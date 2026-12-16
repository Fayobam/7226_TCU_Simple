#include "Inputs.h"

static constexpr uint32_t BUTTON_DEBOUNCE_MS = 50;
static constexpr uint32_t ATF_PN_DEBOUNCE_MS = 100;

void Inputs::begin() {
    pinMode(PIN_PADDLE_UP,   INPUT_PULLDOWN);
    pinMode(PIN_PADDLE_DOWN, INPUT_PULLDOWN);
    pinMode(PIN_TPS,         INPUT);
    pinMode(PIN_ATF_TEMP,    INPUT);

    _up_prev   = (digitalRead(PIN_PADDLE_UP) == HIGH);
    _down_prev = (digitalRead(PIN_PADDLE_DOWN) == HIGH);
    _pn_since_ms = millis();
}

void Inputs::readButtons(uint32_t now_ms, InputReadings& out) {
    bool up   = (digitalRead(PIN_PADDLE_UP) == HIGH);
    bool down = (digitalRead(PIN_PADDLE_DOWN) == HIGH);
    out.up_raw   = up;
    out.down_raw = down;
    out.up_edge   = false;
    out.down_edge = false;

    if (up && !_up_prev && (now_ms - _last_up_ms >= BUTTON_DEBOUNCE_MS)) {
        out.up_edge = true;
        _last_up_ms = now_ms;
    }
    if (down && !_down_prev && (now_ms - _last_down_ms >= BUTTON_DEBOUNCE_MS)) {
        out.down_edge = true;
        _last_down_ms = now_ms;
    }
    _up_prev   = up;
    _down_prev = down;
}

void Inputs::readTps(const TcuSettings& cfg, InputReadings& out) {
    (void)out;
    float raw_v = analogReadMilliVolts(PIN_TPS) / 1000.0f;

    // 3-sample median spike filter: rejects single-sample ignition/alternator EMI glitches with ~0 lag
    if (!_tps_win_init) {
        _tps_win[0] = _tps_win[1] = _tps_win[2] = raw_v;
        _tps_win_init = true;
    } else {
        _tps_win[_tps_win_idx] = raw_v;
        _tps_win_idx = (_tps_win_idx + 1) % 3;
    }
    float a = _tps_win[0], b = _tps_win[1], c = _tps_win[2];
    float v = (a > b) ? ((b > c) ? b : ((a > c) ? c : a))
                      : ((a > c) ? a : ((b > c) ? c : b));
    _tps_v = v;

    if (v < TPS_VALID_MIN_V || v > TPS_VALID_MAX_V) {
        _tps_valid = false;
        _tps_filt += 0.04f * (0.0f - _tps_filt);
        return;
    }

    _tps_valid = true;
    float span = cfg.tps_wot_v - cfg.tps_closed_v;
    float pct = (span > 0.1f) ? ((v - cfg.tps_closed_v) / span) * 100.0f : 0.0f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;

    // Gentle asymmetric EMA @ 500 Hz: fast rise (~25 ms tau) for crisp throttle response,
    // smoother fall (~57 ms tau) to damp ADC/potentiometer noise without sluggishness.
    float alpha = (pct > _tps_filt) ? 0.08f : 0.035f;
    _tps_filt += alpha * (pct - _tps_filt);
}

void Inputs::readAtf(uint32_t now_ms, InputReadings& out) {
    (void)out;
    float v = analogReadMilliVolts(PIN_ATF_TEMP) / 1000.0f;
    _atf_v = v;

    bool raw_open    = (v >= ATF_PN_OPEN_V);
    bool raw_engaged = (v > ATF_SHORT_MIN_V && v < ATF_PN_OPEN_V);

    _atf_valid = raw_engaged;
    if (raw_engaged) {
        // R9 = 2.7K (red-violet-red) pullup to 3.3V, PTC thermistor on conductor plate
        float denom = ADC_REF_V - v;
        if (denom > 0.05f) {
            float ohms = TEMP_PULLUP_OHMS * (v / denom);
            float temp_c = (ohms - 800.0f) / 10.0f;
            if (temp_c < -20.0f) temp_c = -20.0f;
            if (temp_c > 150.0f) temp_c = 150.0f;
            _atf_temp_c += 0.05f * (temp_c - _atf_temp_c);
        }
    }

    // Debounce P/N (open >3.0V) vs Engaged (0.1..3.0V). Short (<0.1V) holds previous state safely.
    if (raw_open || raw_engaged) {
        bool cand_pn = raw_open;
        if (cand_pn != _pn_candidate) {
            _pn_candidate = cand_pn;
            _pn_since_ms = now_ms;
        } else if (cand_pn != _pn_state && (now_ms - _pn_since_ms >= ATF_PN_DEBOUNCE_MS)) {
            _pn_state = cand_pn;
        }
    }
}

void Inputs::update(uint32_t now_ms, const TcuSettings& cfg, InputReadings& out) {
    readButtons(now_ms, out);
    if (_adc_phase == 0) {
        readTps(cfg, out);
    } else {
        readAtf(now_ms, out);
    }
    _adc_phase ^= 1;

    // Always write cached analog & P/N states on EVERY 1 ms tick (prevents Tick-0 false Drive glitch)
    out.tps_v       = _tps_v;
    out.tps_pct     = _tps_filt;
    out.tps_valid   = _tps_valid;
    out.atf_v       = _atf_v;
    out.atf_temp_c  = _atf_temp_c;
    out.atf_open_pn = _pn_state;
    out.atf_valid   = _atf_valid;
}
