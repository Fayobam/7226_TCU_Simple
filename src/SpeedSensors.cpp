#include "SpeedSensors.h"

static constexpr float MAX_RPM_N2  = 8500.0f;
static constexpr float MAX_RPM_N3  = 8500.0f;
static constexpr float MAX_RPM_OUT = 9000.0f;
static constexpr float MAX_RPM_ENG = 8500.0f;

bool SpeedSensors::initUnit(pcnt_unit_handle_t* unit_out, uint8_t pin) {
    pcnt_unit_config_t ucfg = {};
    ucfg.high_limit = 32767;
    ucfg.low_limit  = -1;
    if (pcnt_new_unit(&ucfg, unit_out) != ESP_OK) return false;

    // 1.2 us hardware glitch filter rejects ignition/solenoid switching spikes
    pcnt_glitch_filter_config_t fcfg = {};
    fcfg.max_glitch_ns = 1200;
    if (pcnt_unit_set_glitch_filter(*unit_out, &fcfg) != ESP_OK) return false;

    pcnt_chan_config_t ccfg = {};
    ccfg.edge_gpio_num  = pin;
    ccfg.level_gpio_num = -1;
    pcnt_channel_handle_t chan = nullptr;
    if (pcnt_new_channel(*unit_out, &ccfg, &chan) != ESP_OK) return false;

    // Count BOTH rising & falling edges for 2x low-speed resolution
    if (pcnt_channel_set_edge_action(
            chan,
            PCNT_CHANNEL_EDGE_ACTION_INCREASE,
            PCNT_CHANNEL_EDGE_ACTION_INCREASE) != ESP_OK) {
        return false;
    }

    if (pcnt_unit_enable(*unit_out) != ESP_OK) return false;
    if (pcnt_unit_clear_count(*unit_out) != ESP_OK) return false;
    if (pcnt_unit_start(*unit_out) != ESP_OK) return false;
    return true;
}

int SpeedSensors::readAndClear(pcnt_unit_handle_t unit) {
    if (!unit) return 0;
    int count = 0;
    if (pcnt_unit_get_count(unit, &count) == ESP_OK) {
        pcnt_unit_clear_count(unit);
        return (count > 0) ? count : 0;
    }
    return 0;
}

bool SpeedSensors::begin() {
    _win_n2.reset();
    _win_n3.reset();
    _win_out.reset();
    _win_eng.reset();

    bool ok = true;
    ok = ok && initUnit(&_u_n2,  PIN_N2_SPEED);
    ok = ok && initUnit(&_u_n3,  PIN_N3_SPEED);
    ok = ok && initUnit(&_u_out, PIN_OUT_SPEED);
    ok = ok && initUnit(&_u_eng, PIN_ENG_SPEED);

    _hw_ok = ok;
    _last_ms = millis();
    if (_hw_ok) {
        Serial.println("SpeedSensors: 4x ESP32 PCNT initialized (both-edge, 1.2us filter, 5x20ms window).");
    } else {
        Serial.println("SpeedSensors: PCNT init FAILED — speeds disabled.");
    }
    return _hw_ok;
}

bool SpeedSensors::update(uint32_t now_ms, const TcuSettings& cfg, SpeedReadings& out) {
    out.hw_ok = _hw_ok;
    if (!_hw_ok) {
        out.n2_rpm = out.n3_rpm = out.turbine_rpm = out.output_rpm = out.engine_rpm = 0.0f;
        return false;
    }

    uint32_t dt = now_ms - _last_ms;
    if (dt < PCNT_SAMPLE_MS) return false;
    _last_ms = now_ms;

    uint16_t e_n2  = static_cast<uint16_t>(readAndClear(_u_n2));
    uint16_t e_n3  = static_cast<uint16_t>(readAndClear(_u_n3));
    uint16_t e_out = static_cast<uint16_t>(readAndClear(_u_out));
    uint16_t e_eng = static_cast<uint16_t>(readAndClear(_u_eng));

    const TransSpec& spec = getTransSpec(cfg.trans_variant);
    float out_ppr = (cfg.out_ppr >= 1) ? static_cast<float>(cfg.out_ppr) : 1.0f;
    float eng_ppr = (cfg.eng_ppr >= 1) ? static_cast<float>(cfg.eng_ppr) : 1.0f;

    out.n2_rpm      = _win_n2.push(e_n2,  dt, TEETH_N2, MAX_RPM_N2);
    out.n3_rpm      = _win_n3.push(e_n3,  dt, TEETH_N3, MAX_RPM_N3);
    if (cfg.out_speed_en) {
        out.output_rpm = _win_out.push(e_out, dt, out_ppr, MAX_RPM_OUT);
    } else {
        _win_out.reset();
        out.output_rpm = 0.0f;
    }
    out.engine_rpm  = _win_eng.push(e_eng, dt, eng_ppr, MAX_RPM_ENG);
    out.turbine_rpm = computeTurbineRpm(out.n2_rpm, out.n3_rpm, spec.blend_k);
    out.sample_seq  = ++_seq;
    return true;
}
