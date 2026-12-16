#include "WCanBus.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

static WCanBus* g_wcan_inst = nullptr;

bool WCanBus::begin() {
    g_wcan_inst = this;
    if (esp_now_init() != ESP_OK) {
        Serial.println("WCanBus: esp_now_init() failed");
        _ready = false;
        return false;
    }

    esp_now_register_recv_cb([](const esp_now_recv_info_t* info, const uint8_t* data, int len) {
        (void)info;
        WCanBus::onRecvStatic(nullptr, data, len);
    });

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, WCAN_BCAST_MAC, 6);
    peer.channel = 0;          // Follow active SoftAP channel (WCAN_WIFI_CHANNEL = 6)
    peer.ifidx   = WIFI_IF_AP; // Transmit on SoftAP interface (zero STA netif needed)
    peer.encrypt = false;

    if (!esp_now_is_peer_exist(WCAN_BCAST_MAC)) {
        if (esp_now_add_peer(&peer) != ESP_OK) {
            Serial.println("WCanBus: esp_now_add_peer(BCAST) failed");
            _ready = false;
            return false;
        }
    }

    _ready = true;
    Serial.printf("WCanBus: ESP-NOW v%u active on Ch %u (Broadcast FF:FF:FF:FF:FF:FF)\n",
                  WCAN_VERSION, WCAN_WIFI_CHANNEL);
    return true;
}

void WCanBus::onRecvStatic(const uint8_t* mac, const uint8_t* data, int len) {
    (void)mac;
    if (!g_wcan_inst || !data || len <= 0) return;
    WCanFrame f = {};
    if (wcanUnpack(data, static_cast<size_t>(len), f)) {
        g_wcan_inst->handleRxFrame(f);
    }
}

void WCanBus::handleRxFrame(const WCanFrame& f) {
    if (f.src_node == WCAN_NODE_TCU || f.src_node >= WCAN_NODE_MAX) return;
    uint32_t now = millis();

    portENTER_CRITICAL(&_mux);
    _rx_total++;
    WCanNodeHealth& nh = _nodes[f.src_node];
    nh.seen         = true;
    nh.last_seen_ms = now;
    nh.rx_count++;
    nh.last_seq     = f.seq;

    if (f.msg_id == WCAN_MSG_SW_CTRL && f.len >= sizeof(WCanSwCtrl)) {
        WCanSwCtrl sw = {};
        memcpy(&sw, f.data, sizeof(sw));
        _sw_btn_state  = sw.btn_state;
        _sw_last_rx_ms = now;

        // Deduplicate 3x instant burst frames via rolling sequence counter
        if (!_sw_has_seq || f.seq != _sw_last_seq) {
            _sw_has_seq  = true;
            _sw_last_seq = f.seq;
            if (sw.btn_edges & WCAN_SW_PADDLE_UP)   _sw_up_edge   = true;
            if (sw.btn_edges & WCAN_SW_PADDLE_DOWN) _sw_dn_edge   = true;
            if (sw.btn_edges & WCAN_SW_MODE_CYCLE)  _sw_mode_edge = true;
        }
    } else if (f.msg_id == WCAN_MSG_REAR_BODY && f.len >= sizeof(WCanRearBody)) {
        WCanRearBody rb = {};
        memcpy(&rb, f.data, sizeof(rb));
        _rear_brake_sw   = (rb.flags & WCAN_REAR_BRAKE_SW) != 0;
        _rear_last_rx_ms = now;
    }
    portEXIT_CRITICAL(&_mux);
}

void WCanBus::popWirelessInputs(uint32_t now_ms, WCanRxInputs& out) {
    portENTER_CRITICAL(&_mux);
    out.up_edge   = _sw_up_edge;
    out.down_edge = _sw_dn_edge;
    out.mode_edge = _sw_mode_edge;
    _sw_up_edge   = false;
    _sw_dn_edge   = false;
    _sw_mode_edge = false;

    // 180 ms dead-man failsafe on held buttons (never sticks ON if RF drops)
    bool sw_alive = ((now_ms - _sw_last_rx_ms) <= WCAN_HOLD_DEADMAN_MS);
    out.up_held   = sw_alive && ((_sw_btn_state & WCAN_SW_PADDLE_UP) != 0);
    out.down_held = sw_alive && ((_sw_btn_state & WCAN_SW_PADDLE_DOWN) != 0);

    bool rear_alive = ((now_ms - _rear_last_rx_ms) <= WCAN_NODE_TIMEOUT_MS);
    out.brake_sw    = rear_alive && _rear_brake_sw;
    portEXIT_CRITICAL(&_mux);
}

uint8_t WCanBus::getOnlineNodeMask(uint32_t now_ms) const {
    uint8_t mask = 0;
    portENTER_CRITICAL(&_mux);
    for (uint8_t i = 1; i < WCAN_NODE_MAX; ++i) {
        if (_nodes[i].seen && (now_ms - _nodes[i].last_seen_ms) <= WCAN_NODE_TIMEOUT_MS) {
            mask |= static_cast<uint8_t>(1U << i);
        }
    }
    portEXIT_CRITICAL(&_mux);
    return mask;
}

void WCanBus::sendBroadcast(uint16_t msg_id, const void* payload, uint8_t len) {
    if (!_ready) return;
    uint8_t buf[WCAN_MAX_FRAME_LEN];
    size_t n = wcanPack(buf, sizeof(buf), msg_id, WCAN_NODE_TCU, ++_tx_seq, payload, len);
    if (n > 0) {
        if (esp_now_send(WCAN_BCAST_MAC, buf, n) == ESP_OK) {
            _tx_count++;
        }
    }
}

void WCanBus::loop(uint32_t now_ms, const TcuTelemetry& telem, const TcuSettings& cfg, float tcu_temp_c) {
    if (!_ready) return;

    // 1. 0x100 TCU_DRIVE @ 20 Hz (50 ms) OR immediately on gear/range transition
    bool state_changed = (telem.gear != _prev_gear) || (telem.range != _prev_range);
    if (state_changed || (now_ms - _last_drive_tx_ms) >= 50) {
        _last_drive_tx_ms = now_ms;
        _prev_gear        = telem.gear;
        _prev_range       = telem.range;

        WCanTcuDrive d = {};
        d.range       = telem.range;
        d.gear        = telem.gear;
        d.target_gear = telem.target_gear;
        d.stage       = telem.stage;
        d.drive_mode  = telem.drive_mode;
        float ltps    = telem.tps_valid ? telem.tps_pct : telem.eff_tps_pct;
        d.tps_pct     = static_cast<uint8_t>(constrain((int)(ltps + 0.5f), 0, 100));
        d.atf_temp_c  = static_cast<int8_t>(constrain((int)(telem.atf_temp_c + 0.5f), -20, 125));
        d.tcc_pct     = telem.tcc_pct;
        d.eng_rpm     = static_cast<uint16_t>(constrain((int)(telem.engine_rpm + 0.5f), 0, 10000));
        d.turb_rpm    = static_cast<uint16_t>(constrain((int)(telem.turbine_rpm + 0.5f), 0, 10000));
        d.out_rpm     = static_cast<uint16_t>(constrain((int)(telem.eff_out_rpm + 0.5f), 0, 10000));

        float rl = (cfg.redline_rpm > 3000) ? static_cast<float>(cfg.redline_rpm) : 6200.0f;
        float start_rpm = rl * 0.48f;
        float sl = (telem.engine_rpm <= start_rpm) ? 0.0f : ((telem.engine_rpm - start_rpm) / (rl - start_rpm)) * 100.0f;
        d.shift_light_pct = static_cast<uint8_t>(constrain((int)(sl + 0.5f), 0, 100));

        uint8_t fl = 0;
        if (telem.range == RANGE_REVERSE)                 fl |= WCAN_TCU_FLAG_REVERSE;
        if (telem.stage != STAGE_IDLE)                    fl |= WCAN_TCU_FLAG_SHIFTING;
        if (telem.engine_rpm >= rl * 0.94f)               fl |= WCAN_TCU_FLAG_REDLINE;
        if (telem.slip_warning)                           fl |= WCAN_TCU_FLAG_SLIP_WARN;
        if (telem.bench_mode)                             fl |= WCAN_TCU_FLAG_BENCH;
        if (d.tps_pct >= 85)                              fl |= WCAN_TCU_FLAG_WOT_CUT;
        if (telem.atf_valid && telem.atf_temp_c >= 108.0f)fl |= WCAN_TCU_FLAG_ATF_HOT;
        if (telem.tcc_pct >= 15)                          fl |= WCAN_TCU_FLAG_TCC_LOCKED;
        d.flags = fl;

        sendBroadcast(WCAN_MSG_TCU_DRIVE, &d, sizeof(d));
    }

    // 2. 0x101 TCU_DIAG @ 2 Hz (500 ms)
    if ((now_ms - _last_diag_tx_ms) >= 500) {
        _last_diag_tx_ms = now_ms;
        WCanTcuDiag dg = {};
        dg.tcu_temp_c      = static_cast<int8_t>(constrain((int)(tcu_temp_c + 0.5f), -20, 125));
        dg.last_grade      = telem.last_shift_grade;
        dg.tcc_state       = telem.tcc_state;
        dg.eff_sport_pct   = telem.eff_sport_pct;
        dg.last_shift_ms   = telem.last_shift_ms;
        dg.conv_slip_rpm   = telem.conv_slip_rpm;
        dg.adapt_count     = telem.adapt_count;
        dg.tcc_adapt_count = telem.tcc_adapt_count;
        sendBroadcast(WCAN_MSG_TCU_DIAG, &dg, sizeof(dg));
    }
}
