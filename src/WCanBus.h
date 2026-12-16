#pragma once
#include <Arduino.h>
#include "Config.h"
#include "WCanProtocol.h"

// ============================================================================
// Core 0 Wireless CAN-Bus (W-CAN v1.0) Driver over ESP-NOW
// - Runs strictly on Core 0 alongside Wi-Fi SoftAP (Channel 6)
// - Zero CPU overhead on Core 1 1000 Hz Gearbox physics loop
// ============================================================================
struct WCanNodeHealth {
    bool     seen;
    uint32_t last_seen_ms;
    uint32_t rx_count;
    uint16_t last_seq;
};

struct WCanRxInputs {
    bool up_edge;
    bool down_edge;
    bool up_held;
    bool down_held;
    bool mode_edge;
    bool brake_sw;
};

class WCanBus {
  public:
    bool begin(); // Call on Core 0 AFTER WiFi.softAP(..., WCAN_WIFI_CHANNEL)
    void loop(uint32_t now_ms, const TcuTelemetry& telem, const TcuSettings& cfg, float tcu_temp_c);

    // Non-blocking spinlock read for Core 1 (~1 us)
    void popWirelessInputs(uint32_t now_ms, WCanRxInputs& out);

    // Bus health snapshot for WebUI diagnostics
    uint8_t getOnlineNodeMask(uint32_t now_ms) const;
    uint32_t getTxCount() const { return _tx_count; }
    uint32_t getRxCount() const { return _rx_total; }
    bool isReady() const { return _ready; }

  private:
    static void onRecvStatic(const uint8_t* mac, const uint8_t* data, int len);
    void handleRxFrame(const WCanFrame& f);
    void sendBroadcast(uint16_t msg_id, const void* payload, uint8_t len);

    bool         _ready = false;
    uint16_t     _tx_seq = 0;
    uint32_t     _tx_count = 0;
    uint32_t     _rx_total = 0;
    uint32_t     _last_drive_tx_ms = 0;
    uint32_t     _last_diag_tx_ms = 0;
    uint8_t      _prev_gear = 255;
    uint8_t      _prev_range = 255;

    mutable portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
    WCanNodeHealth _nodes[WCAN_NODE_MAX] = {};

    // Decoded wireless steering / body inputs
    bool     _sw_up_edge = false;
    bool     _sw_dn_edge = false;
    bool     _sw_mode_edge = false;
    uint16_t _sw_btn_state = 0;
    uint32_t _sw_last_rx_ms = 0;
    bool     _sw_has_seq = false;
    uint16_t _sw_last_seq = 0;

    bool     _rear_brake_sw = false;
    uint32_t _rear_last_rx_ms = 0;
};
