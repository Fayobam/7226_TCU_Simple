#pragma once
#include <Arduino.h>
#include <DNSServer.h>
#include <ESPAsyncWebServer.h>
#include "Config.h"
#include "WCanBus.h"

// ============================================================================
// Core 0 AP-Only Web Server & WebSocket Telemetry/Tuning Interface
// - Serves gzipped PROGMEM dashboard (include/tcu_index_html.h)
// - Thread-safe spinlock snapshots between Core 1 (physics) and Core 0 (web)
// ============================================================================
class WebUI {
  public:
    WebUI();

    void begin(const TcuSettings& initial_settings);
    void loop(); // Called periodically on Core 0

    // Called from Core 1 (non-blocking spinlock copy, a few microseconds)
    void publishTelemetry(const TcuTelemetry& t);
    void publishLearnWiz(const LearnWizSnapshot& snap);
    void publishShiftTrace(const ShiftTraceBuffer& trace);
    void ingestAutoLearn(const AutoLearnEvent& ev);
    void ingestShiftAdapt(const ShiftAdaptEvent& ev);
    void ingestTccAdapt(const TccAdaptEvent& ev);
    uint32_t latestTraceSeq();
    void readControlInputs(TcuSettings& out_cfg, BenchCommand& out_bench,
                           bool& out_web_up, bool& out_web_down,
                           bool& out_wcan_up_held, bool& out_wcan_dn_held);
    bool popWizCommand(uint8_t& out_mode, bool& out_reset);
    bool isOtaActive() const { return _ota_active; }

  private:
    void handleWsEvent(AsyncWebSocket* srv, AsyncWebSocketClient* client,
                       AwsEventType type, void* arg, uint8_t* data, size_t len);
    void processQueuedCommands();
    void handleCommandJson(uint32_t client_id, const char* json_str);
    void pushTelemetry();
    void broadcastSettings(const char* msg, bool ok);
    void sendSettingsToClient(uint32_t client_id, const char* msg, bool ok);
    String buildTelemetryJson();
    String buildSettingsJson(const char* msg, bool ok);
    String buildTraceJson(uint32_t req_seq = 0);
    String buildTraceIndexJson(uint32_t after_seq = 0);
    String buildLearnWizJson();

    DNSServer      _dns;
    AsyncWebServer _server;
    AsyncWebSocket _ws;

    portMUX_TYPE _mux = portMUX_INITIALIZER_UNLOCKED;
    TcuTelemetry     _telem = {};
    TcuSettings      _cfg = {};
    BenchCommand     _bench = {false, 100, 100, 0, SOL_NONE};
    bool             _web_up_req = false;
    bool             _web_down_req = false;
    bool             _learn_dirty = false;
    uint32_t         _learn_dirty_ms = 0;
    bool             _learn_broadcast_pend = false;
    LearnWizSnapshot _wiz_snap = {};
    bool             _wiz_cmd_pend = false;
    uint8_t          _wiz_cmd_mode = WIZ_OFF;
    bool             _wiz_cmd_reset = false;

    struct CmdSlot {
        uint32_t client_id;
        char     body[4096];
    };
    CmdSlot _cmd_q[4] = {};
    uint8_t _cmd_head = 0;
    uint8_t _cmd_tail = 0;
    uint8_t _cmd_count = 0;

    // Multi-frame / multi-packet WebSocket RX reassembly buffer (fixes mobile TCP splits)
    uint32_t _rx_client_id = 0;
    size_t   _rx_expected  = 0;
    size_t   _rx_written   = 0;
    char     _rx_buf[4096] = {};

    uint32_t _last_push_ms = 0;
    uint32_t _last_cleanup_ms = 0;
    float    _tcu_temp_c = 0.0f;
    WCanBus  _wcan;

    // Standstill-interlocked Wi-Fi OTA update state (Core 0 only)
    volatile bool _ota_active = false;
    bool          _ota_ok = false;
    bool          _ota_reboot_pend = false;
    uint32_t      _ota_reboot_at_ms = 0;
    uint32_t      _ota_last_chunk_ms = 0;
    char          _ota_err[96] = {};
};
