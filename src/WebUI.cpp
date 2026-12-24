#include "WebUI.h"
#include "SettingsStore.h"
#include "Gearbox.h"
#include "tcu_index_html.h"
#include <WiFi.h>
#include <ArduinoJson.h>
#include <Update.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <cstring>

static constexpr uint32_t TELEM_PUSH_MS = 50; // 20 Hz live dashboard refresh (Core 0)

// ============================================================================
// Warm-Reboot-Persistent 8-Shift 200 Hz Ring Buffer (.noinit SRAM)
// - Never touched while idling/cruising (only written on shift completion).
// - Survives ESP32 software/WDT/brownout resets with zero Flash wear.
// ============================================================================
struct TraceRingStore {
    uint32_t magic;
    uint32_t checksum;
    uint32_t latest_seq;
    uint8_t  head;  // Next write index (0..SHIFT_TRACE_RING_SIZE-1)
    uint8_t  count; // Valid entries (0..SHIFT_TRACE_RING_SIZE)
    uint16_t reserved;
    ShiftTraceBuffer slots[SHIFT_TRACE_RING_SIZE];
};

static __NOINIT_ATTR TraceRingStore g_trace_ring;

static uint32_t computeRingChecksum(const TraceRingStore& r) {
    uint32_t h = 2166136261UL;
    auto mix = [&](uint32_t v) { h ^= v; h *= 16777619UL; };
    mix(r.magic);
    mix(r.latest_seq);
    mix((static_cast<uint32_t>(r.head) << 8) | r.count);
    for (uint8_t i = 0; i < r.count && i < SHIFT_TRACE_RING_SIZE; ++i) {
        const ShiftTraceBuffer& s = r.slots[i];
        mix(s.seq);
        mix((static_cast<uint32_t>(s.row) << 16) | s.count);
        mix(s.duration_ms);
    }
    return h;
}

static void initOrRecoverTraceRing() {
    esp_reset_reason_t reason = esp_reset_reason();
    bool can_recover = (reason != ESP_RST_POWERON) &&
                       (g_trace_ring.magic == SHIFT_TRACE_RING_MAGIC) &&
                       (g_trace_ring.head < SHIFT_TRACE_RING_SIZE) &&
                       (g_trace_ring.count <= SHIFT_TRACE_RING_SIZE);
    if (can_recover) {
        for (uint8_t i = 0; i < g_trace_ring.count; ++i) {
            if (g_trace_ring.slots[i].count > SHIFT_TRACE_MAX_SAMPLES) {
                can_recover = false;
                break;
            }
        }
    }
    if (can_recover && g_trace_ring.checksum == computeRingChecksum(g_trace_ring)) {
        Serial.printf("WebUI: recovered %u shift trace(s) across warm reset (latest seq=%lu).\n",
                      g_trace_ring.count, (unsigned long)g_trace_ring.latest_seq);
        return;
    }
    memset(&g_trace_ring, 0, sizeof(g_trace_ring));
    g_trace_ring.magic    = SHIFT_TRACE_RING_MAGIC;
    g_trace_ring.checksum = computeRingChecksum(g_trace_ring);
}

static const char CAPTIVE_PORTAL_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="refresh" content="3;url=http://192.168.4.1/">
<title>SIMPLETCU — Connected</title>
<style>
  *{box-sizing:border-box;margin:0;padding:0}
  body{font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;background:#0b0f14;color:#e6edf3;display:flex;align-items:center;justify-content:center;min-height:100vh;padding:20px}
  .card{width:100%;max-width:420px;background:#141b24;border:1px solid #263242;border-radius:14px;padding:24px;box-shadow:0 12px 32px rgba(0,0,0,.45)}
  h1{font-size:1.35rem;letter-spacing:.04em;color:#58a6ff;margin-bottom:6px}
  .sub{font-size:.9rem;color:#9aa7b8;margin-bottom:18px}
  .info{background:#0e141c;border:1px solid #1f2a38;border-radius:10px;padding:12px 14px;margin-bottom:16px;font-size:.88rem;line-height:1.55}
  .info b{color:#e6edf3}
  .info code{color:#7ee787;font-family:monospace}
  .led{font-size:.82rem;color:#9aa7b8;margin-bottom:18px;line-height:1.5}
  .led b{color:#58a6ff}
  .btn{display:block;width:100%;text-align:center;background:#1f6feb;color:#fff;text-decoration:none;font-weight:600;padding:13px 16px;border-radius:10px;font-size:1rem}
  .btn:active{background:#1a5fd0}
  .hint{text-align:center;font-size:.78rem;color:#7d8b9c;margin-top:12px}
</style>
</head>
<body>
  <div class="card">
    <h1>SIMPLETCU</h1>
    <div class="sub">Mercedes 722.6 (NAG1) Manual Transmission Controller</div>
    <div class="info">
      <div><b>Wi-Fi Network:</b> <code>SIMPLETCU</code> &nbsp;/&nbsp; <b>Pass:</b> <code>SIMPLETCU</code></div>
      <div><b>Web Interface:</b> <code>http://192.168.4.1</code></div>
      <div><b>Tip:</b> If your phone warns "No Internet", choose <b>Keep / Stay Connected</b>, then open any URL or tap below.</div>
    </div>
    <div class="led">
      <b>Blue LED Status:</b> Slow blink = P/N &bull; Solid = In Gear &bull; Fast blink = Shifting &bull; Double blink = Bench &bull; Rapid flash = Fault/Slip
    </div>
    <a class="btn" href="http://192.168.4.1/">Open TCU Web Interface</a>
    <div class="hint">Redirecting automatically in 3 seconds&hellip;</div>
  </div>
</body>
</html>)rawliteral";

WebUI::WebUI() : _server(80), _ws("/ws") {}

void WebUI::begin(const TcuSettings& initial_settings) {
    initOrRecoverTraceRing();
    portENTER_CRITICAL(&_mux);
    _cfg = initial_settings;
    _bench = {false, 100, 100, 0, SOL_NONE};
    _telem.trace_seq = g_trace_ring.latest_seq;
    portEXIT_CRITICAL(&_mux);

    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS, WCAN_WIFI_CHANNEL, 0, 4);
    WiFi.setSleep(false);

    // Start Wireless CAN-Bus (ESP-NOW) on the exact same fixed Wi-Fi channel
    _wcan.begin();

    // Captive DNS: resolve every domain to the ESP32 AP IP (192.168.4.1)
    _dns.setErrorReplyCode(DNSReplyCode::NoError);
    _dns.start(53, "*", WiFi.softAPIP());

    Serial.printf("WebUI: AP started SSID='%s' IP=%s (Captive Portal active)\n",
                  AP_SSID, WiFi.softAPIP().toString().c_str());

    _ws.onEvent([this](AsyncWebSocket* s, AsyncWebSocketClient* c,
                       AwsEventType type, void* arg, uint8_t* data, size_t len) {
        this->handleWsEvent(s, c, type, arg, data, len);
    });
    _server.addHandler(&_ws);

    const String ap_ip = WiFi.softAPIP().toString();
    const String root_url = String("http://") + ap_ip + "/";
    const String portal_url = String("http://") + ap_ip + "/portal";

    _server.on("/", HTTP_GET, [ap_ip, root_url](AsyncWebServerRequest* req) {
        if (req->host().length() > 0 && req->host() != ap_ip) {
            req->redirect(root_url);
            return;
        }
        AsyncWebServerResponse* res = req->beginResponse(
            200, "text/html", TCU_INDEX_HTML_GZ, TCU_INDEX_HTML_GZ_LEN);
        res->addHeader("Content-Encoding", "gzip");
        res->addHeader("Cache-Control", "no-store");
        res->addHeader("X-Content-Type-Options", "nosniff");
        req->send(res);
    });

    _server.on("/portal", HTTP_GET, [](AsyncWebServerRequest* req) {
        AsyncWebServerResponse* res = req->beginResponse(200, "text/html", CAPTIVE_PORTAL_HTML);
        res->addHeader("Cache-Control", "no-store");
        req->send(res);
    });

    _server.on("/api/status", HTTP_GET, [this](AsyncWebServerRequest* req) {
        req->send(200, "application/json", this->buildTelemetryJson());
    });

    _server.on("/api/settings", HTTP_GET, [this](AsyncWebServerRequest* req) {
        req->send(200, "application/json", this->buildSettingsJson("ok", true));
    });

    _server.on("/api/trace", HTTP_GET, [this](AsyncWebServerRequest* req) {
        uint32_t seq = req->hasParam("seq") ? req->getParam("seq")->value().toInt() : 0;
        req->send(200, "application/json", this->buildTraceJson(seq));
    });

    _server.on("/api/traces", HTTP_GET, [this](AsyncWebServerRequest* req) {
        uint32_t after = req->hasParam("after") ? req->getParam("after")->value().toInt() : 0;
        req->send(200, "application/json", this->buildTraceIndexJson(after));
    });

    _server.on("/api/learn_wiz", HTTP_GET, [this](AsyncWebServerRequest* req) {
        req->send(200, "application/json", this->buildLearnWizJson());
    });

    auto isOtaSafe = [this]() -> bool {
        TcuTelemetry t;
        portENTER_CRITICAL(&_mux);
        t = _telem;
        portEXIT_CRITICAL(&_mux);
        return (t.range == RANGE_PN && t.output_rpm < 20.0f &&
                t.n2_rpm < 50.0f && t.n3_rpm < 50.0f && t.engine_rpm < 150.0f);
    };

    _server.on("/api/ota_info", HTTP_GET, [isOtaSafe](AsyncWebServerRequest* req) {
        char buf[192];
        snprintf(buf, sizeof(buf),
                 "{\"fw\":\"%s\",\"build\":\"%s %s\",\"safe\":%s,\"maxBytes\":%lu}",
                 FW_VERSION, __DATE__, __TIME__, isOtaSafe() ? "true" : "false",
                 (unsigned long)ESP.getFreeSketchSpace());
        req->send(200, "application/json", buf);
    });

    auto setWdtMs = [](uint32_t ms) {
        esp_task_wdt_config_t w = {};
        w.timeout_ms     = ms;
        w.idle_core_mask = 0;
        w.trigger_panic  = true;
        esp_task_wdt_reconfigure(&w);
    };

    _server.on(
        "/api/ota", HTTP_POST,
        [this, setWdtMs](AsyncWebServerRequest* req) {
            if (_ota_ok) {
                req->send(200, "application/json", "{\"ok\":true,\"msg\":\"Firmware flashed! Rebooting TCU...\"}");
            } else {
                _ota_active = false;
                setWdtMs(250);
                String msg = _ota_err[0] ? String(_ota_err) : String("OTA upload failed");
                msg.replace("\"", "'");
                req->send(409, "application/json", String("{\"ok\":false,\"msg\":\"") + msg + "\"}");
            }
        },
        [this, isOtaSafe, setWdtMs](AsyncWebServerRequest* req, const String& filename, size_t index,
                                    uint8_t* data, size_t len, bool final) {
            (void)filename;
            if (index == 0) {
                _ota_ok = false;
                _ota_err[0] = '\0';
                if (!isOtaSafe()) {
                    strlcpy(_ota_err, "OTA blocked: Shift to P/N with engine OFF", sizeof(_ota_err));
                    return;
                }
                if (len == 0 || data[0] != 0xE9) {
                    strlcpy(_ota_err, "Invalid image: select ESP32 firmware.bin", sizeof(_ota_err));
                    return;
                }
                // Quiesce WebSockets, W-CAN & Core 1 loop and relax WDT during SPI flash erases
                _ota_active = true;
                _ota_last_chunk_ms = millis();
                _ws.closeAll();
                setWdtMs(15000);
                size_t otaSize = UPDATE_SIZE_UNKNOWN;
                if (req->hasHeader("X-Ota-Size")) {
                    size_t hdrSz = static_cast<size_t>(req->header("X-Ota-Size").toInt());
                    if (hdrSz > 65536 && hdrSz <= ESP.getFreeSketchSpace()) otaSize = hdrSz;
                }
                if (!Update.begin(otaSize, U_FLASH)) {
                    strlcpy(_ota_err, Update.errorString(), sizeof(_ota_err));
                    _ota_active = false;
                    setWdtMs(250);
                    return;
                }
            }
            if (_ota_err[0] != '\0') return;
            _ota_last_chunk_ms = millis();
            if (len > 0 && Update.write(data, len) != len) {
                strlcpy(_ota_err, Update.errorString(), sizeof(_ota_err));
                Update.abort();
                _ota_active = false;
                setWdtMs(250);
                return;
            }
            if (final) {
                if (!isOtaSafe()) {
                    strlcpy(_ota_err, "OTA aborted: vehicle left P/N standstill", sizeof(_ota_err));
                    Update.abort();
                    _ota_active = false;
                    setWdtMs(250);
                    return;
                }
                if (Update.end(true)) {
                    _ota_ok           = true;
                    _ota_reboot_pend  = true;
                    _ota_reboot_at_ms = millis() + 800;
                } else {
                    strlcpy(_ota_err, Update.errorString(), sizeof(_ota_err));
                    _ota_active = false;
                    setWdtMs(250);
                }
            }
        });

    // Captive portal OS probes (Android, iOS/macOS, Windows, Firefox) -> redirect to /portal info page
    auto sendPortalRedirect = [portal_url](AsyncWebServerRequest* req) {
        req->redirect(portal_url);
    };
    _server.on("/generate_204", HTTP_GET, sendPortalRedirect);
    _server.on("/gen_204", HTTP_GET, sendPortalRedirect);
    _server.on("/hotspot-detect.html", HTTP_GET, sendPortalRedirect);
    _server.on("/library/test/success.html", HTTP_GET, sendPortalRedirect);
    _server.on("/connecttest.txt", HTTP_GET, sendPortalRedirect);
    _server.on("/ncsi.txt", HTTP_GET, sendPortalRedirect);
    _server.on("/redirect", HTTP_GET, sendPortalRedirect);
    _server.on("/fwlink", HTTP_GET, sendPortalRedirect);
    _server.on("/canonical.html", HTTP_GET, sendPortalRedirect);
    _server.on("/success.txt", HTTP_GET, sendPortalRedirect);

    // Any other URL typed in a browser redirects straight to the TCU web interface
    _server.onNotFound([root_url](AsyncWebServerRequest* req) {
        req->redirect(root_url);
    });

    _server.begin();
}

void WebUI::publishTelemetry(const TcuTelemetry& t) {
    portENTER_CRITICAL(&_mux);
    _telem = t;
    portEXIT_CRITICAL(&_mux);
}

void WebUI::publishLearnWiz(const LearnWizSnapshot& snap) {
    portENTER_CRITICAL(&_mux);
    _wiz_snap = snap;
    portEXIT_CRITICAL(&_mux);
}

bool WebUI::popWizCommand(uint8_t& out_mode, bool& out_reset) {
    bool pend = false;
    portENTER_CRITICAL(&_mux);
    if (_wiz_cmd_pend) {
        out_mode      = _wiz_cmd_mode;
        out_reset     = _wiz_cmd_reset;
        _wiz_cmd_pend = false;
        _wiz_cmd_reset = false;
        pend = true;
    }
    portEXIT_CRITICAL(&_mux);
    return pend;
}

void WebUI::publishShiftTrace(const ShiftTraceBuffer& trace) {
    portENTER_CRITICAL(&_mux);
    uint8_t idx = g_trace_ring.head % SHIFT_TRACE_RING_SIZE;
    g_trace_ring.slots[idx] = trace;
    g_trace_ring.head = (idx + 1) % SHIFT_TRACE_RING_SIZE;
    if (g_trace_ring.count < SHIFT_TRACE_RING_SIZE) {
        g_trace_ring.count++;
    }
    g_trace_ring.latest_seq = trace.seq;
    g_trace_ring.magic      = SHIFT_TRACE_RING_MAGIC;
    g_trace_ring.checksum   = computeRingChecksum(g_trace_ring);
    portEXIT_CRITICAL(&_mux);
}

uint32_t WebUI::latestTraceSeq() {
    uint32_t s;
    portENTER_CRITICAL(&_mux);
    s = g_trace_ring.latest_seq;
    portEXIT_CRITICAL(&_mux);
    return s;
}

void WebUI::ingestAutoLearn(const AutoLearnEvent& ev) {
    if (!ev.valid) return;
    uint32_t now = millis();
    portENTER_CRITICAL(&_mux);
    Gearbox::applyAutoLearnSample(_cfg, ev);
    if (!_learn_dirty) {
        _learn_dirty = true;
        _learn_dirty_ms = now;
    }
    _learn_broadcast_pend = true;
    portEXIT_CRITICAL(&_mux);
}

void WebUI::ingestShiftAdapt(const ShiftAdaptEvent& ev) {
    if (!ev.valid) return;
    uint32_t now = millis();
    portENTER_CRITICAL(&_mux);
    Gearbox::applyShiftAdaptSample(_cfg, ev);
    if (!_learn_dirty) {
        _learn_dirty = true;
        _learn_dirty_ms = now;
    }
    _learn_broadcast_pend = true;
    portEXIT_CRITICAL(&_mux);
}

void WebUI::ingestTccAdapt(const TccAdaptEvent& ev) {
    if (!ev.valid) return;
    uint32_t now = millis();
    portENTER_CRITICAL(&_mux);
    Gearbox::applyTccAdaptSample(_cfg, ev);
    if (!_learn_dirty) {
        _learn_dirty = true;
        _learn_dirty_ms = now;
    }
    _learn_broadcast_pend = true;
    portEXIT_CRITICAL(&_mux);
}

void WebUI::readControlInputs(TcuSettings& out_cfg, BenchCommand& out_bench,
                              bool& out_web_up, bool& out_web_down,
                              bool& out_wcan_up_held, bool& out_wcan_dn_held) {
    WCanRxInputs w = {};
    _wcan.popWirelessInputs(millis(), w);

    portENTER_CRITICAL(&_mux);
    out_cfg      = _cfg;
    out_bench    = _bench;
    out_web_up   = _web_up_req || w.up_edge;
    out_web_down = _web_down_req || w.down_edge;
    _web_up_req   = false;
    _web_down_req = false;
    if (w.mode_edge) {
        _cfg.drive_mode = static_cast<uint8_t>((_cfg.drive_mode + 1) % 4);
        out_cfg.drive_mode = _cfg.drive_mode;
        _learn_broadcast_pend = true;
    }
    portEXIT_CRITICAL(&_mux);

    out_wcan_up_held = w.up_held;
    out_wcan_dn_held = w.down_held;
}

void WebUI::handleWsEvent(AsyncWebSocket* srv, AsyncWebSocketClient* client,
                          AwsEventType type, void* arg, uint8_t* data, size_t len) {
    (void)srv;
    if (type == WS_EVT_CONNECT) {
        portENTER_CRITICAL(&_mux);
        if (_cmd_count < 4) {
            CmdSlot& slot = _cmd_q[_cmd_tail];
            slot.client_id = client->id();
            strncpy(slot.body, "{\"cmd\":\"get_settings\"}", sizeof(slot.body) - 1);
            slot.body[sizeof(slot.body) - 1] = '\0';
            _cmd_tail = (_cmd_tail + 1) % 4;
            _cmd_count++;
        }
        portEXIT_CRITICAL(&_mux);
        return;
    }

    if (type == WS_EVT_DISCONNECT) {
        if (_ws.count() <= 1) {
            portENTER_CRITICAL(&_mux);
            _bench.active = false;
            _bench.sol_id = SOL_NONE;
            portEXIT_CRITICAL(&_mux);
        }
        return;
    }

    if (type == WS_EVT_DATA) {
        AwsFrameInfo* info = reinterpret_cast<AwsFrameInfo*>(arg);
        if (info->opcode != WS_TEXT && info->opcode != WS_CONTINUATION) {
            return;
        }
        // Single-packet complete message (fast path)
        if (info->final && info->index == 0 && info->len == len) {
            if (len == 0 || len >= sizeof(_cmd_q[0].body)) return;
            portENTER_CRITICAL(&_mux);
            if (_cmd_count < 4) {
                CmdSlot& slot = _cmd_q[_cmd_tail];
                slot.client_id = client->id();
                memcpy(slot.body, data, len);
                slot.body[len] = '\0';
                _cmd_tail = (_cmd_tail + 1) % 4;
                _cmd_count++;
            }
            portEXIT_CRITICAL(&_mux);
            return;
        }

        // Multi-chunk / fragmented message reassembly (common for save_settings over mobile Wi-Fi)
        if (info->index == 0) {
            _rx_client_id = client->id();
            _rx_expected  = info->len;
            _rx_written   = 0;
        }
        if (client->id() != _rx_client_id || _rx_expected == 0 ||
            _rx_expected >= sizeof(_rx_buf) || (info->index + len) > _rx_expected) {
            _rx_expected = 0;
            _rx_written  = 0;
            return;
        }
        memcpy(_rx_buf + info->index, data, len);
        _rx_written = info->index + len;

        if (info->final && _rx_written == _rx_expected) {
            _rx_buf[_rx_written] = '\0';
            portENTER_CRITICAL(&_mux);
            if (_cmd_count < 4) {
                CmdSlot& slot = _cmd_q[_cmd_tail];
                slot.client_id = client->id();
                memcpy(slot.body, _rx_buf, _rx_written + 1);
                _cmd_tail = (_cmd_tail + 1) % 4;
                _cmd_count++;
            }
            portEXIT_CRITICAL(&_mux);
            _rx_expected = 0;
            _rx_written  = 0;
        }
    }
}

void WebUI::processQueuedCommands() {
    static CmdSlot slot;
    while (true) {
        bool have = false;

        portENTER_CRITICAL(&_mux);
        if (_cmd_count > 0) {
            slot = _cmd_q[_cmd_head];
            _cmd_head = (_cmd_head + 1) % 4;
            _cmd_count--;
            have = true;
        }
        portEXIT_CRITICAL(&_mux);

        if (!have) break;
        handleCommandJson(slot.client_id, slot.body);
    }
}

void WebUI::handleCommandJson(uint32_t client_id, const char* json_str) {
    JsonDocument doc;
    if (deserializeJson(doc, json_str) != DeserializationError::Ok) return;

    const char* cmd = doc["cmd"] | "";
    if (strcmp(cmd, "get_settings") == 0) {
        sendSettingsToClient(client_id, "loaded", true);
        return;
    }

    if (strcmp(cmd, "reset_settings") == 0) {
        uint8_t cur_var = NAG_SMALL;
        portENTER_CRITICAL(&_mux);
        cur_var = _cfg.trans_variant;
        portEXIT_CRITICAL(&_mux);
        uint8_t v = !doc["variant"].isNull() ? (uint8_t)doc["variant"] : cur_var;
        TcuSettings s = makeDefaultSettings(v);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        sendSettingsToClient(client_id, saved ? "Defaults restored & saved" : "Defaults restored (NVS failed)", saved);
        return;
    }

    if (strcmp(cmd, "load_variant_preset") == 0) {
        uint8_t v = (!doc["variant"].isNull() && (uint8_t)doc["variant"] == NAG_BIG) ? NAG_BIG : NAG_SMALL;
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        applyVariantBaseline(s, v);
        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        const char* label = (v == NAG_BIG)
            ? (saved ? "Loaded W5A580 Big NAG baseline (wiring kept)" : "W5A580 baseline loaded in RAM")
            : (saved ? "Loaded W5A330 Small NAG baseline (wiring kept)" : "W5A330 baseline loaded in RAM");
        broadcastSettings(label, saved);
        return;
    }

    if (strcmp(cmd, "cal_tps") == 0) {
        const char* pt = doc["point"] | "";
        TcuTelemetry t;
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        t = _telem;
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        if (strcmp(pt, "closed") == 0)      s.tps_closed_v = t.tps_v;
        else if (strcmp(pt, "wot") == 0)    s.tps_wot_v = t.tps_v;
        else return;

        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        portEXIT_CRITICAL(&_mux);
        sendSettingsToClient(client_id, saved ? "TPS calibrated & saved" : "TPS updated (NVS failed)", saved);
        return;
    }

    // OFGear-style on-the-fly shift rater: nudge either a specific (row, bin) or the last-shifted cell
    if (strcmp(cmd, "nudge_last") == 0 || strcmp(cmd, "nudge_cell") == 0) {
        int delta = doc["delta"] | 0;
        if (delta == 0) return;
        delta = constrain(delta, -10, 10);

        TcuTelemetry t;
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        t = _telem;
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        int row = !doc["row"].isNull() ? (int)doc["row"] : (int)t.last_shift_row;
        int bin = !doc["bin"].isNull() ? (int)doc["bin"] : (int)t.last_shift_tps_bin;

        if (row < 0 || row >= SHIFT_ROW_COUNT || bin < 0 || bin >= TPS_BIN_COUNT) {
            sendSettingsToClient(client_id, "No completed shift to rate yet", false);
            return;
        }
        int nv = static_cast<int>(s.spc_map[row][bin]) + delta;
        s.spc_map[row][bin] = static_cast<uint8_t>(constrain(nv, 15, 100));
        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        portEXIT_CRITICAL(&_mux);
        sendSettingsToClient(client_id, saved ? "Shift cell nudged & saved" : "Nudged in RAM (NVS failed)", saved);
        return;
    }

    // Quick 1-tap Cockpit mode / Shadow-Learn / Sportiness toggle
    if (strcmp(cmd, "set_auto_quick") == 0) {
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        if (!doc["drive_mode"].isNull()) {
            uint8_t pm = doc["drive_mode"];
            s.drive_mode = (pm <= PROFILE_AGILITY) ? pm : PROFILE_MANUAL;
        }
        if (!doc["auto_learn_en"].isNull())  s.auto_learn_en  = doc["auto_learn_en"] ? 1 : 0;
        if (!doc["auto_sport_pct"].isNull()) s.auto_sport_pct = doc["auto_sport_pct"];
        if (!doc["adapt_enable"].isNull())   s.adapt_enable   = doc["adapt_enable"] ? 1 : 0;
        if (!doc["tcc_learn_en"].isNull())   s.tcc_learn_en   = doc["tcc_learn_en"] ? 1 : 0;

        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        static const char* const PROF_MSG[4] = {
            "M · Manual Profile Active",
            "C · Comfort Profile (2nd Launch / Plush)",
            "S · Standard Auto Profile Active",
            "A · Agility Profile (Crisp / Sport)"
        };
        const char* m = !doc["adapt_enable"].isNull()
                            ? (s.adapt_enable ? "Safe-Sporty Shift Adaptives ON" : "Shift Adaptives Frozen (Monitor Only)")
                            : PROF_MSG[s.drive_mode & 3];
        broadcastSettings(m, saved);
        return;
    }

    if (strcmp(cmd, "bake_adaptives") == 0) {
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        Gearbox::bakeAdaptivesIntoBase(s);
        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        broadcastSettings(saved ? "Learned trims baked into Base SPC & Fill maps!" : "Baked in RAM", saved);
        return;
    }

    if (strcmp(cmd, "reset_adaptives") == 0) {
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        Gearbox::resetAdaptives(s);
        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        broadcastSettings(saved ? "Adaptive trims cleared to 0%" : "Adaptives cleared in RAM", saved);
        return;
    }

    if (strcmp(cmd, "bake_tcc_adapt") == 0) {
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        Gearbox::bakeTccAdaptIntoBase(s);
        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        broadcastSettings(saved ? "Learned engine-torque trims baked into Base TCC Map!" : "TCC baked in RAM", saved);
        return;
    }

    if (strcmp(cmd, "reset_tcc_adapt") == 0) {
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        Gearbox::resetTccAdapt(s);
        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        broadcastSettings(saved ? "TCC engine-torque trims cleared to 0%" : "TCC trims cleared in RAM", saved);
        return;
    }

    // Guided Clutch & TCC Kiss-Point / Fill-Time Learn Wizard commands
    if (strcmp(cmd, "wiz_start") == 0) {
        uint8_t m = doc["mode"] | (uint8_t)WIZ_CLUTCH;
        if (m != WIZ_CLUTCH && m != WIZ_TCC) m = WIZ_OFF;
        portENTER_CRITICAL(&_mux);
        _wiz_cmd_mode  = m;
        _wiz_cmd_reset = false;
        _wiz_cmd_pend  = true;
        portEXIT_CRITICAL(&_mux);
        sendSettingsToClient(client_id, (m == WIZ_TCC) ? "TCC Kiss-Point Sweep armed (cruise steady in 3rd+)" : "Clutch Kiss & Fill Learn active (drive calmly warm)", true);
        return;
    }

    if (strcmp(cmd, "wiz_stop") == 0) {
        portENTER_CRITICAL(&_mux);
        _wiz_cmd_mode  = WIZ_OFF;
        _wiz_cmd_reset = false;
        _wiz_cmd_pend  = true;
        portEXIT_CRITICAL(&_mux);
        sendSettingsToClient(client_id, "Learn Wizard paused", true);
        return;
    }

    if (strcmp(cmd, "wiz_reset") == 0) {
        portENTER_CRITICAL(&_mux);
        _wiz_cmd_mode  = WIZ_OFF;
        _wiz_cmd_reset = true;
        _wiz_cmd_pend  = true;
        portEXIT_CRITICAL(&_mux);
        sendSettingsToClient(client_id, "Learn Wizard measurements cleared", true);
        return;
    }

    if (strcmp(cmd, "wiz_apply") == 0) {
        TcuSettings s;
        LearnWizSnapshot snap;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        snap = _wiz_snap;
        portEXIT_CRITICAL(&_mux);

        uint8_t applied = Gearbox::applyLearnWizToSettings(s, snap);
        if (applied == 0) {
            sendSettingsToClient(client_id, "No wizard measurements captured yet", false);
            return;
        }
        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        _wiz_cmd_mode = WIZ_OFF;
        _wiz_cmd_pend = true;
        portEXIT_CRITICAL(&_mux);
        broadcastSettings(saved ? "Applied learned Kiss-Points & Fill times to NVS!" : "Applied in RAM (NVS failed)", saved);
        return;
    }

    // Reset ONLY the Smart Auto shift curves back to baseline (keeps 8x8 SPC & 5x8 MPC intact!)
    if (strcmp(cmd, "reset_auto_curves") == 0) {
        TcuSettings def = makeDefaultSettings();
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        memcpy(s.auto_up_rpm, def.auto_up_rpm, sizeof(s.auto_up_rpm));
        memcpy(s.auto_dn_rpm, def.auto_dn_rpm, sizeof(s.auto_dn_rpm));
        s.auto_learned_cnt = 0;
        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        broadcastSettings(saved ? "Auto shift curves reset to baseline" : "Auto curves reset in RAM", saved);
        return;
    }

    if (strcmp(cmd, "save_settings") == 0) {
        TcuSettings s;
        portENTER_CRITICAL(&_mux);
        s = _cfg;
        portEXIT_CRITICAL(&_mux);

        if (!doc["trans_variant"].isNull())     s.trans_variant     = doc["trans_variant"];
        if (!doc["launch_first_en"].isNull())   s.launch_first_en   = doc["launch_first_en"] ? 1 : 0;
        if (!doc["out_speed_en"].isNull())      s.out_speed_en      = doc["out_speed_en"] ? 1 : 0;
        if (!doc["out_ppr"].isNull())           s.out_ppr           = doc["out_ppr"];
        if (!doc["eng_ppr"].isNull())           s.eng_ppr           = doc["eng_ppr"];
        if (!doc["tps_closed_v"].isNull())      s.tps_closed_v      = doc["tps_closed_v"];
        if (!doc["tps_wot_v"].isNull())         s.tps_wot_v         = doc["tps_wot_v"];
        if (!doc["mpc_pn_pct"].isNull())        s.mpc_pn_pct        = doc["mpc_pn_pct"];
        if (!doc["spc_pn_pct"].isNull())        s.spc_pn_pct        = doc["spc_pn_pct"];
        if (!doc["launch_pulse_ms"].isNull())   s.launch_pulse_ms   = doc["launch_pulse_ms"];
        if (!doc["firmness_trim"].isNull())     s.firmness_trim     = doc["firmness_trim"];
        if (!doc["bleed_spc_pct"].isNull())     s.bleed_spc_pct     = doc["bleed_spc_pct"];
        if (!doc["fill_spc_pct"].isNull())      s.fill_spc_pct      = doc["fill_spc_pct"];
        if (!doc["overlap_ramp_span"].isNull()) s.overlap_ramp_span = doc["overlap_ramp_span"];
        if (!doc["overlap_ramp_ms"].isNull())      s.overlap_ramp_ms      = doc["overlap_ramp_ms"];
        if (!doc["shift_timeout_ms"].isNull())     s.shift_timeout_ms     = doc["shift_timeout_ms"];
        if (!doc["sol_kick_pct"].isNull())         s.sol_kick_pct         = doc["sol_kick_pct"];
        if (!doc["sol_kick_ms"].isNull())          s.sol_kick_ms          = doc["sol_kick_ms"];
        if (!doc["sol_hold_pct"].isNull())         s.sol_hold_pct         = doc["sol_hold_pct"];
        if (!doc["lock_hold_ms"].isNull())         s.lock_hold_ms         = doc["lock_hold_ms"];
        if (!doc["open_loop_overlap_ms"].isNull()) s.open_loop_overlap_ms = doc["open_loop_overlap_ms"];
        if (!doc["downshift_max_rpm"].isNull()) s.downshift_max_rpm = doc["downshift_max_rpm"];
        if (!doc["redline_rpm"].isNull())       s.redline_rpm       = doc["redline_rpm"];
        if (!doc["redline_hold_ms"].isNull())   s.redline_hold_ms   = doc["redline_hold_ms"];
        if (!doc["tcc_enable"].isNull())        s.tcc_enable        = doc["tcc_enable"] ? 1 : 0;
        if (!doc["tcc_min_gear"].isNull())      s.tcc_min_gear      = doc["tcc_min_gear"];
        if (!doc["tcc_min_out_rpm"].isNull())   s.tcc_min_out_rpm   = doc["tcc_min_out_rpm"];
        if (!doc["tcc_min_tps"].isNull())       s.tcc_min_tps       = doc["tcc_min_tps"];
        if (!doc["tcc_max_tps"].isNull())       s.tcc_max_tps       = doc["tcc_max_tps"];
        if (!doc["tcc_min_temp_c"].isNull())    s.tcc_min_temp_c    = doc["tcc_min_temp_c"];
        if (!doc["tcc_max_pct"].isNull())       s.tcc_max_pct       = doc["tcc_max_pct"];
        if (!doc["tcc_ramp_pct_s"].isNull())    s.tcc_ramp_pct_s    = doc["tcc_ramp_pct_s"];
        if (!doc["drive_mode"].isNull()) {
            uint8_t pm = doc["drive_mode"];
            s.drive_mode = (pm <= PROFILE_AGILITY) ? pm : PROFILE_MANUAL;
        }
        if (!doc["auto_learn_en"].isNull())     s.auto_learn_en     = doc["auto_learn_en"] ? 1 : 0;
        if (!doc["auto_sport_pct"].isNull())    s.auto_sport_pct    = doc["auto_sport_pct"];
        if (!doc["auto_override_ms"].isNull())  s.auto_override_ms  = doc["auto_override_ms"];
        if (!doc["adapt_enable"].isNull())      s.adapt_enable      = doc["adapt_enable"] ? 1 : 0;
        if (!doc["tcc_learn_en"].isNull())      s.tcc_learn_en      = doc["tcc_learn_en"] ? 1 : 0;
        if (!doc["tcc_fast_relock_en"].isNull()) s.tcc_fast_relock_en = doc["tcc_fast_relock_en"] ? 1 : 0;
        if (!doc["tcc_bite_pct"].isNull())      s.tcc_bite_pct      = doc["tcc_bite_pct"];

        if (doc["tcc_slip_target"].is<JsonArray>()) {
            JsonArray arr = doc["tcc_slip_target"];
            for (uint8_t c = 0; c < TPS_BIN_COUNT && c < arr.size(); ++c) {
                s.tcc_slip_target[c] = arr[c];
            }
        }
        if (doc["tcc_map"].is<JsonArray>()) {
            JsonArray rows = doc["tcc_map"];
            for (uint8_t g = 0; g < TCC_GEAR_COUNT && g < rows.size(); ++g) {
                JsonArray cols = rows[g];
                for (uint8_t c = 0; c < TPS_BIN_COUNT && c < cols.size(); ++c) {
                    s.tcc_map[g][c] = cols[c];
                }
            }
        }

        if (doc["fill_ms"].is<JsonArray>()) {
            JsonArray arr = doc["fill_ms"];
            for (uint8_t r = 0; r < SHIFT_ROW_COUNT && r < arr.size(); ++r) {
                s.fill_ms[r] = arr[r];
            }
        }
        if (doc["mpc_map"].is<JsonArray>()) {
            JsonArray rows = doc["mpc_map"];
            for (uint8_t g = 0; g < GEAR_ROW_COUNT && g < rows.size(); ++g) {
                JsonArray cols = rows[g];
                for (uint8_t c = 0; c < TPS_BIN_COUNT && c < cols.size(); ++c) {
                    s.mpc_map[g][c] = cols[c];
                }
            }
        }
        if (doc["spc_map"].is<JsonArray>()) {
            JsonArray rows = doc["spc_map"];
            for (uint8_t r = 0; r < SHIFT_ROW_COUNT && r < rows.size(); ++r) {
                JsonArray cols = rows[r];
                for (uint8_t c = 0; c < TPS_BIN_COUNT && c < cols.size(); ++c) {
                    s.spc_map[r][c] = cols[c];
                }
            }
        }
        if (doc["auto_up_rpm"].is<JsonArray>()) {
            JsonArray rows = doc["auto_up_rpm"];
            for (uint8_t r = 0; r < AUTO_CURVE_COUNT && r < rows.size(); ++r) {
                JsonArray cols = rows[r];
                for (uint8_t c = 0; c < TPS_BIN_COUNT && c < cols.size(); ++c) {
                    s.auto_up_rpm[r][c] = cols[c];
                }
            }
        }
        if (doc["auto_dn_rpm"].is<JsonArray>()) {
            JsonArray rows = doc["auto_dn_rpm"];
            for (uint8_t r = 0; r < AUTO_CURVE_COUNT && r < rows.size(); ++r) {
                JsonArray cols = rows[r];
                for (uint8_t c = 0; c < TPS_BIN_COUNT && c < cols.size(); ++c) {
                    s.auto_dn_rpm[r][c] = cols[c];
                }
            }
        }

        SettingsStore::sanitize(s);
        bool saved = SettingsStore::save(s);
        portENTER_CRITICAL(&_mux);
        _cfg = s;
        _learn_dirty = false;
        portEXIT_CRITICAL(&_mux);
        sendSettingsToClient(client_id, saved ? "Settings & maps saved to NVS" : "Applied to RAM (NVS failed)", saved);
        return;
    }

    if (strcmp(cmd, "shift") == 0) {
        const char* dir = doc["dir"] | "";
        portENTER_CRITICAL(&_mux);
        if (strcmp(dir, "up") == 0)        _web_up_req = true;
        else if (strcmp(dir, "down") == 0) _web_down_req = true;
        portEXIT_CRITICAL(&_mux);
        return;
    }

    if (strcmp(cmd, "bench") == 0) {
        BenchCommand b = {};
        b.active  = doc["active"] | false;
        int mpc   = doc["mpc"] | 100;
        int spc   = doc["spc"] | 100;
        int tcc   = doc["tcc"] | 0;
        int sol   = doc["sol"] | 0;
        b.mpc_pct = static_cast<uint8_t>(constrain(mpc, 0, 100));
        b.spc_pct = static_cast<uint8_t>(constrain(spc, 0, 100));
        b.tcc_pct = static_cast<uint8_t>(constrain(tcc, 0, 100));
        b.sol_id  = (sol >= SOL_NONE && sol <= SOL_Y4) ? static_cast<uint8_t>(sol) : SOL_NONE;

        portENTER_CRITICAL(&_mux);
        _bench = b;
        portEXIT_CRITICAL(&_mux);
        return;
    }
}

String WebUI::buildTelemetryJson() {
    TcuTelemetry t;
    portENTER_CRITICAL(&_mux);
    t = _telem;
    portEXIT_CRITICAL(&_mux);

    JsonDocument doc;
    doc["type"]       = "telem";
    doc["up"]         = t.uptime_ms;
    doc["loopUs"]     = t.loop_us_max;
    doc["range"]      = t.range;
    doc["gear"]       = t.gear;
    doc["targetGear"] = t.target_gear;
    doc["confirmed"]  = t.gear_confirmed;
    doc["stage"]      = t.stage;
    doc["prog"]       = t.shift_progress_pct;
    doc["tpsBin"]     = t.active_tps_bin;
    doc["shiftRow"]   = t.active_shift_row;
    doc["lastRow"]    = t.last_shift_row;
    doc["lastBin"]    = t.last_shift_tps_bin;

    doc["n2"]         = roundf(t.n2_rpm);
    doc["n3"]         = roundf(t.n3_rpm);
    doc["turb"]       = roundf(t.turbine_rpm);
    doc["out"]        = roundf(t.output_rpm);
    doc["eng"]        = roundf(t.engine_rpm);
    doc["ratio"]      = roundf(t.live_ratio * 1000.0f) / 1000.0f;

    doc["tpsV"]       = roundf(t.tps_v * 1000.0f) / 1000.0f;
    doc["tps"]        = roundf(t.tps_pct * 10.0f) / 10.0f;
    doc["tpsOk"]      = t.tps_valid;
    doc["atfV"]       = roundf(t.atf_v * 1000.0f) / 1000.0f;
    doc["atfC"]       = roundf(t.atf_temp_c * 10.0f) / 10.0f;
    doc["tcuC"]       = roundf(_tcu_temp_c * 10.0f) / 10.0f;
    doc["atfPn"]      = t.atf_open_pn;
    doc["atfOk"]      = t.atf_valid;
    doc["pUp"]        = t.paddle_up_raw;
    doc["pDn"]        = t.paddle_down_raw;

    doc["mpc"]        = t.mpc_pct;
    doc["spc"]        = t.spc_pct;
    doc["tcc"]        = t.tcc_pct;
    doc["sol"]        = t.active_sol;
    doc["bench"]      = t.bench_mode;

    doc["expTurb"]    = roundf(t.expected_turbine_rpm);
    doc["slipRpm"]    = roundf(t.slip_rpm);
    doc["ratioErr"]   = roundf(t.ratio_error * 1000.0f) / 1000.0f;
    doc["slipWarn"]   = t.slip_warning;
    doc["lastMs"]     = t.last_shift_ms;
    doc["lastFlare"]  = roundf(t.last_shift_peak_flare);
    doc["lastTo"]     = t.last_shift_timed_out;
    doc["overrevBlk"] = t.overrev_blocks;
    doc["redlineUp"]  = t.redline_upshifts;
    doc["traceSeq"]   = t.trace_seq;
    doc["mode"]       = t.drive_mode;
    doc["learnEn"]    = t.auto_learn_en;
    doc["aFlags"]     = t.auto_flags;
    doc["sport"]      = t.eff_sport_pct;
    doc["effOut"]     = roundf(t.eff_out_rpm);
    doc["effTps"]     = roundf(t.eff_tps_pct * 10.0f) / 10.0f;
    doc["ovRem"]      = t.override_rem_ms;
    doc["learnedCnt"] = t.auto_learned_cnt;
    doc["adaptEn"]    = t.adapt_enable;
    doc["grade"]      = t.last_shift_grade;
    doc["adaptApp"]   = t.last_adapt_applied;
    doc["adaptSpcD"]  = t.last_adapt_spc_d;
    doc["adaptFillD"] = t.last_adapt_fill_d;
    doc["xferMs"]     = t.last_transfer_ms;
    doc["adaptCnt"]   = t.adapt_count;
    doc["tccState"]   = t.tcc_state;
    doc["tccLearnEn"] = t.tcc_learn_en;
    doc["convSlip"]   = t.conv_slip_rpm;
    doc["tccTargSlip"]= t.tcc_target_slip;
    doc["tccPi"]      = t.tcc_pi_trim;
    doc["tccAdaptCnt"]= t.tcc_adapt_count;
    doc["tccRelock"]  = t.tcc_relock_active;
    doc["wizMode"]    = t.wiz_mode;
    doc["wizDone"]    = t.wiz_done_mask;
    doc["wizTccBite"] = t.wiz_tcc_bite;
    doc["lockJerk"]   = roundf(t.last_lockup_jerk * 10.0f) / 10.0f;
    doc["shiftEngy"]  = t.last_shift_energy;
    doc["clTrack"]    = t.cl_track_active;
    doc["sClass"]     = t.shift_class;
    doc["fState"]     = t.fuzzy_state;
    doc["wcanMask"]   = _wcan.getOnlineNodeMask(millis());

    String out;
    serializeJson(doc, out);
    return out;
}

String WebUI::buildTraceJson(uint32_t req_seq) {
    static ShiftTraceBuffer snap;
    bool found = false;
    portENTER_CRITICAL(&_mux);
    if (g_trace_ring.count > 0) {
        if (req_seq == 0) {
            uint8_t newest = (g_trace_ring.head + SHIFT_TRACE_RING_SIZE - 1) % SHIFT_TRACE_RING_SIZE;
            snap = g_trace_ring.slots[newest];
            found = true;
        } else {
            for (uint8_t i = 0; i < g_trace_ring.count; ++i) {
                if (g_trace_ring.slots[i].seq == req_seq) {
                    snap = g_trace_ring.slots[i];
                    found = true;
                    break;
                }
            }
        }
    }
    portEXIT_CRITICAL(&_mux);

    if (!found) {
        return "{\"seq\":0,\"n\":0}";
    }

    // Compact parallel-array JSON avoids large DOM heap overhead on Core 0
    String s;
    s.reserve(snap.count * 36 + 200);
    char hdr[288];
    snprintf(hdr, sizeof(hdr),
             "{\"seq\":%lu,\"row\":%u,\"bin\":%u,\"from\":%u,\"to\":%u,"
             "\"ms\":%u,\"xfer\":%u,\"grade\":%u,\"mode\":%u,\"sClass\":%u,\"jerk\":%.1f,"
             "\"flare\":%.0f,\"atf\":%.1f,\"toFlag\":%u,\"n\":%u,",
             (unsigned long)snap.seq, snap.row, snap.tps_bin, snap.from_gear, snap.to_gear,
             snap.duration_ms, snap.xfer_ms, snap.grade, snap.drive_mode, snap.shift_class,
             snap.lockup_jerk, snap.peak_flare, snap.atf_c, snap.timed_out, snap.count);
    s += hdr;

    auto appendField = [&](const char* key, bool trailing_comma, auto getter) {
        s += '"'; s += key; s += "\":[";
        for (uint16_t i = 0; i < snap.count; ++i) {
            if (i) s += ',';
            s += String(getter(snap.samples[i]));
        }
        s += trailing_comma ? "]," : "]}";
    };

    appendField("t",    true,  [](const ShiftTraceSample& x) { return x.dt_ms; });
    appendField("eng",  true,  [](const ShiftTraceSample& x) { return x.eng;   });
    appendField("turb", true,  [](const ShiftTraceSample& x) { return x.turb;  });
    appendField("n2",   true,  [](const ShiftTraceSample& x) { return x.n2;    });
    appendField("n3",   true,  [](const ShiftTraceSample& x) { return x.n3;    });
    appendField("out",  true,  [](const ShiftTraceSample& x) { return x.out;   });
    appendField("tps",  true,  [](const ShiftTraceSample& x) { return x.tps;   });
    appendField("spc",  true,  [](const ShiftTraceSample& x) { return x.spc;   });
    appendField("mpc",  true,  [](const ShiftTraceSample& x) { return x.mpc;   });
    appendField("st",   false, [](const ShiftTraceSample& x) { return x.stage; });
    return s;
}

String WebUI::buildTraceIndexJson(uint32_t after_seq) {
    uint32_t seqs[SHIFT_TRACE_RING_SIZE] = {};
    uint8_t n = 0;
    uint32_t latest = 0;

    portENTER_CRITICAL(&_mux);
    latest = g_trace_ring.latest_seq;
    // Walk oldest -> newest in the circular buffer
    uint8_t start = (g_trace_ring.count < SHIFT_TRACE_RING_SIZE) ? 0 : g_trace_ring.head;
    for (uint8_t i = 0; i < g_trace_ring.count; ++i) {
        uint8_t idx = (start + i) % SHIFT_TRACE_RING_SIZE;
        uint32_t sq = g_trace_ring.slots[idx].seq;
        if (sq > after_seq && g_trace_ring.slots[idx].count > 0) {
            seqs[n++] = sq;
        }
    }
    portEXIT_CRITICAL(&_mux);

    String out = "{\"latest\":";
    out += String(latest);
    out += ",\"cap\":";
    out += String(SHIFT_TRACE_RING_SIZE);
    out += ",\"seqs\":[";
    for (uint8_t i = 0; i < n; ++i) {
        if (i) out += ',';
        out += String(seqs[i]);
    }
    out += "]}";
    return out;
}

String WebUI::buildLearnWizJson() {
    LearnWizSnapshot w;
    portENTER_CRITICAL(&_mux);
    w = _wiz_snap;
    portEXIT_CRITICAL(&_mux);

    JsonDocument doc;
    doc["mode"]        = w.mode;
    doc["tccState"]    = w.tcc_state;
    doc["tccBite"]     = w.tcc_bite_pct;
    doc["tccBaseSlip"] = w.tcc_base_slip;
    JsonArray hArr = doc["hits"].to<JsonArray>();
    JsonArray sArr = doc["biteSpc"].to<JsonArray>();
    JsonArray mArr = doc["biteMs"].to<JsonArray>();
    JsonArray fArr = doc["recFill"].to<JsonArray>();
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        hArr.add(w.hits[r]);
        sArr.add(w.bite_spc[r]);
        mArr.add(w.bite_ms[r]);
        fArr.add(w.rec_fill[r]);
    }
    String out;
    serializeJson(doc, out);
    return out;
}

String WebUI::buildSettingsJson(const char* msg, bool ok) {
    TcuSettings s;
    portENTER_CRITICAL(&_mux);
    s = _cfg;
    portEXIT_CRITICAL(&_mux);

    JsonDocument doc;
    doc["type"]              = "settings";
    doc["ok"]                = ok;
    doc["msg"]               = msg;
    doc["fw"]                = FW_VERSION;
    doc["fwBuild"]           = __DATE__ " " __TIME__;
    doc["trans_variant"]     = s.trans_variant;
    doc["launch_first_en"]   = s.launch_first_en;
    doc["out_speed_en"]      = s.out_speed_en;
    doc["out_ppr"]           = s.out_ppr;
    doc["eng_ppr"]           = s.eng_ppr;
    doc["tps_closed_v"]      = roundf(s.tps_closed_v * 1000.0f) / 1000.0f;
    doc["tps_wot_v"]         = roundf(s.tps_wot_v * 1000.0f) / 1000.0f;
    doc["mpc_pn_pct"]        = s.mpc_pn_pct;
    doc["spc_pn_pct"]        = s.spc_pn_pct;
    doc["launch_pulse_ms"]   = s.launch_pulse_ms;
    doc["firmness_trim"]     = s.firmness_trim;
    doc["bleed_spc_pct"]     = s.bleed_spc_pct;
    doc["fill_spc_pct"]      = s.fill_spc_pct;
    doc["overlap_ramp_span"] = s.overlap_ramp_span;
    doc["overlap_ramp_ms"]      = s.overlap_ramp_ms;
    doc["shift_timeout_ms"]     = s.shift_timeout_ms;
    doc["sol_kick_pct"]         = s.sol_kick_pct;
    doc["sol_kick_ms"]          = s.sol_kick_ms;
    doc["sol_hold_pct"]         = s.sol_hold_pct;
    doc["lock_hold_ms"]         = s.lock_hold_ms;
    doc["open_loop_overlap_ms"] = s.open_loop_overlap_ms;
    doc["downshift_max_rpm"] = s.downshift_max_rpm;
    doc["redline_rpm"]       = s.redline_rpm;
    doc["redline_hold_ms"]   = s.redline_hold_ms;
    doc["tcc_enable"]        = s.tcc_enable;
    doc["tcc_min_gear"]      = s.tcc_min_gear;
    doc["tcc_min_out_rpm"]   = s.tcc_min_out_rpm;
    doc["tcc_min_tps"]       = s.tcc_min_tps;
    doc["tcc_max_tps"]       = s.tcc_max_tps;
    doc["tcc_min_temp_c"]    = s.tcc_min_temp_c;
    doc["tcc_max_pct"]       = s.tcc_max_pct;
    doc["tcc_ramp_pct_s"]    = s.tcc_ramp_pct_s;
    doc["drive_mode"]        = s.drive_mode;
    doc["auto_learn_en"]     = s.auto_learn_en;
    doc["auto_sport_pct"]    = s.auto_sport_pct;
    doc["auto_override_ms"]  = s.auto_override_ms;
    doc["auto_learned_cnt"]  = s.auto_learned_cnt;
    doc["adapt_enable"]      = s.adapt_enable;
    doc["adapt_count"]       = s.adapt_count;
    doc["tcc_learn_en"]       = s.tcc_learn_en;
    doc["tcc_adapt_count"]    = s.tcc_adapt_count;
    doc["tcc_fast_relock_en"] = s.tcc_fast_relock_en;
    doc["tcc_bite_pct"]       = s.tcc_bite_pct;

    JsonArray sbArr = doc["spc_bite_pct"].to<JsonArray>();
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) sbArr.add(s.spc_bite_pct[r]);

    doc["temp_adapt_count"] = s.temp_adapt_count;
    JsonArray tspArr = doc["temp_spc_adapt"].to<JsonArray>();
    JsonArray tflArr = doc["temp_fill_adapt"].to<JsonArray>();
    for (uint8_t z = 0; z < TEMP_ZONE_COUNT; ++z) {
        tspArr.add(s.temp_spc_adapt[z]);
        tflArr.add(s.temp_fill_adapt[z]);
    }

    JsonArray tsArr = doc["tcc_slip_target"].to<JsonArray>();
    for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) tsArr.add(s.tcc_slip_target[c]);

    JsonArray tmArr = doc["tcc_map"].to<JsonArray>();
    for (uint8_t g = 0; g < TCC_GEAR_COUNT; ++g) {
        JsonArray row = tmArr.add<JsonArray>();
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) row.add(s.tcc_map[g][c]);
    }

    JsonArray taArr = doc["tcc_adapt"].to<JsonArray>();
    for (uint8_t g = 0; g < TCC_GEAR_COUNT; ++g) {
        JsonArray row = taArr.add<JsonArray>();
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) row.add(s.tcc_adapt[g][c]);
    }

    JsonArray fArr = doc["fill_ms"].to<JsonArray>();
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) fArr.add(s.fill_ms[r]);

    JsonArray faArr = doc["fill_adapt_ms"].to<JsonArray>();
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) faArr.add(s.fill_adapt_ms[r]);

    JsonArray mArr = doc["mpc_map"].to<JsonArray>();
    for (uint8_t g = 0; g < GEAR_ROW_COUNT; ++g) {
        JsonArray row = mArr.add<JsonArray>();
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) row.add(s.mpc_map[g][c]);
    }

    JsonArray sArr = doc["spc_map"].to<JsonArray>();
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        JsonArray row = sArr.add<JsonArray>();
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) row.add(s.spc_map[r][c]);
    }

    JsonArray saArr = doc["spc_adapt"].to<JsonArray>();
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        JsonArray row = saArr.add<JsonArray>();
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) row.add(s.spc_adapt[r][c]);
    }

    JsonArray auArr = doc["auto_up_rpm"].to<JsonArray>();
    for (uint8_t r = 0; r < AUTO_CURVE_COUNT; ++r) {
        JsonArray row = auArr.add<JsonArray>();
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) row.add(s.auto_up_rpm[r][c]);
    }

    JsonArray adArr = doc["auto_dn_rpm"].to<JsonArray>();
    for (uint8_t r = 0; r < AUTO_CURVE_COUNT; ++r) {
        JsonArray row = adArr.add<JsonArray>();
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) row.add(s.auto_dn_rpm[r][c]);
    }

    String out;
    serializeJson(doc, out);
    return out;
}

void WebUI::broadcastSettings(const char* msg, bool ok) {
    if (_ws.count() == 0) return;
    String payload = buildSettingsJson(msg, ok);
    for (auto& c : _ws.getClients()) {
        if (c.status() == WS_CONNECTED && c.canSend()) {
            c.text(payload);
        }
    }
}

void WebUI::sendSettingsToClient(uint32_t client_id, const char* msg, bool ok) {
    String payload = buildSettingsJson(msg, ok);
    AsyncWebSocketClient* c = _ws.client(client_id);
    if (c && c->status() == WS_CONNECTED && c->canSend()) {
        c->text(payload);
    }
}

void WebUI::pushTelemetry() {
    if (_ws.count() == 0) return;
    String payload = buildTelemetryJson();
    for (auto& c : _ws.getClients()) {
        if (c.status() == WS_CONNECTED && c.queueLen() < 2 && c.canSend()) {
            c.text(payload);
        }
    }
}

void WebUI::loop() {
    uint32_t now = millis();

    if (_ota_reboot_pend && (int32_t)(now - _ota_reboot_at_ms) >= 0) {
        _ota_reboot_pend = false;
        ESP.restart();
    }
    if (_ota_active) {
        // 8-second inactivity auto-recovery if a Wi-Fi client drops mid-OTA upload
        if (!_ota_reboot_pend && (now - _ota_last_chunk_ms) > 8000) {
            Update.abort();
            _ota_active = false;
            esp_task_wdt_config_t w = {};
            w.timeout_ms     = 250;
            w.idle_core_mask = 0;
            w.trigger_panic  = true;
            esp_task_wdt_reconfigure(&w);
        }
        // Quiesce DNS, WebSockets, NVS & W-CAN while SPI flash is being written
        return;
    }

    _dns.processNextRequest();
    processQueuedCommands();

    bool do_bcast = false;
    bool do_save  = false;
    static TcuSettings snap_save;
    portENTER_CRITICAL(&_mux);
    if (_learn_broadcast_pend) {
        _learn_broadcast_pend = false;
        do_bcast = true;
    }
    // Lazy NVS flush of learned paddle shifts: save immediately on P/N park or every 45 s
    if (_learn_dirty && (_telem.range == RANGE_PN || (now - _learn_dirty_ms) >= 45000)) {
        _learn_dirty = false;
        snap_save = _cfg;
        do_save = true;
    }
    portEXIT_CRITICAL(&_mux);

    if (do_save) {
        SettingsStore::save(snap_save);
    }
    if (do_bcast) {
        broadcastSettings("Synced live TCU state", true);
    }

    // Broadcast 20 Hz 0x100 TCU_DRIVE & 2 Hz 0x101 TCU_DIAG over W-CAN (Core 0 only)
    static TcuTelemetry wcan_t;
    static TcuSettings  wcan_c;
    portENTER_CRITICAL(&_mux);
    wcan_t = _telem;
    wcan_c = _cfg;
    portEXIT_CRITICAL(&_mux);
    _wcan.loop(now, wcan_t, wcan_c, _tcu_temp_c);

    if ((now - _last_push_ms) >= TELEM_PUSH_MS) {
        _last_push_ms = now;
        pushTelemetry();
    }
    if ((now - _last_cleanup_ms) >= 1000) {
        _last_cleanup_ms = now;
        _tcu_temp_c = temperatureRead();
        _ws.cleanupClients(4);
    }
}
