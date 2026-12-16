// ============================================================================
// W-CAN v1.0 Companion Sketch: Steering Wheel Node (ESP32-C3 / ESP32)
// Copy src/WCanProtocol.h into this sketch folder before compiling.
// ============================================================================
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "WCanProtocol.h"

// Adjust GPIOs for your ESP32-C3 SuperMini / ESP32 wiring (active-LOW to GND)
constexpr int PIN_BTN_UP   = 2;
constexpr int PIN_BTN_DOWN = 3;
constexpr int PIN_BTN_MODE = 4;
constexpr int PIN_BTN_HORN = 5;

static uint16_t g_tx_seq = 0;
static uint16_t g_prev_state = 0;
static uint32_t g_last_tx_ms = 0;
static WCanTcuDrive g_tcu = {};
static uint32_t g_tcu_seen_ms = 0;

static void sendSwFrame(uint16_t state, uint16_t edges, uint8_t repeats) {
    WCanSwCtrl p = {};
    p.btn_state = state;
    p.btn_edges = edges;
    p.wheel_mv  = 3300;
    p.reserved  = 0;

    uint8_t buf[WCAN_MAX_FRAME_LEN];
    uint16_t seq = ++g_tx_seq;
    size_t n = wcanPack(buf, sizeof(buf), WCAN_MSG_SW_CTRL, WCAN_NODE_STEERING, seq, &p, sizeof(p));
    for (uint8_t i = 0; i < repeats; ++i) {
        esp_now_send(WCAN_BCAST_MAC, buf, n);
        if (i + 1 < repeats) delay(5); // 3x burst at 0/5/10 ms, deduped by same seq
    }
    g_last_tx_ms = millis();
}

static void onWCanRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    (void)info;
    WCanFrame f = {};
    if (!wcanUnpack(data, static_cast<size_t>(len), f)) return;
    if (f.msg_id == WCAN_MSG_TCU_DRIVE && f.len >= sizeof(WCanTcuDrive)) {
        memcpy(&g_tcu, f.data, sizeof(g_tcu));
        g_tcu_seen_ms = millis();
        // Drive shift-light LEDs / steering OLED here using g_tcu.gear & g_tcu.shift_light_pct!
    }
}

void setup() {
    pinMode(PIN_BTN_UP,   INPUT_PULLUP);
    pinMode(PIN_BTN_DOWN, INPUT_PULLUP);
    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    pinMode(PIN_BTN_HORN, INPUT_PULLUP);

    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(WCAN_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    esp_now_init();
    esp_now_register_recv_cb(onWCanRecv);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, WCAN_BCAST_MAC, 6);
    peer.channel = WCAN_WIFI_CHANNEL;
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
}

void loop() {
    uint32_t now = millis();
    uint16_t st = 0;
    if (digitalRead(PIN_BTN_UP)   == LOW) st |= WCAN_SW_PADDLE_UP;
    if (digitalRead(PIN_BTN_DOWN) == LOW) st |= WCAN_SW_PADDLE_DOWN;
    if (digitalRead(PIN_BTN_MODE) == LOW) st |= WCAN_SW_MODE_CYCLE;
    if (digitalRead(PIN_BTN_HORN) == LOW) st |= WCAN_SW_HORN;

    uint16_t edges = st & static_cast<uint16_t>(~g_prev_state);
    if (edges != 0) {
        sendSwFrame(st, edges, 3); // Instant 3x burst on new button press
        g_prev_state = st;
        delay(25); // Simple debounce
        return;
    }
    if (st != g_prev_state) {
        sendSwFrame(st, 0, 2); // Immediate release notification (especially for Horn)
        g_prev_state = st;
        return;
    }

    // Stream at 25 ms while any button is held (keeps 180 ms dead-man alive), else 250 ms heartbeat
    uint32_t interval = (st != 0) ? 25 : 250;
    if ((now - g_last_tx_ms) >= interval) {
        sendSwFrame(st, 0, 1);
    }
    delay(2);
}
