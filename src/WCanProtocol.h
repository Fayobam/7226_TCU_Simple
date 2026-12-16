#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

// ============================================================================
// W-CAN v1.0 — Wireless Automotive CAN-Style Bus over ESP-NOW
// ============================================================================
// Portable, zero-dependency protocol header. Copy this single file into any
// ESP32 / ESP32-C3 / ESP32-S3 node in the vehicle (TCU, Steering Wheel, A/C,
// Rear Light Cluster, Dash, ECU Bridge, Body Relay).
//
// Radio Layer:
//   - Transport:  ESP-NOW Broadcast (MAC FF:FF:FF:FF:FF:FF)
//   - Channel:    Fixed Wi-Fi Channel 6 (coexists with TCU SoftAP 192.168.4.1)
//   - Endianness: Little-Endian (native Xtensa / RISC-V / x86)
//   - Integrity:  16-bit Magic (0x5743 "WC") + CRC-16/CCITT-FALSE
// ============================================================================

constexpr uint8_t  WCAN_WIFI_CHANNEL   = 6;
constexpr uint16_t WCAN_MAGIC          = 0x5743; // "WC"
constexpr uint8_t  WCAN_VERSION        = 1;
constexpr uint8_t  WCAN_MAX_DATA       = 24;
constexpr uint8_t  WCAN_HEADER_LEN     = 9;      // magic(2)+ver(1)+msg_id(2)+src(1)+seq(2)+len(1)
constexpr uint8_t  WCAN_CRC_LEN        = 2;
constexpr uint8_t  WCAN_MAX_FRAME_LEN  = WCAN_HEADER_LEN + WCAN_MAX_DATA + WCAN_CRC_LEN; // 35 bytes
constexpr uint32_t WCAN_NODE_TIMEOUT_MS = 1500;  // Node marked OFFLINE if silent > 1.5 s
constexpr uint32_t WCAN_HOLD_DEADMAN_MS = 180;   // Failsafe cutoff for held momentary outputs (horn/paddle)

// Broadcast MAC address (all nodes publish & monitor on this address)
static constexpr uint8_t WCAN_BCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

// ----------------------------------------------------------------------------
// Node Identifiers (src_node)
// ----------------------------------------------------------------------------
enum WCanNodeId : uint8_t {
    WCAN_NODE_UNKNOWN     = 0,
    WCAN_NODE_TCU         = 1, // 722.6 SimpleTCU (also hosts Wi-Fi AP on Ch 6)
    WCAN_NODE_STEERING    = 2, // Steering Wheel (Paddles, Horn, Mode, Shift LEDs)
    WCAN_NODE_AC          = 3, // Climate / A/C Compressor & Aux Fan Controller
    WCAN_NODE_REAR_LIGHTS = 4, // Intelligent Rear Light Cluster & Brake Switch
    WCAN_NODE_DASH        = 5, // Digital Instrument Cluster / Telemetry Display
    WCAN_NODE_ECU_BRIDGE  = 6, // Engine ECU Bridge (Coolant, Boost, AFR, Batt V)
    WCAN_NODE_BODY_RELAY  = 7, // Dash/Column Relay Box (Horn Relay, Aux Outputs)
    WCAN_NODE_MAX         = 8
};

// ----------------------------------------------------------------------------
// CAN-Style Arbitration / Message IDs (msg_id)
// ----------------------------------------------------------------------------
enum WCanMsgId : uint16_t {
    WCAN_MSG_TCU_DRIVE   = 0x100, // 20 Hz + on gear/range change (TCU -> Bus)
    WCAN_MSG_TCU_DIAG    = 0x101, // 2 Hz diagnostics (TCU -> Bus)
    WCAN_MSG_SW_CTRL     = 0x200, // 3x instant burst on press + 4 Hz heartbeat (Steering -> Bus)
    WCAN_MSG_AC_STATUS   = 0x300, // 2 Hz + on change (A/C -> Bus)
    WCAN_MSG_REAR_BODY   = 0x400, // 2 Hz + on change (Rear Lights / Brake -> Bus)
    WCAN_MSG_ENG_EXT     = 0x500  // 10-20 Hz engine extras (ECU Bridge -> Bus)
};

// ----------------------------------------------------------------------------
// Bitmasks
// ----------------------------------------------------------------------------
// 0x100 TCU_DRIVE flags
enum WCanTcuFlags : uint8_t {
    WCAN_TCU_FLAG_REVERSE    = (1 << 0), // Gearbox in Reverse (rear reverse lights)
    WCAN_TCU_FLAG_SHIFTING   = (1 << 1), // Active shift in progress
    WCAN_TCU_FLAG_REDLINE    = (1 << 2), // Near/at redline (>= 94% redline_rpm)
    WCAN_TCU_FLAG_SLIP_WARN  = (1 << 3), // Non-intervening clutch slip warning
    WCAN_TCU_FLAG_BENCH      = (1 << 4), // Standstill bench mode active
    WCAN_TCU_FLAG_WOT_CUT    = (1 << 5), // TPS >= 85% (A/C compressor cutoff request)
    WCAN_TCU_FLAG_ATF_HOT    = (1 << 6), // ATF >= 108 C (Aux cooling fan request)
    WCAN_TCU_FLAG_TCC_LOCKED = (1 << 7)  // TCC actively regulating / locked
};

// 0x200 SW_CTRL button bitmask (btn_state & btn_edges)
enum WCanSwButtons : uint16_t {
    WCAN_SW_PADDLE_UP   = (1 << 0), // Shift UP paddle (hold 1.2s in Auto to resume)
    WCAN_SW_PADDLE_DOWN = (1 << 1), // Shift DOWN paddle
    WCAN_SW_MODE_CYCLE  = (1 << 2), // Cycle Drive Profile M -> C -> S -> A
    WCAN_SW_HORN        = (1 << 3), // Horn pad (momentary, 180 ms dead-man failsafe)
    WCAN_SW_AUX_1       = (1 << 4), // Spare button 1 (e.g. Cruise / Aux)
    WCAN_SW_AUX_2       = (1 << 5), // Spare button 2
    WCAN_SW_AUX_3       = (1 << 6), // Spare button 3
    WCAN_SW_AUX_4       = (1 << 7)  // Spare button 4
};

// 0x400 REAR_BODY flags
enum WCanRearFlags : uint8_t {
    WCAN_REAR_BRAKE_SW   = (1 << 0), // Brake pedal pressed
    WCAN_REAR_REVERSE_ON = (1 << 1), // Reverse lamps active
    WCAN_REAR_TAIL_ON    = (1 << 2), // Tail / parking lights active
    WCAN_REAR_TURN_L     = (1 << 3), // Left turn signal
    WCAN_REAR_TURN_R     = (1 << 4), // Right turn signal
    WCAN_REAR_TRUNK_OPEN = (1 << 5)  // Trunk / boot open switch
};

// ----------------------------------------------------------------------------
// Wire Frame & Typed Payloads (all <= 24 bytes, tightly packed little-endian)
// ----------------------------------------------------------------------------
struct __attribute__((packed)) WCanFrame {
    uint16_t magic;                  // WCAN_MAGIC (0x5743)
    uint8_t  version;                // WCAN_VERSION (1)
    uint16_t msg_id;                 // WCanMsgId
    uint8_t  src_node;               // WCanNodeId
    uint16_t seq;                    // Sender rolling sequence counter (dedupes bursts)
    uint8_t  len;                    // Valid payload bytes in data[0..len-1]
    uint8_t  data[WCAN_MAX_DATA];    // Payload
    uint16_t crc16;                  // CRC-16/CCITT-FALSE over bytes [0 .. 9+len-1]
};

// 0x100: TCU_DRIVE (16 bytes) — 20 Hz + immediate on gear/range change
struct __attribute__((packed)) WCanTcuDrive {
    uint8_t  range;           // 0=P/N, 1=DRIVE, 2=REVERSE
    uint8_t  gear;            // 0=P/N/R, 1..5=Forward
    uint8_t  target_gear;     // 1..5 during shift
    uint8_t  stage;           // 0=IDLE, 1=BLEED, 2=FILL, 3=OVERLAP, 4=FINISH
    uint8_t  drive_mode;      // 0=M, 1=C, 2=S, 3=A
    uint8_t  tps_pct;         // 0..100% (effective load)
    int8_t   atf_temp_c;      // -20..125 C
    uint8_t  tcc_pct;         // 0..100% TCC duty
    uint16_t eng_rpm;         // Engine RPM (0..10000)
    uint16_t turb_rpm;        // Turbine RPM (0..10000)
    uint16_t out_rpm;         // Effective Output Shaft RPM (HW VSS or Virtual N2/N3)
    uint8_t  shift_light_pct; // 0..100% progressive shift-light bar
    uint8_t  flags;           // WCanTcuFlags bitmask
};
static_assert(sizeof(WCanTcuDrive) <= WCAN_MAX_DATA, "WCanTcuDrive exceeds 24 bytes");

// 0x101: TCU_DIAG (12 bytes) — 2 Hz
struct __attribute__((packed)) WCanTcuDiag {
    int8_t   tcu_temp_c;      // ESP32 internal temp C
    uint8_t  last_grade;      // ShiftGrade (0..5)
    uint8_t  tcc_state;       // TccRegState (0..3)
    uint8_t  eff_sport_pct;   // Dynamic sportiness 0..100%
    uint16_t last_shift_ms;   // Last shift total duration (ms)
    int16_t  conv_slip_rpm;   // Engine - Turbine RPM
    uint16_t adapt_count;     // Total shift adaptive trims
    uint16_t tcc_adapt_count; // Total TCC torque trims
};
static_assert(sizeof(WCanTcuDiag) <= WCAN_MAX_DATA, "WCanTcuDiag exceeds 24 bytes");

// 0x200: SW_CTRL (8 bytes) — 3x burst (0/5/10 ms) on button event + 4 Hz heartbeat
struct __attribute__((packed)) WCanSwCtrl {
    uint16_t btn_state;       // Currently held buttons (WCanSwButtons)
    uint16_t btn_edges;       // Rising-edge presses since last seq (deduped via frame.seq)
    uint16_t wheel_mv;        // Steering-wheel supply voltage (mV, e.g. 3300 or 5000)
    uint16_t reserved;        // 0 (future rotary encoder / analog dial)
};
static_assert(sizeof(WCanSwCtrl) <= WCAN_MAX_DATA, "WCanSwCtrl exceeds 24 bytes");

// 0x300: AC_STATUS (6 bytes) — 2 Hz + on change
struct __attribute__((packed)) WCanAcStatus {
    uint8_t  ac_flags;        // bit0=AC_REQ, bit1=COMP_ON, bit2=AUX_FAN_ON
    uint8_t  fan_pct;         // Blower / condenser fan duty 0..100%
    int8_t   cabin_temp_c;    // Cabin temp C
    int8_t   evap_temp_c;     // Evaporator temp C
    uint16_t reserved;
};
static_assert(sizeof(WCanAcStatus) <= WCAN_MAX_DATA, "WCanAcStatus exceeds 24 bytes");

// 0x400: REAR_BODY (4 bytes) — 2 Hz + on change
struct __attribute__((packed)) WCanRearBody {
    uint8_t  flags;           // WCanRearFlags bitmask (bit0 = brake_sw)
    uint8_t  lamp_fault_mask; // Optional bulb-out / LED diagnostic bitmask
    uint16_t reserved;
};
static_assert(sizeof(WCanRearBody) <= WCAN_MAX_DATA, "WCanRearBody exceeds 24 bytes");

// 0x500: ENG_EXT (10 bytes) — 10-20 Hz (future ECU bridge)
struct __attribute__((packed)) WCanEngExt {
    int8_t   coolant_c;       // Engine coolant C
    uint8_t  oil_psi;         // Oil pressure PSI
    uint16_t map_kpa_x10;     // Manifold pressure kPa * 10
    uint16_t afr_x100;        // Air-fuel ratio * 100 (e.g. 1470 = 14.70)
    uint16_t batt_mv;         // Vehicle battery voltage (mV, e.g. 13800)
    uint16_t reserved;
};
static_assert(sizeof(WCanEngExt) <= WCAN_MAX_DATA, "WCanEngExt exceeds 24 bytes");

// ----------------------------------------------------------------------------
// CRC-16/CCITT-FALSE (Poly 0x1021, Init 0xFFFF, No Reflect, No Final XOR)
// ----------------------------------------------------------------------------
inline uint16_t wcanCrc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

// Pack a typed payload into a compact wire buffer (returns total bytes to pass to esp_now_send)
inline size_t wcanPack(uint8_t* out_buf, size_t out_cap,
                       uint16_t msg_id, uint8_t src_node, uint16_t seq,
                       const void* payload, uint8_t payload_len) {
    if (!out_buf || payload_len > WCAN_MAX_DATA) return 0;
    size_t total = static_cast<size_t>(WCAN_HEADER_LEN) + payload_len + WCAN_CRC_LEN;
    if (out_cap < total) return 0;

    out_buf[0] = static_cast<uint8_t>(WCAN_MAGIC & 0xFF);
    out_buf[1] = static_cast<uint8_t>((WCAN_MAGIC >> 8) & 0xFF);
    out_buf[2] = WCAN_VERSION;
    out_buf[3] = static_cast<uint8_t>(msg_id & 0xFF);
    out_buf[4] = static_cast<uint8_t>((msg_id >> 8) & 0xFF);
    out_buf[5] = src_node;
    out_buf[6] = static_cast<uint8_t>(seq & 0xFF);
    out_buf[7] = static_cast<uint8_t>((seq >> 8) & 0xFF);
    out_buf[8] = payload_len;
    if (payload_len > 0 && payload) {
        memcpy(out_buf + WCAN_HEADER_LEN, payload, payload_len);
    }
    uint16_t crc = wcanCrc16(out_buf, static_cast<size_t>(WCAN_HEADER_LEN) + payload_len);
    out_buf[WCAN_HEADER_LEN + payload_len]     = static_cast<uint8_t>(crc & 0xFF);
    out_buf[WCAN_HEADER_LEN + payload_len + 1] = static_cast<uint8_t>((crc >> 8) & 0xFF);
    return total;
}

// Validate & unpack an incoming ESP-NOW buffer into a WCanFrame (returns true if valid)
inline bool wcanUnpack(const uint8_t* raw, size_t raw_len, WCanFrame& out) {
    if (!raw || raw_len < (WCAN_HEADER_LEN + WCAN_CRC_LEN) || raw_len > WCAN_MAX_FRAME_LEN) {
        return false;
    }
    uint16_t magic = static_cast<uint16_t>(raw[0]) | (static_cast<uint16_t>(raw[1]) << 8);
    if (magic != WCAN_MAGIC || raw[2] != WCAN_VERSION) return false;

    uint8_t plen = raw[8];
    if (plen > WCAN_MAX_DATA || raw_len != static_cast<size_t>(WCAN_HEADER_LEN) + plen + WCAN_CRC_LEN) {
        return false;
    }
    uint16_t rx_crc = static_cast<uint16_t>(raw[WCAN_HEADER_LEN + plen]) |
                      (static_cast<uint16_t>(raw[WCAN_HEADER_LEN + plen + 1]) << 8);
    uint16_t calc_crc = wcanCrc16(raw, static_cast<size_t>(WCAN_HEADER_LEN) + plen);
    if (rx_crc != calc_crc) return false;

    out.magic    = magic;
    out.version  = raw[2];
    out.msg_id   = static_cast<uint16_t>(raw[3]) | (static_cast<uint16_t>(raw[4]) << 8);
    out.src_node = raw[5];
    out.seq      = static_cast<uint16_t>(raw[6]) | (static_cast<uint16_t>(raw[7]) << 8);
    out.len      = plen;
    memset(out.data, 0, sizeof(out.data));
    if (plen > 0) memcpy(out.data, raw + WCAN_HEADER_LEN, plen);
    out.crc16    = rx_crc;
    return true;
}
