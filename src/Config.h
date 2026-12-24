#pragma once
#include <Arduino.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// 7226_TCU_Simple — Hardware Pinout, Geometry, 8x8 Tables, Settings & Telemetry
// Matches existing ESP32 DevKit V1 circuitry from 7226_TCU_Core (minimal subset)
// ============================================================================

// --- Solenoid PWM outputs (LEDC 10-bit MPC/SPC/TCC, 8-bit Y3/Y4/Y5) ---
constexpr uint8_t PIN_MPC = 26; // Line pressure (1 kHz, INVERTED: 100% = 0 PWM)
constexpr uint8_t PIN_SPC = 25; // Shift pressure (1 kHz, INVERTED: 100% = 0 PWM)
constexpr uint8_t PIN_TCC = 27; // Torque converter clutch (100 Hz, NORMAL)
constexpr uint8_t PIN_Y3  = 14; // 1-2 / 4-5 shift solenoid (1 kHz, kick+hold)
constexpr uint8_t PIN_Y5  = 19; // 2-3 shift solenoid (1 kHz, kick+hold)
constexpr uint8_t PIN_Y4  = 18; // 3-4 shift solenoid (1 kHz, kick+hold)

// --- Speed inputs (ESP32 Hardware PCNT units 0..3, matched to FayobamTCU PCB) ---
constexpr uint8_t PIN_N2_SPEED  = 34; // Internal N2 drum (60 teeth)
constexpr uint8_t PIN_N3_SPEED  = 35; // Internal N3 drum (60 teeth)
constexpr uint8_t PIN_OUT_SPEED = 23; // Yoke / differential output (J18 /OUT_SPEED)
constexpr uint8_t PIN_ENG_SPEED = 32; // Engine RPM tach (J10 /ENGINE_RPM)

// --- Minimal driver & sensor inputs ---
constexpr uint8_t PIN_PADDLE_UP   = 21; // Active HIGH (INPUT_PULLDOWN)
constexpr uint8_t PIN_PADDLE_DOWN = 22; // Active HIGH (INPUT_PULLDOWN)
constexpr uint8_t PIN_TPS         = 36; // ADC1_CH0 (0-3.3V)
constexpr uint8_t PIN_ATF_TEMP    = 39; // ADC1_CH3 (Temp + P/N series switch)
constexpr uint8_t PIN_STATUS_LED  = 2;  // Onboard blue LED (active HIGH, TCU status)

// --- Analog hardware constants (matching installed R9 = 2.7K red-violet-red pull-up to 3.3V) ---
constexpr float TEMP_PULLUP_OHMS = 2700.0f;
constexpr float ADC_REF_V        = 3.3f;
constexpr float ATF_PN_OPEN_V    = 3.00f; // >3.0V => open circuit (P/N)
constexpr float ATF_SHORT_MIN_V  = 0.10f; // <0.1V => short / invalid
// TPS uses a 3K/3K (2:1) divider on FayobamTCU PCB (R15/R16): 0.5-4.5V sensor => 0.25-2.25V at GPIO36
constexpr float TPS_VALID_MIN_V  = 0.10f;
constexpr float TPS_VALID_MAX_V  = 3.20f;

// --- Internal 722.6 tooth counts ---
constexpr float TEETH_N2 = 60.0f;
constexpr float TEETH_N3 = 60.0f;

// --- Wi-Fi AP defaults (WPA2 AP + Captive Portal) & Firmware Version ---
constexpr const char* FW_VERSION = "v1.5.1";
constexpr const char* AP_SSID    = "SIMPLETCU";
constexpr const char* AP_PASS    = "SIMPLETCU"; // >= 8 chars for WPA2

// --- 8-column TPS Load Axis (shared by 8x8 SPC & 5x8 MPC tables) ---
constexpr uint8_t TPS_BIN_COUNT    = 8;
constexpr uint8_t SHIFT_ROW_COUNT  = 8; // 1-2, 2-3, 3-4, 4-5, 2-1, 3-2, 4-3, 5-4
constexpr uint8_t GEAR_ROW_COUNT   = 5; // 1st..5th
constexpr uint8_t AUTO_CURVE_COUNT = 4; // 4 adjacent pairs: (1-2, 2-3, 3-4, 4-5) up & (2-1, 3-2, 4-3, 5-4) down
constexpr uint8_t TCC_GEAR_COUNT   = 4; // TCC-capable gears: 2nd, 3rd, 4th, 5th

static const uint8_t TPS_AXIS[TPS_BIN_COUNT] = { 0, 5, 12, 22, 35, 50, 70, 100 };

enum ShiftRow : uint8_t {
    SR_12 = 0, // 1 -> 2 (Y3)
    SR_23 = 1, // 2 -> 3 (Y5)
    SR_34 = 2, // 3 -> 4 (Y4)
    SR_45 = 3, // 4 -> 5 (Y3)
    SR_21 = 4, // 2 -> 1 (Y3)
    SR_32 = 5, // 3 -> 2 (Y5)
    SR_43 = 6, // 4 -> 3 (Y4)
    SR_54 = 7, // 5 -> 4 (Y3)
    SR_NONE = 255
};

// ============================================================================
// Transmission Geometry (W5A330 Small NAG vs W5A580 Big NAG)
// ============================================================================
enum TransVariant : uint8_t {
    NAG_SMALL = 0, // W5A330
    NAG_BIG   = 1  // W5A580
};

struct TransSpec {
    float ratio[5];       // Gears 1..5
    float rev_r1;         // Standard reverse (B1 + B3 + K3)
    float rev_r2;         // Winter reverse (K1 + B3 + K3)
    float blend_k;        // Front planetary K = 1 + Zsun/Zring
    const char* name;
};

static const TransSpec TRANS_SPECS[2] = {
    { {3.932f, 2.408f, 1.486f, 1.000f, 0.830f}, 3.100f, 1.900f, 1.6410f, "W5A330 Small NAG" },
    { {3.595f, 2.186f, 1.405f, 1.000f, 0.831f}, 3.168f, 1.930f, 1.6304f, "W5A580 Big NAG"   }
};

inline const TransSpec& getTransSpec(uint8_t variant) {
    return TRANS_SPECS[(variant == NAG_BIG) ? NAG_BIG : NAG_SMALL];
}

// ============================================================================
// Operating States & Shift Stages (Early Ultimate-NAG52 4-Stage Model)
// ============================================================================
enum RangeState : uint8_t {
    RANGE_PN      = 0,  // ATF circuit open (Park / Neutral)
    RANGE_DRIVE   = 1,  // Forward range (engaged)
    RANGE_REVERSE = 2   // Detected rolling reverse (N2 == 0, N3 > 0)
};

enum ShiftStage : uint8_t {
    STAGE_IDLE    = 0,
    STAGE_BLEED   = 1,  // Drop TCC, prep SPC low (50 ms)
    STAGE_FILL    = 2,  // Fire shift solenoid, hold fill SPC
    STAGE_OVERLAP = 3,  // Ramp SPC through 8x8 target, monitor progress -> 95% or timeout
    STAGE_FINISH  = 4   // Release solenoid, settle SPC/MPC back to cruise
};

// Classic 4-Quadrant OEM / Peng Dong Shift Classification
enum ShiftClass : uint8_t {
    SC_NONE       = 0,
    SC_PWR_ON_UP  = 1,  // Accelerating upshift (on-coming clutch pulls turbine down)
    SC_PWR_OFF_UP = 2,  // Lift-off / coast upshift (engine braking pulls turbine down)
    SC_PWR_OFF_DN = 3,  // Coasting / braking downshift (on-coming clutch spins engine up)
    SC_PWR_ON_DN  = 4   // Kickdown / power-on downshift (engine revs up first, then on-coming catches)
};

enum SolenoidId : uint8_t {
    SOL_NONE = 0,
    SOL_Y3   = 1, // 1-2 / 4-5
    SOL_Y5   = 2, // 2-3
    SOL_Y4   = 3  // 3-4
};

enum DriveProfile : uint8_t {
    PROFILE_MANUAL   = 0, // M — Pure Manual (exact 8x8 maps, crisp 0.92x paddle ramp)
    PROFILE_COMFORT  = 1, // C — 2nd-gear velvet launch (W/C), early 0.88x shifts, -3% SPC, 1.20x ramp
    PROFILE_STANDARD = 2, // S — Balanced Smart Auto (1st launch, 1:1 learned curves & maps)
    PROFILE_AGILITY  = 3  // A — Rand Ash Agility (eager curves, +4% SPC/MPC, 0.72x fast ramp, 4.5s corner hold, fast TCC)
};

// Backwards-compatible aliases
constexpr uint8_t MODE_MANUAL = PROFILE_MANUAL;
constexpr uint8_t MODE_AUTO   = PROFILE_STANDARD;

enum AutoStateFlags : uint8_t {
    AUTO_FLAG_VIRTUAL_VSS = 1 << 0, // Using N2/N3 virtual output speed (no external VSS)
    AUTO_FLAG_ACCEL_LOAD  = 1 << 1, // Using acceleration-inferred load (no valid TPS)
    AUTO_FLAG_OVERRIDE    = 1 << 2, // Temporary manual paddle override active in Auto
    AUTO_FLAG_CORNER_HOLD = 1 << 3, // Fast-off throttle lift holding gear
    AUTO_FLAG_LEARN_ARMED = 1 << 4, // Shadow-Learn waiting 1.5s steady-gear confirmation
    AUTO_FLAG_N3_FAULT    = 1 << 5  // N3 sensor dropout detected (parity guard & N3 CL bypassed safely)
};

enum ShiftGrade : uint8_t {
    GRADE_NONE   = 0,
    GRADE_SPORTY = 1, // Crisp, clean transfer inside target window (0 trim)
    GRADE_FLARE  = 2, // Turbine rose above starting gear speed (+SPC / +Fill)
    GRADE_LAZY   = 3, // Slow overlap / excess clutch slip (+SPC)
    GRADE_BIND   = 4, // Premature pull-down during fill (-Fill)
    GRADE_HARSH  = 5  // Abrupt high-decel snap at light/mid load (-SPC)
};

// Bounded safety guardrails for Safe-Sporty Shift Adaptives & Smart TCC Torque Learning
constexpr int8_t ADAPT_SPC_MIN_PCT = -5;  // Max softening allowed (never risks clutch slip)
constexpr int8_t ADAPT_SPC_MAX_PCT = 12;  // Generous firming headroom to stop flare/slip
constexpr int8_t ADAPT_FILL_MIN_MS = -25; // Max fill reduction (anti-bind)
constexpr int8_t ADAPT_FILL_MAX_MS = 35;  // Max fill extension (anti-early-flare)
constexpr int8_t TEMP_SPC_MIN_PCT  = -8;  // Max cold/temp SPC softening
constexpr int8_t TEMP_SPC_MAX_PCT  = 10;  // Max hot/temp SPC firming
constexpr int8_t TEMP_FILL_MIN_MS  = -25; // Max temp-zone fill reduction
constexpr int8_t TEMP_FILL_MAX_MS  = 40;  // Max temp-zone fill extension
constexpr uint8_t TEMP_ZONE_COUNT  = 4;   // 0=Cold(<35C), 1=Cool(35-55C), 2=Warm(55-85C ref), 3=Hot(>85C)
constexpr int8_t TCC_ADAPT_MIN_PCT = -15; // Max TCC softening (anti-shudder cushion)
constexpr int8_t TCC_ADAPT_MAX_PCT = 25;  // Max TCC firming (high-torque engine learning)

enum TccRegState : uint8_t {
    TCC_REG_OFF        = 0, // Unlocked
    TCC_REG_OPEN_LOOP  = 1, // Engaged via 4x8 Map (Engine RPM tach unconnected)
    TCC_REG_CLOSED_SLIP= 2, // Active closed-loop micro-slip PI + Engine Torque Learning
    TCC_REG_GLAZE_GUARD= 3  // Temporary 5s thermal cooldown after runaway slip
};

enum LearnWizMode : uint8_t {
    WIZ_OFF    = 0,
    WIZ_CLUTCH = 1, // Rolling warm light-load Clutch Kiss-Point & Fill-Time Learn
    WIZ_TCC    = 2  // Steady-cruise TCC Kiss-Point Sweep (requires Engine RPM)
};

// ============================================================================
// Persistent NVS Settings (8x8 SPC, 5x8 MPC, Smart Auto, Adaptives & Smart TCC)
// ============================================================================
constexpr uint32_t SETTINGS_MAGIC   = 0x7226000BUL;
constexpr uint16_t SETTINGS_VERSION = 11;

struct TcuSettings {
    uint32_t magic;
    uint16_t version;
    uint8_t  trans_variant;       // 0 = W5A330 Small NAG, 1 = W5A580 Big NAG
    uint8_t  launch_first_en;     // 1 = pulse Y3 on standstill P/N->engaged (1st / R1)
    uint8_t  out_speed_en;        // 1 = use Output Speed Sensor (GPIO 23), 0 = disabled (ignore floating pin)

    // Speed sensor PPRs
    uint16_t out_ppr;             // Yoke / diff sensor pulses per rev
    uint16_t eng_ppr;             // Engine tach pulses per rev

    // TPS voltage calibration
    float    tps_closed_v;
    float    tps_wot_v;

    // P/N standby duties (inverted pressure %: 100 = 0 coil current)
    uint8_t  mpc_pn_pct;
    uint8_t  spc_pn_pct;

    // 5x8 Cruising Line Pressure table (MPC %, rows = Gear 1..5, cols = TPS_AXIS[0..7])
    // Seeded from dueATC / 7226_TCU_Core road-proven 70% light-load floor -> 100% by ~60% TPS.
    uint8_t  mpc_map[GEAR_ROW_COUNT][TPS_BIN_COUNT];

    // 8x8 Per-Shift Pressure table (SPC %, rows = SR_12..SR_54, cols = TPS_AXIS[0..7])
    // Higher % = Firmer shift (less coil current, higher hydraulic pressure).
    // Y3 rows (1-2, 4-5, 2-1, 5-4) are seeded softer to account for Y3's ~1.9x valve gain.
    uint8_t  spc_map[SHIFT_ROW_COUNT][TPS_BIN_COUNT];

    // Per-shift fill times (ms) for all 8 transitions: 1-2, 2-3, 3-4, 4-5, 2-1, 3-2, 4-3, 5-4
    uint16_t fill_ms[SHIFT_ROW_COUNT];
    uint16_t launch_pulse_ms;     // Standstill Y3 pulse time for 1st/R1

    // Global OFGear-style shift firmness trim (-20..+20% applied to spc_map)
    int8_t   firmness_trim;
    uint8_t  bleed_spc_pct;       // Bleed prep SPC (50 ms)
    uint8_t  fill_spc_pct;        // Base fill SPC
    uint8_t  overlap_ramp_span;   // Overlap starts at (target - span) and ramps to (target + span/2)
    uint16_t overlap_ramp_ms;     // Nominal ramp time at light load (shortens with TPS)
    uint16_t shift_timeout_ms;    // Warm backstop timeout (auto-stretched when ATF < 40C)

    // On/off shift solenoid drive (Y3/Y4/Y5) & hydraulic latch tuning
    uint8_t  sol_kick_pct;        // Initial kick PWM % (50..100, default 100%)
    uint16_t sol_kick_ms;         // Kick duration (ms, 20..500, default 150 ms)
    uint8_t  sol_hold_pct;        // Hold PWM % after kick (25..100, default 65%)
    uint16_t lock_hold_ms;        // Max-pressure (SPC=100%) latch hold with solenoid ON (ms)
    uint16_t open_loop_overlap_ms;// Open-loop overlap floor when output speed absent (ms)

    // Protection & redline auto-upshift
    uint16_t downshift_max_rpm;   // Money-shift ceiling (block downshift above this)
    uint16_t redline_rpm;         // Auto-upshift RPM threshold
    uint16_t redline_hold_ms;     // Hold time at redline before auto-upshift (0 = disabled)

    // Tunable automatic TCC lockup
    uint8_t  tcc_enable;          // 1 = auto TCC enabled
    uint8_t  tcc_min_gear;        // Min gear (1..5, default 3)
    uint16_t tcc_min_out_rpm;     // Min output shaft RPM to lock
    uint8_t  tcc_min_tps;         // Min TPS % (unlock on coast below this)
    uint8_t  tcc_max_tps;         // Max TPS % (unlock under heavy WOT above this)
    int8_t   tcc_min_temp_c;      // Min ATF temp C to allow lockup
    uint8_t  tcc_max_pct;         // Max TCC duty % when locked
    uint8_t  tcc_ramp_pct_s;      // TCC engage ramp rate (%/sec)

    // Bespoke Smart Auto Mode & Manual-Paddle Shadow-Learn (appended after v5 prefix)
    uint8_t  drive_mode;          // 0 = MODE_MANUAL, 1 = MODE_AUTO
    uint8_t  auto_learn_en;       // 1 = Shadow-Learn shift points from manual paddle shifts
    uint8_t  auto_sport_pct;      // Base sportiness bias (0..100%, default 25%)
    uint16_t auto_override_ms;    // Paddle-override hold duration in Auto (ms, 0 = stay until UP held)
    uint16_t auto_up_rpm[AUTO_CURVE_COUNT][TPS_BIN_COUNT]; // Output RPM for 1->2, 2->3, 3->4, 4->5
    uint16_t auto_dn_rpm[AUTO_CURVE_COUNT][TPS_BIN_COUNT]; // Output RPM for 2->1, 3->2, 4->3, 5->4
    uint16_t auto_learned_cnt;    // Count of clean manual shifts blended into Auto curves

    // Bounded Safe-Sporty Shift Adaptives (appended after v6 prefix; base maps stay untouched)
    uint8_t  adapt_enable;        // 0 = Grade-only monitor (freeze trims), 1 = Active micro-trimming
    int8_t   spc_adapt[SHIFT_ROW_COUNT][TPS_BIN_COUNT]; // Clamped [-5%, +12%]
    int8_t   fill_adapt_ms[SHIFT_ROW_COUNT];            // Clamped [-25 ms, +35 ms]
    uint16_t adapt_count;         // Total clean adaptive micro-trims applied

    // Smart Micro-Slip TCC & Engine-Torque Learning (appended after v7 prefix)
    uint8_t  tcc_learn_en;        // 1 = Learn steady-state engine torque into tcc_adapt when Eng RPM wired
    uint16_t tcc_slip_target[TPS_BIN_COUNT];            // Target converter slip RPM vs TPS (tight low load -> loose high load)
    uint8_t  tcc_map[TCC_GEAR_COUNT][TPS_BIN_COUNT];    // Base TCC duty % for Gears 2..5 x TPS 0..100%
    int8_t   tcc_adapt[TCC_GEAR_COUNT][TPS_BIN_COUNT];  // Learned engine-torque TCC trim % [-15%, +25%]
    uint16_t tcc_adapt_count;     // Total learned engine-torque TCC trims

    // Fast Post-Shift TCC Re-Lock & Kiss-Point / Fill-Time Calibration (appended after v8 prefix)
    uint8_t  tcc_fast_relock_en;            // 1 = Pre-fill to kiss point & 2x fast re-lock when N2==N3
    uint8_t  tcc_bite_pct;                  // Learned TCC hydraulic kiss point % (15..55%, default 28%)
    uint8_t  spc_bite_pct[SHIFT_ROW_COUNT]; // Learned SPC hydraulic bite/kiss % per shift (0 = unmeasured)

    // 4-Zone Temperature-Adaptive Trims (appended after v9 prefix)
    // Zones: 0=Cold(<35C @25C), 1=Cool(35-55C @45C), 2=Warm(55-85C @70C ref), 3=Hot(>85C @98C)
    int8_t   temp_spc_adapt[TEMP_ZONE_COUNT];  // [-8%, +10%]
    int8_t   temp_fill_adapt[TEMP_ZONE_COUNT]; // [-25, +40 ms]
    uint16_t temp_adapt_count;                 // Total temp-zone micro-trims applied
};

inline TcuSettings makeDefaultSettings(uint8_t variant = NAG_SMALL) {
    TcuSettings s = {};
    s.magic             = SETTINGS_MAGIC;
    s.version           = SETTINGS_VERSION;
    s.trans_variant     = (variant == NAG_BIG) ? NAG_BIG : NAG_SMALL;
    s.launch_first_en   = 1;
    s.out_speed_en      = 0; // Disabled by default until output speed sensor is wired to GPIO 23

    s.out_ppr           = 24;
    s.eng_ppr           = 2;

    // FayobamTCU PCB R15/R16 = 3K/3K (2:1) divider: 0.5V-4.5V TPS -> 0.25V-2.25V at GPIO36
    s.tps_closed_v      = 0.25f;
    s.tps_wot_v         = 2.25f;

    s.mpc_pn_pct        = 35;  // Soft P/N pressure for smooth garage-shift engagement
    s.spc_pn_pct        = 67;

    // 5x8 MPC Line Pressure (dueATC / 7226_TCU_Core 70% light-load floor -> 100% by ~60% TPS)
    // Cols:              0%   5%  12%  22%  35%  50%  70% 100%
    const uint8_t def_mpc[GEAR_ROW_COUNT][TPS_BIN_COUNT] = {
        { 70, 70, 70, 72, 76, 86, 100, 100 }, // 1st
        { 72, 72, 72, 74, 78, 88, 100, 100 }, // 2nd
        { 74, 74, 74, 76, 80, 90, 100, 100 }, // 3rd
        { 76, 76, 76, 78, 82, 92, 100, 100 }, // 4th
        { 78, 78, 78, 80, 84, 94, 100, 100 }  // 5th
    };
    for (uint8_t g = 0; g < GEAR_ROW_COUNT; ++g)
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c)
            s.mpc_map[g][c] = def_mpc[g][c];

    // 8x8 SPC Shift Pressure (Higher % = Firmer shift; 722.6 4.5-ohm EDS coil cracks ~68-70% @ 14V)
    // Seeded on non-linear TPS axis for 3x granularity in 0-35% daily driving; 1->2 softened -2% at light load.
    // Cols:              0%   5%  12%  22%  35%  50%  70% 100%
    const uint8_t def_spc[SHIFT_ROW_COUNT][TPS_BIN_COUNT] = {
        { 70, 71, 72, 74, 78, 83, 88, 96 }, // 1->2 (Y3, softened -2% light load for plush 150-180ms)
        { 74, 75, 76, 78, 81, 85, 90, 98 }, // 2->3 (Y5)
        { 76, 77, 78, 80, 84, 88, 93, 99 }, // 3->4 (Y4, anti-flare bias)
        { 72, 73, 74, 76, 79, 83, 88, 96 }, // 4->5 (Y3)
        { 70, 71, 72, 74, 76, 80, 85, 93 }, // 2->1 (Y3)
        { 72, 73, 74, 76, 78, 82, 87, 95 }, // 3->2 (Y5)
        { 74, 75, 76, 78, 80, 84, 89, 97 }, // 4->3 (Y4)
        { 70, 71, 72, 74, 76, 80, 85, 94 }  // 5->4 (Y3)
    };
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r)
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c)
            s.spc_map[r][c] = def_spc[r][c];

    // Per-shift fill times (ms): 1-2, 2-3, 3-4, 4-5, 2-1, 3-2, 4-3, 5-4
    s.fill_ms[SR_12]    = 140;
    s.fill_ms[SR_23]    = 150;
    s.fill_ms[SR_34]    = 190; // Slightly longer 3-4 fill to prevent K3/K2 flare
    s.fill_ms[SR_45]    = 130;
    s.fill_ms[SR_21]    = 120;
    s.fill_ms[SR_32]    = 140;
    s.fill_ms[SR_43]    = 160;
    s.fill_ms[SR_54]    = 120;
    s.launch_pulse_ms   = 350;

    s.firmness_trim     = 0;
    s.bleed_spc_pct     = 60;
    s.fill_spc_pct      = 70;
    s.overlap_ramp_span = 10;
    s.overlap_ramp_ms   = 340;
    s.shift_timeout_ms  = 750;

    s.sol_kick_pct         = 100;
    s.sol_kick_ms          = 150;
    s.sol_hold_pct         = 65;
    s.lock_hold_ms         = 200;
    s.open_loop_overlap_ms = 450;

    s.downshift_max_rpm = 5800;
    s.redline_rpm       = 6200;
    s.redline_hold_ms   = 400; // 0 = disabled

    s.tcc_enable        = 1;
    s.tcc_min_gear      = 3;
    s.tcc_min_out_rpm   = 1200;
    s.tcc_min_tps       = 5;
    s.tcc_max_tps       = 75;
    s.tcc_min_temp_c    = 35;
    s.tcc_max_pct       = 85;
    s.tcc_ramp_pct_s    = 60;

    // Smart Auto defaults (seeded for W5A330 / 722.6 in Output Shaft RPM; ~27 out_rpm = 1 km/h)
    s.drive_mode        = MODE_MANUAL; // Default Manual; switchable live from Cockpit
    s.auto_learn_en     = 0;
    s.auto_sport_pct    = 25;
    s.auto_override_ms  = 10000;       // 10 s paddle hold in Auto (or hold UP 1.2 s to resume immediately)
    s.auto_learned_cnt  = 0;

    // Cols:                  0%    5%   12%   22%   35%   50%   70%  100%
    const uint16_t def_up[AUTO_CURVE_COUNT][TPS_BIN_COUNT] = {
        {  480,  495,  515,  570,  680,  840, 1080, 1450 }, // 1->2 (~18..54 km/h)
        {  850,  875,  910, 1000, 1170, 1410, 1790, 2360 }, // 2->3 (~32..87 km/h)
        { 1380, 1415, 1465, 1605, 1860, 2230, 2830, 3820 }, // 3->4 (~51..141 km/h)
        { 1950, 2000, 2070, 2275, 2640, 3150, 3980, 5600 }  // 4->5 (~72..207 km/h)
    };
    const uint16_t def_dn[AUTO_CURVE_COUNT][TPS_BIN_COUNT] = {
        {  160,  195,  240,  315,  425,  550,  750, 1080 }, // 2->1 (coast waits near stop for tiny dRPM)
        {  520,  580,  645,  710,  835, 1020, 1310, 1800 }, // 3->2
        {  860,  950, 1040, 1145, 1335, 1615, 2080, 2920 }, // 4->3
        { 1260, 1380, 1500, 1650, 1915, 2310, 2950, 4250 }  // 5->4
    };
    for (uint8_t r = 0; r < AUTO_CURVE_COUNT; ++r) {
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            s.auto_up_rpm[r][c] = def_up[r][c];
            s.auto_dn_rpm[r][c] = def_dn[r][c];
        }
    }

    s.adapt_enable = 0; // Safe monitor-only by default until enabled in UI
    s.adapt_count  = 0;
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        s.fill_adapt_ms[r] = 0;
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            s.spc_adapt[r][c] = 0;
        }
    }

    // Smart Micro-Slip TCC defaults (722.6 regulated micro-slip: tight 20-28 RPM cruise -> soft under high torque)
    s.tcc_learn_en    = 1;
    s.tcc_adapt_count = 0;
    // Cols:                        0%   5%  12%  22%  35%  50%  70% 100%
    const uint16_t def_tcc_slip[TPS_BIN_COUNT] = {
        40,  26,  20,  24,  33,  50,  85, 200
    };
    const uint8_t def_tcc_map[TCC_GEAR_COUNT][TPS_BIN_COUNT] = {
        { 24, 30, 36, 41, 46, 51, 47,  0 }, // 2nd
        { 28, 35, 44, 50, 56, 61, 55,  0 }, // 3rd
        { 32, 40, 52, 58, 64, 69, 63,  0 }, // 4th
        { 34, 44, 56, 63, 70, 75, 68,  0 }  // 5th
    };
    for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
        s.tcc_slip_target[c] = def_tcc_slip[c];
        for (uint8_t g = 0; g < TCC_GEAR_COUNT; ++g) {
            s.tcc_map[g][c]   = def_tcc_map[g][c];
            s.tcc_adapt[g][c] = 0;
        }
    }

    s.tcc_fast_relock_en = 1;
    s.tcc_bite_pct       = 28;
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        s.spc_bite_pct[r] = 0;
    }
    for (uint8_t z = 0; z < TEMP_ZONE_COUNT; ++z) {
        s.temp_spc_adapt[z]  = 0;
        s.temp_fill_adapt[z] = 0;
    }
    s.temp_adapt_count = 0;

    // W5A580 (Big NAG) variant adjustments: larger clutch pistons (+fill, slightly lower SPC),
    // taller 1st-3rd gear ratios (+8%/+6% output RPM auto curves), and stronger TCC clutch.
    if (s.trans_variant == NAG_BIG) {
        const uint16_t big_fill[SHIFT_ROW_COUNT] = { 160, 175, 215, 145, 135, 155, 180, 135 };
        for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
            s.fill_ms[r] = big_fill[r];
            for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
                uint8_t drop = (c < 5) ? 3 : 2;
                s.spc_map[r][c] = (s.spc_map[r][c] > (15 + drop)) ? static_cast<uint8_t>(s.spc_map[r][c] - drop) : 15;
            }
        }
        const float ratio_scale[AUTO_CURVE_COUNT] = { 1.08f, 1.08f, 1.05f, 1.00f };
        for (uint8_t r = 0; r < AUTO_CURVE_COUNT; ++r) {
            for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
                s.auto_up_rpm[r][c] = static_cast<uint16_t>(s.auto_up_rpm[r][c] * ratio_scale[r] + 0.5f);
                s.auto_dn_rpm[r][c] = static_cast<uint16_t>(s.auto_dn_rpm[r][c] * ratio_scale[r] + 0.5f);
            }
        }
        const uint16_t big_tcc_slip[TPS_BIN_COUNT] = { 35, 18, 25, 38, 55, 80, 115, 160 };
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            s.tcc_slip_target[c] = big_tcc_slip[c];
        }
    }
    return s;
}

// Apply W5A330 / W5A580 hydraulic maps & curves while preserving vehicle wiring calibration (TPS/PPR/redline)
inline void applyVariantBaseline(TcuSettings& s, uint8_t variant) {
    TcuSettings base = makeDefaultSettings(variant);
    s.trans_variant = base.trans_variant;
    memcpy(s.mpc_map, base.mpc_map, sizeof(s.mpc_map));
    memcpy(s.spc_map, base.spc_map, sizeof(s.spc_map));
    memcpy(s.fill_ms, base.fill_ms, sizeof(s.fill_ms));
    memcpy(s.auto_up_rpm, base.auto_up_rpm, sizeof(s.auto_up_rpm));
    memcpy(s.auto_dn_rpm, base.auto_dn_rpm, sizeof(s.auto_dn_rpm));
    memcpy(s.tcc_slip_target, base.tcc_slip_target, sizeof(s.tcc_slip_target));
    memcpy(s.tcc_map, base.tcc_map, sizeof(s.tcc_map));
    // Zero old adaptives so previous gearbox's trims never carry over
    memset(s.spc_adapt, 0, sizeof(s.spc_adapt));
    memset(s.fill_adapt_ms, 0, sizeof(s.fill_adapt_ms));
    memset(s.tcc_adapt, 0, sizeof(s.tcc_adapt));
    memset(s.spc_bite_pct, 0, sizeof(s.spc_bite_pct));
    memset(s.temp_spc_adapt, 0, sizeof(s.temp_spc_adapt));
    memset(s.temp_fill_adapt, 0, sizeof(s.temp_fill_adapt));
    s.temp_adapt_count = 0;
    s.tcc_bite_pct     = base.tcc_bite_pct;
    s.adapt_count      = 0;
    s.tcc_adapt_count  = 0;
    s.auto_learned_cnt = 0;
}

// ============================================================================
// Live Telemetry Snapshot (Published Core 1 -> Core 0)
// ============================================================================
struct TcuTelemetry {
    uint32_t uptime_ms;
    uint32_t loop_us_max;

    // Range & Gear
    uint8_t  range;               // RangeState
    uint8_t  gear;                // 0 = P/N or R, 1..5 = forward gear
    uint8_t  target_gear;         // 1..5 during shift
    uint8_t  gear_confirmed;      // 1 = ratio confirmed while rolling
    uint8_t  stage;               // ShiftStage
    uint8_t  shift_progress_pct;  // 0..100 during OVERLAP

    // Live table crosshair & last-shift cell (for OFGear-style on-the-fly rating)
    uint8_t  active_tps_bin;      // 0..7
    uint8_t  active_shift_row;    // 0..7 during shift, 255 when idle
    uint8_t  last_shift_row;      // 0..7, or 255 if no shift yet
    uint8_t  last_shift_tps_bin;  // 0..7

    // Speeds (from PCNT)
    float    n2_rpm;
    float    n3_rpm;
    float    turbine_rpm;
    float    output_rpm;
    float    engine_rpm;
    float    live_ratio;

    // Analog & Digital Inputs
    float    tps_v;
    float    tps_pct;
    uint8_t  tps_valid;
    float    atf_v;
    float    atf_temp_c;
    uint8_t  atf_open_pn;         // 1 = debounced open circuit (P/N)
    uint8_t  atf_valid;           // 1 = live valid temp reading
    uint8_t  paddle_up_raw;
    uint8_t  paddle_down_raw;

    // Outputs
    uint8_t  mpc_pct;
    uint8_t  spc_pct;
    uint8_t  tcc_pct;
    uint8_t  active_sol;          // SolenoidId
    uint8_t  bench_mode;

    // Tuning Diagnostics (NON-INTERVENING Slip Monitor + Last Shift Stats)
    float    expected_turbine_rpm;
    float    slip_rpm;            // turbine_rpm - expected_turbine_rpm
    float    ratio_error;         // live_ratio - expected_ratio
    uint8_t  slip_warning;        // 1 = diagnostic flag only (never intervenes)
    uint16_t last_shift_ms;
    float    last_shift_peak_flare;
    uint8_t  last_shift_timed_out;
    uint32_t overrev_blocks;
    uint32_t redline_upshifts;
    uint32_t trace_seq;           // Increments when a new 200 Hz post-shift trace is ready

    // Smart Auto & Sensor-Fallback Live Telemetry
    uint8_t  drive_mode;          // 0 = Manual, 1 = Smart Auto
    uint8_t  auto_learn_en;       // 1 = Shadow-Learn enabled
    uint8_t  auto_flags;          // Bitmask of AutoStateFlags
    uint8_t  eff_sport_pct;       // Live dynamic sportiness (0..100%)
    float    eff_out_rpm;         // Effective output shaft RPM (HW VSS or Virtual N2/N3)
    float    eff_tps_pct;         // Effective load % (Live TPS or Accel-inferred fallback)
    uint16_t override_rem_ms;     // Remaining manual override ms in Auto
    uint16_t auto_learned_cnt;    // Total learned paddle shifts

    // Shift Quality Evaluator & Adaptive Trim Live Diagnostics
    uint8_t  adapt_enable;        // 1 = Active micro-trimming
    uint8_t  last_shift_grade;    // ShiftGrade (0..5)
    uint8_t  last_adapt_applied;  // 1 = Last shift passed clean-gate and nudged adapt map
    int8_t   last_adapt_spc_d;    // Last SPC nudge (-1..+2%)
    int8_t   last_adapt_fill_d;   // Last Fill nudge (-5..+5 ms)
    uint16_t last_transfer_ms;    // Measured 85% mechanical RPM transfer time (ms)
    uint16_t adapt_count;         // Total adaptive micro-trims applied

    // Smart TCC Micro-Slip & Engine-Torque Learning Diagnostics
    uint8_t  tcc_state;           // TccRegState (0..3)
    uint8_t  tcc_learn_en;        // 1 = Engine-torque learning enabled
    int16_t  conv_slip_rpm;       // Live (engine_rpm - turbine_rpm) when Eng RPM wired
    uint16_t tcc_target_slip;     // Active target slip RPM for current load
    int8_t   tcc_pi_trim;         // Instantaneous closed-loop PI duty trim (%)
    uint16_t tcc_adapt_count;     // Total learned engine-torque TCC trims
    uint8_t  tcc_relock_active;   // 1 = Fast Post-Shift TCC Re-Lock active
    uint8_t  wiz_mode;            // LearnWizMode (0=OFF, 1=CLUTCH, 2=TCC)
    uint8_t  wiz_done_mask;       // Bitmask (bits 0..7) of shifts converged (>=3 clean hits)
    uint8_t  wiz_tcc_bite;        // Live learned TCC kiss point % (0 if not yet locked)

    // Peng Dong (2015) Shift Dynamics Telemetry (Lockup Jerk, Slip Energy, Closed-Loop S-Curve)
    float    last_lockup_jerk;    // Peak lockup jerk (kRPM/s^2) at end of inertia phase
    uint16_t last_shift_energy;   // Relative clutch thermal slip energy index
    uint8_t  cl_track_active;     // 1 = Closed-loop S-curve inertia tracking active (VSS or N3/N2)
    uint8_t  shift_class;         // ShiftClass (0=NONE, 1=PWR_ON_UP, 2=PWR_OFF_UP, 3=PWR_OFF_DN, 4=PWR_ON_DN)
    uint8_t  fuzzy_state;         // 0=CRUISE, 1=GRADE/HILL, 2=SPIRITED, 3=DECEL
};

// Live Guided Kiss-Point & Fill-Time Wizard status snapshot (Core 1 -> Core 0)
struct LearnWizSnapshot {
    uint8_t  mode;                       // LearnWizMode (0..2)
    uint8_t  tcc_state;                  // 0=idle, 1=wait_steady, 2=base_slip, 3=sweeping, 4=locked
    uint8_t  tcc_bite_pct;               // Measured TCC kiss point % (0 if not yet found)
    uint16_t tcc_base_slip;              // Measured open-converter baseline slip RPM
    uint8_t  hits[SHIFT_ROW_COUNT];      // Clean samples collected per shift (0..3+)
    uint8_t  bite_spc[SHIFT_ROW_COUNT];  // Averaged measured kiss SPC % per shift
    uint16_t bite_ms[SHIFT_ROW_COUNT];   // Averaged dead-air delay (ms) after FILL
    uint16_t rec_fill[SHIFT_ROW_COUNT];  // Recommended converged fill_ms per shift
};

// Emitted by Gearbox on Core 1 when steady-state TCC slip error learns engine torque
struct TccAdaptEvent {
    bool    valid;
    uint8_t gear_idx;   // 0..3 (Gears 2..5)
    uint8_t tps_bin;    // 0..7
    int8_t  duty_delta; // -1 or +1 %
};

// Emitted by Gearbox on Core 1 when a clean shift produces a bounded micro-trim
struct ShiftAdaptEvent {
    bool    valid;
    uint8_t row;          // 0..7
    uint8_t tps_bin;      // 0..7
    int8_t  spc_delta;    // -1..+2 %
    int8_t  fill_delta_ms;// -5..+5 ms
    uint8_t grade;        // ShiftGrade
    uint8_t temp_zone;    // 0=Cold, 1=Cool, 2=Warm(8x8 master), 3=Hot
};

// Emitted by Gearbox on Core 1 when a manual paddle shift passes the 1.5s steady-gear gate
struct AutoLearnEvent {
    bool    valid;
    bool    is_upshift;
    uint8_t curve_idx;  // 0..3 (1-2/2-1, 2-3/3-2, 3-4/4-3, 4-5/5-4)
    float   tps_pct;    // 0..100
    float   out_rpm;    // Effective output shaft RPM at shift initiation
};

// High-resolution 200 Hz (5 ms) shift trace captured on Core 1 ONLY during shifts
// and stored in an 8-shift ESP32 ring buffer (never overwritten while idling/cruising).
constexpr uint16_t SHIFT_TRACE_MAX_SAMPLES = 300; // 300 x 5 ms = 1.50 s
constexpr uint32_t SHIFT_TRACE_STEP_MS     = 5;   // 200 Hz sampling
constexpr uint8_t  SHIFT_TRACE_RING_SIZE   = 8;   // Last 8 shifts kept on ESP32 (~38 KB SRAM)
constexpr uint32_t SHIFT_TRACE_RING_MAGIC  = 0x72265452UL; // "7226TR" warm-reboot survival tag

struct ShiftTraceSample {
    uint16_t dt_ms;
    uint16_t eng;
    uint16_t turb;
    uint16_t n2;
    uint16_t n3;
    uint16_t out;
    uint8_t  tps;
    uint8_t  spc;
    uint8_t  mpc;
    uint8_t  stage;
};

struct ShiftTraceBuffer {
    uint32_t seq;
    uint8_t  row;       // ShiftRow (0..7)
    uint8_t  tps_bin;   // 0..7
    uint8_t  from_gear;
    uint8_t  to_gear;
    uint16_t duration_ms;
    float    peak_flare;
    float    atf_c;
    uint8_t  timed_out;
    uint8_t  grade;     // ShiftGrade (0..5)
    uint8_t  drive_mode;// DriveProfile (0=M, 1=C, 2=S, 3=A)
    uint8_t  shift_class;// ShiftClass (0=NONE, 1=PWR_ON_UP, 2=PWR_OFF_UP, 3=PWR_OFF_DN, 4=PWR_ON_DN)
    float    lockup_jerk;// Peak lockup jerk (kRPM/s^2)
    uint16_t xfer_ms;   // 85% mechanical RPM transfer time (ms)
    uint16_t count;
    ShiftTraceSample samples[SHIFT_TRACE_MAX_SAMPLES];
};

// Bench test override command (only honored at standstill)
struct BenchCommand {
    bool    active;
    uint8_t mpc_pct;
    uint8_t spc_pct;
    uint8_t tcc_pct;
    uint8_t sol_id;      // SolenoidId (0 = all off)
};

// Plain sensor snapshots passed into Gearbox::update()
struct SpeedReadings {
    float    n2_rpm;
    float    n3_rpm;
    float    turbine_rpm;
    float    output_rpm;
    float    engine_rpm;
    uint32_t sample_seq; // Increments every 20 ms PCNT update
    bool     hw_ok;
};

struct InputReadings {
    bool  up_edge;          // Single-tick rising edge on Paddle UP
    bool  down_edge;        // Single-tick rising edge on Paddle DOWN
    bool  up_raw;
    bool  down_raw;

    float tps_v;
    float tps_pct;          // 0..100 filtered
    bool  tps_valid;

    float atf_v;
    float atf_temp_c;       // Live temp when engaged, held last valid when in P/N
    bool  atf_open_pn;      // Debounced P/N state (true = open circuit >3.0V)
    bool  atf_valid;        // True while live thermistor reading is in 0.1..3.0V
};
