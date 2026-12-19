#include "SettingsStore.h"
#include "Gearbox.h"
#include <Preferences.h>
#include <cstddef>
#include <cstring>

static const char* NVS_NS      = "tcu_simple";
static const char* NVS_KEY     = "cfg_v11";
static const char* NVS_KEY_V10 = "cfg_v10";
static const char* NVS_KEY_V9  = "cfg_v9";
static const char* NVS_KEY_V8  = "cfg_v8";
static const char* NVS_KEY_V7  = "cfg_v7";
static const char* NVS_KEY_V6  = "cfg_v6";
static const char* NVS_KEY_V5  = "cfg_v5";
static constexpr uint32_t SETTINGS_MAGIC_V10  = 0x7226000AUL;
static constexpr uint16_t SETTINGS_VERSION_V10= 10;
static constexpr uint32_t SETTINGS_MAGIC_V9   = 0x72260009UL;
static constexpr uint16_t SETTINGS_VERSION_V9 = 9;
static constexpr uint32_t SETTINGS_MAGIC_V8   = 0x72260008UL;
static constexpr uint16_t SETTINGS_VERSION_V8 = 8;
static constexpr uint32_t SETTINGS_MAGIC_V7   = 0x72260007UL;
static constexpr uint16_t SETTINGS_VERSION_V7 = 7;
static constexpr uint32_t SETTINGS_MAGIC_V6   = 0x72260006UL;
static constexpr uint16_t SETTINGS_VERSION_V6 = 6;
static constexpr uint32_t SETTINGS_MAGIC_V5   = 0x72260005UL;
static constexpr uint16_t SETTINGS_VERSION_V5 = 5;

// Lossless resampling helper: migrates old linear {0,15,30,45,60,75,90,100} rows
// onto the new non-linear v11 TPS_AXIS {0,5,12,22,35,50,70,100}.
static const uint8_t OLD_LIN_AXIS[TPS_BIN_COUNT] = { 0, 15, 30, 45, 60, 75, 90, 100 };

template <typename T>
static void resampleRowToV11(T row[TPS_BIN_COUNT]) {
    T orig[TPS_BIN_COUNT];
    for (uint8_t i = 0; i < TPS_BIN_COUNT; ++i) orig[i] = row[i];
    for (uint8_t dst = 0; dst < TPS_BIN_COUNT; ++dst) {
        float tps = static_cast<float>(TPS_AXIS[dst]);
        float val = static_cast<float>(orig[0]);
        if (tps >= 100.0f) {
            val = static_cast<float>(orig[TPS_BIN_COUNT - 1]);
        } else {
            for (uint8_t i = 0; i < TPS_BIN_COUNT - 1; ++i) {
                if (tps <= static_cast<float>(OLD_LIN_AXIS[i + 1])) {
                    float span = static_cast<float>(OLD_LIN_AXIS[i + 1] - OLD_LIN_AXIS[i]);
                    float f = (span > 0.0f) ? ((tps - static_cast<float>(OLD_LIN_AXIS[i])) / span) : 0.0f;
                    val = static_cast<float>(orig[i]) + f * (static_cast<float>(orig[i + 1]) - static_cast<float>(orig[i]));
                    break;
                }
            }
        }
        row[dst] = static_cast<T>(val >= 0.0f ? (val + 0.5f) : (val - 0.5f));
    }
}

static void resampleAllTablesToV11(TcuSettings& s) {
    for (uint8_t g = 0; g < GEAR_ROW_COUNT; ++g)   resampleRowToV11(s.mpc_map[g]);
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        resampleRowToV11(s.spc_map[r]);
        resampleRowToV11(s.spc_adapt[r]);
    }
    for (uint8_t r = 0; r < AUTO_CURVE_COUNT; ++r) {
        resampleRowToV11(s.auto_up_rpm[r]);
        resampleRowToV11(s.auto_dn_rpm[r]);
    }
    resampleRowToV11(s.tcc_slip_target);
    for (uint8_t g = 0; g < TCC_GEAR_COUNT; ++g) {
        resampleRowToV11(s.tcc_map[g]);
        resampleRowToV11(s.tcc_adapt[g]);
    }
}

static uint8_t clampU8(uint8_t v, uint8_t lo, uint8_t hi) {
    return (v < lo) ? lo : (v > hi ? hi : v);
}
static uint16_t clampU16(uint16_t v, uint16_t lo, uint16_t hi) {
    return (v < lo) ? lo : (v > hi ? hi : v);
}

namespace SettingsStore {

void sanitize(TcuSettings& s) {
    s.magic             = SETTINGS_MAGIC;
    s.version           = SETTINGS_VERSION;
    s.trans_variant     = (s.trans_variant == NAG_BIG) ? NAG_BIG : NAG_SMALL;
    s.launch_first_en   = s.launch_first_en ? 1 : 0;
    s.out_speed_en      = s.out_speed_en ? 1 : 0;

    s.out_ppr           = clampU16(s.out_ppr, 1, 200);
    s.eng_ppr           = clampU16(s.eng_ppr, 1, 120);

    if (s.tps_closed_v < 0.05f || s.tps_closed_v > 2.5f) s.tps_closed_v = 0.25f;
    if (s.tps_wot_v < s.tps_closed_v + 0.4f || s.tps_wot_v > 3.25f) {
        s.tps_wot_v = (s.tps_closed_v + 2.00f <= 3.20f) ? (s.tps_closed_v + 2.00f) : 2.25f;
    }

    s.mpc_pn_pct        = clampU8(s.mpc_pn_pct, 20, 100);
    s.spc_pn_pct        = clampU8(s.spc_pn_pct, 20, 100);

    for (uint8_t g = 0; g < GEAR_ROW_COUNT; ++g) {
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            s.mpc_map[g][c] = clampU8(s.mpc_map[g][c], 25, 100);
        }
    }
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            s.spc_map[r][c] = clampU8(s.spc_map[r][c], 15, 100);
        }
        s.fill_ms[r] = clampU16(s.fill_ms[r], 40, 500);
    }

    s.launch_pulse_ms   = clampU16(s.launch_pulse_ms, 100, 800);
    if (s.firmness_trim < -20) s.firmness_trim = -20;
    if (s.firmness_trim > 20)  s.firmness_trim = 20;
    s.bleed_spc_pct     = clampU8(s.bleed_spc_pct, 5, 80);
    s.fill_spc_pct      = clampU8(s.fill_spc_pct, 10, 95);
    s.overlap_ramp_span = clampU8(s.overlap_ramp_span, 0, 40);
    s.overlap_ramp_ms      = clampU16(s.overlap_ramp_ms, 100, 1500);
    s.shift_timeout_ms     = clampU16(s.shift_timeout_ms, 300, 2500);
    s.sol_kick_pct         = clampU8(s.sol_kick_pct, 50, 100);
    s.sol_kick_ms          = clampU16(s.sol_kick_ms, 20, 500);
    s.sol_hold_pct         = clampU8(s.sol_hold_pct, 25, 100);
    s.lock_hold_ms         = clampU16(s.lock_hold_ms, 0, 600);
    s.open_loop_overlap_ms = clampU16(s.open_loop_overlap_ms, 200, 1500);

    s.downshift_max_rpm = clampU16(s.downshift_max_rpm, 2500, 8000);
    s.redline_rpm       = clampU16(s.redline_rpm, 3000, 8500);
    s.redline_hold_ms   = clampU16(s.redline_hold_ms, 0, 5000);

    s.tcc_enable        = s.tcc_enable ? 1 : 0;
    s.tcc_min_gear      = clampU8(s.tcc_min_gear, 1, 5);
    s.tcc_min_out_rpm   = clampU16(s.tcc_min_out_rpm, 300, 6000);
    s.tcc_min_tps       = clampU8(s.tcc_min_tps, 0, 90);
    s.tcc_max_tps       = clampU8(s.tcc_max_tps, s.tcc_min_tps, 100);
    if (s.tcc_min_temp_c < -10) s.tcc_min_temp_c = -10;
    if (s.tcc_min_temp_c > 110) s.tcc_min_temp_c = 110;
    s.tcc_max_pct       = clampU8(s.tcc_max_pct, 10, 100);
    s.tcc_ramp_pct_s    = clampU8(s.tcc_ramp_pct_s, 10, 200);

    s.drive_mode        = (s.drive_mode <= PROFILE_AGILITY) ? s.drive_mode : PROFILE_MANUAL;
    s.auto_learn_en     = s.auto_learn_en ? 1 : 0;
    s.auto_sport_pct    = clampU8(s.auto_sport_pct, 0, 100);
    if (s.auto_override_ms != 0) {
        s.auto_override_ms = clampU16(s.auto_override_ms, 2000, 60000);
    }
    Gearbox::enforceAutoMapConstraints(s);

    s.adapt_enable = s.adapt_enable ? 1 : 0;
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        if (s.fill_adapt_ms[r] < ADAPT_FILL_MIN_MS) s.fill_adapt_ms[r] = ADAPT_FILL_MIN_MS;
        if (s.fill_adapt_ms[r] > ADAPT_FILL_MAX_MS) s.fill_adapt_ms[r] = ADAPT_FILL_MAX_MS;
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            if (s.spc_adapt[r][c] < ADAPT_SPC_MIN_PCT) s.spc_adapt[r][c] = ADAPT_SPC_MIN_PCT;
            if (s.spc_adapt[r][c] > ADAPT_SPC_MAX_PCT) s.spc_adapt[r][c] = ADAPT_SPC_MAX_PCT;
        }
    }

    s.tcc_learn_en = s.tcc_learn_en ? 1 : 0;
    for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
        s.tcc_slip_target[c] = clampU16(s.tcc_slip_target[c], 10, 400);
        for (uint8_t g = 0; g < TCC_GEAR_COUNT; ++g) {
            s.tcc_map[g][c] = clampU8(s.tcc_map[g][c], 0, 100);
            if (s.tcc_adapt[g][c] < TCC_ADAPT_MIN_PCT) s.tcc_adapt[g][c] = TCC_ADAPT_MIN_PCT;
            if (s.tcc_adapt[g][c] > TCC_ADAPT_MAX_PCT) s.tcc_adapt[g][c] = TCC_ADAPT_MAX_PCT;
        }
    }

    s.tcc_fast_relock_en = s.tcc_fast_relock_en ? 1 : 0;
    s.tcc_bite_pct       = clampU8(s.tcc_bite_pct, 15, 55);
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        if (s.spc_bite_pct[r] != 0) {
            s.spc_bite_pct[r] = clampU8(s.spc_bite_pct[r], 55, 85);
        }
    }
    for (uint8_t z = 0; z < TEMP_ZONE_COUNT; ++z) {
        if (s.temp_spc_adapt[z] < TEMP_SPC_MIN_PCT)  s.temp_spc_adapt[z]  = TEMP_SPC_MIN_PCT;
        if (s.temp_spc_adapt[z] > TEMP_SPC_MAX_PCT)  s.temp_spc_adapt[z]  = TEMP_SPC_MAX_PCT;
        if (s.temp_fill_adapt[z] < TEMP_FILL_MIN_MS) s.temp_fill_adapt[z] = TEMP_FILL_MIN_MS;
        if (s.temp_fill_adapt[z] > TEMP_FILL_MAX_MS) s.temp_fill_adapt[z] = TEMP_FILL_MAX_MS;
    }
    // Keep Zone 2 (Warm 55-85C) anchored at 0 so 8x8 spc_adapt & fill_adapt_ms never double-count
    s.temp_spc_adapt[2]  = 0;
    s.temp_fill_adapt[2] = 0;
}

bool load(TcuSettings& s) {
    Preferences prefs;
    if (!prefs.begin(NVS_NS, true)) {
        s = makeDefaultSettings();
        return false;
    }
    TcuSettings tmp = {};
    bool ok = (prefs.getBytesLength(NVS_KEY) == sizeof(TcuSettings)) &&
              (prefs.getBytes(NVS_KEY, &tmp, sizeof(TcuSettings)) == sizeof(TcuSettings)) &&
              (tmp.magic == SETTINGS_MAGIC) &&
              (tmp.version == SETTINGS_VERSION);

    // Lossless upgrade from v10..v5 -> v11 (re-interpolates all 8-col maps onto non-linear TPS_AXIS)
    bool migrated = false;
    if (!ok) {
        const size_t v10_len = sizeof(TcuSettings);
        const size_t v9_len  = offsetof(TcuSettings, temp_spc_adapt);
        const size_t v8_len  = offsetof(TcuSettings, tcc_fast_relock_en);
        const size_t v7_len  = offsetof(TcuSettings, tcc_learn_en);
        const size_t v6_len  = offsetof(TcuSettings, adapt_enable);
        const size_t v5_len  = offsetof(TcuSettings, drive_mode);
        auto tryMigrate = [&](const char* key, size_t len, uint32_t mag, uint16_t ver) {
            if (prefs.getBytesLength(key) != len) return false;
            tmp = makeDefaultSettings();
            if (prefs.getBytes(key, &tmp, len) == len && tmp.magic == mag && tmp.version == ver) {
                tmp.magic   = SETTINGS_MAGIC;
                tmp.version = SETTINGS_VERSION;
                resampleAllTablesToV11(tmp);
                return true;
            }
            return false;
        };
        if (tryMigrate(NVS_KEY_V10, v10_len, SETTINGS_MAGIC_V10, SETTINGS_VERSION_V10) ||
            tryMigrate(NVS_KEY_V9, v9_len, SETTINGS_MAGIC_V9, SETTINGS_VERSION_V9) ||
            tryMigrate(NVS_KEY_V8, v8_len, SETTINGS_MAGIC_V8, SETTINGS_VERSION_V8) ||
            tryMigrate(NVS_KEY_V7, v7_len, SETTINGS_MAGIC_V7, SETTINGS_VERSION_V7) ||
            tryMigrate(NVS_KEY_V6, v6_len, SETTINGS_MAGIC_V6, SETTINGS_VERSION_V6) ||
            tryMigrate(NVS_KEY_V5, v5_len, SETTINGS_MAGIC_V5, SETTINGS_VERSION_V5)) {
            ok = true;
            migrated = true;
        }
    }
    prefs.end();

    if (ok) {
        sanitize(tmp);
        s = tmp;
        if (migrated) {
            save(s);
        }
        return true;
    }
    s = makeDefaultSettings();
    return false;
}

bool save(const TcuSettings& in) {
    TcuSettings s = in;
    sanitize(s);
    Preferences prefs;
    if (!prefs.begin(NVS_NS, false)) return false;
    size_t written = prefs.putBytes(NVS_KEY, &s, sizeof(TcuSettings));
    prefs.end();
    if (written != sizeof(TcuSettings)) return false;

    TcuSettings verify = {};
    if (!prefs.begin(NVS_NS, true)) return false;
    bool match = (prefs.getBytes(NVS_KEY, &verify, sizeof(TcuSettings)) == sizeof(TcuSettings)) &&
                 (memcmp(&verify, &s, sizeof(TcuSettings)) == 0);
    prefs.end();
    return match;
}

bool resetToDefaults(TcuSettings& s) {
    s = makeDefaultSettings();
    return save(s);
}

} // namespace SettingsStore
