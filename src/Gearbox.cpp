#include "Gearbox.h"
#include <math.h>

static constexpr uint32_t BLEED_MS               = 50;   // Matches early UN52 bleed phase
static constexpr uint32_t SETTLE_MS              = 80;   // Post-latch solenoid-off settle time
static constexpr uint32_t SYNC_DWELL_MS          = 50;
static constexpr uint32_t GARAGE_HOLD_MS         = 250;  // Soft MPC/SPC hold while clutches physically fill on P/N->Gear
static constexpr uint32_t GARAGE_RAMP_MS         = 900;  // Total velvet garage-shift ramp (250 ms hold + 650 ms glide)
static constexpr uint32_t REV_CONFIRM_MS         = 100;
static constexpr uint32_t FWD_CONFIRM_MS         = 150;
static constexpr uint32_t BENCH_SOL_MAX_MS       = 3000; // Hard 3 s max on-time for 4-ohm shift coils
static constexpr float    STANDSTILL_MAX_OUT_RPM = 100.0f;
static constexpr float    ROLLING_MIN_OUT_RPM    = 150.0f;
static constexpr float    ROLLING_CATCH_TARGET_RPM     = 2800.0f; // Target cruise RPM ceiling on rolling N->D catch
static constexpr float    NO_VSS_ROLLING_TURBINE_RPM   = 300.0f;  // Pre-N turbine RPM proving vehicle was rolling
static constexpr float    NO_VSS_ABORT_LAUNCH_TURB_RPM = 1100.0f; // Mid-drive reboot / high-RPM guard against 1st-gear Y3 pulse
static constexpr uint32_t NO_VSS_QUICK_COAST_MS        = 3000;    // Brief D->N->D: catch back to pre-N gear
static constexpr uint32_t NO_VSS_MAX_COAST_MS          = 8000;    // Longer N coast: drop 1 gear; >8s = standstill
static constexpr uint32_t LEARN_STEADY_COMMIT_MS       = 1500;    // Must hold new gear 1.5s cleanly to learn paddle shift
static constexpr uint32_t UP_HOLD_RESUME_AUTO_MS       = 1200;    // Hold UP paddle 1.2s in Auto override to resume Auto
static constexpr uint32_t CORNER_HOLD_MS               = 2500;    // Fast throttle-lift upshift hold duration
static constexpr float    LOCKUP_DECEL_GUARD_RPM_S     = -2200.0f;// Sudden decel / sensor-drop auto-downshift inhibit

struct ProfileTraits {
    bool     is_auto;
    bool     force_second_launch; // Comfort/Winter 2nd-gear start & R2 reverse
    int8_t   spc_offset_pct;      // Profile hydraulic firmness bias
    int8_t   mpc_offset_pct;      // Profile line-pressure reserve boost
    float    ramp_scale;          // Overlap ramp duration multiplier (<1 faster, >1 plusher)
    float    up_rpm_scale;        // Base upshift schedule multiplier
    float    dn_rpm_scale;        // Base downshift schedule multiplier
    uint8_t  min_sport_pct;       // Minimum sportiness floor (Agility = 68%)
    float    corner_lift_rate_s;  // dTPS/dt threshold to trigger Corner Hold
    uint32_t corner_hold_ms;      // Corner Hold duration (ms)
    float    override_scale;      // Paddle override timer multiplier
    float    tcc_ramp_scale;      // TCC lockup ramp speed multiplier
    bool     agility_tcc_g2;      // Allow TCC lockup down to 2nd gear in Agility
};

static ProfileTraits getProfileTraits(uint8_t prof) {
    switch (prof) {
        case PROFILE_COMFORT:
            return { true,  true,  -4, 0, 1.32f, 0.88f, 0.85f,  0, -95.0f, 1800, 0.80f, 0.75f, false };
        case PROFILE_STANDARD:
            // True everyday daily: Comfort's velvet hydraulics (-4% SPC, 1.32x ramp) WITH 1st-gear launch
            return { true,  false, -4, 0, 1.32f, 1.00f, 1.00f,  0, -80.0f, 2500, 1.00f, 1.00f, false };
        case PROFILE_AGILITY:
            return { true,  false, +4, +4, 0.72f, 1.04f, 1.08f, 68, -55.0f, 4500, 1.50f, 1.60f, true  };
        case PROFILE_MANUAL:
        default:
            return { false, false,  0, 0, 0.92f, 1.00f, 1.00f,  0, -80.0f, 2500, 1.00f, 1.00f, false };
    }
}

static float clampF(float v, float lo, float hi) {
    return (v < lo) ? lo : (v > hi ? hi : v);
}

static uint8_t clampPct(float v) {
    if (v <= 0.0f) return 0;
    if (v >= 100.0f) return 100;
    return static_cast<uint8_t>(v + 0.5f);
}

void Gearbox::reset() {
    _range = RANGE_PN;
    _gear = 0;
    _from_gear = 0;
    _target_gear = 0;
    _gear_confirmed = false;
    _stage = STAGE_IDLE;
    _shift_sol = SOL_NONE;
    _shift_row = SR_NONE;
    _shift_start_ms = 0;
    _stage_start_ms = 0;
    _sync_since_ms = 0;
    _shift_progress = 0;
    _launch_pulse_active = false;
    _launch_pulse_start_ms = 0;
    _garage_ramp_active = false;
    _garage_ramp_start_ms = 0;
    _rev_since_ms = 0;
    _fwd_cand_gear = 0;
    _fwd_cand_since_ms = 0;
    _catch_target_gear = 0;
    _pre_pn_gear = 0;
    _pre_pn_turbine_rpm = 0.0f;
    _pn_enter_ms = 0;
    _redline_since_ms = 0;
    _tcc_cmd = 0.0f;
    _tcc_engaged = false;
    _tcc_state = TCC_REG_OFF;
    _tcc_pi_i = 0.0f;
    _tcc_pi_trim = 0;
    _tcc_target_slip = 0;
    _tcc_engaged_ms = 0;
    _tcc_learn_dwell_ms = 0;
    _tcc_over_slip_ms = 0;
    _tcc_cooldown_until_ms = 0;
    _tps_rate_last_s = 0.0f;
    _last_update_ms = 0;
    _has_last_ms = false;
    _peak_flare = 0.0f;
    _last_shift_ms = 0;
    _last_shift_peak_flare = 0.0f;
    _last_shift_timed_out = false;
    _last_shift_row = SR_NONE;
    _last_shift_tps_bin = 0;
    _overrev_blocks = 0;
    _redline_upshifts = 0;

    _shift_entry_turb_rpm = 0.0f;
    _was_catch_shift = false;
    _bind_detected = false;
    _early_flare_detected = false;
    _mech_transfer_ms = 0;
    _peak_turb_rate_s = 0.0f;
    _prev_ov_turb_rpm = 0.0f;
    _prev_ov_sample_ms = 0;
    _last_shift_grade = GRADE_NONE;
    _last_adapt_applied = false;
    _last_adapt_spc_d = 0;
    _last_adapt_fill_d = 0;
    _last_transfer_ms = 0;
    _bench_sol_id = SOL_NONE;
    _bench_sol_start_ms = 0;
    _bench_sol_timed_out = false;
    _mpc_filt = 0.0f;
    _mpc_filt_init = false;
    _pn_boot_silent = true;
    _pn_zero_rpm_ms = 0;
    _parity_bad_ms = 0;
    _parity_hold_until_ms = 0;
    _n3_fault_active = false;
    _n3_parity_trips = 0;
    _n3_last_trip_ms = 0;
    _n3_recover_ms = 0;
    _tcc_relock_armed = false;
    _tcc_relock_until_ms = 0;
    _tcc_relock_boost_until_ms = 0;
    _bite_detected = false;
    _bite_spc_pct = 0;
    _bite_delay_ms = 0;
    _wiz = {};
    _tcc_wiz_timer_ms = 0;
    _tcc_wiz_slip_acc = 0.0f;
    _tcc_wiz_slip_n = 0;
    _tcc_wiz_drop_ms = 0;

    _last_kin_ms = 0;
    _has_kin_ms = false;
    _eff_out_rpm = 0.0f;
    _prev_eff_out_rpm = 0.0f;
    _out_accel_filt = 0.0f;
    _eff_tps_pct = 0.0f;
    _prev_tps_pct = 0.0f;
    _auto_tps_filt = 0.0f;
    _tps_hist_250 = 0.0f;
    _dn_req_hold_ms = 0;
    _fuzzy_grade = 0.0f;
    _fuzzy_state = 0;
    _dyn_sport = 0.0f;
    _using_virt_vss = false;
    _using_accel_load = false;
    _n2_dropout_guard = false;
    _auto_inhibit_dn_until_ms = 0;
    _corner_hold_until_ms = 0;
    _auto_override_active = false;
    _auto_override_until_ms = 0;
    _up_hold_start_ms = 0;
    _up_hold_consumed = false;
    _last_idle_enter_ms = 0;
    _last_auto_dir = 0;
    _pend_learn = {};
}

uint8_t Gearbox::routingSolenoid(uint8_t from_gear, uint8_t to_gear) {
    if (from_gear < 1 || from_gear > 5 || to_gear < 1 || to_gear > 5) return SOL_NONE;
    uint8_t lo = (from_gear < to_gear) ? from_gear : to_gear;
    uint8_t hi = (from_gear > to_gear) ? from_gear : to_gear;
    if (hi - lo != 1) return SOL_NONE; // Adjacent shifts only
    if (lo == 1 || lo == 4) return SOL_Y3; // 1-2 or 4-5
    if (lo == 2)            return SOL_Y5; // 2-3
    if (lo == 3)            return SOL_Y4; // 3-4
    return SOL_NONE;
}

uint8_t Gearbox::shiftRowIndex(uint8_t from_gear, uint8_t to_gear) {
    if (from_gear == 1 && to_gear == 2) return SR_12;
    if (from_gear == 2 && to_gear == 3) return SR_23;
    if (from_gear == 3 && to_gear == 4) return SR_34;
    if (from_gear == 4 && to_gear == 5) return SR_45;
    if (from_gear == 2 && to_gear == 1) return SR_21;
    if (from_gear == 3 && to_gear == 2) return SR_32;
    if (from_gear == 4 && to_gear == 3) return SR_43;
    if (from_gear == 5 && to_gear == 4) return SR_54;
    return SR_NONE;
}

uint8_t Gearbox::nearestTpsBin(float tps_pct) {
    float t = clampF(tps_pct, 0.0f, 100.0f);
    uint8_t best = 0;
    float best_d = 1000.0f;
    for (uint8_t i = 0; i < TPS_BIN_COUNT; ++i) {
        float d = fabsf(t - static_cast<float>(TPS_AXIS[i]));
        if (d < best_d) {
            best_d = d;
            best = i;
        }
    }
    return best;
}

float Gearbox::interpRow(const uint8_t row[TPS_BIN_COUNT], float tps_pct) {
    float t = clampF(tps_pct, 0.0f, 100.0f);
    if (t <= TPS_AXIS[0]) return static_cast<float>(row[0]);
    if (t >= TPS_AXIS[TPS_BIN_COUNT - 1]) return static_cast<float>(row[TPS_BIN_COUNT - 1]);

    for (uint8_t i = 0; i < TPS_BIN_COUNT - 1; ++i) {
        float x0 = static_cast<float>(TPS_AXIS[i]);
        float x1 = static_cast<float>(TPS_AXIS[i + 1]);
        if (t >= x0 && t <= x1) {
            float frac = (x1 > x0) ? ((t - x0) / (x1 - x0)) : 0.0f;
            return static_cast<float>(row[i]) + frac * (static_cast<float>(row[i + 1]) - static_cast<float>(row[i]));
        }
    }
    return static_cast<float>(row[TPS_BIN_COUNT - 1]);
}

float Gearbox::interpRowI8(const int8_t row[TPS_BIN_COUNT], float tps_pct) {
    float t = clampF(tps_pct, 0.0f, 100.0f);
    if (t <= TPS_AXIS[0]) return static_cast<float>(row[0]);
    if (t >= TPS_AXIS[TPS_BIN_COUNT - 1]) return static_cast<float>(row[TPS_BIN_COUNT - 1]);

    for (uint8_t i = 0; i < TPS_BIN_COUNT - 1; ++i) {
        float x0 = static_cast<float>(TPS_AXIS[i]);
        float x1 = static_cast<float>(TPS_AXIS[i + 1]);
        if (t >= x0 && t <= x1) {
            float frac = (x1 > x0) ? ((t - x0) / (x1 - x0)) : 0.0f;
            return static_cast<float>(row[i]) + frac * (static_cast<float>(row[i + 1]) - static_cast<float>(row[i]));
        }
    }
    return static_cast<float>(row[TPS_BIN_COUNT - 1]);
}

float Gearbox::interpRowU16(const uint16_t row[TPS_BIN_COUNT], float tps_pct) {
    float t = clampF(tps_pct, 0.0f, 100.0f);
    if (t <= TPS_AXIS[0]) return static_cast<float>(row[0]);
    if (t >= TPS_AXIS[TPS_BIN_COUNT - 1]) return static_cast<float>(row[TPS_BIN_COUNT - 1]);

    for (uint8_t i = 0; i < TPS_BIN_COUNT - 1; ++i) {
        float x0 = static_cast<float>(TPS_AXIS[i]);
        float x1 = static_cast<float>(TPS_AXIS[i + 1]);
        if (t >= x0 && t <= x1) {
            float frac = (x1 > x0) ? ((t - x0) / (x1 - x0)) : 0.0f;
            return static_cast<float>(row[i]) + frac * (static_cast<float>(row[i + 1]) - static_cast<float>(row[i]));
        }
    }
    return static_cast<float>(row[TPS_BIN_COUNT - 1]);
}

void Gearbox::enforceAutoMapConstraints(TcuSettings& s) {
    const TransSpec& spec = getTransSpec(s.trans_variant);
    float max_safe_turb = static_cast<float>((s.downshift_max_rpm >= 2500) ? s.downshift_max_rpm : 5800) * 0.94f;

    for (uint8_t r = 0; r < AUTO_CURVE_COUNT; ++r) {
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            if (s.auto_up_rpm[r][c] < 260)  s.auto_up_rpm[r][c] = 260;
            if (s.auto_up_rpm[r][c] > 6800) s.auto_up_rpm[r][c] = 6800;
            if (s.auto_dn_rpm[r][c] < 160)  s.auto_dn_rpm[r][c] = 160;
            if (s.auto_dn_rpm[r][c] > 5600) s.auto_dn_rpm[r][c] = 5600;
        }
        // Non-decreasing monotonicity across TPS load (0% -> 100%)
        for (uint8_t c = 1; c < TPS_BIN_COUNT; ++c) {
            if (s.auto_up_rpm[r][c] < s.auto_up_rpm[r][c - 1]) s.auto_up_rpm[r][c] = s.auto_up_rpm[r][c - 1];
            if (s.auto_dn_rpm[r][c] < s.auto_dn_rpm[r][c - 1]) s.auto_dn_rpm[r][c] = s.auto_dn_rpm[r][c - 1];
        }
    }

    // Strict road-speed ordering across gears (1->2 < 2->3 < 3->4 < 4->5)
    for (uint8_t r = 1; r < AUTO_CURVE_COUNT; ++r) {
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            uint16_t min_up = s.auto_up_rpm[r - 1][c] + 150;
            if (s.auto_up_rpm[r][c] < min_up) s.auto_up_rpm[r][c] = min_up;
        }
    }

    // Strict >=22% anti-hunt hysteresis (downshift <= 0.78 * upshift) + overrev ceiling
    for (uint8_t r = 0; r < AUTO_CURVE_COUNT; ++r) {
        uint16_t safe_dn_cap = static_cast<uint16_t>(max_safe_turb / spec.ratio[r]);
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            uint16_t hyst_cap = static_cast<uint16_t>((static_cast<uint32_t>(s.auto_up_rpm[r][c]) * 78U) / 100U);
            uint16_t max_dn = (safe_dn_cap < hyst_cap) ? safe_dn_cap : hyst_cap;
            if (max_dn < 160) max_dn = 160;
            if (r > 0) {
                uint16_t min_dn = s.auto_dn_rpm[r - 1][c] + 90;
                if (min_dn > max_dn) min_dn = max_dn;
                if (s.auto_dn_rpm[r][c] < min_dn) s.auto_dn_rpm[r][c] = min_dn;
            }
            if (s.auto_dn_rpm[r][c] > max_dn) s.auto_dn_rpm[r][c] = max_dn;
        }
        for (uint8_t c = 1; c < TPS_BIN_COUNT; ++c) {
            if (s.auto_dn_rpm[r][c] < s.auto_dn_rpm[r][c - 1]) s.auto_dn_rpm[r][c] = s.auto_dn_rpm[r][c - 1];
        }
    }
}

void Gearbox::applyAutoLearnSample(TcuSettings& s, const AutoLearnEvent& ev) {
    if (!ev.valid || ev.curve_idx >= AUTO_CURVE_COUNT) return;
    float t = clampF(ev.tps_pct, 0.0f, 100.0f);
    float target_rpm = clampF(ev.out_rpm, 180.0f, 6500.0f);

    uint8_t i0 = 0, i1 = 0;
    float frac = 0.0f;
    if (t >= static_cast<float>(TPS_AXIS[TPS_BIN_COUNT - 1])) {
        i0 = i1 = TPS_BIN_COUNT - 1;
    } else {
        for (uint8_t i = 0; i < TPS_BIN_COUNT - 1; ++i) {
            float x0 = static_cast<float>(TPS_AXIS[i]);
            float x1 = static_cast<float>(TPS_AXIS[i + 1]);
            if (t >= x0 && t <= x1) {
                i0 = i;
                i1 = i + 1;
                frac = (x1 > x0) ? ((t - x0) / (x1 - x0)) : 0.0f;
                break;
            }
        }
    }

    // Confidence-weighted EMA: responsive early (0.24), settles smoothly to 0.10 with experience
    float exp_decay = clampF(static_cast<float>(s.auto_learned_cnt) / 40.0f, 0.0f, 1.0f);
    float alpha = 0.24f - 0.14f * exp_decay;

    uint16_t (&row)[TPS_BIN_COUNT] = ev.is_upshift ? s.auto_up_rpm[ev.curve_idx]
                                                   : s.auto_dn_rpm[ev.curve_idx];
    float w0 = (i0 == i1) ? 1.0f : (1.0f - frac);
    float w1 = (i0 == i1) ? 0.0f : frac;

    row[i0] = static_cast<uint16_t>(static_cast<float>(row[i0]) + (alpha * w0) * (target_rpm - static_cast<float>(row[i0])) + 0.5f);
    if (i1 != i0 && w1 > 0.02f) {
        row[i1] = static_cast<uint16_t>(static_cast<float>(row[i1]) + (alpha * w1) * (target_rpm - static_cast<float>(row[i1])) + 0.5f);
    }

    // Bidirectional monotonic propagation anchored at the dominant learned bin
    uint8_t anchor = (w1 > w0) ? i1 : i0;
    for (uint8_t c = anchor + 1; c < TPS_BIN_COUNT; ++c) {
        if (row[c] < row[c - 1]) row[c] = row[c - 1];
    }
    for (int c = static_cast<int>(anchor) - 1; c >= 0; --c) {
        if (row[c] > row[c + 1]) row[c] = row[c + 1];
    }

    if (s.auto_learned_cnt < 65535) s.auto_learned_cnt++;
    enforceAutoMapConstraints(s);
}

uint8_t Gearbox::tempZoneIndex(float atf_c) {
    if (atf_c < 35.0f) return 0; // Cold (<35C)
    if (atf_c < 55.0f) return 1; // Cool (35-55C)
    if (atf_c <= 85.0f) return 2; // Warm reference (55-85C -> master 8x8 maps)
    return 3;                     // Hot (>85C)
}

float Gearbox::interpTempZoneI8(const int8_t z[TEMP_ZONE_COUNT], float atf_c) {
    static constexpr float CENTERS[TEMP_ZONE_COUNT] = { 25.0f, 45.0f, 70.0f, 98.0f };
    if (atf_c <= CENTERS[0]) return static_cast<float>(z[0]);
    if (atf_c >= CENTERS[TEMP_ZONE_COUNT - 1]) return static_cast<float>(z[TEMP_ZONE_COUNT - 1]);
    for (uint8_t i = 0; i < TEMP_ZONE_COUNT - 1; ++i) {
        if (atf_c >= CENTERS[i] && atf_c <= CENTERS[i + 1]) {
            float f = (atf_c - CENTERS[i]) / (CENTERS[i + 1] - CENTERS[i]);
            return static_cast<float>(z[i]) + f * (static_cast<float>(z[i + 1]) - static_cast<float>(z[i]));
        }
    }
    return 0.0f;
}

void Gearbox::applyShiftAdaptSample(TcuSettings& s, const ShiftAdaptEvent& ev) {
    if (!ev.valid || ev.row >= SHIFT_ROW_COUNT || ev.tps_bin >= TPS_BIN_COUNT) return;

    // Zone 2 (Warm 55-85C) updates the master 8x8 SPC & per-shift Fill adaptive maps.
    // Zones 0 (Cold <35C), 1 (Cool 35-55C), and 3 (Hot >85C) update the 4-zone Temperature-Adaptive curves
    // so cold/cool/hot viscosity shifts adapt independently without polluting warm base maps or double-counting!
    if (ev.temp_zone == 2 || ev.temp_zone >= TEMP_ZONE_COUNT) {
        int nv_spc = static_cast<int>(s.spc_adapt[ev.row][ev.tps_bin]) + static_cast<int>(ev.spc_delta);
        if (nv_spc < ADAPT_SPC_MIN_PCT) nv_spc = ADAPT_SPC_MIN_PCT;
        if (nv_spc > ADAPT_SPC_MAX_PCT) nv_spc = ADAPT_SPC_MAX_PCT;
        s.spc_adapt[ev.row][ev.tps_bin] = static_cast<int8_t>(nv_spc);

        int nv_fill = static_cast<int>(s.fill_adapt_ms[ev.row]) + static_cast<int>(ev.fill_delta_ms);
        if (nv_fill < ADAPT_FILL_MIN_MS) nv_fill = ADAPT_FILL_MIN_MS;
        if (nv_fill > ADAPT_FILL_MAX_MS) nv_fill = ADAPT_FILL_MAX_MS;
        s.fill_adapt_ms[ev.row] = static_cast<int8_t>(nv_fill);

        if (s.adapt_count < 65535) s.adapt_count++;
    } else {
        uint8_t z = ev.temp_zone;
        int nv_spc = static_cast<int>(s.temp_spc_adapt[z]) + static_cast<int>(ev.spc_delta);
        if (nv_spc < TEMP_SPC_MIN_PCT) nv_spc = TEMP_SPC_MIN_PCT;
        if (nv_spc > TEMP_SPC_MAX_PCT) nv_spc = TEMP_SPC_MAX_PCT;
        s.temp_spc_adapt[z] = static_cast<int8_t>(nv_spc);

        int nv_fill = static_cast<int>(s.temp_fill_adapt[z]) + static_cast<int>(ev.fill_delta_ms);
        if (nv_fill < TEMP_FILL_MIN_MS) nv_fill = TEMP_FILL_MIN_MS;
        if (nv_fill > TEMP_FILL_MAX_MS) nv_fill = TEMP_FILL_MAX_MS;
        s.temp_fill_adapt[z] = static_cast<int8_t>(nv_fill);

        if (s.temp_adapt_count < 65535) s.temp_adapt_count++;
    }
}

void Gearbox::bakeAdaptivesIntoBase(TcuSettings& s) {
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        int nf = static_cast<int>(s.fill_ms[r]) + static_cast<int>(s.fill_adapt_ms[r]);
        if (nf < 40)  nf = 40;
        if (nf > 500) nf = 500;
        s.fill_ms[r] = static_cast<uint16_t>(nf);
        s.fill_adapt_ms[r] = 0;

        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            int ns = static_cast<int>(s.spc_map[r][c]) + static_cast<int>(s.spc_adapt[r][c]);
            if (ns < 15)  ns = 15;
            if (ns > 100) ns = 100;
            s.spc_map[r][c] = static_cast<uint8_t>(ns);
            s.spc_adapt[r][c] = 0;
        }
    }
    s.adapt_count = 0;
}

void Gearbox::resetAdaptives(TcuSettings& s) {
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        s.fill_adapt_ms[r] = 0;
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            s.spc_adapt[r][c] = 0;
        }
    }
    for (uint8_t z = 0; z < TEMP_ZONE_COUNT; ++z) {
        s.temp_spc_adapt[z]  = 0;
        s.temp_fill_adapt[z] = 0;
    }
    s.adapt_count      = 0;
    s.temp_adapt_count = 0;
}

void Gearbox::applyTccAdaptSample(TcuSettings& s, const TccAdaptEvent& ev) {
    if (!ev.valid || ev.gear_idx >= TCC_GEAR_COUNT || ev.tps_bin >= TPS_BIN_COUNT) return;
    int nv = static_cast<int>(s.tcc_adapt[ev.gear_idx][ev.tps_bin]) + static_cast<int>(ev.duty_delta);
    if (nv < TCC_ADAPT_MIN_PCT) nv = TCC_ADAPT_MIN_PCT;
    if (nv > TCC_ADAPT_MAX_PCT) nv = TCC_ADAPT_MAX_PCT;
    s.tcc_adapt[ev.gear_idx][ev.tps_bin] = static_cast<int8_t>(nv);
    if (s.tcc_adapt_count < 65535) s.tcc_adapt_count++;
}

void Gearbox::bakeTccAdaptIntoBase(TcuSettings& s) {
    for (uint8_t g = 0; g < TCC_GEAR_COUNT; ++g) {
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            int nv = static_cast<int>(s.tcc_map[g][c]) + static_cast<int>(s.tcc_adapt[g][c]);
            if (nv < 0)   nv = 0;
            if (nv > 100) nv = 100;
            s.tcc_map[g][c]   = static_cast<uint8_t>(nv);
            s.tcc_adapt[g][c] = 0;
        }
    }
    s.tcc_adapt_count = 0;
}

void Gearbox::resetTccAdapt(TcuSettings& s) {
    for (uint8_t g = 0; g < TCC_GEAR_COUNT; ++g) {
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            s.tcc_adapt[g][c] = 0;
        }
    }
    s.tcc_adapt_count = 0;
}

void Gearbox::setLearnWizMode(uint8_t mode) {
    if (mode > WIZ_TCC) mode = WIZ_OFF;
    _wiz.mode = mode;
    if (mode == WIZ_TCC) {
        _wiz.tcc_state     = 1; // wait_steady
        _wiz.tcc_bite_pct  = 0;
        _wiz.tcc_base_slip = 0;
        _tcc_wiz_timer_ms  = 0;
        _tcc_wiz_slip_acc  = 0.0f;
        _tcc_wiz_slip_n    = 0;
        _tcc_wiz_drop_ms   = 0;
    } else if (mode == WIZ_OFF) {
        if (_wiz.tcc_state != 4) _wiz.tcc_state = 0;
        _tcc_wiz_timer_ms = 0;
        _tcc_wiz_drop_ms  = 0;
    }
}

void Gearbox::resetLearnWiz() {
    uint8_t cur_mode = _wiz.mode;
    _wiz = {};
    _wiz.mode = cur_mode;
    if (cur_mode == WIZ_TCC) _wiz.tcc_state = 1;
    _tcc_wiz_timer_ms = 0;
    _tcc_wiz_slip_acc = 0.0f;
    _tcc_wiz_slip_n   = 0;
    _tcc_wiz_drop_ms  = 0;
}

uint8_t Gearbox::applyLearnWizToSettings(TcuSettings& s, const LearnWizSnapshot& wiz) {
    uint8_t applied = 0;
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        if (wiz.hits[r] > 0) {
            if (wiz.rec_fill[r] >= 70 && wiz.rec_fill[r] <= 280) {
                s.fill_ms[r]       = wiz.rec_fill[r];
                s.fill_adapt_ms[r] = 0;
            }
            if (wiz.bite_spc[r] >= 55 && wiz.bite_spc[r] <= 85) {
                s.spc_bite_pct[r] = wiz.bite_spc[r];
                // Ensure 0% TPS SPC base cell sits at least at bite_spc + 2% so shifts never stall in deadband
                uint8_t min_base = static_cast<uint8_t>((wiz.bite_spc[r] + 2 > 95) ? 95 : (wiz.bite_spc[r] + 2));
                if (s.spc_map[r][0] < min_base) s.spc_map[r][0] = min_base;
            }
            applied++;
        }
    }
    if (wiz.tcc_bite_pct >= 18 && wiz.tcc_bite_pct <= 50) {
        s.tcc_bite_pct = wiz.tcc_bite_pct;
        // Anchor light-load TCC base map floor gently so engagement starts right at learned kiss point
        uint8_t light_floor = static_cast<uint8_t>(wiz.tcc_bite_pct + 4);
        for (uint8_t g = 0; g < TCC_GEAR_COUNT; ++g) {
            if (s.tcc_map[g][1] > 0 && s.tcc_map[g][1] < light_floor) {
                s.tcc_map[g][1] = light_floor;
            }
        }
        applied++;
    }
    return applied;
}

float Gearbox::coldScale(float atf_c) const {
    if (atf_c >= 40.0f) return 1.0f;
    float cold = clampF((40.0f - atf_c) / 40.0f, 0.0f, 1.0f);
    return 1.0f + 0.5f * cold; // Up to 1.5x duration at <= 0C
}

uint8_t Gearbox::cruiseMpc(const TcuSettings& cfg, uint8_t gear, float tps_pct, float atf_c) const {
    uint8_t g_idx = (gear >= 1 && gear <= GEAR_ROW_COUNT) ? (gear - 1) : 1; // fallback 2nd row
    float mpc = interpRow(cfg.mpc_map[g_idx], tps_pct) +
                static_cast<float>(getProfileTraits(cfg.drive_mode).mpc_offset_pct);
    // Slight cold-fluid cushion below 30C (up to +8% line pressure)
    if (atf_c < 30.0f) {
        mpc += clampF((30.0f - atf_c) / 30.0f, 0.0f, 1.0f) * 8.0f;
    }
    return clampPct(mpc);
}

uint8_t Gearbox::applyGarageRamp(uint32_t now_ms, const TcuSettings& cfg, float tps_pct, float atf_c, uint8_t target_mpc) {
    if (!_garage_ramp_active) return target_mpc;
    uint32_t elapsed = now_ms - _garage_ramp_start_ms;
    // Full-range ATF viscosity compensation for P/N -> D/R garage shifts:
    // - Cold thick oil (<45C): soften MPC by up to -10% (at <=25C) to eliminate cold engagement clunk.
    // - Hot thin oil (>45C): boost MPC by up to +18% (at >=80C) and guarantee >=48% once >=58C
    //   so hot D/R & 1st always load positively on the first try.
    float temp_adj = 0.0f;
    if (atf_c < 45.0f) {
        temp_adj = -clampF((45.0f - atf_c) / 20.0f, 0.0f, 1.0f) * 10.0f;
    } else {
        temp_adj = clampF((atf_c - 45.0f) / 35.0f, 0.0f, 1.0f) * 18.0f;
    }
    float min_hot_floor = (atf_c >= 58.0f) ? 48.0f : 20.0f;
    float start_mpc = clampF(static_cast<float>(cfg.mpc_pn_pct) + temp_adj, min_hot_floor, static_cast<float>(target_mpc));
    // Immediately cancel soft ramp if driver stabs throttle (>25% TPS) or timer completes
    if (elapsed >= GARAGE_RAMP_MS || tps_pct > 25.0f || start_mpc >= static_cast<float>(target_mpc)) {
        _garage_ramp_active = false;
        return target_mpc;
    }
    if (elapsed <= GARAGE_HOLD_MS) {
        return clampPct(start_mpc);
    }
    float frac = static_cast<float>(elapsed - GARAGE_HOLD_MS) / static_cast<float>(GARAGE_RAMP_MS - GARAGE_HOLD_MS);
    float mpc = start_mpc + frac * (static_cast<float>(target_mpc) - start_mpc);
    return clampPct(mpc);
}

float Gearbox::shiftTargetSpc(const TcuSettings& cfg, uint8_t row, float tps_pct, float atf_c) const {
    if (row >= SHIFT_ROW_COUNT) return 60.0f;
    float base = interpRow(cfg.spc_map[row], tps_pct) +
                 static_cast<float>(cfg.firmness_trim) +
                 static_cast<float>(getProfileTraits(cfg.drive_mode).spc_offset_pct) +
                 interpRowI8(cfg.spc_adapt[row], tps_pct) +
                 interpTempZoneI8(cfg.temp_spc_adapt, atf_c);
    return clampF(base, 15.0f, 100.0f);
}

bool Gearbox::checkDownshiftSafe(const TcuSettings& cfg,
                                 const SpeedReadings& speeds,
                                 uint8_t target_gear) const {
    if (_gear < 2 || target_gear < 1 || target_gear >= _gear) return false;
    const TransSpec& spec = getTransSpec(cfg.trans_variant);
    float r_cur  = spec.ratio[_gear - 1];
    float r_targ = spec.ratio[target_gear - 1];

    // Check BOTH output-based and turbine-based predictions so a dead output sensor
    // cannot defeat the money-shift guard.
    float pred_from_out  = speeds.output_rpm * r_targ;
    float pred_from_turb = (r_cur > 0.1f) ? (speeds.turbine_rpm * (r_targ / r_cur)) : 0.0f;
    float predicted_rpm  = (pred_from_out > pred_from_turb) ? pred_from_out : pred_from_turb;

    float max_allowed = static_cast<float>(cfg.downshift_max_rpm);
    // Extra safety margin on 2->1 when external VSS is absent so unmeasured road speed cannot overrev 1st
    if (_using_virt_vss && target_gear == 1 && max_allowed > 1200.0f) {
        max_allowed -= 600.0f;
    }
    return predicted_rpm <= max_allowed;
}

uint8_t Gearbox::matchForwardGear(const TcuSettings& cfg,
                                  const SpeedReadings& speeds,
                                  float live_ratio) const {
    if (speeds.output_rpm < ROLLING_MIN_OUT_RPM || speeds.n2_rpm < 50.0f || live_ratio <= 0.5f) {
        return 0;
    }
    const TransSpec& spec = getTransSpec(cfg.trans_variant);
    uint8_t best_gear = 0;
    float best_err = 0.10f;

    for (uint8_t g = 1; g <= 5; ++g) {
        bool n3_ok = (g == 1 || g == 5)
            ? (speeds.n3_rpm < 120.0f)
            : (fabsf(speeds.n2_rpm - speeds.n3_rpm) <= 200.0f);
        if (!n3_ok) continue;

        float err = fabsf(live_ratio - spec.ratio[g - 1]);
        if (err < best_err) {
            best_err = err;
            best_gear = g;
        }
    }
    return best_gear;
}

uint8_t Gearbox::pickRollingCatchGear(const TcuSettings& cfg, float output_rpm) const {
    if (output_rpm < STANDSTILL_MAX_OUT_RPM) return 2;
    const TransSpec& spec = getTransSpec(cfg.trans_variant);
    float max_safe = static_cast<float>(cfg.downshift_max_rpm);
    float target_rpm = (ROLLING_CATCH_TARGET_RPM < max_safe) ? ROLLING_CATCH_TARGET_RPM : max_safe;

    for (uint8_t g = 2; g <= 5; ++g) {
        if ((output_rpm * spec.ratio[g - 1]) <= target_rpm) {
            return g;
        }
    }
    return 5;
}

void Gearbox::startShift(uint32_t now_ms, uint8_t target_gear, const InputReadings& inputs, float entry_turb_rpm) {
    uint8_t sol = routingSolenoid(_gear, target_gear);
    uint8_t row = shiftRowIndex(_gear, target_gear);
    if (sol == SOL_NONE || row == SR_NONE) return;

    _from_gear             = _gear;
    _target_gear           = target_gear;
    _shift_sol             = sol;
    _shift_row             = row;
    _stage                 = STAGE_BLEED;
    _shift_start_ms        = now_ms;
    _stage_start_ms        = now_ms;
    _sync_since_ms         = 0;
    _shift_progress        = 0;
    _shift_tps             = inputs.tps_valid ? inputs.tps_pct : _eff_tps_pct;
    _shift_atf             = inputs.atf_temp_c;
    _peak_flare            = 0.0f;
    _redline_since_ms      = 0;
    _shift_entry_turb_rpm  = entry_turb_rpm;
    _was_catch_shift       = (_catch_target_gear > 0);
    _bind_detected         = false;
    _early_flare_detected  = false;
    _mech_transfer_ms      = 0;
    _peak_turb_rate_s      = 0.0f;
    _prev_ov_turb_rpm      = entry_turb_rpm;
    _prev_ov_sample_ms     = now_ms;
    _bite_detected         = false;
    _bite_spc_pct          = 0;
    _bite_delay_ms         = 0;
    _tcc_relock_armed      = false;
    _tcc_relock_boost_until_ms = 0;
    if (target_gear > _gear) {
        _shift_class = (_shift_tps >= 12.0f) ? SC_PWR_ON_UP : SC_PWR_OFF_UP;
    } else {
        _shift_class = (_shift_tps >= 15.0f) ? SC_PWR_ON_DN : SC_PWR_OFF_DN;
    }
    _ov_cl_trim            = 0.0f;
    _ov_cl_active          = false;
    _ov_soft_land_active   = false;
    _ov_end_mpc            = 100.0f;
    _prev_ov_rate_s        = 0.0f;
    _has_ov_rate           = false;
    _peak_lockup_jerk      = 0.0f;
    _shift_energy_acc      = 0.0f;

    // Immediately drop TCC on shift initiation (preserve Glaze-Guard cooldown timer across shifts)
    _tcc_cmd = 0.0f;
    _tcc_engaged = false;
    _tcc_state = TCC_REG_OFF;
    _tcc_pi_i = 0.0f;
    _tcc_pi_trim = 0;
    _tcc_engaged_ms = 0;
    _tcc_learn_dwell_ms = 0;
    _tcc_over_slip_ms = 0;
}

void Gearbox::updateRollingIdentity(uint32_t now_ms,
                                    const TcuSettings& cfg,
                                    const SpeedReadings& speeds,
                                    float live_ratio) {
    if (speeds.output_rpm < ROLLING_MIN_OUT_RPM) {
        _rev_since_ms = 0;
        _fwd_cand_gear = 0;
        _fwd_cand_since_ms = 0;
        return;
    }

    // 1. Reverse signature: N2 == 0 while N3 spins
    if (speeds.n2_rpm < 30.0f && speeds.n3_rpm >= 50.0f) {
        _fwd_cand_gear = 0;
        _fwd_cand_since_ms = 0;
        if (_rev_since_ms == 0) {
            _rev_since_ms = now_ms;
        } else if ((now_ms - _rev_since_ms) >= REV_CONFIRM_MS) {
            _range = RANGE_REVERSE;
            _gear = 0;
            _gear_confirmed = false;
            _catch_target_gear = 0;
            _tcc_cmd = 0.0f;
            _tcc_engaged = false;
        }
        return;
    }
    _rev_since_ms = 0;

    // 2. Forward gear confirmation & self-sync from live ratio + N3 pattern
    uint8_t best_gear = matchForwardGear(cfg, speeds, live_ratio);
    if (best_gear != 0) {
        if (best_gear != _fwd_cand_gear) {
            _fwd_cand_gear = best_gear;
            _fwd_cand_since_ms = now_ms;
        } else if ((now_ms - _fwd_cand_since_ms) >= FWD_CONFIRM_MS) {
            _range = RANGE_DRIVE;
            _gear = best_gear;
            _gear_confirmed = true;
        }
    } else {
        _fwd_cand_gear = 0;
        _fwd_cand_since_ms = 0;
    }
}

void Gearbox::updateTcc(uint32_t now_ms,
                        uint32_t dt_ms,
                        const TcuSettings& cfg,
                        const SpeedReadings& sp,
                        float eff_out_rpm,
                        const InputReadings& inputs,
                        TccAdaptEvent* out_tcc_adapt) {
    const ProfileTraits pt = getProfileTraits(cfg.drive_mode);
    uint8_t min_g = (pt.agility_tcc_g2 && cfg.tcc_min_gear > 2) ? 2 : cfg.tcc_min_gear;
    float eff_tps = inputs.tps_valid ? inputs.tps_pct : _eff_tps_pct;
    bool in_glaze_cooldown = ((int32_t)(_tcc_cooldown_until_ms - now_ms) > 0);

    // Always compute live target slip for telemetry clarity
    float targ_slip = interpRowU16(cfg.tcc_slip_target, eff_tps);
    if (inputs.atf_valid && inputs.atf_temp_c >= 112.0f && eff_tps <= 55.0f) {
        // Hot-ATF Cooling Strategy: tighten cruise micro-slip by 40% to cut converter heat generation
        targ_slip = clampF(targ_slip * 0.60f, 14.0f, 400.0f);
    }
    _tcc_target_slip = static_cast<uint16_t>(targ_slip + 0.5f);

    // --- Guided TCC Kiss-Point Sweep Wizard (WIZ_TCC) ---
    if (_wiz.mode == WIZ_TCC) {
        float dt_s = static_cast<float>(dt_ms) / 1000.0f;
        bool eng_ok = (sp.engine_rpm >= 350.0f && sp.turbine_rpm >= 250.0f);
        bool steady_cruise = eng_ok && _range == RANGE_DRIVE && _stage == STAGE_IDLE &&
                             !_launch_pulse_active && _gear >= 3 && !in_glaze_cooldown &&
                             (!inputs.atf_valid || inputs.atf_temp_c >= 50.0f) &&
                             fabsf(_tps_rate_last_s) <= 25.0f;
        if (!steady_cruise) {
            _tcc_cmd = 0.0f;
            _tcc_engaged = false;
            _tcc_state = in_glaze_cooldown ? TCC_REG_GLAZE_GUARD : TCC_REG_OFF;
            _wiz.tcc_state = 1;
            _tcc_wiz_timer_ms = 0;
            _tcc_wiz_slip_acc = 0.0f;
            _tcc_wiz_slip_n   = 0;
            _tcc_wiz_drop_ms  = 0;
            return;
        }
        float conv_slip = sp.engine_rpm - sp.turbine_rpm;
        if (_wiz.tcc_state <= 1) {
            // Wait 200 ms steady before sampling open-converter slip
            _tcc_cmd = 0.0f;
            _tcc_state = TCC_REG_OFF;
            _tcc_wiz_timer_ms += dt_ms;
            if (_tcc_wiz_timer_ms >= 200) {
                _wiz.tcc_state    = 2;
                _tcc_wiz_timer_ms = 0;
                _tcc_wiz_slip_acc = 0.0f;
                _tcc_wiz_slip_n   = 0;
            }
            return;
        } else if (_wiz.tcc_state == 2) {
            // Measure open-converter baseline slip over 500 ms with TCC = 0%
            _tcc_cmd = 0.0f;
            _tcc_state = TCC_REG_OFF;
            _tcc_wiz_timer_ms += dt_ms;
            _tcc_wiz_slip_acc += conv_slip;
            _tcc_wiz_slip_n++;
            if (_tcc_wiz_timer_ms >= 500 && _tcc_wiz_slip_n > 0) {
                float avg_slip = _tcc_wiz_slip_acc / static_cast<float>(_tcc_wiz_slip_n);
                if (avg_slip >= 60.0f) {
                    _wiz.tcc_base_slip = static_cast<uint16_t>(avg_slip + 0.5f);
                    _wiz.tcc_state     = 3; // Sweeping
                    _tcc_cmd           = 15.0f;
                    _tcc_wiz_drop_ms   = 0;
                } else {
                    // Not enough open slip (coasting) -> keep waiting
                    _tcc_wiz_timer_ms = 0;
                    _tcc_wiz_slip_acc = 0.0f;
                    _tcc_wiz_slip_n   = 0;
                }
            }
            return;
        } else if (_wiz.tcc_state == 3) {
            // Sweep TCC duty smoothly 15% -> 65% at +8%/s until slip drops >= 28 RPM for 80 ms
            _tcc_state = TCC_REG_CLOSED_SLIP;
            _tcc_cmd += 8.0f * dt_s;
            if (conv_slip <= (static_cast<float>(_wiz.tcc_base_slip) - 28.0f)) {
                _tcc_wiz_drop_ms += dt_ms;
                if (_tcc_wiz_drop_ms >= 80) {
                    _wiz.tcc_bite_pct = clampPct(clampF(_tcc_cmd, 18.0f, 50.0f));
                    _wiz.tcc_state    = 4; // Locked!
                    _wiz.mode         = WIZ_OFF;
                    _tcc_engaged      = true;
                    _tcc_engaged_ms   = 0;
                    return;
                }
            } else {
                _tcc_wiz_drop_ms = 0;
            }
            if (_tcc_cmd >= 65.0f) {
                // Failed to detect slip drop -> abort safely
                _tcc_cmd       = 0.0f;
                _wiz.tcc_state = 0;
                _wiz.mode      = WIZ_OFF;
            }
            return;
        }
    }

    if (!cfg.tcc_enable || _range != RANGE_DRIVE || _stage != STAGE_IDLE ||
        _launch_pulse_active || _gear < min_g) {
        _tcc_cmd = 0.0f;
        _tcc_engaged = false;
        _tcc_state = in_glaze_cooldown ? TCC_REG_GLAZE_GUARD : TCC_REG_OFF;
        _tcc_pi_i = 0.0f;
        _tcc_pi_trim = 0;
        _tcc_engaged_ms = 0;
        _tcc_learn_dwell_ms = 0;
        _tcc_over_slip_ms = 0;
        return;
    }

    float dt_s = static_cast<float>(dt_ms) / 1000.0f;
    float min_out = static_cast<float>(cfg.tcc_min_out_rpm) * (cfg.drive_mode == PROFILE_COMFORT ? 0.90f : 1.0f);

    if (in_glaze_cooldown) {
        _tcc_engaged = false;
    } else if (!_tcc_engaged) {
        bool can_lock =
            (eff_out_rpm >= min_out) &&
            (eff_tps >= static_cast<float>(cfg.tcc_min_tps)) &&
            (eff_tps <= static_cast<float>(cfg.tcc_max_tps)) &&
            (inputs.atf_temp_c >= static_cast<float>(cfg.tcc_min_temp_c));
        if (can_lock) {
            _tcc_engaged = true;
            _tcc_engaged_ms = 0;
            _tcc_pi_i = 0.0f;
            _tcc_learn_dwell_ms = 0;
            _tcc_over_slip_ms = 0;
        }
    } else {
        float rel_rpm  = (min_out > 100.0f)          ? (min_out - 100.0f)                            : 0.0f;
        float rel_tmin = (cfg.tcc_min_tps > 2)       ? static_cast<float>(cfg.tcc_min_tps - 2)       : 0.0f;
        float rel_tmax = static_cast<float>(cfg.tcc_max_tps + 3);
        float rel_temp = static_cast<float>(cfg.tcc_min_temp_c - 3);

        bool must_unlock =
            (eff_out_rpm < rel_rpm) ||
            (eff_tps < rel_tmin) ||
            (eff_tps > rel_tmax) ||
            (inputs.atf_temp_c < rel_temp);
        if (must_unlock) _tcc_engaged = false;
    }

    if (!_tcc_engaged) {
        _tcc_state = in_glaze_cooldown ? TCC_REG_GLAZE_GUARD : TCC_REG_OFF;
        _tcc_pi_i = 0.0f;
        _tcc_pi_trim = 0;
        _tcc_engaged_ms = 0;
        _tcc_learn_dwell_ms = 0;
        _tcc_over_slip_ms = 0;
        _tcc_cmd -= 250.0f * dt_s;
        if (_tcc_cmd < 0.0f) _tcc_cmd = 0.0f;
        return;
    }

    _tcc_engaged_ms += dt_ms;
    uint8_t g_idx = (_gear >= 2 && _gear <= 5) ? (_gear - 2) : 0;
    float base_cell = interpRow(cfg.tcc_map[g_idx], eff_tps);
    float adapt_cell = interpRowI8(cfg.tcc_adapt[g_idx], eff_tps);
    float max_duty = static_cast<float>(cfg.tcc_max_pct);
    float ff_duty = (base_cell < 2.0f) ? 0.0f : clampF(base_cell + adapt_cell, 8.0f, max_duty);

    float target_duty = ff_duty;
    bool eng_alive = (sp.engine_rpm >= 350.0f && sp.turbine_rpm >= 250.0f);

    if (!eng_alive || ff_duty <= 0.5f) {
        // Never-Strand Open-Loop Map Mode (Engine RPM tach unconnected):
        // smoothly follows 4x8 base + learned duty map, tapering down at high load.
        _tcc_state = (ff_duty <= 0.5f) ? TCC_REG_OFF : TCC_REG_OPEN_LOOP;
        _tcc_pi_i = 0.0f;
        _tcc_pi_trim = 0;
        _tcc_learn_dwell_ms = 0;
        _tcc_over_slip_ms = 0;
    } else {
        // Closed-Loop Micro-Slip Regulation + Engine-Torque Learning
        _tcc_state = TCC_REG_CLOSED_SLIP;
        float conv_slip = sp.engine_rpm - sp.turbine_rpm;
        float err = conv_slip - targ_slip;

        float p_term = clampF(err * 0.12f, -10.0f, 14.0f);
        if (_tcc_engaged_ms >= 250) {
            _tcc_pi_i = clampF(_tcc_pi_i + err * 0.25f * dt_s, -15.0f, 28.0f);
        }
        float pi_tot = clampF(p_term + _tcc_pi_i, -15.0f, 30.0f);
        _tcc_pi_trim = static_cast<int8_t>(pi_tot >= 0.0f ? (pi_tot + 0.5f) : (pi_tot - 0.5f));
        target_duty = clampF(ff_duty + pi_tot, 5.0f, max_duty);

        // 2.0s Glaze-Guard: if clamped (>=35% duty) yet slipping > (target + 180 RPM), release for 5s cooldown
        if (_tcc_cmd >= 35.0f && conv_slip > (targ_slip + 180.0f)) {
            _tcc_over_slip_ms += dt_ms;
            if (_tcc_over_slip_ms >= 2000) {
                _tcc_cooldown_until_ms = now_ms + 5000;
                _tcc_engaged = false;
                _tcc_state = TCC_REG_GLAZE_GUARD;
                _tcc_cmd = 0.0f;
                _tcc_pi_i = 0.0f;
                _tcc_pi_trim = 0;
                _tcc_over_slip_ms = 0;
                return;
            }
        } else {
            _tcc_over_slip_ms = 0;
        }

        // Steady-State Engine-Torque Learning: transfer persistent PI effort into tcc_adapt[gear][tps]
        bool learn_gate = cfg.tcc_learn_en &&
                          inputs.atf_valid && inputs.atf_temp_c >= 60.0f && inputs.atf_temp_c <= 108.0f &&
                          _gear >= 2 && _gear <= 5 &&
                          conv_slip > -15.0f && _tcc_over_slip_ms == 0 &&
                          fabsf(_tps_rate_last_s) <= 18.0f;
        if (learn_gate && fabsf(_tcc_pi_i) >= 2.5f) {
            _tcc_learn_dwell_ms += dt_ms;
            if (_tcc_learn_dwell_ms >= 800) {
                int8_t step = (_tcc_pi_i > 0.0f) ? 1 : -1;
                if (out_tcc_adapt) {
                    *out_tcc_adapt = { true, g_idx, nearestTpsBin(eff_tps), step };
                }
                _tcc_pi_i -= static_cast<float>(step);
                _tcc_learn_dwell_ms = 0;
            }
        } else {
            _tcc_learn_dwell_ms = 0;
        }
    }

    // Profile-Aware Fast Post-Shift TCC Re-Lock:
    // - Comfort (C): OFF (always smooth 0.75x ramp from 0% -> zero double-bump!)
    // - Standard (S): gentler pre-jump (bite - 8%) + 1.35x ramp (no float, no second bump)
    // - Agility (A) & Manual (M): full crisp pre-jump (bite - 4%) + 2.0x ramp
    if (cfg.tcc_fast_relock_en && cfg.drive_mode != PROFILE_COMFORT && _tcc_relock_armed &&
        (int32_t)(_tcc_relock_until_ms - now_ms) > 0 && target_duty > 10.0f) {
        bool gear_locked = (_gear == 5) ||
                           (sp.n2_rpm >= 200.0f && fabsf(sp.n2_rpm - sp.n3_rpm) <= 80.0f);
        if (gear_locked) {
            float margin   = (cfg.drive_mode == PROFILE_STANDARD) ? 8.0f : 4.0f;
            float pre_jump = clampF(static_cast<float>(cfg.tcc_bite_pct) - margin, 10.0f, target_duty * 0.80f);
            if (_tcc_cmd < pre_jump) {
                _tcc_cmd = pre_jump;
            }
            _tcc_relock_armed          = false;
            _tcc_relock_boost_until_ms = now_ms + 400;
        }
    }

    float boost_factor = (cfg.drive_mode == PROFILE_STANDARD) ? 1.35f : 2.0f;
    float relock_mult  = ((int32_t)(_tcc_relock_boost_until_ms - now_ms) > 0) ? boost_factor : 1.0f;
    float up_rate = static_cast<float>(cfg.tcc_ramp_pct_s) * pt.tcc_ramp_scale * relock_mult * dt_s;
    float dn_rate = 150.0f * dt_s; // Smoothly & quickly yields more slip as load rises
    if (_tcc_cmd < target_duty) {
        _tcc_cmd += up_rate;
        if (_tcc_cmd > target_duty) _tcc_cmd = target_duty;
    } else if (_tcc_cmd > target_duty) {
        _tcc_cmd -= dn_rate;
        if (_tcc_cmd < target_duty) _tcc_cmd = target_duty;
    }
    if (_tcc_cmd >= target_duty - 1.0f) {
        _tcc_relock_boost_until_ms = 0;
    }
}

void Gearbox::updateKinematicsAndIntent(uint32_t now_ms,
                                        const TcuSettings& cfg,
                                        const SpeedReadings& sp,
                                        const InputReadings& inputs) {
    const TransSpec& spec = getTransSpec(cfg.trans_variant);
    bool vss_alive = cfg.out_speed_en && (sp.output_rpm >= 50.0f);
    _n2_dropout_guard = false;

    float raw_out = 0.0f;
    if (vss_alive) {
        _using_virt_vss = false;
        raw_out = sp.output_rpm;
    } else {
        // Never-Strand Virtual Output Speed from internal N2/N3 planetary kinematics
        _using_virt_vss = true;
        if (_range == RANGE_DRIVE && _gear >= 1 && _gear <= 5) {
            if (_gear >= 2 && _gear <= 4 && sp.n2_rpm < 40.0f && sp.n3_rpm > 250.0f) {
                // Single-sensor N2 fault while rolling in 2nd/3rd/4th: N3 == turbine_rpm!
                _n2_dropout_guard = true;
                raw_out = sp.n3_rpm / spec.ratio[_gear - 1];
            } else if (_stage == STAGE_IDLE && !_launch_pulse_active) {
                raw_out = sp.turbine_rpm / spec.ratio[_gear - 1];
            } else {
                // Hold last road speed steady across open-loop clutch overlap
                raw_out = _eff_out_rpm;
            }
        } else {
            raw_out = 0.0f;
        }
    }
    _eff_out_rpm = raw_out;

    uint32_t dt_kin = _has_kin_ms ? (now_ms - _last_kin_ms) : 20;
    if (_has_kin_ms && dt_kin < 20) {
        if (inputs.tps_valid) _eff_tps_pct = inputs.tps_pct;
        return;
    }
    if (dt_kin > 250) dt_kin = 250;
    bool first_kin = !_has_kin_ms;
    _last_kin_ms = now_ms;
    _has_kin_ms = true;

    float dt_s = static_cast<float>(dt_kin) / 1000.0f;
    float out_accel_s = first_kin ? 0.0f : ((raw_out - _prev_eff_out_rpm) / dt_s);
    if (!first_kin && _prev_eff_out_rpm > 350.0f && out_accel_s < LOCKUP_DECEL_GUARD_RPM_S) {
        // Sudden wheel-lockup or VSS wire-drop guard: block auto-downshifts for 900 ms
        _auto_inhibit_dn_until_ms = now_ms + 900;
    }
    _prev_eff_out_rpm = raw_out;
    _out_accel_filt += 0.28f * (out_accel_s - _out_accel_filt);

    if (inputs.tps_valid) {
        _using_accel_load = false;
        float tps_rate_s = first_kin ? 0.0f : ((inputs.tps_pct - _prev_tps_pct) / dt_s);
        _tps_rate_last_s = tps_rate_s;
        _prev_tps_pct = inputs.tps_pct;
        _eff_tps_pct  = inputs.tps_pct;
        // Slow Auto-Schedule TPS filter (tau ~300 ms, faster above 65% for crisp WOT kickdown)
        // + 250 ms lagged baseline for fuzzy delta-TPS intent detection.
        if (first_kin) {
            _auto_tps_filt = _eff_tps_pct;
            _tps_hist_250  = _eff_tps_pct;
        } else {
            float tau_a = (_eff_tps_pct >= 65.0f) ? 0.12f : 0.30f;
            float a_a   = clampF(dt_s / tau_a, 0.0f, 1.0f);
            _auto_tps_filt += a_a * (_eff_tps_pct - _auto_tps_filt);
            float a_h   = clampF(dt_s / 0.25f, 0.0f, 1.0f);
            _tps_hist_250  += a_h * (_eff_tps_pct - _tps_hist_250);
        }

        // Fast-Off Corner / Braking Hold: profile-scaled lift sensitivity & hold duration
        const ProfileTraits pt = getProfileTraits(cfg.drive_mode);
        if (!first_kin && tps_rate_s < pt.corner_lift_rate_s && raw_out > 420.0f) {
            _corner_hold_until_ms = now_ms + pt.corner_hold_ms;
        } else if (inputs.tps_pct > 45.0f && tps_rate_s > 20.0f) {
            _corner_hold_until_ms = 0;
        }

        float ped_sp = clampF((tps_rate_s - 45.0f) / 180.0f, 0.0f, 1.0f);
        float rpm_sp = clampF((sp.turbine_rpm - 3600.0f) / 2000.0f, 0.0f, 1.0f);
        float inst_sp = (ped_sp > rpm_sp) ? ped_sp : rpm_sp;
        if (inst_sp > _dyn_sport) _dyn_sport += 0.35f * (inst_sp - _dyn_sport);
        else                      _dyn_sport *= 0.985f;

        // Fuzzy Grade / Road-Load Membership (moderate TPS with flat/falling speed => climbing hill)
        if (raw_out >= 300.0f && _auto_tps_filt >= 20.0f && _auto_tps_filt <= 60.0f) {
            float exp_acc = (_auto_tps_filt - 15.0f) * 2.8f;
            float grade_in = clampF((exp_acc - _out_accel_filt - 25.0f) / 60.0f, 0.0f, 1.0f);
            _fuzzy_grade += 0.08f * (grade_in - _fuzzy_grade);
        } else {
            _fuzzy_grade *= 0.94f;
        }
    } else {
        // Never-Strand Load Fallback (TPS unplugged): infer safe 0..45% load from vehicle acceleration
        _using_accel_load = true;
        float synth_tps = 12.0f;
        if (_out_accel_filt <= -45.0f) {
            synth_tps = 0.0f;
        } else if (_out_accel_filt > 40.0f) {
            synth_tps = 12.0f + clampF((_out_accel_filt - 40.0f) / 320.0f, 0.0f, 1.0f) * 33.0f;
        }
        _eff_tps_pct += 0.25f * (synth_tps - _eff_tps_pct);
        _auto_tps_filt = _eff_tps_pct;
        _tps_hist_250  = _eff_tps_pct;
        _tps_rate_last_s = 0.0f;
        _dyn_sport *= 0.98f;
    }
}

SolenoidCommand Gearbox::update(uint32_t now_ms,
                                const TcuSettings& cfg,
                                const SpeedReadings& speeds,
                                const InputReadings& inputs,
                                const BenchCommand& bench,
                                TcuTelemetry& out_telem,
                                AutoLearnEvent* out_learn,
                                ShiftAdaptEvent* out_adapt,
                                TccAdaptEvent* out_tcc_adapt) {
    if (out_learn) *out_learn = {};
    if (out_adapt) *out_adapt = {};
    if (out_tcc_adapt) *out_tcc_adapt = {};
    uint32_t dt_ms = _has_last_ms ? (now_ms - _last_update_ms) : 1;
    if (dt_ms > 100) dt_ms = 100;
    _last_update_ms = now_ms;
    _has_last_ms = true;

    SpeedReadings sp = speeds;
    if (!cfg.out_speed_en) {
        sp.output_rpm = 0.0f;
    }

    const TransSpec& spec = getTransSpec(cfg.trans_variant);
    float live_ratio = (sp.output_rpm >= ROLLING_MIN_OUT_RPM && sp.n2_rpm > 20.0f)
                           ? (sp.turbine_rpm / sp.output_rpm)
                           : 0.0f;

    SolenoidCommand cmd = {100, 100, 0, SOL_NONE};
    bool bench_allowed = bench.active &&
                         sp.engine_rpm < 50.0f &&
                         sp.output_rpm < 50.0f &&
                         _stage == STAGE_IDLE;

    if (!bench_allowed) {
        _bench_sol_id = SOL_NONE;
        _bench_sol_timed_out = false;
    }

    updateKinematicsAndIntent(now_ms, cfg, sp, inputs);

    // Hold-UP-Paddle (1.2 s) in Auto Mode immediately cancels manual override and resumes Auto
    if (inputs.up_raw) {
        if (_up_hold_start_ms == 0) {
            _up_hold_start_ms = now_ms;
            _up_hold_consumed = false;
        } else if (!_up_hold_consumed && (now_ms - _up_hold_start_ms) >= UP_HOLD_RESUME_AUTO_MS) {
            _up_hold_consumed = true;
            _auto_override_active = false;
        }
    } else {
        _up_hold_start_ms = 0;
        _up_hold_consumed = false;
    }
    const ProfileTraits prof = getProfileTraits(cfg.drive_mode);
    if (!prof.is_auto) {
        _auto_override_active = false;
    }

    // ------------------------------------------------------------------------
    // 1. Standstill Bench Override (3 s hard cutoff on on/off shift coils)
    // ------------------------------------------------------------------------
    if (bench_allowed) {
        _launch_pulse_active = false;
        _catch_target_gear = 0;
        cmd.mpc_pct    = bench.mpc_pct;
        cmd.spc_pct    = bench.spc_pct;
        cmd.tcc_pct    = bench.tcc_pct;

        if (bench.sol_id == SOL_NONE) {
            _bench_sol_id = SOL_NONE;
            _bench_sol_timed_out = false;
            cmd.active_sol = SOL_NONE;
        } else {
            if (bench.sol_id != _bench_sol_id) {
                _bench_sol_id = bench.sol_id;
                _bench_sol_start_ms = now_ms;
                _bench_sol_timed_out = false;
            } else if ((now_ms - _bench_sol_start_ms) >= BENCH_SOL_MAX_MS) {
                _bench_sol_timed_out = true;
            }
            cmd.active_sol = _bench_sol_timed_out ? static_cast<uint8_t>(SOL_NONE) : _bench_sol_id;
        }
    }
    // ------------------------------------------------------------------------
    // 2. Park / Neutral (ATF circuit open > 3.0V)
    // ------------------------------------------------------------------------
    else if (inputs.atf_open_pn) {
        if (_range == RANGE_DRIVE) {
            // Remember pre-Neutral gear and turbine speed for no-VSS rolling D->N->D catch
            _pre_pn_gear = (_stage != STAGE_IDLE && _target_gear >= 1 && _target_gear <= 5) ? _target_gear : _gear;
            _pre_pn_turbine_rpm = sp.turbine_rpm;
            _pn_enter_ms = now_ms;
        }
        _range = RANGE_PN;
        _gear = 0;
        _target_gear = 0;
        _gear_confirmed = false;
        _stage = STAGE_IDLE;
        _shift_sol = SOL_NONE;
        _shift_row = SR_NONE;
        _shift_progress = 0;
        _launch_pulse_active = false;
        _garage_ramp_active = false;
        _catch_target_gear = 0;
        _auto_override_active = false;
        _corner_hold_until_ms = 0;
        _parity_bad_ms = 0;
        _parity_hold_until_ms = 0;
        _last_auto_dir = 0;
        _pend_learn = {};
        _rev_since_ms = 0;
        _fwd_cand_gear = 0;
        _fwd_cand_since_ms = 0;
        _redline_since_ms = 0;
        _tcc_cmd = 0.0f;
        _tcc_engaged = false;
        _tcc_state = TCC_REG_OFF;
        _tcc_pi_i = 0.0f;
        _tcc_pi_trim = 0;
        _tcc_engaged_ms = 0;
        _tcc_learn_dwell_ms = 0;
        _tcc_over_slip_ms = 0;

        // Key-ON Engine-OFF (KOEO) Zero-Stress Solenoid Standby:
        // In P/N with engine & shafts stopped, command MPC=100% & SPC=100% (= 0% PWM on inverted coils)
        // so all 6 solenoids stay completely silent, cool, and unpowered until engine starts.
        bool spinning = (sp.engine_rpm >= 150.0f) || (sp.n2_rpm >= 50.0f) ||
                        (sp.n3_rpm >= 50.0f) || (sp.output_rpm >= 50.0f);
        if (spinning) {
            _pn_boot_silent = false;
            _pn_zero_rpm_ms = 0;
            cmd.mpc_pct     = cfg.mpc_pn_pct;
            cmd.spc_pct     = cfg.spc_pn_pct;
        } else {
            if (_pn_zero_rpm_ms < 2000) _pn_zero_rpm_ms += dt_ms;
            if (_pn_boot_silent || _pn_zero_rpm_ms >= 1000) {
                cmd.mpc_pct = 100; // 0% PWM (inverted MPC coil OFF)
                cmd.spc_pct = 100; // 0% PWM (inverted SPC coil OFF)
            } else {
                cmd.mpc_pct = cfg.mpc_pn_pct;
                cmd.spc_pct = cfg.spc_pn_pct;
            }
        }
        cmd.tcc_pct    = 0;
        cmd.active_sol = SOL_NONE;
        _mpc_filt_init = false;
    }
    // ------------------------------------------------------------------------
    // 3. Engaged Range (Drive or Reverse)
    // ------------------------------------------------------------------------
    else {
        if (_range == RANGE_PN) {
            _range = RANGE_DRIVE;
            _gear_confirmed = false;
            _rev_since_ms = 0;
            _fwd_cand_gear = 0;
            _fwd_cand_since_ms = 0;
            _catch_target_gear = 0;

            if (sp.output_rpm >= STANDSTILL_MAX_OUT_RPM) {
                // Rolling entry with output speed sensor: NEVER fire 1st-gear Y3 launch pulse.
                _launch_pulse_active = false;
                if (matchForwardGear(cfg, sp, live_ratio) != 0) {
                    // Gearbox already locked in a forward gear (e.g. mid-drive TCU reboot):
                    // let updateRollingIdentity() sync to the true gear without forcing shifts.
                    _gear = 0;
                    _garage_ramp_active = false;
                } else {
                    // Genuine rolling N -> D: 722.6 hydraulic rest is 2nd; soft-ramp and auto-catch
                    // up to the speed-appropriate cruise gear (2..5).
                    uint8_t cg = pickRollingCatchGear(cfg, sp.output_rpm);
                    _gear = 2;
                    _garage_ramp_active = true;
                    _garage_ramp_start_ms = now_ms;
                    _catch_target_gear = (cg > 2) ? cg : 0;
                }
            } else if (!cfg.out_speed_en &&
                       _pre_pn_gear >= 2 &&
                       _pre_pn_turbine_rpm >= NO_VSS_ROLLING_TURBINE_RPM &&
                       (now_ms - _pn_enter_ms) <= NO_VSS_MAX_COAST_MS) {
                // Rolling D -> N -> D without external output speed sensor:
                // NEVER fire 1st-gear Y3 launch pulse; engage softly in hydraulic-default 2nd
                // and step back up toward the pre-Neutral gear.
                uint32_t pn_dur = now_ms - _pn_enter_ms;
                uint8_t cg = (pn_dur <= NO_VSS_QUICK_COAST_MS)
                                 ? _pre_pn_gear
                                 : ((_pre_pn_gear > 3) ? static_cast<uint8_t>(_pre_pn_gear - 1) : static_cast<uint8_t>(2));
                _gear = 2;
                _launch_pulse_active = false;
                _garage_ramp_active = true;
                _garage_ramp_start_ms = now_ms;
                _catch_target_gear = (cg > 2) ? cg : 0;
            } else if (!cfg.out_speed_en && sp.turbine_rpm >= NO_VSS_ABORT_LAUNCH_TURB_RPM) {
                // Mid-drive TCU reboot / brownout recovery without VSS while turbine is spinning fast:
                // NEVER fire 1st-gear Y3 launch pulse; catch safely in hydraulic-default 2nd.
                _gear = 2;
                _launch_pulse_active = false;
                _garage_ramp_active = true;
                _garage_ramp_start_ms = now_ms;
            } else {
                // Standstill P/N -> D or R engagement: soft-MPC garage ramp over 500 ms
                // Comfort profile (C) forces 2nd-gear / R2 velvet launch like OEM Mercedes W/C mode!
                _garage_ramp_active = true;
                _garage_ramp_start_ms = now_ms;
                bool use_first = cfg.launch_first_en && !prof.force_second_launch;
                if (use_first) {
                    _gear = 1;
                    _launch_pulse_active = true;
                    _launch_pulse_start_ms = now_ms;
                } else {
                    _gear = 2;
                    _launch_pulse_active = false;
                }
            }
            _pre_pn_gear = 0;
            _pre_pn_turbine_rpm = 0.0f;
            _last_idle_enter_ms = now_ms;
            _last_auto_dir = 0;
        }

        if (_launch_pulse_active) {
            if ((now_ms - _launch_pulse_start_ms) >= cfg.launch_pulse_ms ||
                sp.output_rpm >= ROLLING_MIN_OUT_RPM ||
                (!cfg.out_speed_en && sp.turbine_rpm >= NO_VSS_ABORT_LAUNCH_TURB_RPM)) {
                _launch_pulse_active = false;
            }
        }

        // Any mid-shift paddle tap cancels an uncommitted pass-through learn sample
        if (_stage != STAGE_IDLE && (inputs.up_edge || inputs.down_edge)) {
            _pend_learn = {};
        }

        float load_tps = inputs.tps_valid ? inputs.tps_pct : _eff_tps_pct;

        if (_launch_pulse_active) {
            uint8_t base_mpc = cruiseMpc(cfg, 1, load_tps, inputs.atf_temp_c);
            uint8_t g_mpc    = applyGarageRamp(now_ms, cfg, load_tps, inputs.atf_temp_c, base_mpc);
            // When ATF is warm (>=55C), ensure Y3 1st-gear launch pulse has >=50% line pressure so it never starves
            if (inputs.atf_temp_c >= 55.0f && g_mpc < 50) g_mpc = 50;
            // When ATF is cold (<45C), soften launch-pulse SPC by up to -12% to eliminate cold 1st-gear clunk
            float cold_spc_cut = (inputs.atf_temp_c < 45.0f)
                                     ? (clampF((45.0f - inputs.atf_temp_c) / 20.0f, 0.0f, 1.0f) * 12.0f)
                                     : 0.0f;
            cmd.mpc_pct    = g_mpc;
            cmd.spc_pct    = clampPct(clampF(static_cast<float>(cfg.fill_spc_pct) - cold_spc_cut, 45.0f, 95.0f));
            cmd.tcc_pct    = 0;
            cmd.active_sol = SOL_Y3;
        }
        // --- Active 4-stage shift driven by 8x8 SPC table + Per-Shift Fill ---
        else if (_stage != STAGE_IDLE) {
            uint32_t stage_elapsed = now_ms - _stage_start_ms;
            float c_scale = coldScale(_shift_atf);
            float target_spc = shiftTargetSpc(cfg, _shift_row, _shift_tps, _shift_atf);

            if (_stage == STAGE_BLEED) {
                cmd.mpc_pct    = cruiseMpc(cfg, _from_gear, _shift_tps, _shift_atf);
                cmd.spc_pct    = cfg.bleed_spc_pct;
                cmd.tcc_pct    = 0;
                cmd.active_sol = SOL_NONE;

                if (stage_elapsed >= BLEED_MS) {
                    _stage = STAGE_FILL;
                    _stage_start_ms = now_ms;
                }
            } else if (_stage == STAGE_FILL) {
                float base_fill_ms = clampF(static_cast<float>(cfg.fill_ms[_shift_row]) +
                                                static_cast<float>(cfg.fill_adapt_ms[_shift_row]) +
                                                interpTempZoneI8(cfg.temp_fill_adapt, _shift_atf),
                                            40.0f, 500.0f);
                uint32_t fill_dur = static_cast<uint32_t>(base_fill_ms * c_scale);
                float fill_spc = clampF(static_cast<float>(cfg.fill_spc_pct) + _shift_tps * 0.12f, 15.0f, target_spc);
                float work_mpc_f = static_cast<float>(cruiseMpc(cfg, _from_gear, _shift_tps, _shift_atf));
                // Ultimate-NAG52 COAST_32_21 / COAST_54_43 insight: on low-speed Power-OFF coast downshifts,
                // start draining MPC ALREADY during FILL and use gentle low fill SPC so the off-going clutch
                // releases before the on-coming clutch grips (zero tie-up / wheel-braking lurch!).
                bool coast_fill = (_shift_class == SC_PWR_OFF_DN && _shift_tps < 8.0f && _shift_entry_turb_rpm < 1600.0f);
                if (coast_fill) {
                    fill_spc = clampF(static_cast<float>(cfg.fill_spc_pct) - 8.0f, 52.0f, target_spc - 4.0f);
                    float f_fill = (fill_dur > 0) ? clampF(static_cast<float>(stage_elapsed) / static_cast<float>(fill_dur), 0.0f, 1.0f) : 1.0f;
                    float fill_mpc_dip = ((cfg.drive_mode == PROFILE_COMFORT || cfg.drive_mode == PROFILE_STANDARD) ? 8.5f : 7.0f) * f_fill;
                    work_mpc_f = clampF(work_mpc_f - fill_mpc_dip, 55.0f, work_mpc_f);
                } else if (work_mpc_f < fill_spc) {
                    work_mpc_f = fill_spc;
                }

                cmd.mpc_f      = work_mpc_f;
                cmd.mpc_pct    = clampPct(work_mpc_f);
                cmd.spc_f      = fill_spc;
                cmd.spc_pct    = clampPct(fill_spc);
                cmd.tcc_pct    = 0;
                cmd.active_sol = _shift_sol;

                // Detect premature tie-up / bind during late FILL (>35% of gear-step drop before overlap)
                if (_target_gear > _from_gear && _shift_entry_turb_rpm >= 1100.0f &&
                    stage_elapsed >= (fill_dur * 60U) / 100U) {
                    float exp_drop = _shift_entry_turb_rpm * (1.0f - (spec.ratio[_target_gear - 1] / spec.ratio[_from_gear - 1]));
                    if (exp_drop > 200.0f && (_shift_entry_turb_rpm - sp.turbine_rpm) > (exp_drop * 0.35f)) {
                        _bind_detected = true;
                    }
                }

                if (stage_elapsed >= fill_dur) {
                    _stage = STAGE_OVERLAP;
                    _stage_start_ms = now_ms;
                    _sync_since_ms = 0;
                    // Anchor no-VSS flare baseline right at OVERLAP entry so normal acceleration
                    // during BLEED+FILL is never falsely graded as clutch flare!
                    _shift_entry_turb_rpm = sp.turbine_rpm;
                    _prev_ov_turb_rpm = sp.turbine_rpm;
                    _prev_ov_sample_ms = now_ms;
                }
            } else if (_stage == STAGE_OVERLAP) {
                float r_from = spec.ratio[_from_gear - 1];
                float r_to   = spec.ratio[_target_gear - 1];
                bool  moving = (sp.output_rpm >= ROLLING_MIN_OUT_RPM && sp.n2_rpm > 50.0f);

                // Unified Silky Low-Load / Low-RPM Calibration Across ALL Modes (M / C / S / A):
                // Below 20% TPS (and low RPM), all modes share calm velvet hydraulics;
                // across 20% -> 30% TPS, Agility smoothly wakes up to 100% full +4% snap & 0.72x ramp!
                float tps_soft = clampF((30.0f - _shift_tps) / 25.0f, 0.0f, 1.0f);
                float rpm_soft = (_shift_entry_turb_rpm > 100.0f)
                                     ? clampF((2200.0f - _shift_entry_turb_rpm) / 1000.0f, 0.0f, 1.0f)
                                     : 1.0f;
                float low_load_blend = tps_soft * rpm_soft;
                bool  low_coast_dn   = (_target_gear < _from_gear && _shift_tps < 20.0f && _shift_entry_turb_rpm < 1800.0f);
                bool  velvet_coast_dn = (_shift_class == SC_PWR_OFF_DN && _shift_tps < 8.0f && _shift_entry_turb_rpm < 1600.0f);
                float unify_soft     = clampF((30.0f - _shift_tps) / 10.0f, 0.0f, 1.0f) *
                                       ((_shift_entry_turb_rpm > 100.0f)
                                            ? clampF((2300.0f - _shift_entry_turb_rpm) / 500.0f, 0.0f, 1.0f)
                                            : 1.0f);
                if (low_coast_dn) unify_soft = 1.0f;

                // Fade out Agility's +4% SPC & 0.72x fast-ramp in the <20% -> 30% TPS zone
                float eff_target_spc = target_spc;
                if (unify_soft > 0.01f && prof.spc_offset_pct > 0) {
                    eff_target_spc = clampF(target_spc - unify_soft * static_cast<float>(prof.spc_offset_pct), 15.0f, 100.0f);
                }
                float eff_ramp_scale = prof.ramp_scale;
                if (unify_soft > 0.01f && eff_ramp_scale < 1.32f) {
                    eff_ramp_scale = eff_ramp_scale + unify_soft * (1.32f - eff_ramp_scale);
                }

                float load_factor = 1.0f - 0.45f * clampF(_shift_tps / 100.0f, 0.0f, 1.0f);
                float ramp_ms = static_cast<float>(cfg.overlap_ramp_ms) * load_factor * eff_ramp_scale * c_scale;
                if (velvet_coast_dn) {
                    // Velvet coast downshift: slow 1.85x glide (~830 ms warm) so the engine spins up
                    // smoothly like feathering a manual clutch instead of braking the wheels!
                    ramp_ms *= 1.85f;
                } else if (low_coast_dn) {
                    ramp_ms *= 1.55f;
                } else if (low_load_blend > 0.01f) {
                    // Low-speed / low-load city shifts: stretch ramp up to 1.45x (~650 ms) for silky
                    // manual-clutch feathering; fades cleanly to 1.00x by 30% TPS / 2200 RPM.
                    ramp_ms *= (1.0f + 0.45f * low_load_blend);
                }
                if (ramp_ms < 85.0f) ramp_ms = 85.0f;

                float t_lin  = clampF(static_cast<float>(stage_elapsed) / ramp_ms, 0.0f, 1.0f);
                float t_ramp = t_lin * (1.0f - 0.25f * low_load_blend * (1.0f - t_lin));
                float span   = static_cast<float>(cfg.overlap_ramp_span);
                float fill_floor = clampF(static_cast<float>(cfg.fill_spc_pct) + _shift_tps * 0.12f, 15.0f, eff_target_spc);
                float feather_drop = (low_load_blend > 0.20f) ? (3.5f * low_load_blend) : 0.0f;
                if (feather_drop > 0.0f) {
                    fill_floor = clampF(fill_floor - feather_drop, 60.0f, eff_target_spc);
                }
                float spc_lo = clampF(eff_target_spc - span, fill_floor, eff_target_spc);
                float spc_hi = clampF(eff_target_spc + span * 0.5f, spc_lo, 100.0f);
                if (velvet_coast_dn) {
                    // Unlock low-pressure 10-bit SPC feathering below fill_floor on 0% TPS coast downshifts
                    // (zero flare risk at closed throttle; feathers clutch smoothly without wheel-braking lurch).
                    fill_floor = clampF(eff_target_spc - 12.0f, 52.0f, fill_floor);
                    spc_lo     = clampF(eff_target_spc - 10.0f, 54.0f, eff_target_spc - 5.0f);
                    spc_hi     = clampF(eff_target_spc - 1.5f, spc_lo + 4.0f, 100.0f);
                }
                float spc_base = spc_lo + t_ramp * (spc_hi - spc_lo);

                bool finished = false;
                bool timed_out = false;
                bool is_y3_n3_shift = (_shift_row == SR_12 || _shift_row == SR_21 ||
                                       _shift_row == SR_45 || _shift_row == SR_54);
                bool n3_closed_loop = (!moving && !_n3_fault_active && is_y3_n3_shift && sp.n2_rpm >= 200.0f);

                // Measure 85% mechanical RPM transfer time, peak turbine snap rate, lockup jerk & slip energy
                float est_from = moving ? (sp.output_rpm * r_from) : _shift_entry_turb_rpm;
                float est_to   = moving ? (sp.output_rpm * r_to)   : (_shift_entry_turb_rpm * (r_to / r_from));
                float est_span = est_to - est_from;
                if (_mech_transfer_ms == 0) {
                    if (n3_closed_loop) {
                        bool rising_n3 = (_shift_row == SR_12 || _shift_row == SR_54);
                        float p_n3 = rising_n3 ? clampF(sp.n3_rpm / sp.n2_rpm, 0.0f, 1.0f)
                                               : clampF(1.0f - (sp.n3_rpm / sp.n2_rpm), 0.0f, 1.0f);
                        if (p_n3 >= 0.85f) {
                            _mech_transfer_ms = (stage_elapsed == 0) ? 1 : static_cast<uint16_t>(stage_elapsed);
                        }
                    } else if (fabsf(est_span) > 150.0f) {
                        float pm = (sp.turbine_rpm - est_from) / est_span;
                        if (pm >= 0.85f) {
                            _mech_transfer_ms = (stage_elapsed == 0) ? 1 : static_cast<uint16_t>(stage_elapsed);
                        }
                    }
                }
                if ((now_ms - _prev_ov_sample_ms) >= 20) {
                    float dt_ov = static_cast<float>(now_ms - _prev_ov_sample_ms);
                    float signed_rate = (sp.turbine_rpm - _prev_ov_turb_rpm) * (1000.0f / dt_ov);
                    float rate = fabsf(signed_rate);
                    if (rate > _peak_turb_rate_s) _peak_turb_rate_s = rate;
                    if (_has_ov_rate && (_shift_progress >= 75 || t_lin >= 0.75f)) {
                        float jerk = fabsf(signed_rate - _prev_ov_rate_s) / (dt_ov * 0.001f);
                        if (jerk > _peak_lockup_jerk) _peak_lockup_jerk = jerk;
                    }
                    _prev_ov_rate_s    = signed_rate;
                    _has_ov_rate       = true;
                    _prev_ov_turb_rpm  = sp.turbine_rpm;
                    _prev_ov_sample_ms = now_ms;
                }
                {
                    float slip_abs = fabsf(sp.turbine_rpm - est_to);
                    _shift_energy_acc += ((_shift_tps + 15.0f) * slip_abs * (static_cast<float>(dt_ms) * 0.001f)) * 0.002f;
                }

                float t_env = t_lin;
                if (moving) {
                    // Tier 1: Hardware Output Speed Sensor (VSS) ratio-based closed-loop (all 8 shifts)
                    float rpm_from = sp.output_rpm * r_from;
                    float rpm_to   = sp.output_rpm * r_to;
                    float rspan    = rpm_to - rpm_from;
                    float prog     = 0.0f;
                    if (fabsf(rspan) > 10.0f) {
                        prog = clampF((sp.turbine_rpm - rpm_from) / rspan, 0.0f, 1.0f) * 100.0f;
                    }
                    _shift_progress = clampPct(prog);

                    float flare = 0.0f;
                    if (_target_gear > _from_gear) {
                        if (sp.turbine_rpm > rpm_from) flare = sp.turbine_rpm - rpm_from;
                    } else {
                        if (sp.turbine_rpm > rpm_to) flare = sp.turbine_rpm - rpm_to;
                    }
                    if (flare > _peak_flare) _peak_flare = flare;

                    bool ratio_synced = ((_shift_progress >= 95) && (live_ratio >= (r_to - 0.15f))) ||
                                        (fabsf(live_ratio - r_to) <= 0.06f);
                    if (ratio_synced) {
                        if (_sync_since_ms == 0) _sync_since_ms = now_ms;
                        else if ((now_ms - _sync_since_ms) >= SYNC_DWELL_MS) finished = true;
                    } else {
                        _sync_since_ms = 0;
                    }

                    float base_to_ms = static_cast<float>(cfg.shift_timeout_ms) * c_scale;
                    float min_to_ms  = (velvet_coast_dn || low_load_blend > 0.40f) ? (ramp_ms + 180.0f) : base_to_ms;
                    uint32_t timeout_ms = static_cast<uint32_t>((base_to_ms > min_to_ms) ? base_to_ms : min_to_ms);
                    if (!finished && stage_elapsed >= timeout_ms) {
                        finished = true;
                        timed_out = true;
                    }
                } else if (n3_closed_loop) {
                    // Tier 2: N3/N2 Planetary Closed-Loop Fallback (1<->2 and 4<->5 when VSS absent)
                    if (_target_gear > _from_gear && _shift_entry_turb_rpm >= 1000.0f) {
                        float base_t = _shift_entry_turb_rpm + 25.0f;
                        if (sp.turbine_rpm > base_t) {
                            float f = sp.turbine_rpm - base_t;
                            if (f > _peak_flare) _peak_flare = f;
                        }
                    }

                    bool rising_n3 = (_shift_row == SR_12 || _shift_row == SR_54);
                    float p_n3 = rising_n3 ? clampF(sp.n3_rpm / sp.n2_rpm, 0.0f, 1.0f)
                                           : clampF(1.0f - (sp.n3_rpm / sp.n2_rpm), 0.0f, 1.0f);
                    _shift_progress = clampPct(p_n3 * 100.0f);

                    if (_shift_progress >= 95 && stage_elapsed >= 100) {
                        if (_sync_since_ms == 0) _sync_since_ms = now_ms;
                        else if ((now_ms - _sync_since_ms) >= SYNC_DWELL_MS) finished = true;
                    } else {
                        _sync_since_ms = 0;
                    }

                    float ol_ms = static_cast<float>(cfg.open_loop_overlap_ms) * c_scale;
                    if (ramp_ms > ol_ms) ol_ms = ramp_ms;
                    if (!finished && stage_elapsed >= static_cast<uint32_t>(ol_ms)) {
                        finished = true;
                    }
                } else {
                    // Tier 3: Pure Open-Loop Fallback (2<->3, 3<->4 without VSS, or crawl <200 RPM)
                    if (_target_gear > _from_gear && _shift_entry_turb_rpm >= 1000.0f) {
                        float base_t = _shift_entry_turb_rpm + 25.0f;
                        if (sp.turbine_rpm > base_t) {
                            float f = sp.turbine_rpm - base_t;
                            if (f > _peak_flare) _peak_flare = f;
                        }
                    }

                    float ol_ms = static_cast<float>(cfg.open_loop_overlap_ms) * c_scale;
                    if (ramp_ms > ol_ms) ol_ms = ramp_ms;
                    float ol_t = clampF(static_cast<float>(stage_elapsed) / ol_ms, 0.0f, 1.0f);
                    t_env    = ol_t;
                    spc_base = spc_lo + ol_t * (spc_hi - spc_lo);
                    _shift_progress = clampPct(ol_t * 100.0f);
                    if (stage_elapsed >= static_cast<uint32_t>(ol_ms)) finished = true;
                }

                // --- 4-Quadrant OEM / Peng Dong (2015) Shift Shaping ---
                // 1. Power-ON Downshift (Kickdown): Inertia phase FIRST (hold SPC kiss-ready while
                //    engine revs up via early MPC bleed), then Torque phase SECOND (crisp SPC catch
                //    as turbine approaches target gear sync, or immediately on flare >= 80 RPM).
                // 2. Power-OFF Upshift: Engine braking already pulls turbine down -> gentle -2% SPC cushion.
                bool cl_avail = (moving || n3_closed_loop);
                if (_shift_class == SC_PWR_ON_DN) {
                    float catch_f = 0.0f;
                    if (_peak_flare >= 80.0f) {
                        catch_f = 1.0f; // Flare protection: immediately catch lower gear
                    } else if (cl_avail) {
                        catch_f = clampF((static_cast<float>(_shift_progress) - 60.0f) / 35.0f, 0.0f, 1.0f);
                    } else {
                        catch_f = clampF((t_env - 0.40f) / 0.55f, 0.0f, 1.0f);
                    }
                    spc_base = spc_lo + catch_f * (spc_hi - spc_lo);
                } else if (_shift_class == SC_PWR_OFF_UP && _peak_flare < 40.0f) {
                    spc_base = clampF(spc_base - 2.0f, fill_floor, 100.0f);
                }

                // --- Peng Dong (2015) Strategy 1: Sensor-Gated Closed-Loop S-Curve Inertia Tracking ---
                // Automatically activates when Tier-1 HW VSS (all 8 shifts) or Tier-2 N3/N2 (1<->2, 4<->5) is active;
                // stays smoothly neutral (0%) during open-loop fallback or Power-ON Downshift rev-up.
                if (cl_avail && _shift_class != SC_PWR_ON_DN && t_lin >= 0.10f && t_lin <= 0.92f) {
                    float p_ref    = 0.5f * (1.0f - cosf(3.14159265f * t_lin));
                    float p_meas   = static_cast<float>(_shift_progress) / 100.0f;
                    float err      = p_ref - p_meas;
                    float raw_trim = clampF(err * 12.0f, -4.0f, 5.0f);
                    if (_peak_flare >= 60.0f && raw_trim < 0.0f) raw_trim = 0.0f;
                    _ov_cl_trim += 0.25f * (raw_trim - _ov_cl_trim);
                    _ov_cl_active = true;
                } else {
                    _ov_cl_trim  *= 0.85f;
                    _ov_cl_active = false;
                }

                // --- Peng Dong (2015) Strategy 2: End-of-Inertia-Phase Soft-Landing SPC Taper ---
                // Eases oncoming SPC slightly right before lockup to cancel the sudden inertia-torque step.
                // Unified silky landing on low-speed/low-load shifts across ALL modes (including Agility!);
                // zero pullback on spirited Agility shifts or Power-ON Downshift catch.
                uint8_t eff_mode = (unify_soft >= 0.85f && cfg.drive_mode != PROFILE_COMFORT)
                                       ? static_cast<uint8_t>(PROFILE_STANDARD)
                                       : cfg.drive_mode;
                float sl_max = 0.0f;
                float sl_tps_lim = 0.0f;
                if (_shift_class != SC_PWR_ON_DN) {
                    if (eff_mode == PROFILE_COMFORT || eff_mode == PROFILE_STANDARD) {
                        sl_max = 4.8f; sl_tps_lim = 55.0f;
                    } else if (eff_mode == PROFILE_MANUAL) {
                        sl_max = 2.2f; sl_tps_lim = 35.0f;
                    }
                }
                float soft_dip = 0.0f;
                if (sl_max > 0.0f && _peak_flare < 40.0f && _shift_tps < sl_tps_lim) {
                    float sl_fade = clampF((sl_tps_lim - _shift_tps) / sl_tps_lim, 0.0f, 1.0f);
                    if (cl_avail) {
                        if (_shift_progress >= 78) {
                            float u = clampF((static_cast<float>(_shift_progress) - 78.0f) / 16.0f, 0.0f, 1.0f);
                            soft_dip = sl_max * sl_fade * u;
                        }
                    } else if (_shift_tps < 25.0f && t_env >= 0.85f) {
                        float u = clampF((t_env - 0.85f) / 0.15f, 0.0f, 1.0f);
                        soft_dip = 0.5f * sl_max * sl_fade * u;
                    }
                }
                if (soft_dip > 0.25f) _ov_soft_land_active = true;

                float spc_now = clampF(spc_base + _ov_cl_trim - soft_dip, fill_floor, 100.0f);

                // --- Peng Dong (2015) Strategy 3: 4-Quadrant All-Shift Coordinated MPC Off-Going Bleed ---
                // All 722.6 shifts pass through overlap regulating valves (1-2/4-5, 2-3, 3-4) biased by MPC (p_Mod):
                // - PWR_OFF_DN: generous smooth bleed so coasting downshifts release without bind.
                // - PWR_ON_DN (kickdown): early-peaking MPC release so the engine revs freely to sync, then recovers.
                // - PWR_OFF_UP: moderate bleed even on 1->2/2->3 because B1/B2 hold engine-braking torque!
                // - PWR_ON_UP: gentle bleed on 1->2/2->3 (tapers to 0% by 40% TPS), fuller bleed on 3->4/4->5 (by 55% TPS).
                float base_mpc = static_cast<float>(cruiseMpc(cfg, _target_gear, load_tps, _shift_atf));
                if (unify_soft > 0.01f && prof.mpc_offset_pct > 0) {
                    base_mpc = clampF(base_mpc - unify_soft * static_cast<float>(prof.mpc_offset_pct), 55.0f, 100.0f);
                }
                float mpc_now  = base_mpc;
                bool  is_fw_up = (_shift_row == SR_12 || _shift_row == SR_23);
                float flare_abort = (_shift_class == SC_PWR_ON_DN) ? 80.0f : 50.0f;
                if (_peak_flare < flare_abort) {
                    float max_dip = 0.0f;
                    float load_fade = 0.0f;
                    float env = sinf(3.14159265f * t_env);

                    if (_shift_class == SC_PWR_ON_DN) {
                        // Early-peaking envelope (peaks at t_env = 0.30, recovers smoothly before catch)
                        env = (t_env < 0.30f)
                                  ? sinf(1.5707963f * (t_env / 0.30f))
                                  : cosf(1.5707963f * ((t_env - 0.30f) / 0.70f));
                        load_fade = clampF(1.0f - 0.65f * clampF((_shift_tps - 15.0f) / 65.0f, 0.0f, 1.0f), 0.35f, 1.0f);
                        max_dip   = (eff_mode == PROFILE_COMFORT || eff_mode == PROFILE_STANDARD) ? 9.0f : 5.5f;
                    } else if (_shift_class == SC_PWR_OFF_DN) {
                        load_fade = 1.0f;
                        max_dip   = (eff_mode == PROFILE_COMFORT || eff_mode == PROFILE_STANDARD) ? 12.0f : 5.0f;
                        if (velvet_coast_dn) {
                            // Hold MPC drained across t=0.15..0.85 (like Ultimate-NAG52 overlap2)
                            // so off-going clutch stays completely free while SPC feathers gently;
                            // STAGE_FINISH then glides MPC smoothly back up over 240 ms!
                            if (t_env < 0.15f) {
                                env = sinf(1.5707963f * (t_env / 0.15f));
                            } else if (t_env <= 0.85f) {
                                env = 1.0f;
                            } else {
                                env = 0.65f + 0.35f * cosf(1.5707963f * ((t_env - 0.85f) / 0.15f));
                            }
                        }
                    } else if (_shift_class == SC_PWR_OFF_UP) {
                        load_fade = 1.0f;
                        if (is_fw_up) {
                            max_dip = (eff_mode == PROFILE_COMFORT || eff_mode == PROFILE_STANDARD) ? 7.0f : 4.0f;
                        } else {
                            max_dip = (eff_mode == PROFILE_COMFORT || eff_mode == PROFILE_STANDARD) ? 9.5f : 5.0f;
                        }
                    } else if (_shift_class == SC_PWR_ON_UP) {
                        float tps_lim = is_fw_up ? 40.0f : 55.0f;
                        if (_shift_tps < tps_lim) {
                            load_fade = clampF((tps_lim - _shift_tps) / tps_lim, 0.0f, 1.0f);
                            if (is_fw_up) {
                                max_dip = (eff_mode == PROFILE_COMFORT || eff_mode == PROFILE_STANDARD) ? 5.0f : 2.0f;
                            } else {
                                max_dip = (eff_mode == PROFILE_COMFORT || eff_mode == PROFILE_STANDARD) ? 8.5f : 3.0f;
                            }
                        }
                    }

                    if (max_dip > 0.0f && load_fade > 0.0f && env > 0.0f) {
                        mpc_now = clampF(base_mpc - max_dip * load_fade * env, 55.0f, base_mpc);
                    }
                }

                cmd.mpc_f      = mpc_now;
                cmd.mpc_pct    = clampPct(mpc_now);
                _ov_end_mpc    = mpc_now;
                cmd.spc_f      = spc_now;
                cmd.spc_pct    = clampPct(spc_now);
                _ov_end_spc    = spc_now;
                cmd.tcc_pct    = 0;
                cmd.active_sol = _shift_sol;

                if ((moving || n3_closed_loop) && !_bite_detected && _shift_progress >= 5) {
                    _bite_detected = true;
                    _bite_spc_pct  = cmd.spc_pct;
                    _bite_delay_ms = (stage_elapsed > 65535) ? 65535 : static_cast<uint16_t>(stage_elapsed);
                }

                if (stage_elapsed <= 80 && _peak_flare >= 75.0f) {
                    _early_flare_detected = true;
                }

                if (finished) {
                    // Guided Clutch Kiss-Point & Fill-Time Learn Wizard (WIZ_CLUTCH)
                    if (_wiz.mode == WIZ_CLUTCH && (moving || n3_closed_loop) &&
                        !timed_out && !_was_catch_shift && _shift_row < SHIFT_ROW_COUNT) {
                        bool wiz_clean = inputs.atf_valid &&
                                         (_shift_atf >= 60.0f) && (_shift_atf <= 105.0f) &&
                                         (fabsf(load_tps - _shift_tps) <= 12.0f) &&
                                         (_shift_tps <= 50.0f) &&
                                         (_bite_detected || _bind_detected);
                        if (wiz_clean) {
                            uint8_t r = _shift_row;
                            uint16_t cur_fill = (_wiz.hits[r] > 0 && _wiz.rec_fill[r] > 0)
                                                    ? _wiz.rec_fill[r]
                                                    : cfg.fill_ms[r];
                            int16_t f_delta = 0;
                            if (_bind_detected) {
                                f_delta = -10;
                            } else if (_bite_delay_ms > 55) {
                                f_delta = static_cast<int16_t>(clampF(static_cast<float>(_bite_delay_ms - 35) / 3.0f, 5.0f, 20.0f));
                            } else if (_bite_delay_ms < 15) {
                                f_delta = -5;
                            }
                            uint16_t next_fill = static_cast<uint16_t>(clampF(static_cast<float>(cur_fill) + f_delta, 70.0f, 280.0f));
                            uint8_t  meas_spc  = clampPct(clampF(static_cast<float>(_bite_spc_pct > 0 ? _bite_spc_pct : cfg.fill_spc_pct), 55.0f, 85.0f));
                            uint16_t meas_ms   = _bind_detected ? 0 : _bite_delay_ms;

                            if (_wiz.hits[r] == 0) {
                                _wiz.bite_spc[r] = meas_spc;
                                _wiz.bite_ms[r]  = meas_ms;
                            } else {
                                _wiz.bite_spc[r] = static_cast<uint8_t>((static_cast<uint16_t>(_wiz.bite_spc[r]) * 2U + meas_spc + 1U) / 3U);
                                _wiz.bite_ms[r]  = static_cast<uint16_t>((static_cast<uint32_t>(_wiz.bite_ms[r]) * 2U + meas_ms + 1U) / 3U);
                            }
                            _wiz.rec_fill[r] = next_fill;
                            if (_wiz.hits[r] < 255) _wiz.hits[r]++;
                        }
                    }
                    uint32_t total_ms = now_ms - _shift_start_ms;
                    _last_shift_ms         = (total_ms > 65535) ? 65535 : static_cast<uint16_t>(total_ms);
                    _last_shift_peak_flare = _peak_flare;
                    _last_shift_timed_out  = timed_out;
                    _last_shift_row        = _shift_row;
                    _last_shift_tps_bin    = nearestTpsBin(_shift_tps);

                    uint16_t xfer_ms = (_mech_transfer_ms > 0)
                                           ? _mech_transfer_ms
                                           : ((stage_elapsed > 65535) ? 65535 : static_cast<uint16_t>(stage_elapsed));
                    _last_transfer_ms = xfer_ms;

                    // --- Shift Quality Grader & Safe-Sporty Micro-Trim Recommendation ---
                    uint8_t grade  = GRADE_SPORTY;
                    int8_t  spc_d  = 0;
                    int8_t  fill_d = 0;

                    // Profile- & quadrant-aware thresholds so Auto-Adapt never fights silky feathered
                    // low-speed city shifts or velvet coast downshifts in Comfort / Standard.
                    bool plush_prof = (cfg.drive_mode == PROFILE_COMFORT || cfg.drive_mode == PROFILE_STANDARD);
                    uint16_t lazy_lim_ms  = (_shift_class == SC_PWR_OFF_DN)
                                                ? (plush_prof ? 960 : 840)
                                                : ((plush_prof || low_load_blend > 0.40f) ? 680 : 430);
                    uint16_t harsh_lim_ms = (cfg.drive_mode == PROFILE_AGILITY) ? 85  : 115;
                    float    harsh_rate_s = (cfg.drive_mode == PROFILE_AGILITY) ? 14500.0f : 11500.0f;

                    if (_peak_flare >= 75.0f) {
                        grade  = GRADE_FLARE;
                        spc_d  = (_peak_flare >= 160.0f) ? 2 : 1;
                        fill_d = _early_flare_detected ? 5 : 0;
                    } else if (_bind_detected) {
                        grade  = GRADE_BIND;
                        fill_d = -5;
                        spc_d  = (xfer_ms < 130) ? -1 : 0;
                    } else if (timed_out || xfer_ms > lazy_lim_ms) {
                        grade  = GRADE_LAZY;
                        spc_d  = 1;
                    } else if (_shift_entry_turb_rpm >= 1200.0f && _shift_tps < 65.0f &&
                               _peak_flare < 25.0f && (xfer_ms < harsh_lim_ms || _peak_turb_rate_s > harsh_rate_s)) {
                        grade  = GRADE_HARSH;
                        spc_d  = -1;
                    }

                    _last_shift_grade  = grade;
                    _last_adapt_spc_d  = spc_d;
                    _last_adapt_fill_d = fill_d;

                    // N3 Sensor Fault Detection: if a 1->2 shift completes while N2 >= 300 yet N3 is still < 80,
                    // N3 sensor/wiring has dropped out! Latch _n3_fault_active to prevent infinite parity reset loops.
                    if (_shift_row == SR_12 && sp.n2_rpm >= 300.0f && sp.n3_rpm < 80.0f) {
                        _n3_fault_active = true;
                        _n3_recover_ms   = 0;
                    }

                    // 4-Zone Temperature-Aware Clean-Sample Gate (15..112C):
                    // Zone 2 (55-85C) updates 8x8 master adaptives; Zones 0/1/3 update Temp-Zone adaptives!
                    bool temp_ok   = inputs.atf_valid && (_shift_atf >= 15.0f) && (_shift_atf <= 112.0f);
                    bool steady_ok = fabsf(load_tps - _shift_tps) <= 10.0f;
                    bool load_ok   = inputs.tps_valid || (_shift_tps <= 5.0f);
                    bool speed_ok  = (_shift_entry_turb_rpm >= 1200.0f) && !_n2_dropout_guard && !_n3_fault_active && !_was_catch_shift;

                    if (cfg.adapt_enable && (spc_d != 0 || fill_d != 0) &&
                        temp_ok && steady_ok && load_ok && speed_ok) {
                        _last_adapt_applied = true;
                        if (out_adapt) {
                            *out_adapt = { true, _last_shift_row, _last_shift_tps_bin, spc_d, fill_d, grade,
                                           tempZoneIndex(_shift_atf) };
                        }
                    } else {
                        _last_adapt_applied = false;
                    }

                    if (timed_out) {
                        _gear_confirmed = false;
                        _catch_target_gear = 0;
                    } else {
                        _gear = _target_gear;
                        _gear_confirmed = moving;
                        if (_catch_target_gear > 0 && _gear >= _catch_target_gear) {
                            _catch_target_gear = 0;
                        }
                    }

                    _last_lockup_jerk   = _peak_lockup_jerk / 1000.0f;
                    _last_shift_energy  = static_cast<uint16_t>(clampF(_shift_energy_acc, 0.0f, 9999.0f));
                    _ov_cl_active       = false;
                    _stage = STAGE_FINISH;
                    _stage_start_ms = now_ms;
                }
            } else if (_stage == STAGE_FINISH) {
                // Capture any residual lockup jerk during the first 60 ms of FINISH latch
                if (stage_elapsed <= 60 && (now_ms - _prev_ov_sample_ms) >= 20) {
                    float dt_ov = static_cast<float>(now_ms - _prev_ov_sample_ms);
                    float signed_rate = (sp.turbine_rpm - _prev_ov_turb_rpm) * (1000.0f / dt_ov);
                    if (_has_ov_rate) {
                        float jerk = fabsf(signed_rate - _prev_ov_rate_s) / (dt_ov * 0.001f);
                        if (jerk > _peak_lockup_jerk) {
                            _peak_lockup_jerk = jerk;
                            _last_lockup_jerk = _peak_lockup_jerk / 1000.0f;
                        }
                    }
                    _prev_ov_rate_s    = signed_rate;
                    _has_ov_rate       = true;
                    _prev_ov_turb_rpm  = sp.turbine_rpm;
                    _prev_ov_sample_ms = now_ms;
                }

                // OEM / UN52 Max-Pressure Latch: hold shift solenoid ON while SPC jumps to 100%
                // for cfg.lock_hold_ms so the command valve latches onto the main pressure rail,
                // then release solenoid for the final 80 ms settle. (Timed-out shifts release immediately.)
                uint32_t lock_ms = _last_shift_timed_out ? 0 : static_cast<uint32_t>(cfg.lock_hold_ms);
                bool keep_sol_for_latch = (stage_elapsed < lock_ms);
                uint8_t finish_mpc_u8 = cruiseMpc(cfg, _gear, load_tps, inputs.atf_temp_c);
                float   finish_mpc_f  = static_cast<float>(finish_mpc_u8);
                // On downshifts (240 ms dual SPC+MPC glide!), light-load upshifts (<25% TPS, 100 ms),
                // or any soft-landed shift (90 ms), glide smoothly from exact OVERLAP exit pressure -> target!
                uint32_t glide_ms = (_gear < _from_gear) ? 240
                                  : ((_shift_tps < 25.0f && _shift_entry_turb_rpm < 2200.0f) ? 100
                                  : (_ov_soft_land_active ? 90 : 0));
                if (glide_ms > 0 && stage_elapsed < glide_ms) {
                    float f = static_cast<float>(stage_elapsed) / static_cast<float>(glide_ms);
                    float spc_start = clampF(_ov_end_spc, 40.0f, 100.0f);
                    cmd.spc_f   = spc_start + f * (100.0f - spc_start);
                    cmd.spc_pct = clampPct(cmd.spc_f);
                    if (_gear < _from_gear && _ov_end_mpc < finish_mpc_f) {
                        cmd.mpc_f   = _ov_end_mpc + f * (finish_mpc_f - _ov_end_mpc);
                        cmd.mpc_pct = clampPct(cmd.mpc_f);
                    } else {
                        cmd.mpc_f   = finish_mpc_f;
                        cmd.mpc_pct = finish_mpc_u8;
                    }
                } else {
                    cmd.mpc_f   = finish_mpc_f;
                    cmd.mpc_pct = finish_mpc_u8;
                    cmd.spc_f   = 100.0f;
                    cmd.spc_pct = 100;
                }
                cmd.tcc_pct    = 0;
                cmd.active_sol = keep_sol_for_latch ? _shift_sol : static_cast<uint8_t>(SOL_NONE);

                if (stage_elapsed >= (lock_ms + SETTLE_MS)) {
                    // Arm Fast Post-Shift TCC Re-Lock on completed upshifts (especially 1->2 & 2->3)
                    if (!_last_shift_timed_out && _gear > _from_gear && _gear >= 2) {
                        _tcc_relock_armed    = true;
                        _tcc_relock_until_ms = now_ms + 900;
                    }
                    _stage = STAGE_IDLE;
                    _shift_sol = SOL_NONE;
                    _shift_row = SR_NONE;
                    _shift_class = SC_NONE;
                    _target_gear = _gear;
                    _shift_progress = 0;
                    _last_idle_enter_ms = now_ms;
                }
            }
        }
        // --- Cruising / Idle in Gear ---
        else {
            updateRollingIdentity(now_ms, cfg, sp, live_ratio);

            // Auto-clear N3 Sensor Fault as soon as N3 returns cleanly (>=200 RPM for 200 ms)
            if (_n3_fault_active) {
                if (sp.n3_rpm >= 200.0f) {
                    _n3_recover_ms += dt_ms;
                    if (_n3_recover_ms >= 200) {
                        _n3_fault_active = false;
                        _n3_parity_trips = 0;
                        _n3_recover_ms   = 0;
                    }
                } else {
                    _n3_recover_ms = 0;
                }
            }

            // No-VSS N2/N3 Gear-Parity Guard & Self-Sync (automatically bypassed during N3 sensor fault):
            // In 722.6 planetary geometry, Gears 1 & 5 ALWAYS have N3 == 0, while Gears 2/3/4 ALWAYS have N2 == N3.
            if (_using_virt_vss && !_n3_fault_active && _range == RANGE_DRIVE && _gear >= 1 && _gear <= 5 &&
                !_launch_pulse_active && sp.n2_rpm >= 250.0f) {
                bool expect_n3_zero = (_gear == 1 || _gear == 5);
                bool n3_is_zero     = (sp.n3_rpm < 80.0f);
                bool n3_matches_n2  = (sp.n3_rpm >= 200.0f && fabsf(sp.n2_rpm - sp.n3_rpm) <= 130.0f);
                bool parity_bad     = (expect_n3_zero && n3_matches_n2) || (!expect_n3_zero && n3_is_zero);

                if (parity_bad) {
                    _parity_hold_until_ms = now_ms + 1500;
                    _parity_bad_ms += dt_ms;
                    if (_parity_bad_ms >= 250) {
                        if (!expect_n3_zero && n3_is_zero) {
                            // Track repeated N3==0 parity trips: 2 trips within 15 s => N3 sensor fault!
                            if (_n3_last_trip_ms != 0 && (now_ms - _n3_last_trip_ms) <= 15000) {
                                _n3_parity_trips++;
                            } else {
                                _n3_parity_trips = 1;
                            }
                            _n3_last_trip_ms = now_ms;
                            if (_n3_parity_trips >= 2) {
                                _n3_fault_active = true;
                                _n3_recover_ms   = 0;
                            } else {
                                _gear = (_gear == 4 && sp.n2_rpm >= 1400.0f) ? 5 : 1;
                            }
                        } else if (expect_n3_zero && n3_matches_n2) {
                            _gear = (_gear == 5) ? 4 : 2;
                        }
                        _parity_bad_ms      = 0;
                        _last_idle_enter_ms = now_ms;
                    }
                } else {
                    _parity_bad_ms = 0;
                }
            } else {
                _parity_bad_ms = 0;
            }

            // Re-evaluate virtual road speed if rolling identity or parity guard just updated gear
            if (_using_virt_vss && _range == RANGE_DRIVE && _gear >= 1 && _gear <= 5 && !_launch_pulse_active) {
                _eff_out_rpm = (_n2_dropout_guard ? sp.n3_rpm : sp.turbine_rpm) / spec.ratio[_gear - 1];
            }

            bool req_up   = inputs.up_edge;
            bool req_down = inputs.down_edge;
            if (req_up && req_down) {
                req_up = req_down = false;
            }
            bool driver_paddle = (req_up || req_down);

            // Commit staged Shadow-Learn sample once driver holds target gear steadily for 1.5 s
            if (!driver_paddle && _pend_learn.armed) {
                if (!cfg.auto_learn_en || _range != RANGE_DRIVE || _last_shift_timed_out || _gear != _pend_learn.target_gear) {
                    _pend_learn = {};
                } else {
                    if (_pend_learn.settled_since_ms == 0) {
                        _pend_learn.settled_since_ms = now_ms;
                    } else if ((now_ms - _pend_learn.settled_since_ms) >= LEARN_STEADY_COMMIT_MS) {
                        if (out_learn) {
                            *out_learn = { true, _pend_learn.is_upshift, _pend_learn.curve_idx,
                                           _pend_learn.tps_pct, _pend_learn.out_rpm };
                        }
                        _pend_learn = {};
                    }
                }
            }

            if (driver_paddle) {
                // Manual paddle input always overrides any active rolling N->D auto-catch
                _catch_target_gear = 0;
                // Any new paddle click cancels an uncommitted pass-through learn sample (e.g. 5->4->3 double-tap)
                _pend_learn = {};

                if (prof.is_auto && !(req_up && _up_hold_consumed)) {
                    _auto_override_active = true;
                    uint32_t ov_dur = static_cast<uint32_t>(static_cast<float>(cfg.auto_override_ms) * prof.override_scale);
                    _auto_override_until_ms = now_ms + ov_dur;
                }
            }

            // Rolling N -> D auto-catch: step upward one adjacent gear at a time to target cruise gear
            if (!req_up && !req_down && _range == RANGE_DRIVE && _catch_target_gear > 0) {
                if (cfg.out_speed_en) {
                    if (sp.output_rpm < STANDSTILL_MAX_OUT_RPM) {
                        _catch_target_gear = 0;
                    } else {
                        uint8_t dyn_cg = pickRollingCatchGear(cfg, sp.output_rpm);
                        if (dyn_cg < _catch_target_gear) _catch_target_gear = dyn_cg;
                    }
                }
                if (_gear >= 2 && _gear < _catch_target_gear && _gear < 5) {
                    req_up = true;
                } else {
                    _catch_target_gear = 0;
                }
            }

            // Manage temporary manual paddle override expiry in C / S / A Auto Profiles
            if (prof.is_auto && _auto_override_active && cfg.auto_override_ms > 0) {
                if (_eff_tps_pct > 55.0f || (int32_t)(_corner_hold_until_ms - now_ms) > 0) {
                    if ((int32_t)(_auto_override_until_ms - now_ms) < 2500) {
                        _auto_override_until_ms = now_ms + 2500;
                    }
                } else if ((int32_t)(now_ms - _auto_override_until_ms) >= 0) {
                    _auto_override_active = false;
                }
            }

            // --- Bespoke Smart Auto Shift Scheduler (Comfort / Standard / Agility) ---
            bool parity_ok = ((int32_t)(now_ms - _parity_hold_until_ms) >= 0) && (_parity_bad_ms == 0);
            if (!req_up && !req_down && prof.is_auto && !_auto_override_active && parity_ok &&
                _catch_target_gear == 0 && !_launch_pulse_active && _range == RANGE_DRIVE &&
                _gear >= 1 && _gear <= 5) {

                uint32_t idle_dwell = now_ms - _last_idle_enter_ms;
                // Uniform Low-Speed / Low-Load Shift Points across C / S / A:
                // Below 20% filtered TPS, all Auto modes share calm, predictable city shift points;
                // across 20% -> 30% TPS, Comfort / Standard / Agility smoothly diverge to 100%!
                float mode_div = clampF((_auto_tps_filt - 20.0f) / 10.0f, 0.0f, 1.0f);
                float eff_up_scale = 1.0f + mode_div * (prof.up_rpm_scale - 1.0f);
                float eff_dn_scale = 1.0f + mode_div * (prof.dn_rpm_scale - 1.0f);
                float min_sp_f     = mode_div * static_cast<float>(prof.min_sport_pct);
                float cfg_sp_f     = (static_cast<float>(cfg.auto_sport_pct) > min_sp_f)
                                         ? static_cast<float>(cfg.auto_sport_pct) : min_sp_f;
                if (cfg.drive_mode == PROFILE_COMFORT) cfg_sp_f = 0.0f;
                float base_sp   = clampF(cfg_sp_f / 100.0f, 0.0f, 1.0f);
                float eff_sp    = clampF(base_sp + (1.0f - base_sp) * _dyn_sport, 0.0f, 1.0f);
                // 25% sportiness = 1.00x exact table; 0% = 0.92x calm; 100% = 1.22x aggressive
                float sport_mult = (eff_sp <= 0.25f)
                                       ? (0.92f + (eff_sp / 0.25f) * 0.08f)
                                       : (1.00f + ((eff_sp - 0.25f) / 0.75f) * 0.22f);

                // 6-Rule Sugeno Fuzzy Shift-Point Inference (CRUISE / GRADE / SPIRITED / DECEL)
                float m_grade  = _fuzzy_grade;
                float m_decel  = (_auto_tps_filt < 6.0f && _out_accel_filt < -25.0f) ? 1.0f : 0.0f;
                float m_spirit = clampF((eff_sp - 0.35f) / 0.65f, 0.0f, 1.0f) * mode_div;
                float m_cruise = clampF(1.0f - m_grade - m_spirit - m_decel, 0.0f, 1.0f);
                float fuzzy_up_mult = clampF(1.0f - 0.05f * m_cruise + 0.18f * m_grade + 0.06f * m_spirit, 0.93f, 1.24f);
                if (m_grade >= 0.45f)       _fuzzy_state = 1; // GRADE / HILL HOLD
                else if (m_decel >= 0.50f)  _fuzzy_state = 3; // DECEL
                else if (m_spirit >= 0.45f) _fuzzy_state = 2; // SPIRITED
                else                        _fuzzy_state = 0; // CRUISE

                bool dn_inhibited = _n2_dropout_guard || ((int32_t)(_auto_inhibit_dn_until_ms - now_ms) > 0);
                bool corner_hold  = ((int32_t)(_corner_hold_until_ms - now_ms) > 0);
                bool allow_first  = cfg.launch_first_en && !prof.force_second_launch;

                // 1. Confirmed standstill step-down (1st in S/A, 2nd in Comfort/Winter)
                if (_eff_out_rpm < 110.0f && sp.turbine_rpm < 850.0f && !dn_inhibited) {
                    _dn_req_hold_ms = 0;
                    uint8_t stop_gear = allow_first ? 1 : 2;
                    if (_gear > stop_gear && idle_dwell >= 350) {
                        req_down = true;
                        _last_auto_dir = -1;
                    }
                }
                // 2. Rolling Upshift / Downshift Curve Evaluation
                else if (_eff_out_rpm >= 110.0f) {
                    // Evaluate Downshift with 3-Factor Fuzzy Intent (TPS Level, 250ms Delta, Stab Rate)
                    bool dn_cond_met = false;
                    if (_gear > 1 && !dn_inhibited) {
                        bool skip_21 = (_gear == 2 && !allow_first && _eff_tps_pct < 65.0f);
                        // In Standard (S), coasting 2->1 waits for near-dead-stop (<110 out_rpm / ~4 km/h)
                        // unless driver requests an intentional kickdown (>=50% TPS)!
                        bool std_coast_21_block = (cfg.drive_mode == PROFILE_STANDARD && _gear == 2 &&
                                                   _eff_tps_pct < 50.0f && _eff_out_rpm >= 110.0f);
                        bool no_vss_21_block = (_gear == 2 && _using_virt_vss &&
                                                (sp.turbine_rpm > 1500.0f || sp.n2_rpm < 150.0f ||
                                                 fabsf(sp.n2_rpm - sp.n3_rpm) > 130.0f));
                        if (!skip_21 && !std_coast_21_block && !no_vss_21_block) {
                            float tps_delta = _eff_tps_pct - _tps_hist_250;
                            bool  fast_kick = (_eff_tps_pct >= 65.0f) ||
                                              (tps_delta >= 22.0f && _tps_rate_last_s >= 110.0f && _eff_tps_pct >= 38.0f);
                            bool  coast_dn  = (_auto_tps_filt < 8.0f && _eff_tps_pct < 10.0f);
                            float sched_tps = fast_kick ? _eff_tps_pct : _auto_tps_filt;

                            float dn_rpm = interpRowU16(cfg.auto_dn_rpm[_gear - 2], sched_tps) * eff_dn_scale;
                            if (!fast_kick && !coast_dn) {
                                // Gentle mid-throttle tip-in: hold current gear instead of busy downshifting
                                dn_rpm *= 0.86f;
                            } else if (eff_sp > 0.25f) {
                                dn_rpm *= (1.00f + ((eff_sp - 0.25f) / 0.75f) * 0.10f);
                            }
                            float pair_up = interpRowU16(cfg.auto_up_rpm[_gear - 2], sched_tps) * eff_up_scale * sport_mult * fuzzy_up_mult;
                            if (dn_rpm > pair_up * 0.80f) dn_rpm = pair_up * 0.80f;

                            uint32_t base_dn_dwell = (cfg.drive_mode == PROFILE_AGILITY) ? 650 : 900;
                            uint32_t req_dwell = fast_kick ? 350 : ((_last_auto_dir > 0) ? 1650 : base_dn_dwell);
                            uint32_t need_hold = fast_kick ? 100 : (coast_dn ? 200 : 520);

                            if (_eff_out_rpm <= dn_rpm && idle_dwell >= req_dwell &&
                                checkDownshiftSafe(cfg, sp, _gear - 1)) {
                                dn_cond_met = true;
                                _dn_req_hold_ms += dt_ms;
                                if (_dn_req_hold_ms >= need_hold) {
                                    req_down = true;
                                    _last_auto_dir = -1;
                                    _dn_req_hold_ms = 0;
                                }
                            }
                        }
                    }
                    if (!dn_cond_met) _dn_req_hold_ms = 0;

                    // Evaluate Upshift (scaled by 6-rule Sugeno Fuzzy Shift-Point multiplier)
                    if (!req_down && _gear < 5) {
                        float up_rpm = interpRowU16(cfg.auto_up_rpm[_gear - 1], _auto_tps_filt) * eff_up_scale * sport_mult * fuzzy_up_mult;
                        float rl_cap = static_cast<float>((cfg.redline_rpm > 500) ? (cfg.redline_rpm - 250) : 5950) / spec.ratio[_gear - 1];
                        if (up_rpm > rl_cap) up_rpm = rl_cap;

                        bool hold_blk = corner_hold && (_eff_out_rpm < up_rpm * 1.22f) && (_eff_out_rpm < rl_cap);
                        uint32_t base_up_dwell = (cfg.drive_mode == PROFILE_AGILITY) ? 800 : 1050;
                        uint32_t req_dwell = (_eff_tps_pct >= 75.0f) ? 550 : ((_last_auto_dir < 0) ? 1650 : base_up_dwell);
                        if (!hold_blk && _eff_out_rpm >= up_rpm && idle_dwell >= req_dwell) {
                            req_up = true;
                            _last_auto_dir = 1;
                        }
                    }
                } else {
                    _dn_req_hold_ms = 0;
                }
            }

            if (cfg.redline_hold_ms > 0 && _range == RANGE_DRIVE && _gear >= 1 && _gear < 5) {
                if (sp.engine_rpm >= static_cast<float>(cfg.redline_rpm)) {
                    if (_redline_since_ms == 0) {
                        _redline_since_ms = now_ms;
                    } else if ((now_ms - _redline_since_ms) >= cfg.redline_hold_ms) {
                        req_up = true;
                        req_down = false;
                        _redline_since_ms = 0;
                        _redline_upshifts++;
                    }
                } else {
                    _redline_since_ms = 0;
                }
            } else {
                _redline_since_ms = 0;
            }

            if (_range == RANGE_DRIVE && _gear >= 1 && _gear <= 5) {
                float pre_shift_out = _eff_out_rpm;
                float pre_shift_tps = _eff_tps_pct;
                if (req_up && _gear < 5) {
                    startShift(now_ms, _gear + 1, inputs, sp.turbine_rpm);
                    if (_stage == STAGE_BLEED && driver_paddle && cfg.auto_learn_en &&
                        !_launch_pulse_active && pre_shift_out >= 220.0f) {
                        _pend_learn = { true, true, static_cast<uint8_t>(_from_gear - 1),
                                        _target_gear, pre_shift_tps, pre_shift_out, 0 };
                    }
                } else if (req_down && _gear > 1) {
                    uint8_t next_g = _gear - 1;
                    if (checkDownshiftSafe(cfg, sp, next_g)) {
                        startShift(now_ms, next_g, inputs, sp.turbine_rpm);
                        if (_stage == STAGE_BLEED && driver_paddle && cfg.auto_learn_en &&
                            !_launch_pulse_active && pre_shift_out >= 220.0f) {
                            _pend_learn = { true, false, static_cast<uint8_t>(_from_gear - 2),
                                            _target_gear, pre_shift_tps, pre_shift_out, 0 };
                        }
                    } else {
                        _overrev_blocks++;
                    }
                }
            }

            if (_stage == STAGE_BLEED) {
                cmd.mpc_pct    = cruiseMpc(cfg, _from_gear, _shift_tps, _shift_atf);
                cmd.spc_pct    = cfg.bleed_spc_pct;
                cmd.tcc_pct    = 0;
                cmd.active_sol = SOL_NONE;
            } else {
                updateTcc(now_ms, dt_ms, cfg, sp, _eff_out_rpm, inputs, out_tcc_adapt);
                uint8_t raw_mpc = cruiseMpc(cfg, _gear, load_tps, inputs.atf_temp_c);
                float target_mpc = static_cast<float>(raw_mpc);
                if (!_mpc_filt_init || target_mpc >= _mpc_filt) {
                    // Instant rise on throttle increase so clutches never slip
                    _mpc_filt = target_mpc;
                    _mpc_filt_init = true;
                } else {
                    // Gentle 120 ms smooth decay on throttle noise / lift-off
                    float a = clampF(static_cast<float>(dt_ms) / 120.0f, 0.0f, 1.0f);
                    _mpc_filt += a * (target_mpc - _mpc_filt);
                }
                uint8_t base_mpc = clampPct(_mpc_filt);
                cmd.mpc_pct    = applyGarageRamp(now_ms, cfg, load_tps, inputs.atf_temp_c, base_mpc);
                if (!_garage_ramp_active) cmd.mpc_f = clampF(_mpc_filt, 0.0f, 100.0f);
                // Pure-hydraulic velvet garage shift: ramp SPC smoothly alongside MPC instead of slamming 100%
                if (_garage_ramp_active) {
                    float cold_spc_cut = (inputs.atf_temp_c < 45.0f)
                                             ? (clampF((45.0f - inputs.atf_temp_c) / 20.0f, 0.0f, 1.0f) * 12.0f)
                                             : 0.0f;
                    float spc_start = clampF(static_cast<float>(cfg.spc_pn_pct) - cold_spc_cut, 45.0f, 95.0f);
                    uint32_t g_el = now_ms - _garage_ramp_start_ms;
                    if (g_el <= GARAGE_HOLD_MS) {
                        cmd.spc_f   = spc_start;
                        cmd.spc_pct = clampPct(spc_start);
                    } else {
                        float gf = clampF(static_cast<float>(g_el - GARAGE_HOLD_MS) /
                                          static_cast<float>(GARAGE_RAMP_MS - GARAGE_HOLD_MS), 0.0f, 1.0f);
                        cmd.spc_f   = spc_start + gf * (100.0f - spc_start);
                        cmd.spc_pct = clampPct(cmd.spc_f);
                    }
                } else {
                    cmd.spc_f   = 100.0f;
                    cmd.spc_pct = 100;
                }
                cmd.tcc_f      = clampF(_tcc_cmd, 0.0f, 100.0f);
                cmd.tcc_pct    = clampPct(_tcc_cmd);
                cmd.active_sol = SOL_NONE;
            }
        }
    }

    // ------------------------------------------------------------------------
    // 4. Populate Telemetry + Non-Intervening Slip Monitor
    // ------------------------------------------------------------------------
    out_telem.uptime_ms             = now_ms;
    out_telem.range                 = _range;
    out_telem.gear                  = _gear;
    out_telem.target_gear           = (_stage != STAGE_IDLE) ? _target_gear : _gear;
    out_telem.gear_confirmed        = _gear_confirmed ? 1 : 0;
    out_telem.stage                 = _stage;
    out_telem.shift_progress_pct    = _shift_progress;

    out_telem.active_tps_bin        = nearestTpsBin(inputs.tps_pct);
    out_telem.active_shift_row      = (_stage != STAGE_IDLE) ? _shift_row : static_cast<uint8_t>(SR_NONE);
    out_telem.last_shift_row        = _last_shift_row;
    out_telem.last_shift_tps_bin    = _last_shift_tps_bin;

    out_telem.n2_rpm                = sp.n2_rpm;
    out_telem.n3_rpm                = sp.n3_rpm;
    out_telem.turbine_rpm           = sp.turbine_rpm;
    out_telem.output_rpm            = sp.output_rpm;
    out_telem.engine_rpm            = sp.engine_rpm;
    out_telem.live_ratio            = live_ratio;

    out_telem.tps_v                 = inputs.tps_v;
    out_telem.tps_pct               = inputs.tps_pct;
    out_telem.tps_valid             = inputs.tps_valid ? 1 : 0;
    out_telem.atf_v                 = inputs.atf_v;
    out_telem.atf_temp_c            = inputs.atf_temp_c;
    out_telem.atf_open_pn           = inputs.atf_open_pn ? 1 : 0;
    out_telem.atf_valid             = inputs.atf_valid ? 1 : 0;
    out_telem.paddle_up_raw         = inputs.up_raw ? 1 : 0;
    out_telem.paddle_down_raw       = inputs.down_raw ? 1 : 0;

    out_telem.mpc_pct               = cmd.mpc_pct;
    out_telem.spc_pct               = cmd.spc_pct;
    out_telem.tcc_pct               = cmd.tcc_pct;
    out_telem.active_sol            = cmd.active_sol;
    out_telem.bench_mode            = bench_allowed ? 1 : 0;

    out_telem.expected_turbine_rpm  = 0.0f;
    out_telem.slip_rpm              = 0.0f;
    out_telem.ratio_error           = 0.0f;
    out_telem.slip_warning          = 0;

    if (_range == RANGE_DRIVE && _stage == STAGE_IDLE && !_launch_pulse_active &&
        _gear >= 1 && _gear <= 5 && sp.output_rpm >= ROLLING_MIN_OUT_RPM && sp.n2_rpm > 50.0f) {
        float exp_ratio = spec.ratio[_gear - 1];
        float exp_turb  = sp.output_rpm * exp_ratio;
        float slip      = sp.turbine_rpm - exp_turb;
        float r_err     = live_ratio - exp_ratio;

        out_telem.expected_turbine_rpm = exp_turb;
        out_telem.slip_rpm             = slip;
        out_telem.ratio_error          = r_err;
        out_telem.slip_warning         = (fabsf(r_err) > 0.12f && fabsf(slip) > 150.0f) ? 1 : 0;
    }

    out_telem.last_shift_ms         = _last_shift_ms;
    out_telem.last_shift_peak_flare = _peak_flare > 0.0f && _stage != STAGE_IDLE ? _peak_flare : _last_shift_peak_flare;
    out_telem.last_shift_timed_out  = _last_shift_timed_out ? 1 : 0;
    out_telem.overrev_blocks        = _overrev_blocks;
    out_telem.redline_upshifts      = _redline_upshifts;

    uint8_t aflags = 0;
    if (_using_virt_vss)                                      aflags |= AUTO_FLAG_VIRTUAL_VSS;
    if (_using_accel_load)                                    aflags |= AUTO_FLAG_ACCEL_LOAD;
    if (_auto_override_active)                                aflags |= AUTO_FLAG_OVERRIDE;
    if ((int32_t)(_corner_hold_until_ms - now_ms) > 0)        aflags |= AUTO_FLAG_CORNER_HOLD;
    if (_pend_learn.armed)                                    aflags |= AUTO_FLAG_LEARN_ARMED;
    if (_n3_fault_active)                                     aflags |= AUTO_FLAG_N3_FAULT;

    uint8_t cfg_sp_t  = (cfg.auto_sport_pct > prof.min_sport_pct) ? cfg.auto_sport_pct : prof.min_sport_pct;
    if (cfg.drive_mode == PROFILE_COMFORT) cfg_sp_t = 0;
    float base_sp_t = clampF(static_cast<float>(cfg_sp_t) / 100.0f, 0.0f, 1.0f);
    float eff_sp_t  = clampF(base_sp_t + (1.0f - base_sp_t) * _dyn_sport, 0.0f, 1.0f);
    int32_t ov_rem  = (_auto_override_active && cfg.auto_override_ms > 0)
                          ? static_cast<int32_t>(_auto_override_until_ms - now_ms)
                          : 0;

    out_telem.drive_mode       = cfg.drive_mode;
    out_telem.auto_learn_en    = cfg.auto_learn_en;
    out_telem.auto_flags       = aflags;
    out_telem.eff_sport_pct    = clampPct(eff_sp_t * 100.0f);
    out_telem.eff_out_rpm      = _eff_out_rpm;
    out_telem.eff_tps_pct      = _eff_tps_pct;
    out_telem.override_rem_ms  = (ov_rem > 0) ? ((ov_rem > 65535) ? 65535 : static_cast<uint16_t>(ov_rem)) : 0;
    out_telem.auto_learned_cnt = cfg.auto_learned_cnt;

    out_telem.adapt_enable       = cfg.adapt_enable;
    out_telem.last_shift_grade   = _last_shift_grade;
    out_telem.last_adapt_applied = _last_adapt_applied ? 1 : 0;
    out_telem.last_adapt_spc_d   = _last_adapt_spc_d;
    out_telem.last_adapt_fill_d  = _last_adapt_fill_d;
    out_telem.last_transfer_ms   = _last_transfer_ms;
    out_telem.adapt_count        = cfg.adapt_count;

    bool eng_ok_t = (sp.engine_rpm >= 350.0f && sp.turbine_rpm >= 250.0f);
    float cslip = eng_ok_t ? clampF(sp.engine_rpm - sp.turbine_rpm, -999.0f, 4000.0f) : 0.0f;
    out_telem.tcc_state       = _tcc_state;
    out_telem.tcc_learn_en    = cfg.tcc_learn_en;
    out_telem.conv_slip_rpm   = static_cast<int16_t>(cslip >= 0.0f ? (cslip + 0.5f) : (cslip - 0.5f));
    out_telem.tcc_target_slip = _tcc_target_slip;
    out_telem.tcc_pi_trim       = _tcc_pi_trim;
    out_telem.tcc_adapt_count   = cfg.tcc_adapt_count;
    out_telem.tcc_relock_active = ((int32_t)(_tcc_relock_boost_until_ms - now_ms) > 0) ? 1 : 0;
    out_telem.wiz_mode          = _wiz.mode;
    uint8_t done_mask = 0;
    for (uint8_t r = 0; r < SHIFT_ROW_COUNT; ++r) {
        if (_wiz.hits[r] >= 3) done_mask |= static_cast<uint8_t>(1U << r);
    }
    out_telem.wiz_done_mask     = done_mask;
    out_telem.wiz_tcc_bite      = _wiz.tcc_bite_pct;
    out_telem.last_lockup_jerk  = _last_lockup_jerk;
    out_telem.last_shift_energy = _last_shift_energy;
    out_telem.cl_track_active   = _ov_cl_active ? 1 : 0;
    out_telem.shift_class       = (_stage != STAGE_IDLE) ? _shift_class : static_cast<uint8_t>(SC_NONE);
    out_telem.fuzzy_state       = _fuzzy_state;

    if (cmd.mpc_f < 0.0f) cmd.mpc_f = static_cast<float>(cmd.mpc_pct);
    if (cmd.spc_f < 0.0f) cmd.spc_f = static_cast<float>(cmd.spc_pct);
    if (cmd.tcc_f < 0.0f) cmd.tcc_f = static_cast<float>(cmd.tcc_pct);
    return cmd;
}
