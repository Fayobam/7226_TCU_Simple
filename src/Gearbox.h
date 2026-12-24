#pragma once
#include "Config.h"

struct SolenoidCommand {
    uint8_t mpc_pct;
    uint8_t spc_pct;
    uint8_t tcc_pct;
    uint8_t active_sol; // SolenoidId
    // 10-bit (0.1% micro-step) fractional duties for continuous OEM-like hydraulic feathering
    float   mpc_f = -1.0f;
    float   spc_f = -1.0f;
    float   tcc_f = -1.0f;
};

class Gearbox {
  public:
    void reset();
    SolenoidCommand update(uint32_t now_ms,
                           const TcuSettings& cfg,
                           const SpeedReadings& speeds,
                           const InputReadings& inputs,
                           const BenchCommand& bench,
                           TcuTelemetry& out_telem,
                           AutoLearnEvent* out_learn = nullptr,
                           ShiftAdaptEvent* out_adapt = nullptr,
                           TccAdaptEvent* out_tcc_adapt = nullptr);

    static uint8_t routingSolenoid(uint8_t from_gear, uint8_t to_gear);
    static uint8_t shiftRowIndex(uint8_t from_gear, uint8_t to_gear);
    static uint8_t nearestTpsBin(float tps_pct);
    static uint8_t tempZoneIndex(float atf_c);
    static float   interpTempZoneI8(const int8_t z[TEMP_ZONE_COUNT], float atf_c);
    static float   interpRow(const uint8_t row[TPS_BIN_COUNT], float tps_pct);
    static float   interpRowI8(const int8_t row[TPS_BIN_COUNT], float tps_pct);
    static float   interpRowU16(const uint16_t row[TPS_BIN_COUNT], float tps_pct);
    static void    enforceAutoMapConstraints(TcuSettings& cfg);
    static void    applyAutoLearnSample(TcuSettings& cfg, const AutoLearnEvent& ev);
    static void    applyShiftAdaptSample(TcuSettings& cfg, const ShiftAdaptEvent& ev);
    static void    applyTccAdaptSample(TcuSettings& cfg, const TccAdaptEvent& ev);
    static void    bakeAdaptivesIntoBase(TcuSettings& cfg);
    static void    resetAdaptives(TcuSettings& cfg);
    static void    bakeTccAdaptIntoBase(TcuSettings& cfg);
    static void    resetTccAdapt(TcuSettings& cfg);
    static uint8_t applyLearnWizToSettings(TcuSettings& cfg, const LearnWizSnapshot& wiz);

    void             setLearnWizMode(uint8_t mode);
    void             resetLearnWiz();
    LearnWizSnapshot getLearnWizSnapshot() const { return _wiz; }

  private:
    float   coldScale(float atf_c) const;
    uint8_t cruiseMpc(const TcuSettings& cfg, uint8_t gear, float tps_pct, float atf_c) const;
    uint8_t applyGarageRamp(uint32_t now_ms, const TcuSettings& cfg, float tps_pct, float atf_c, uint8_t target_mpc);
    float   shiftTargetSpc(const TcuSettings& cfg, uint8_t row, float tps_pct, float atf_c) const;
    bool    checkDownshiftSafe(const TcuSettings& cfg, const SpeedReadings& speeds, uint8_t target_gear) const;
    uint8_t matchForwardGear(const TcuSettings& cfg, const SpeedReadings& speeds, float live_ratio) const;
    uint8_t pickRollingCatchGear(const TcuSettings& cfg, float output_rpm) const;
    void    startShift(uint32_t now_ms, uint8_t target_gear, const InputReadings& inputs, float entry_turb_rpm);
    void    updateRollingIdentity(uint32_t now_ms, const TcuSettings& cfg, const SpeedReadings& speeds, float live_ratio);
    void    updateTcc(uint32_t now_ms, uint32_t dt_ms, const TcuSettings& cfg, const SpeedReadings& sp, float eff_out_rpm, const InputReadings& inputs, TccAdaptEvent* out_tcc_adapt);
    void    updateKinematicsAndIntent(uint32_t now_ms, const TcuSettings& cfg, const SpeedReadings& sp, const InputReadings& inputs);

    uint8_t  _range = RANGE_PN;
    uint8_t  _gear = 0;            // 0 in P/N or R; 1..5 in Drive
    uint8_t  _from_gear = 0;
    uint8_t  _target_gear = 0;
    bool     _gear_confirmed = false;

    uint8_t  _stage = STAGE_IDLE;
    uint8_t  _shift_sol = SOL_NONE;
    uint8_t  _shift_row = SR_NONE;
    uint32_t _shift_start_ms = 0;
    uint32_t _stage_start_ms = 0;
    uint32_t _sync_since_ms = 0;
    uint8_t  _shift_progress = 0;
    float    _shift_tps = 0.0f;
    float    _shift_atf = 40.0f;
    float    _ov_end_spc = 70.0f;

    // Standstill Y3 launch pulse (1st in Drive / R1 in Reverse) + soft-MPC garage ramp
    bool     _launch_pulse_active = false;
    uint32_t _launch_pulse_start_ms = 0;
    bool     _garage_ramp_active = false;
    uint32_t _garage_ramp_start_ms = 0;

    // Rolling reverse & forward gear confirmation timers
    uint32_t _rev_since_ms = 0;
    uint8_t  _fwd_cand_gear = 0;
    uint32_t _fwd_cand_since_ms = 0;

    // Rolling N -> D auto-catch (factory-style gear selection + no-VSS coast memory)
    uint8_t  _catch_target_gear = 0;
    uint8_t  _pre_pn_gear = 0;
    float    _pre_pn_turbine_rpm = 0.0f;
    uint32_t _pn_enter_ms = 0;

    // Redline auto-upshift hold timer
    uint32_t _redline_since_ms = 0;

    // Smooth Smart Micro-Slip TCC & Glaze-Guard state
    float    _tcc_cmd = 0.0f;
    bool     _tcc_engaged = false;
    uint8_t  _tcc_state = TCC_REG_OFF;
    float    _tcc_pi_i = 0.0f;
    int8_t   _tcc_pi_trim = 0;
    uint16_t _tcc_target_slip = 0;
    uint32_t _tcc_engaged_ms = 0;
    uint32_t _tcc_learn_dwell_ms = 0;
    uint32_t _tcc_over_slip_ms = 0;
    uint32_t _tcc_cooldown_until_ms = 0;
    float    _tps_rate_last_s = 0.0f;
    uint32_t _last_update_ms = 0;
    bool     _has_last_ms = false;

    // Non-intervening tuning diagnostics & last-shift cell
    float    _peak_flare = 0.0f;
    uint16_t _last_shift_ms = 0;
    float    _last_shift_peak_flare = 0.0f;
    bool     _last_shift_timed_out = false;
    uint8_t  _last_shift_row = SR_NONE;
    uint8_t  _last_shift_tps_bin = 0;
    uint32_t _overrev_blocks = 0;
    uint32_t _redline_upshifts = 0;

    // 200 Hz Shift Quality Evaluator & Bounded Adaptives Diagnostics
    float    _shift_entry_turb_rpm = 0.0f;
    bool     _was_catch_shift = false;
    bool     _bind_detected = false;
    bool     _early_flare_detected = false;
    uint16_t _mech_transfer_ms = 0;
    float    _peak_turb_rate_s = 0.0f;
    float    _prev_ov_turb_rpm = 0.0f;
    uint32_t _prev_ov_sample_ms = 0;

    uint8_t  _last_shift_grade = GRADE_NONE;
    bool     _last_adapt_applied = false;
    int8_t   _last_adapt_spc_d = 0;
    int8_t   _last_adapt_fill_d = 0;
    uint16_t _last_transfer_ms = 0;

    // Peng Dong (2015) Coordinated MPC Bleed, S-Curve Tracking & Soft-Landing state
    uint8_t  _shift_class = SC_NONE;
    float    _ov_end_mpc = 100.0f;
    float    _ov_cl_trim = 0.0f;
    bool     _ov_cl_active = false;
    bool     _ov_soft_land_active = false;
    float    _prev_ov_rate_s = 0.0f;
    bool     _has_ov_rate = false;
    float    _peak_lockup_jerk = 0.0f;
    float    _shift_energy_acc = 0.0f;
    float    _last_lockup_jerk = 0.0f;
    uint16_t _last_shift_energy = 0;

    // Bench shift-coil thermal safety guard (3 s max on-time per press)
    uint8_t  _bench_sol_id = SOL_NONE;
    uint32_t _bench_sol_start_ms = 0;
    bool     _bench_sol_timed_out = false;

    // Gentle asymmetric cruise MPC line-pressure filter (instant rise, 120 ms smooth fall)
    float    _mpc_filt = 0.0f;
    bool     _mpc_filt_init = false;

    // Key-ON Engine-OFF (KOEO) zero-PWM solenoid standby in P/N
    bool     _pn_boot_silent = true;
    uint32_t _pn_zero_rpm_ms = 0;

    // No-VSS N2/N3 Gear-Parity Guard & Self-Sync + N3 Sensor Fault Never-Strand Failsafe
    uint32_t _parity_bad_ms = 0;
    uint32_t _parity_hold_until_ms = 0;
    bool     _n3_fault_active = false;
    uint8_t  _n3_parity_trips = 0;
    uint32_t _n3_last_trip_ms = 0;
    uint32_t _n3_recover_ms = 0;

    // Fast Post-Shift TCC Re-Lock state (skip dead-air + 2x ramp when N2 == N3 in IDLE)
    bool     _tcc_relock_armed = false;
    uint32_t _tcc_relock_until_ms = 0;
    uint32_t _tcc_relock_boost_until_ms = 0;

    // Guided Clutch & TCC Kiss-Point / Fill-Time Learn Wizard state
    bool             _bite_detected = false;
    uint8_t          _bite_spc_pct = 0;
    uint16_t         _bite_delay_ms = 0;
    LearnWizSnapshot _wiz = {};
    uint32_t         _tcc_wiz_timer_ms = 0;
    float            _tcc_wiz_slip_acc = 0.0f;
    uint16_t         _tcc_wiz_slip_n = 0;
    uint32_t         _tcc_wiz_drop_ms = 0;

    // Smart Auto, Sensor-Graceful Fallbacks & Shadow-Learn State
    uint32_t _last_kin_ms = 0;
    bool     _has_kin_ms = false;
    float    _eff_out_rpm = 0.0f;
    float    _prev_eff_out_rpm = 0.0f;
    float    _out_accel_filt = 0.0f;
    float    _eff_tps_pct = 0.0f;
    float    _prev_tps_pct = 0.0f;
    float    _auto_tps_filt = 0.0f;      // Slow 300ms-filtered TPS for Auto shift scheduling (prevents tip-in hunting)
    float    _tps_hist_250 = 0.0f;       // ~250ms lagged TPS baseline for fuzzy delta-TPS intent
    uint32_t _dn_req_hold_ms = 0;        // Fuzzy downshift confirmation dwell timer
    float    _fuzzy_grade = 0.0f;        // Smooth 0..1 hill-climb / heavy-load membership
    uint8_t  _fuzzy_state = 0;           // 0=CRUISE, 1=GRADE, 2=SPIRITED, 3=DECEL
    float    _dyn_sport = 0.0f;
    bool     _using_virt_vss = false;
    bool     _using_accel_load = false;
    bool     _n2_dropout_guard = false;

    uint32_t _auto_inhibit_dn_until_ms = 0;
    uint32_t _corner_hold_until_ms = 0;
    bool     _auto_override_active = false;
    uint32_t _auto_override_until_ms = 0;
    uint32_t _up_hold_start_ms = 0;
    bool     _up_hold_consumed = false;
    uint32_t _last_idle_enter_ms = 0;
    int8_t   _last_auto_dir = 0; // +1 upshift, -1 downshift, 0 none

    struct PendingLearn {
        bool     armed;
        bool     is_upshift;
        uint8_t  curve_idx;
        uint8_t  target_gear;
        float    tps_pct;
        float    out_rpm;
        uint32_t settled_since_ms;
    };
    PendingLearn _pend_learn = {};
};
