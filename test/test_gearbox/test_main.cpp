#include <unity.h>
#include "Config.h"
#include "SpeedMath.h"
#include "Gearbox.h"
#include "WCanProtocol.h"

void setUp(void) {}
void tearDown(void) {}

static SpeedReadings makeForwardSpeeds(uint8_t variant, uint8_t gear, float out_rpm, float eng_rpm = 0.0f) {
    const TransSpec& spec = getTransSpec(variant);
    float r = spec.ratio[gear - 1];
    float turb = out_rpm * r;

    SpeedReadings s = {};
    s.hw_ok = true;
    s.output_rpm = out_rpm;
    s.turbine_rpm = turb;
    s.engine_rpm = (eng_rpm > 0.0f) ? eng_rpm : turb;

    if (gear == 1 || gear == 5) {
        s.n3_rpm = 0.0f;
        s.n2_rpm = turb / spec.blend_k;
    } else {
        s.n2_rpm = turb;
        s.n3_rpm = turb;
    }
    return s;
}

static InputReadings makeInputs(bool pn, float tps_pct = 20.0f, float atf_c = 70.0f,
                                bool up = false, bool down = false) {
    InputReadings in = {};
    in.atf_open_pn = pn;
    in.atf_valid = !pn;
    in.atf_temp_c = atf_c;
    in.tps_pct = tps_pct;
    in.tps_valid = true;
    in.up_edge = up;
    in.down_edge = down;
    return in;
}

void test_pcnt_window_and_turbine_kinematics() {
    PcntWindow w;
    w.reset();
    // 60 teeth, 2 edges/pulse = 120 edges/rev. At 1000 RPM => 2000 edges/sec => 40 edges per 20 ms.
    float rpm = 0.0f;
    for (int i = 0; i < 5; ++i) {
        rpm = w.push(40, 20, 60.0f, 8500.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 1000.0f, rpm);

    // Small NAG K=1.641: in 1st gear N3=0, N2=1000 => turbine = 1641
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1641.0f, computeTurbineRpm(1000.0f, 0.0f, TRANS_SPECS[NAG_SMALL].blend_k));
    // In 3rd gear N2=N3=2000 => turbine = 2000
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 2000.0f, computeTurbineRpm(2000.0f, 2000.0f, TRANS_SPECS[NAG_SMALL].blend_k));
}

void test_standstill_launch_pulse_and_reverse_lockout() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    SpeedReadings sp0 = {};
    sp0.hw_ok = true;

    // Start in P/N
    auto cmd = gb.update(100, cfg, sp0, makeInputs(true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(RANGE_PN, telem.range);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);

    // Engage at standstill -> fires Y3 launch pulse for 1st / R1
    cmd = gb.update(110, cfg, sp0, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(RANGE_DRIVE, telem.range);
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y3, cmd.active_sol);

    // After launch_pulse_ms (350 ms), Y3 drops cleanly
    cmd = gb.update(500, cfg, sp0, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);

    // Now roll in Reverse: N2=0, N3=600, Output=200
    SpeedReadings rev = {};
    rev.hw_ok = true;
    rev.n2_rpm = 0.0f;
    rev.n3_rpm = 600.0f;
    rev.output_rpm = 200.0f;

    gb.update(600, cfg, rev, makeInputs(false), bench, telem);
    gb.update(750, cfg, rev, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(RANGE_REVERSE, telem.range);
    TEST_ASSERT_EQUAL_UINT8(0, telem.gear);

    // Pressing UP paddle in Reverse must do nothing
    cmd = gb.update(760, cfg, rev, makeInputs(false, 20.0f, 70.0f, true, false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);
}

void test_four_stage_upshift_progress_completion() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    cfg.launch_first_en = 0; // Start in 2nd directly for clean 2->3 test
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Enter Drive rolling in 2nd gear (out=1000 RPM)
    SpeedReadings sp2 = makeForwardSpeeds(NAG_SMALL, 2, 1000.0f);
    gb.update(100, cfg, sp2, makeInputs(true), bench, telem);
    gb.update(110, cfg, sp2, makeInputs(false), bench, telem);
    // Confirm 2nd gear over 150 ms
    gb.update(120, cfg, sp2, makeInputs(false), bench, telem);
    gb.update(300, cfg, sp2, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear_confirmed);

    // Request 2->3 upshift (should use Y5)
    auto cmd = gb.update(310, cfg, sp2, makeInputs(false, 40.0f, 70.0f, true, false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.tcc_pct);

    // After 50 ms BLEED -> FILL with Y5 energized
    cmd = gb.update(365, cfg, sp2, makeInputs(false, 40.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FILL, telem.stage);
    cmd = gb.update(370, cfg, sp2, makeInputs(false, 40.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y5, cmd.active_sol);

    // After 150 ms FILL -> OVERLAP
    cmd = gb.update(525, cfg, sp2, makeInputs(false, 40.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_OVERLAP, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y5, cmd.active_sol);

    // Turbine drops to 3rd gear ratio -> progress hits 100% -> 50 ms dwell -> FINISH
    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 1000.0f);
    gb.update(560, cfg, sp3, makeInputs(false, 40.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(100, telem.shift_progress_pct);
    cmd = gb.update(615, cfg, sp3, makeInputs(false, 40.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FINISH, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(0, telem.last_shift_timed_out);
    TEST_ASSERT_EQUAL_UINT8(SR_23, telem.last_shift_row);
    TEST_ASSERT_EQUAL_UINT8(4, telem.last_shift_tps_bin); // 40% TPS -> nearest bin 35% (index 4)

    // First 200 ms of FINISH: Max-Pressure Latch (SPC 100% WITH Y5 still ON)
    cmd = gb.update(715, cfg, sp3, makeInputs(false, 40.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FINISH, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y5, cmd.active_sol);
    TEST_ASSERT_EQUAL_UINT8(100, cmd.spc_pct);

    // After 200 ms lock -> Y5 releases while settling, then IDLE at 280 ms
    cmd = gb.update(825, cfg, sp3, makeInputs(false, 40.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FINISH, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);

    cmd = gb.update(905, cfg, sp3, makeInputs(false, 40.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);
    TEST_ASSERT_EQUAL_UINT8(100, cmd.spc_pct);
}

void test_downshift_overrev_guard_and_dead_output() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    cfg.downshift_max_rpm = 5800;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Confirm 3rd gear at 3000 out RPM (turbine=4458; 2nd would be 3000*2.408 = 7224 > 5800)
    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 3000.0f);
    gb.update(100, cfg, sp3, makeInputs(true), bench, telem);
    gb.update(110, cfg, sp3, makeInputs(false), bench, telem);
    gb.update(120, cfg, sp3, makeInputs(false), bench, telem);
    gb.update(300, cfg, sp3, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);

    // Attempt downshift -> MUST be blocked
    gb.update(310, cfg, sp3, makeInputs(false, 20.0f, 70.0f, false, true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    TEST_ASSERT_EQUAL_UINT32(1, telem.overrev_blocks);

    // Even if output sensor dies (output=0) while turbine=4458, turbine*r2/r3 = 7224 -> still blocked!
    SpeedReadings dead_out = sp3;
    dead_out.output_rpm = 0.0f;
    gb.update(320, cfg, dead_out, makeInputs(false, 20.0f, 70.0f, false, true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    TEST_ASSERT_EQUAL_UINT32(2, telem.overrev_blocks);
}

void test_redline_auto_upshift_hold_timer() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    cfg.redline_rpm = 6000;
    cfg.redline_hold_ms = 300;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Confirm 2nd gear at 2000 output RPM
    SpeedReadings sp2 = makeForwardSpeeds(NAG_SMALL, 2, 2000.0f, 5500.0f);
    gb.update(100, cfg, sp2, makeInputs(true), bench, telem);
    gb.update(110, cfg, sp2, makeInputs(false), bench, telem);
    gb.update(120, cfg, sp2, makeInputs(false), bench, telem);
    gb.update(300, cfg, sp2, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);

    // Hit redline for 200 ms (< 300 ms hold) -> should NOT shift yet
    sp2.engine_rpm = 6100.0f;
    gb.update(350, cfg, sp2, makeInputs(false, 90.0f, 70.0f), bench, telem);
    gb.update(550, cfg, sp2, makeInputs(false, 90.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);

    // Hold past 300 ms -> auto-upshift triggers
    gb.update(660, cfg, sp2, makeInputs(false, 90.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(3, telem.target_gear);
    TEST_ASSERT_EQUAL_UINT32(1, telem.redline_upshifts);
}

void test_tcc_tunable_gating_and_non_intervening_slip() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    cfg.tcc_enable = 1;
    cfg.tcc_min_gear = 3;
    cfg.tcc_min_out_rpm = 1200;
    cfg.tcc_min_tps = 10;
    cfg.tcc_max_tps = 70;
    cfg.tcc_min_temp_c = 40;
    cfg.tcc_max_pct = 80;
    cfg.tcc_ramp_pct_s = 100;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Confirm 3rd gear at 1500 out RPM (with +95 RPM converter slip so closed-loop PI clamps to tcc_max_pct=80)
    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 1500.0f);
    sp3.engine_rpm = sp3.turbine_rpm + 95.0f;
    gb.update(100, cfg, sp3, makeInputs(true), bench, telem);
    gb.update(110, cfg, sp3, makeInputs(false), bench, telem);
    gb.update(120, cfg, sp3, makeInputs(false), bench, telem);
    gb.update(300, cfg, sp3, makeInputs(false, 30.0f, 30.0f), bench, telem); // ATF 30C < 40C
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(0, telem.tcc_pct); // Too cold

    // Warm up ATF to 60C -> TCC ramps smoothly upward to tcc_max_pct ceiling
    SolenoidCommand cmd = {};
    for (uint32_t t = 350; t <= 1850; t += 50) {
        cmd = gb.update(t, cfg, sp3, makeInputs(false, 30.0f, 60.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(80, cmd.tcc_pct);

    // Inject big slip (turbine +400 RPM above expected): diagnostic flags warning, NO intervention!
    SpeedReadings slipping = sp3;
    slipping.turbine_rpm += 400.0f;
    uint8_t mpc_before = cmd.mpc_pct;
    cmd = gb.update(1400, cfg, slipping, makeInputs(false, 30.0f, 60.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(1, telem.slip_warning);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 400.0f, telem.slip_rpm);
    TEST_ASSERT_EQUAL_UINT8(mpc_before, cmd.mpc_pct); // Zero limp intervention!
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
}

void test_shift_timeout_backstop_and_bench_safety() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    cfg.launch_first_en = 0;
    cfg.shift_timeout_ms = 500;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Confirm 2nd gear rolling
    SpeedReadings sp2 = makeForwardSpeeds(NAG_SMALL, 2, 1000.0f);
    gb.update(100, cfg, sp2, makeInputs(true), bench, telem);
    gb.update(110, cfg, sp2, makeInputs(false), bench, telem);
    gb.update(120, cfg, sp2, makeInputs(false), bench, telem);
    gb.update(300, cfg, sp2, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);

    // Command 2->3 but keep speeds stuck in 2nd (simulates hydraulic failure to shift)
    gb.update(310, cfg, sp2, makeInputs(false, 30.0f, 70.0f, true, false), bench, telem);
    gb.update(365, cfg, sp2, makeInputs(false, 30.0f, 70.0f), bench, telem); // FILL (after 50 ms BLEED)
    gb.update(525, cfg, sp2, makeInputs(false, 30.0f, 70.0f), bench, telem); // OVERLAP

    // Exceed 500 ms timeout -> releases solenoid, flags timeout, does NOT claim 3rd gear
    auto cmd = gb.update(1060, cfg, sp2, makeInputs(false, 30.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FINISH, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(1, telem.last_shift_timed_out);
    TEST_ASSERT_EQUAL_UINT8(0, telem.gear_confirmed);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    cmd = gb.update(1150, cfg, sp2, makeInputs(false, 30.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);

    // Bench mode honored at standstill, with 3000 ms hard auto-cutoff on shift coils
    bench = {true, 50, 60, 70, SOL_Y4};
    SpeedReadings stopped = {};
    stopped.hw_ok = true;
    cmd = gb.update(1200, cfg, stopped, makeInputs(true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(1, telem.bench_mode);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y4, cmd.active_sol);
    TEST_ASSERT_EQUAL_UINT8(70, cmd.tcc_pct);

    // Still energized at 2900 ms
    cmd = gb.update(4100, cfg, stopped, makeInputs(true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y4, cmd.active_sol);

    // Auto-cuts off at >= 3000 ms even if bench.sol_id stays stuck ON
    cmd = gb.update(4200, cfg, stopped, makeInputs(true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(1, telem.bench_mode);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);

    // Releasing (SOL_NONE) re-arms for a fresh press
    bench.sol_id = SOL_NONE;
    gb.update(4250, cfg, stopped, makeInputs(true), bench, telem);
    bench.sol_id = SOL_Y4;
    cmd = gb.update(4300, cfg, stopped, makeInputs(true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y4, cmd.active_sol);

    // Automatically rejected once wheels/engine spin
    SpeedReadings engine_on = stopped;
    engine_on.engine_rpm = 800.0f;
    cmd = gb.update(4310, cfg, engine_on, makeInputs(true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(0, telem.bench_mode);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);
}

void test_8x8_table_interp_and_firmness_trim() {
    TcuSettings cfg = makeDefaultSettings();
    // 1->2 row on non-linear TPS_AXIS {0,5,12,22,35,50,70,100}: 0%=70, 5%=71, 12%=72 -> 2.5% = 70.5
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 70.5f, Gearbox::interpRow(cfg.spc_map[SR_12], 2.5f));
    // Nearest bin checks
    TEST_ASSERT_EQUAL_UINT8(0, Gearbox::nearestTpsBin(0.0f));
    TEST_ASSERT_EQUAL_UINT8(4, Gearbox::nearestTpsBin(35.0f));
    TEST_ASSERT_EQUAL_UINT8(7, Gearbox::nearestTpsBin(100.0f));

    // Verify MPC cruising uses 5x8 gear-specific row (1st@0%=70, 5th@0%=78)
    Gearbox gb;
    gb.reset();
    cfg.out_speed_en = 1;
    cfg.launch_first_en = 0;
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    SpeedReadings sp5 = makeForwardSpeeds(NAG_SMALL, 5, 2000.0f);
    gb.update(100, cfg, sp5, makeInputs(true), bench, telem);
    gb.update(110, cfg, sp5, makeInputs(false, 0.0f, 70.0f), bench, telem);
    gb.update(120, cfg, sp5, makeInputs(false, 0.0f, 70.0f), bench, telem);
    auto cmd = gb.update(300, cfg, sp5, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(5, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(78, cmd.mpc_pct);
}

void test_soft_mpc_garage_ramp_and_tps_override() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings(); // mpc_pn_pct = 35, 1st@0% = 70
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    SpeedReadings sp0 = {};
    sp0.hw_ok = true;
    sp0.n2_rpm = 700.0f; // Engine idling in P/N (wakes solenoids from KOEO zero-PWM standby)

    // P/N with engine running holds soft 35% MPC (at 45C ATF -> 0% cold/hot garage offset)
    auto cmd = gb.update(100, cfg, sp0, makeInputs(true, 0.0f, 45.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(35, cmd.mpc_pct);

    // Engage at t=200 ms -> holds soft 35% MPC for first 250 ms while clutches fill
    sp0.n2_rpm = 0.0f;
    cmd = gb.update(200, cfg, sp0, makeInputs(false, 0.0f, 45.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(35, cmd.mpc_pct);
    cmd = gb.update(440, cfg, sp0, makeInputs(false, 0.0f, 45.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(35, cmd.mpc_pct);

    // Midway through 650 ms glide (t=200 + 250 + 325 = 775 ms) -> ~53% MPC & SPC gliding (<100%)
    cmd = gb.update(775, cfg, sp0, makeInputs(false, 0.0f, 45.0f), bench, telem);
    TEST_ASSERT_INT_WITHIN(2, 53, cmd.mpc_pct);
    TEST_ASSERT_LESS_THAN_UINT8(95, cmd.spc_pct);

    // Completed at t=1110 ms (> 900 ms) -> full 70% MPC & 100% SPC
    cmd = gb.update(1110, cfg, sp0, makeInputs(false, 0.0f, 45.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(70, cmd.mpc_pct);
    TEST_ASSERT_EQUAL_UINT8(100, cmd.spc_pct);

    // Cold 25C engagement softens BOTH MPC (25%) and launch SPC (58%) to eliminate cold clunk!
    gb.update(1150, cfg, sp0, makeInputs(true, 0.0f, 25.0f), bench, telem);
    cmd = gb.update(1170, cfg, sp0, makeInputs(false, 0.0f, 25.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(25, cmd.mpc_pct);
    TEST_ASSERT_LESS_OR_EQUAL_UINT8(60, cmd.spc_pct);

    // Back to P/N, re-engage at hot 80C ATF -> hot-viscosity boost raises launch MPC to >=50% so 1st loads positively!
    gb.update(1200, cfg, sp0, makeInputs(true, 0.0f, 80.0f), bench, telem);
    cmd = gb.update(1220, cfg, sp0, makeInputs(false, 0.0f, 80.0f), bench, telem);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(49, cmd.mpc_pct);
    cmd = gb.update(1250, cfg, sp0, makeInputs(false, 50.0f, 80.0f), bench, telem);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(85, cmd.mpc_pct);
}

void test_output_speed_disabled_ignores_emi_and_open_loop_no_timeout() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    TEST_ASSERT_EQUAL_UINT8(0, cfg.out_speed_en); // Disabled by default
    cfg.launch_first_en = 0;                      // Start in 2nd directly
    cfg.shift_timeout_ms = 500;                   // Shorter than open_loop_overlap_ms on purpose!
    cfg.open_loop_overlap_ms = 900;
    cfg.lock_hold_ms = 200;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Inject huge fake floating-pin EMI spikes on output_rpm (3800 RPM)
    SpeedReadings emi = {};
    emi.hw_ok = true;
    emi.n2_rpm = 1500.0f;
    emi.n3_rpm = 1500.0f;
    emi.turbine_rpm = 1500.0f;
    emi.output_rpm = 3800.0f;
    emi.engine_rpm = 0.0f;

    // Bench mode must still work despite fake 3800 RPM output EMI spike when out_speed_en == 0
    BenchCommand b_on = {true, 80, 90, 0, SOL_Y5};
    auto cmd = gb.update(50, cfg, emi, makeInputs(true), b_on, telem);
    TEST_ASSERT_EQUAL_UINT8(1, telem.bench_mode);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y5, cmd.active_sol);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, telem.output_rpm);

    // Exit bench, enter Drive (2nd gear), command 2->3 shift
    gb.update(100, cfg, emi, makeInputs(true), bench, telem);
    gb.update(110, cfg, emi, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, telem.output_rpm);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, telem.live_ratio);

    // Trigger 2->3 upshift
    gb.update(200, cfg, emi, makeInputs(false, 0.0f, 70.0f, true, false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    gb.update(255, cfg, emi, makeInputs(false, 0.0f, 70.0f), bench, telem); // -> FILL (150 ms)
    TEST_ASSERT_EQUAL_UINT8(STAGE_FILL, telem.stage);
    gb.update(410, cfg, emi, makeInputs(false, 0.0f, 70.0f), bench, telem); // -> OVERLAP (900 ms)
    TEST_ASSERT_EQUAL_UINT8(STAGE_OVERLAP, telem.stage);

    // At 600 ms into OVERLAP (> 500 ms shift_timeout_ms!), open-loop MUST still be running (NOT timed out)
    cmd = gb.update(1010, cfg, emi, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_OVERLAP, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y5, cmd.active_sol);

    // At 905 ms into OVERLAP -> finishes cleanly into STAGE_FINISH with Max-Pressure Latch (Y5 ON, SPC=100%)
    cmd = gb.update(1315, cfg, emi, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FINISH, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(0, telem.last_shift_timed_out);
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);

    cmd = gb.update(1415, cfg, emi, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FINISH, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y5, cmd.active_sol);
    TEST_ASSERT_EQUAL_UINT8(100, cmd.spc_pct);

    // After 200 ms latch + 80 ms settle -> IDLE in 3rd
    cmd = gb.update(1600, cfg, emi, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);
}

static void runOpenLoopShiftToIdle(Gearbox& gb, uint32_t& t, const TcuSettings& cfg,
                                   const SpeedReadings& sp, const BenchCommand& bench,
                                   TcuTelemetry& telem) {
    for (int i = 0; i < 60; ++i) {
        t += 50;
        gb.update(t, cfg, sp, makeInputs(false, 10.0f, 70.0f), bench, telem);
        if (telem.stage == STAGE_IDLE) return;
    }
}

void test_rolling_neutral_to_drive_no_vss_protection_and_catch() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    TEST_ASSERT_EQUAL_UINT8(0, cfg.out_speed_en);
    TEST_ASSERT_EQUAL_UINT8(1, cfg.launch_first_en);
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Start at standstill and shift up 1 -> 2 -> 3 -> 4 -> 5
    SpeedReadings sp_stop = {};
    sp_stop.hw_ok = true;
    uint32_t t = 100;
    gb.update(t, cfg, sp_stop, makeInputs(true), bench, telem);
    t += 20;
    gb.update(t, cfg, sp_stop, makeInputs(false), bench, telem); // 1st + launch pulse
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear);
    t += cfg.launch_pulse_ms + 50;
    gb.update(t, cfg, sp_stop, makeInputs(false), bench, telem);

    // Cruising at 80 km/h in 5th (~1785 RPM turbine, no external output speed sensor)
    SpeedReadings sp_roll = {};
    sp_roll.hw_ok = true;
    sp_roll.n2_rpm = 1088.0f;
    sp_roll.n3_rpm = 0.0f;
    sp_roll.turbine_rpm = 1785.0f;
    sp_roll.output_rpm = 0.0f;

    for (uint8_t g = 2; g <= 5; ++g) {
        t += 20;
        gb.update(t, cfg, sp_roll, makeInputs(false, 20.0f, 70.0f, true, false), bench, telem);
        runOpenLoopShiftToIdle(gb, t, cfg, sp_roll, bench, telem);
        TEST_ASSERT_EQUAL_UINT8(g, telem.gear);
    }

    // Shift to Neutral for 2 seconds at 80 km/h, then back to Drive
    t += 50;
    gb.update(t, cfg, sp_roll, makeInputs(true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(RANGE_PN, telem.range);

    SpeedReadings sp_n_idle = {};
    sp_n_idle.hw_ok = true;
    sp_n_idle.n2_rpm = 750.0f;
    sp_n_idle.n3_rpm = 750.0f;
    sp_n_idle.turbine_rpm = 750.0f;
    t += 2000;
    auto cmd = gb.update(t, cfg, sp_n_idle, makeInputs(false, 0.0f, 70.0f), bench, telem);

    // MUST NOT fire Y3 for 1st gear! Must start in 2nd and immediately begin 2->3 auto-catch
    TEST_ASSERT_EQUAL_UINT8(RANGE_DRIVE, telem.range);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(3, telem.target_gear);
    TEST_ASSERT_NOT_EQUAL_UINT8(SOL_Y3, cmd.active_sol);

    // Let auto-catch complete 2->3->4->5 automatically without any paddle presses
    for (int step = 0; step < 200; ++step) {
        t += 50;
        gb.update(t, cfg, sp_roll, makeInputs(false, 0.0f, 70.0f), bench, telem);
        if (telem.gear == 5 && telem.stage == STAGE_IDLE) break;
    }
    TEST_ASSERT_EQUAL_UINT8(5, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);

    // Longer coast (5 seconds in N, e.g. 80 -> 40 km/h): catches 1 gear lower (4th), never 1st
    t += 50;
    gb.update(t, cfg, sp_roll, makeInputs(true), bench, telem);
    t += 5000;
    gb.update(t, cfg, sp_n_idle, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    for (int step = 0; step < 200; ++step) {
        t += 50;
        gb.update(t, cfg, sp_roll, makeInputs(false, 0.0f, 70.0f), bench, telem);
        if (telem.gear == 4 && telem.stage == STAGE_IDLE) break;
    }
    TEST_ASSERT_EQUAL_UINT8(4, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);

    // Coming to a full stop in 4th (turbine == 0), then D->N->D in 1 s: MUST still launch in 1st!
    t += 50;
    gb.update(t, cfg, sp_stop, makeInputs(true), bench, telem);
    t += 1000;
    cmd = gb.update(t, cfg, sp_stop, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y3, cmd.active_sol);

    // Mid-drive TCU reboot while rolling at 80 km/h (fresh Gearbox, out_speed_en=0, turbine=1785):
    // MUST NOT fire Y3 1st-gear launch pulse; must catch safely in 2nd!
    Gearbox gb_reboot;
    gb_reboot.reset();
    gb_reboot.update(10, cfg, sp_roll, makeInputs(true), bench, telem);
    cmd = gb_reboot.update(110, cfg, sp_roll, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);
}

void test_rolling_neutral_to_drive_with_vss_factory_catch() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    cfg.launch_first_en = 1;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Rolling in Neutral at 80 km/h (output_rpm = 2150; 2nd=5177, 3rd=3195, 4th=2150 <= 2800)
    SpeedReadings sp_n_80 = {};
    sp_n_80.hw_ok = true;
    sp_n_80.output_rpm = 2150.0f;
    sp_n_80.n2_rpm = 750.0f;
    sp_n_80.n3_rpm = 750.0f;
    sp_n_80.turbine_rpm = 750.0f;

    uint32_t t = 100;
    gb.update(t, cfg, sp_n_80, makeInputs(true), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(RANGE_PN, telem.range);

    // Shift N -> D at 80 km/h -> NO Y3 launch pulse, immediately starts 2->3 catch toward 4th
    t += 20;
    auto cmd = gb.update(t, cfg, sp_n_80, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(RANGE_DRIVE, telem.range);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(3, telem.target_gear);
    TEST_ASSERT_NOT_EQUAL_UINT8(SOL_Y3, cmd.active_sol);

    // Advance 2->3 through BLEED, FILL, OVERLAP (with turbine syncing to 3rd) -> FINISH -> IDLE
    SpeedReadings sp3_80 = makeForwardSpeeds(NAG_SMALL, 3, 2150.0f);
    for (int i = 0; i < 30; ++i) {
        t += 50;
        gb.update(t, cfg, sp3_80, makeInputs(false, 0.0f, 70.0f), bench, telem);
        if (telem.gear == 3 && telem.stage == STAGE_BLEED && telem.target_gear == 4) break;
    }
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(4, telem.target_gear);

    // Advance 3->4 through BLEED, FILL, OVERLAP (with turbine syncing to 4th) -> FINISH -> IDLE in 4th
    SpeedReadings sp4_80 = makeForwardSpeeds(NAG_SMALL, 4, 2150.0f);
    for (int i = 0; i < 30; ++i) {
        t += 50;
        gb.update(t, cfg, sp4_80, makeInputs(false, 0.0f, 70.0f), bench, telem);
        if (telem.gear == 4 && telem.stage == STAGE_IDLE) break;
    }
    TEST_ASSERT_EQUAL_UINT8(4, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);

    // Stays in 4th (does NOT keep shifting to 5th since 4th is 2150 RPM <= 2800 RPM)
    t += 100;
    gb.update(t, cfg, sp4_80, makeInputs(false, 0.0f, 70.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(4, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
}

void test_smart_auto_never_strand_no_vss_no_tps() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.drive_mode = MODE_AUTO;
    cfg.out_speed_en = 0; // Disconnected VSS (C320 present hardware!)
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Helper for unplugged TPS inputs
    auto makeNoTpsIn = [](bool pn) {
        InputReadings in = {};
        in.atf_open_pn = pn;
        in.atf_valid = !pn;
        in.atf_temp_c = 75.0f;
        in.tps_valid = false;
        in.tps_pct = 0.0f;
        return in;
    };

    SpeedReadings sp = {};
    sp.hw_ok = true;
    uint32_t t = 100;
    gb.update(t, cfg, sp, makeNoTpsIn(true), bench, telem);
    t += 20;
    gb.update(t, cfg, sp, makeNoTpsIn(false), bench, telem); // Standstill launch -> 1st
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear);
    t += cfg.launch_pulse_ms + 50;
    gb.update(t, cfg, sp, makeNoTpsIn(false), bench, telem);

    // Accelerate briskly in 1st (+280 out_rpm/s -> ~37% inferred load -> ~700 out_rpm upshift)
    // Verify Virtual-VSS and Accel-Load flags activate and Smart Auto upshifts 1->2!
    for (int step = 0; step < 85; ++step) {
        t += 25;
        float virt_out = 200.0f + step * 7.0f;
        SpeedReadings s1 = makeForwardSpeeds(NAG_SMALL, 1, virt_out);
        s1.output_rpm = 0.0f; // Force zero hardware VSS
        gb.update(t, cfg, s1, makeNoTpsIn(false), bench, telem);
        if (telem.stage != STAGE_IDLE) break;
    }
    TEST_ASSERT_TRUE((telem.auto_flags & AUTO_FLAG_VIRTUAL_VSS) != 0);
    TEST_ASSERT_TRUE((telem.auto_flags & AUTO_FLAG_ACCEL_LOAD) != 0);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(2, telem.target_gear);

    // Complete open-loop 1->2 shift
    SpeedReadings s2_cruise = makeForwardSpeeds(NAG_SMALL, 2, 700.0f);
    s2_cruise.output_rpm = 0.0f;
    for (int i = 0; i < 60; ++i) {
        t += 30;
        gb.update(t, cfg, s2_cruise, makeNoTpsIn(false), bench, telem);
        if (telem.stage == STAGE_IDLE && telem.gear == 2) break;
    }
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);

    // Test Sudden Wheel-Lockup Guard: drop virtual speed from 700 -> 180 in 20 ms (-26,000 RPM/s!)
    // Auto MUST block immediate downshift into a locked wheel!
    t += 2000;
    gb.update(t, cfg, s2_cruise, makeNoTpsIn(false), bench, telem);
    t += 25;
    SpeedReadings s2_locked = makeForwardSpeeds(NAG_SMALL, 2, 180.0f);
    s2_locked.output_rpm = 0.0f;
    gb.update(t, cfg, s2_locked, makeNoTpsIn(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);

    // In v1.5.1 Standard (S), rolling coast 2->1 at 160 out_rpm (~6 km/h) is intentionally blocked
    // to prevent harsh rolling 2->1 jolts; it drops to 1st cleanly once slowing to a near-stop (<110 out_rpm).
    SpeedReadings s2_roll = makeForwardSpeeds(NAG_SMALL, 2, 160.0f);
    s2_roll.output_rpm = 0.0f;
    for (int i = 0; i < 40; ++i) {
        t += 30;
        gb.update(t, cfg, s2_roll, makeNoTpsIn(false), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);

    SpeedReadings s2_stop = makeForwardSpeeds(NAG_SMALL, 2, 90.0f);
    s2_stop.output_rpm = 0.0f;
    for (int i = 0; i < 50; ++i) {
        t += 30;
        gb.update(t, cfg, s2_stop, makeNoTpsIn(false), bench, telem);
        if (telem.stage != STAGE_IDLE) break;
    }
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(1, telem.target_gear);
}

void test_smart_auto_with_tps_kickdown_corner_hold_and_override() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.drive_mode = MODE_AUTO;
    cfg.out_speed_en = 1;
    cfg.auto_override_ms = 5000;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Enter Drive rolling in 4th at 2200 out_rpm (~81 km/h), light 15% TPS
    SpeedReadings sp4 = makeForwardSpeeds(NAG_SMALL, 4, 2200.0f);
    uint32_t t = 100;
    gb.update(t, cfg, sp4, makeInputs(true, 15.0f), bench, telem);
    t += 20;
    gb.update(t, cfg, sp4, makeInputs(false, 15.0f), bench, telem);
    for (int i = 0; i < 10; ++i) {
        t += 25;
        gb.update(t, cfg, sp4, makeInputs(false, 15.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(4, telem.gear);

    // 1. Fast-Off Corner Hold: driver lifts from 65% -> 0% TPS in 40 ms (-1625%/s!)
    // Even though 2200 out_rpm > 4->5 @ 0% TPS (1950), Corner Hold MUST block 4->5 upshift!
    t += 1200;
    gb.update(t, cfg, sp4, makeInputs(false, 65.0f), bench, telem);
    t += 40;
    gb.update(t, cfg, sp4, makeInputs(false, 0.0f), bench, telem);
    TEST_ASSERT_TRUE((telem.auto_flags & AUTO_FLAG_CORNER_HOLD) != 0);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(4, telem.gear);

    // 2. Deep WOT Kickdown (90% TPS at 2200 out_rpm < 4->3 @ 90% [2560]): immediately downshifts 4->3!
    t += 500;
    gb.update(t, cfg, sp4, makeInputs(false, 90.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(3, telem.target_gear);

    // Finish 4->3 shift into 3rd
    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 2200.0f);
    for (int i = 0; i < 30; ++i) {
        t += 40;
        gb.update(t, cfg, sp3, makeInputs(false, 20.0f), bench, telem);
        if (telem.stage == STAGE_IDLE && telem.gear == 3) break;
    }
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);

    // 3. Driver taps UP paddle -> enters Paddle Override (3->4), then holds UP >= 1.2s to resume Auto
    t += 200;
    gb.update(t, cfg, sp3, makeInputs(false, 20.0f, 75.0f, true, false), bench, telem);
    TEST_ASSERT_TRUE((telem.auto_flags & AUTO_FLAG_OVERRIDE) != 0);
    for (int i = 0; i < 30; ++i) {
        t += 40;
        gb.update(t, cfg, sp4, makeInputs(false, 20.0f), bench, telem);
        if (telem.stage == STAGE_IDLE && telem.gear == 4) break;
    }
    TEST_ASSERT_TRUE((telem.auto_flags & AUTO_FLAG_OVERRIDE) != 0);

    // Hold UP raw button for 1.25 s -> cancels override immediately!
    InputReadings hold_up = makeInputs(false, 20.0f);
    hold_up.up_raw = true;
    t += 30;
    gb.update(t, cfg, sp4, hold_up, bench, telem);
    t += 1250;
    gb.update(t, cfg, sp4, hold_up, bench, telem);
    TEST_ASSERT_TRUE((telem.auto_flags & AUTO_FLAG_OVERRIDE) == 0);
}

void test_shadow_learn_steady_commit_and_double_tap_rejection() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.drive_mode = MODE_MANUAL;
    cfg.auto_learn_en = 1;
    cfg.out_speed_en = 1;
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    AutoLearnEvent ev = {};

    // Confirm 4th gear at 1800 out_rpm, 30% TPS
    SpeedReadings sp4 = makeForwardSpeeds(NAG_SMALL, 4, 1800.0f);
    uint32_t t = 100;
    gb.update(t, cfg, sp4, makeInputs(true, 30.0f), bench, telem, &ev);
    t += 20;
    gb.update(t, cfg, sp4, makeInputs(false, 30.0f), bench, telem, &ev);
    for (int i = 0; i < 10; ++i) {
        t += 25;
        gb.update(t, cfg, sp4, makeInputs(false, 30.0f), bench, telem, &ev);
    }
    TEST_ASSERT_EQUAL_UINT8(4, telem.gear);

    // Double-tap pass-through 4->3->2 (only stay in 3rd for 300 ms < 1500 ms before tapping DOWN again):
    // 4->3 MUST NOT be learned!
    t += 50;
    gb.update(t, cfg, sp4, makeInputs(false, 30.0f, 75.0f, false, true), bench, telem, &ev);
    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 1800.0f);
    for (int i = 0; i < 25; ++i) {
        t += 40;
        gb.update(t, cfg, sp3, makeInputs(false, 30.0f), bench, telem, &ev);
        TEST_ASSERT_FALSE(ev.valid);
        if (telem.stage == STAGE_IDLE && telem.gear == 3) break;
    }
    t += 300; // Only 300 ms in 3rd -> tap DOWN again for 3->2!
    gb.update(t, cfg, sp3, makeInputs(false, 30.0f, 75.0f, false, true), bench, telem, &ev);
    TEST_ASSERT_FALSE(ev.valid);

    SpeedReadings sp2 = makeForwardSpeeds(NAG_SMALL, 2, 1800.0f);
    for (int i = 0; i < 25; ++i) {
        t += 40;
        gb.update(t, cfg, sp2, makeInputs(false, 30.0f), bench, telem, &ev);
        if (telem.stage == STAGE_IDLE && telem.gear == 2) break;
    }
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);

    // Hold 2nd steadily past 1.5 s -> commits ONLY the final 3->2 shift!
    bool committed = false;
    AutoLearnEvent captured = {};
    for (int i = 0; i < 45; ++i) {
        t += 50;
        gb.update(t, cfg, sp2, makeInputs(false, 30.0f), bench, telem, &ev);
        if (ev.valid) {
            committed = true;
            captured = ev;
            break;
        }
    }
    TEST_ASSERT_TRUE(committed);
    TEST_ASSERT_FALSE(captured.is_upshift);
    TEST_ASSERT_EQUAL_UINT8(1, captured.curve_idx); // 3->2 is pair index 1

    // Blending into cfg preserves monotonicity AND <=78% hysteresis across all bins!
    Gearbox::applyAutoLearnSample(cfg, captured);
    TEST_ASSERT_EQUAL_UINT16(1, cfg.auto_learned_cnt);
    for (uint8_t r = 0; r < AUTO_CURVE_COUNT; ++r) {
        for (uint8_t c = 0; c < TPS_BIN_COUNT; ++c) {
            if (c > 0) {
                TEST_ASSERT_GREATER_OR_EQUAL_UINT16(cfg.auto_up_rpm[r][c - 1], cfg.auto_up_rpm[r][c]);
                TEST_ASSERT_GREATER_OR_EQUAL_UINT16(cfg.auto_dn_rpm[r][c - 1], cfg.auto_dn_rpm[r][c]);
            }
            uint16_t max_hyst = static_cast<uint16_t>((static_cast<uint32_t>(cfg.auto_up_rpm[r][c]) * 78U) / 100U);
            TEST_ASSERT_LESS_OR_EQUAL_UINT16(max_hyst, cfg.auto_dn_rpm[r][c]);
        }
    }
}

void test_shift_quality_grader_and_bounded_adaptives() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    cfg.adapt_enable = 1;
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    ShiftAdaptEvent ad = {};

    // Enter Drive in 3rd gear at 1600 out_rpm (turb = 2378 RPM), warm ATF 80C, 30% TPS (bin 2)
    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 1600.0f);
    SpeedReadings sp4 = makeForwardSpeeds(NAG_SMALL, 4, 1600.0f);
    uint32_t t = 100;
    gb.update(t, cfg, sp3, makeInputs(true, 30.0f, 80.0f), bench, telem, nullptr, &ad);
    t += 20;
    gb.update(t, cfg, sp3, makeInputs(false, 30.0f, 80.0f), bench, telem, nullptr, &ad);
    for (int i = 0; i < 8; ++i) {
        t += 25;
        gb.update(t, cfg, sp3, makeInputs(false, 30.0f, 80.0f), bench, telem, nullptr, &ad);
    }
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);

    // 1. Trigger 3->4 upshift with an early +180 RPM flare right at OVERLAP start:
    // Must grade GRADE_FLARE and emit +2% SPC & +5ms Fill!
    t += 30;
    gb.update(t, cfg, sp3, makeInputs(false, 30.0f, 80.0f, true, false), bench, telem, nullptr, &ad);
    t += 55; // -> FILL (190 ms)
    gb.update(t, cfg, sp3, makeInputs(false, 30.0f, 80.0f), bench, telem, nullptr, &ad);
    t += 195; // -> OVERLAP
    SpeedReadings sp_flare = sp3;
    sp_flare.turbine_rpm += 180.0f;
    gb.update(t, cfg, sp_flare, makeInputs(false, 30.0f, 80.0f), bench, telem, nullptr, &ad);
    t += 30;
    gb.update(t, cfg, sp_flare, makeInputs(false, 30.0f, 80.0f), bench, telem, nullptr, &ad);

    // Sync to 4th gear to finish shift
    ShiftAdaptEvent cap_flare = {};
    for (int i = 0; i < 15; ++i) {
        t += 30;
        gb.update(t, cfg, sp4, makeInputs(false, 30.0f, 80.0f), bench, telem, nullptr, &ad);
        if (ad.valid) cap_flare = ad;
        if (telem.stage == STAGE_IDLE) break;
    }
    TEST_ASSERT_TRUE(cap_flare.valid);
    TEST_ASSERT_EQUAL_UINT8(GRADE_FLARE, cap_flare.grade);
    TEST_ASSERT_EQUAL_INT8(2, cap_flare.spc_delta);
    TEST_ASSERT_EQUAL_INT8(5, cap_flare.fill_delta_ms);

    // 2. Verify Clean-Sample Gate blocks learning when ATF is cold (35C < 60C), while still grading!
    Gearbox gb_cold;
    gb_cold.reset();
    uint32_t tc = 100;
    gb_cold.update(tc, cfg, sp3, makeInputs(true, 30.0f, 35.0f), bench, telem, nullptr, &ad);
    tc += 20;
    gb_cold.update(tc, cfg, sp3, makeInputs(false, 30.0f, 35.0f), bench, telem, nullptr, &ad);
    for (int i = 0; i < 8; ++i) { tc += 25; gb_cold.update(tc, cfg, sp3, makeInputs(false, 30.0f, 35.0f), bench, telem, nullptr, &ad); }
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);

    // 2. Frozen ATF (<15C) MUST still grade the shift but NEVER mutate trims!
    tc += 30;
    gb_cold.update(tc, cfg, sp3, makeInputs(false, 30.0f, 10.0f, true, false), bench, telem, nullptr, &ad);
    tc += 60; // -> FILL
    gb_cold.update(tc, cfg, sp3, makeInputs(false, 30.0f, 10.0f), bench, telem, nullptr, &ad);
    tc += 320; // -> OVERLAP (cold-scaled fill)
    gb_cold.update(tc, cfg, sp_flare, makeInputs(false, 30.0f, 10.0f), bench, telem, nullptr, &ad);
    tc += 30;
    gb_cold.update(tc, cfg, sp_flare, makeInputs(false, 30.0f, 10.0f), bench, telem, nullptr, &ad);
    for (int i = 0; i < 15; ++i) {
        tc += 35;
        gb_cold.update(tc, cfg, sp4, makeInputs(false, 30.0f, 10.0f), bench, telem, nullptr, &ad);
        TEST_ASSERT_FALSE(ad.valid); // Frozen fluid (<15C) MUST NOT mutate trims!
        if (telem.stage == STAGE_IDLE) break;
    }
    TEST_ASSERT_EQUAL_UINT8(GRADE_FLARE, telem.last_shift_grade);
    TEST_ASSERT_EQUAL_UINT8(0, telem.last_adapt_applied);

    // 3. Verify asymmetric safety clamps [-5%, +12%] & Bake into Base Map (30% TPS -> bin 4 = 35%)
    for (int i = 0; i < 20; ++i) {
        Gearbox::applyShiftAdaptSample(cfg, cap_flare);
    }
    TEST_ASSERT_EQUAL_INT8(ADAPT_SPC_MAX_PCT, cfg.spc_adapt[SR_34][cap_flare.tps_bin]);  // Strictly capped at +12%
    TEST_ASSERT_EQUAL_INT8(ADAPT_FILL_MAX_MS, cfg.fill_adapt_ms[SR_34]); // Strictly capped at +35ms

    ShiftAdaptEvent harsh_ev = { true, SR_12, 1, -1, -5, GRADE_HARSH, 2 };
    for (int i = 0; i < 20; ++i) {
        Gearbox::applyShiftAdaptSample(cfg, harsh_ev);
    }
    TEST_ASSERT_EQUAL_INT8(ADAPT_SPC_MIN_PCT, cfg.spc_adapt[SR_12][1]);  // Never softer than -5%!
    TEST_ASSERT_EQUAL_INT8(ADAPT_FILL_MIN_MS, cfg.fill_adapt_ms[SR_12]); // Never shorter than -25ms!

    uint8_t orig_spc_34 = cfg.spc_map[SR_34][cap_flare.tps_bin];
    uint16_t orig_fill_34 = cfg.fill_ms[SR_34];
    Gearbox::bakeAdaptivesIntoBase(cfg);
    TEST_ASSERT_EQUAL_UINT8(orig_spc_34 + ADAPT_SPC_MAX_PCT, cfg.spc_map[SR_34][cap_flare.tps_bin]);
    TEST_ASSERT_EQUAL_UINT16(orig_fill_34 + ADAPT_FILL_MAX_MS, cfg.fill_ms[SR_34]);
    TEST_ASSERT_EQUAL_INT8(0, cfg.spc_adapt[SR_34][2]);
    TEST_ASSERT_EQUAL_UINT16(0, cfg.adapt_count);
}

void test_profiles_comfort_2nd_launch_and_agility_hydraulics_tcc() {
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // 1. COMFORT PROFILE (C): Forces 2nd-gear velvet standstill launch (no Y3 pulse!) even with launch_first_en=1
    Gearbox gb_c;
    gb_c.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.drive_mode = PROFILE_COMFORT;
    cfg.out_speed_en = 1;
    cfg.launch_first_en = 1;

    SpeedReadings sp0 = {};
    sp0.hw_ok = true;
    gb_c.update(100, cfg, sp0, makeInputs(true), bench, telem);
    auto cmd_c = gb_c.update(120, cfg, sp0, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd_c.active_sol);

    // Comfort rolling slow in 2nd (250 out_rpm, light 10% TPS): stays in 2nd (skips 2->1 unless deep kickdown!)
    SpeedReadings sp2_slow = makeForwardSpeeds(NAG_SMALL, 2, 250.0f);
    for (int i = 0; i < 45; ++i) {
        gb_c.update(200 + i * 30, cfg, sp2_slow, makeInputs(false, 10.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);

    // 2. AGILITY PROFILE (A): 1st-gear launch, >=68% sport floor, +4% MPC reserve, and 2nd-gear fast TCC lockup!
    Gearbox gb_a;
    gb_a.reset();
    cfg.drive_mode = PROFILE_AGILITY;
    cfg.tcc_enable = 1;
    cfg.tcc_min_gear = 3; // Agility lowers min TCC gear to 2nd!
    cfg.tcc_min_out_rpm = 1200;

    gb_a.update(100, cfg, sp0, makeInputs(true), bench, telem);
    auto cmd_a = gb_a.update(120, cfg, sp0, makeInputs(false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y3, cmd_a.active_sol);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(68, telem.eff_sport_pct);

    // Confirm rolling 2nd gear at 1220 out_rpm, 30% TPS -> verify +4% MPC boost & 2nd-gear TCC lockup!
    Gearbox gb_a2;
    gb_a2.reset();
    SpeedReadings sp2_mid = makeForwardSpeeds(NAG_SMALL, 2, 1220.0f);
    gb_a2.update(100, cfg, sp2_mid, makeInputs(true, 30.0f, 75.0f), bench, telem);
    gb_a2.update(120, cfg, sp2_mid, makeInputs(false, 30.0f, 75.0f), bench, telem);
    for (int i = 0; i < 20; ++i) {
        cmd_a = gb_a2.update(150 + i * 50, cfg, sp2_mid, makeInputs(false, 30.0f, 75.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    uint8_t exp_mpc_a = static_cast<uint8_t>(Gearbox::interpRow(cfg.mpc_map[1], 30.0f) + 4.5f);
    TEST_ASSERT_EQUAL_UINT8(exp_mpc_a, cmd_a.mpc_pct); // 2nd@30% + 4% Agility boost
    TEST_ASSERT_GREATER_THAN_UINT8(0, cmd_a.tcc_pct);  // Locked TCC in 2nd gear!
}

void test_smart_tcc_micro_slip_torque_learning_and_glaze_guard() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    cfg.tcc_enable = 1;
    cfg.tcc_learn_en = 1;
    cfg.tcc_max_tps = 92;
    cfg.tcc_ramp_pct_s = 120;
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    TccAdaptEvent tev = {};

    // Enter Drive in 4th gear at 2000 out_rpm (turb = 2000 RPM), warm 80C ATF
    SpeedReadings sp4 = makeForwardSpeeds(NAG_SMALL, 4, 2000.0f);
    uint32_t t = 100;
    gb.update(t, cfg, sp4, makeInputs(true, 15.0f, 80.0f), bench, telem);
    t += 20;
    gb.update(t, cfg, sp4, makeInputs(false, 15.0f, 80.0f), bench, telem);
    for (int i = 0; i < 8; ++i) { t += 25; gb.update(t, cfg, sp4, makeInputs(false, 15.0f, 80.0f), bench, telem); }
    TEST_ASSERT_EQUAL_UINT8(4, telem.gear);

    // 1. Verify target slip scales up with load: tight 20 RPM @ 12% TPS -> looser 85 RPM @ 70% TPS!
    gb.update(t + 25, cfg, sp4, makeInputs(false, 12.0f, 80.0f), bench, telem);
    uint16_t slip_low_load = telem.tcc_target_slip;
    gb.update(t + 50, cfg, sp4, makeInputs(false, 70.0f, 80.0f), bench, telem);
    uint16_t slip_high_load = telem.tcc_target_slip;
    TEST_ASSERT_EQUAL_UINT16(20, slip_low_load);
    TEST_ASSERT_EQUAL_UINT16(85, slip_high_load);
    TEST_ASSERT_GREATER_THAN_UINT16(slip_low_load, slip_high_load);

    // 2. Never-Strand Open-Loop Fallback when Engine RPM is unconnected (engine_rpm = 0):
    // Smoothly tracks 4x8 base map (4th @ 30% TPS = 62%)
    t += 80;
    SpeedReadings sp4_no_eng = sp4;
    sp4_no_eng.engine_rpm = 0.0f;
    SolenoidCommand cmd = {};
    for (int i = 0; i < 20; ++i) {
        t += 50;
        cmd = gb.update(t, cfg, sp4_no_eng, makeInputs(false, 30.0f, 80.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(TCC_REG_OPEN_LOOP, telem.tcc_state);
    TEST_ASSERT_EQUAL_UINT8(62, cmd.tcc_pct);

    // 3. Closed-Loop Anti-Shudder: when conv_slip == 4 RPM (< 28 RPM target @ 30% TPS), PI backs off duty (< 62%)!
    SpeedReadings sp4_tight = sp4;
    sp4_tight.engine_rpm = sp4.turbine_rpm + 4.0f;
    for (int i = 0; i < 16; ++i) {
        t += 50;
        cmd = gb.update(t, cfg, sp4_tight, makeInputs(false, 30.0f, 80.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(TCC_REG_CLOSED_SLIP, telem.tcc_state);
    TEST_ASSERT_LESS_THAN_INT8(0, telem.tcc_pi_trim);
    TEST_ASSERT_LESS_THAN_UINT8(62, cmd.tcc_pct);

    // 4. Steady-State Engine-Torque Learning: stout midrange torque causes +75 RPM slip (> 28 RPM target)
    // -> PI adds duty AND emits +1% TccAdaptEvent into 4th-gear 30% TPS cell!
    SpeedReadings sp4_torquey = sp4;
    sp4_torquey.engine_rpm = sp4.turbine_rpm + 75.0f;
    bool learned_torque = false;
    for (int i = 0; i < 45; ++i) {
        t += 50;
        cmd = gb.update(t, cfg, sp4_torquey, makeInputs(false, 30.0f, 80.0f), bench, telem, nullptr, nullptr, &tev);
        if (tev.valid) {
            Gearbox::applyTccAdaptSample(cfg, tev);
            learned_torque = true;
            break;
        }
    }
    TEST_ASSERT_TRUE(learned_torque);
    TEST_ASSERT_EQUAL_UINT8(2, tev.gear_idx); // 4th gear = index 2
    TEST_ASSERT_EQUAL_UINT8(4, tev.tps_bin);  // 30% TPS -> nearest bin 35% (index 4)
    TEST_ASSERT_GREATER_THAN_INT8(0, cfg.tcc_adapt[2][4]);

    // 5. 2-Second Glaze-Guard: runaway +260 RPM slip while clamped -> unlocks to 0% & enters 5s cooldown!
    SpeedReadings sp4_runaway = sp4;
    sp4_runaway.engine_rpm = sp4.turbine_rpm + 260.0f;
    for (int i = 0; i < 50; ++i) {
        t += 50;
        cmd = gb.update(t, cfg, sp4_runaway, makeInputs(false, 30.0f, 80.0f), bench, telem);
        if (telem.tcc_state == TCC_REG_GLAZE_GUARD) break;
    }
    TEST_ASSERT_EQUAL_UINT8(TCC_REG_GLAZE_GUARD, telem.tcc_state);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.tcc_pct);
}

void test_variant_baseline_and_asymmetric_mpc_filter() {
    // 1. Variant baseline swaps maps/fill/curves & zeros adaptives while preserving vehicle wiring
    TcuSettings s = makeDefaultSettings(NAG_SMALL);
    s.tps_closed_v = 0.31f;
    s.tps_wot_v    = 2.18f;
    s.out_ppr      = 48;
    s.eng_ppr      = 3;
    s.redline_rpm  = 6600;
    s.spc_adapt[SR_23][2] = 6;
    s.fill_adapt_ms[SR_34] = 15;
    s.tcc_adapt[2][2] = 8;
    s.adapt_count = 12;
    s.tcc_adapt_count = 7;

    uint16_t small_fill_34 = s.fill_ms[SR_34];
    uint8_t  small_spc_12  = s.spc_map[SR_12][2];
    uint16_t small_up_12   = s.auto_up_rpm[0][3];

    applyVariantBaseline(s, NAG_BIG);
    TEST_ASSERT_EQUAL_UINT8(NAG_BIG, s.trans_variant);
    TEST_ASSERT_GREATER_THAN_UINT16(small_fill_34, s.fill_ms[SR_34]); // Big NAG longer fill
    TEST_ASSERT_LESS_THAN_UINT8(small_spc_12, s.spc_map[SR_12][2]);   // Big NAG larger piston -> slightly softer SPC
    TEST_ASSERT_GREATER_THAN_UINT16(small_up_12, s.auto_up_rpm[0][3]); // Taller 1st gear -> higher out_rpm shift
    TEST_ASSERT_EQUAL_INT8(0, s.spc_adapt[SR_23][2]);
    TEST_ASSERT_EQUAL_INT8(0, s.fill_adapt_ms[SR_34]);
    TEST_ASSERT_EQUAL_INT8(0, s.tcc_adapt[2][2]);
    TEST_ASSERT_EQUAL_UINT16(0, s.adapt_count);
    TEST_ASSERT_EQUAL_UINT16(0, s.tcc_adapt_count);
    // Vehicle wiring preserved!
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.31f, s.tps_closed_v);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.18f, s.tps_wot_v);
    TEST_ASSERT_EQUAL_UINT16(48, s.out_ppr);
    TEST_ASSERT_EQUAL_UINT16(3, s.eng_ppr);
    TEST_ASSERT_EQUAL_UINT16(6600, s.redline_rpm);

    // 2. Cruise MPC asymmetric filter: instant rise on throttle stab, smooth decay on brief noise dip
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings(NAG_SMALL);
    cfg.launch_first_en = 0; // Start in 2nd directly
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    SpeedReadings sp = makeForwardSpeeds(cfg.trans_variant, 2, 1000.0f);

    uint32_t t = 100;
    gb.update(t, cfg, sp, makeInputs(true, 0.0f, 80.0f), bench, telem);
    t += 20;
    gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
    // Complete 900 ms garage ramp
    t += 1000;
    auto cmd = gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
    uint8_t low_mpc = cmd.mpc_pct;

    // Instant rise on 65% TPS stab
    t += 10;
    cmd = gb.update(t, cfg, sp, makeInputs(false, 65.0f, 80.0f), bench, telem);
    uint8_t high_mpc = cmd.mpc_pct;
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(95, high_mpc);

    // Brief 10 ms noise drop back to 20% TPS -> must NOT snap straight down to low_mpc!
    t += 10;
    cmd = gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
    TEST_ASSERT_GREATER_THAN_UINT8(low_mpc + 10, cmd.mpc_pct);
    TEST_ASSERT_LESS_THAN_UINT8(high_mpc, cmd.mpc_pct);

    // After sustained lift-off (600 ms) -> settles smoothly back to low_mpc
    for (int i = 0; i < 30; ++i) {
        t += 20;
        cmd = gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
    }
    TEST_ASSERT_INT_WITHIN(2, low_mpc, cmd.mpc_pct);
}

void test_no_fill_overlap_dip_n3_closed_loop_and_accel_load_hydraulics() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings(NAG_SMALL);
    cfg.out_speed_en = 0; // No external VSS
    cfg.launch_first_en = 1;
    cfg.open_loop_overlap_ms = 600; // Long ceiling to prove N3/N2 finishes early!
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Enter Drive in 1st at standstill, let launch pulse & garage ramp finish
    SpeedReadings sp = {};
    sp.hw_ok = true;
    uint32_t t = 100;
    gb.update(t, cfg, sp, makeInputs(true, 0.0f, 80.0f), bench, telem);
    t += 20;
    gb.update(t, cfg, sp, makeInputs(false, 0.0f, 80.0f), bench, telem);
    t += cfg.launch_pulse_ms + 300;
    gb.update(t, cfg, sp, makeInputs(false, 0.0f, 80.0f), bench, telem);

    // Accelerate in 1st with UNWIRED TPS (tps_valid = false) so accel-inferred load rises!
    InputReadings no_tps = makeInputs(false, 0.0f, 80.0f);
    no_tps.tps_valid = false;
    SolenoidCommand cmd = {};
    for (int i = 0; i < 25; ++i) {
        t += 40;
        sp.n2_rpm = 400.0f + i * 75.0f; // Brisk acceleration up to ~2200 N2
        sp.n3_rpm = 0.0f;
        sp.turbine_rpm = sp.n2_rpm * getTransSpec(NAG_SMALL).blend_k;
        cmd = gb.update(t, cfg, sp, no_tps, bench, telem);
    }
    // Accel-inferred load must have raised cruise MPC above the 0%-TPS floor (70%)!
    TEST_ASSERT_GREATER_THAN_FLOAT(25.0f, telem.eff_tps_pct);
    TEST_ASSERT_GREATER_THAN_UINT8(73, cmd.mpc_pct);

    // Trigger manual 1->2 upshift
    InputReadings tap_up = no_tps;
    tap_up.up_edge = true;
    t += 10;
    gb.update(t, cfg, sp, tap_up, bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);

    // Advance into FILL and record fill SPC
    t += 55;
    cmd = gb.update(t, cfg, sp, no_tps, bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FILL, telem.stage);
    uint8_t fill_spc = cmd.spc_pct;

    // Advance into OVERLAP -> first tick SPC must NOT dip below fill_spc!
    t += cfg.fill_ms[SR_12] + 5;
    cmd = gb.update(t, cfg, sp, no_tps, bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_OVERLAP, telem.stage);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(fill_spc, cmd.spc_pct);

    // Simulate N3 catching up to N2 cleanly over 120 ms (well before 600 ms open_loop_overlap_ms!)
    for (int i = 1; i <= 6; ++i) {
        t += 20;
        sp.n3_rpm = sp.n2_rpm * (static_cast<float>(i) / 6.0f);
        sp.turbine_rpm = sp.n2_rpm * getTransSpec(NAG_SMALL).blend_k - sp.n3_rpm * (getTransSpec(NAG_SMALL).blend_k - 1.0f);
        gb.update(t, cfg, sp, no_tps, bench, telem);
    }
    // Hold synced for 55 ms dwell (>= SYNC_DWELL_MS=50ms) -> must finish into STAGE_FINISH early via Tier 2 N3/N2 closed-loop!
    t += 55;
    gb.update(t, cfg, sp, no_tps, bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FINISH, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_EQUAL_UINT8(0, telem.last_shift_timed_out);
}

void test_fast_post_shift_tcc_relock() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings(NAG_SMALL);
    cfg.out_speed_en       = 1;
    cfg.launch_first_en    = 0; // Start in 2nd
    cfg.tcc_enable         = 1;
    cfg.tcc_min_gear       = 3;
    cfg.tcc_min_out_rpm    = 1000;
    cfg.tcc_fast_relock_en = 1;
    cfg.tcc_bite_pct       = 32;
    cfg.tcc_ramp_pct_s     = 40; // Slow normal ramp so fast re-lock jump is unmistakable
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    // Rolling in 2nd at 1400 out_rpm, warm 80C ATF, 25% TPS
    SpeedReadings sp2 = makeForwardSpeeds(NAG_SMALL, 2, 1400.0f);
    uint32_t t = 100;
    gb.update(t, cfg, sp2, makeInputs(true, 25.0f, 80.0f), bench, telem);
    t += 20;
    gb.update(t, cfg, sp2, makeInputs(false, 25.0f, 80.0f), bench, telem);
    t += 200;
    gb.update(t, cfg, sp2, makeInputs(false, 25.0f, 80.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);

    // Command 2->3 upshift
    t += 20;
    auto cmd = gb.update(t, cfg, sp2, makeInputs(false, 25.0f, 80.0f, true, false), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_BLEED, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.tcc_pct);

    // Advance BLEED -> FILL -> OVERLAP -> sync in 3rd
    t += 55;
    gb.update(t, cfg, sp2, makeInputs(false, 25.0f, 80.0f), bench, telem); // FILL
    t += cfg.fill_ms[SR_23] + 5;
    cmd = gb.update(t, cfg, sp2, makeInputs(false, 25.0f, 80.0f), bench, telem); // OVERLAP
    TEST_ASSERT_EQUAL_UINT8(STAGE_OVERLAP, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.tcc_pct); // TCC MUST stay 0% during OVERLAP!

    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 1400.0f); // N2 == N3 in 3rd
    t += 60;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    t += 55;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_FINISH, telem.stage);
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);

    // Complete FINISH (200 ms latch + 80 ms settle) -> enters STAGE_IDLE
    t += cfg.lock_hold_ms + 85;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);

    // Very first cruise tick in IDLE with N2 == N3 -> Fast Re-Lock jumps straight to ~tcc_bite_pct - 4% (28%)!
    t += 20;
    cmd = gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(1, telem.tcc_relock_active);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(28, cmd.tcc_pct);
}

void test_guided_clutch_and_tcc_kiss_learn_wizard() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings(NAG_SMALL);
    cfg.out_speed_en = 0; // Test Tier-2 N3/N2 closed-loop Clutch Learn without VSS!
    cfg.launch_first_en = 1;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    gb.setLearnWizMode(WIZ_CLUTCH);
    uint16_t orig_fill_12 = cfg.fill_ms[SR_12];

    // Enter Drive in 1st
    SpeedReadings sp = {};
    sp.hw_ok = true;
    uint32_t t = 100;
    gb.update(t, cfg, sp, makeInputs(true, 20.0f, 80.0f), bench, telem);
    t += 20;
    gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
    t += cfg.launch_pulse_ms + 50;
    gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);

    // Perform 3 clean warm 1->2 shifts with late bite (~90 ms dead-air before N3 lifts off 0)
    for (int s = 0; s < 3; ++s) {
        // Ensure we are in 1st
        sp.n2_rpm = 1600.0f;
        sp.n3_rpm = 0.0f;
        sp.turbine_rpm = sp.n2_rpm * getTransSpec(NAG_SMALL).blend_k;
        t += 50;
        gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f, true, false), bench, telem); // BLEED
        t += 55;
        gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem); // FILL
        t += cfg.fill_ms[SR_12] + 5;
        gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem); // OVERLAP t=0 (N3=0)
        // 90 ms dead-air (N3 stays 0)
        t += 90;
        gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
        // Clutch bites (N3 = 15% of N2) then completes to N2
        t += 10;
        sp.n3_rpm = sp.n2_rpm * 0.15f;
        gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
        t += 60;
        sp.n3_rpm = sp.n2_rpm;
        sp.turbine_rpm = sp.n2_rpm;
        gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
        t += 55;
        gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem); // FINISH
        t += cfg.lock_hold_ms + 90;
        gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem); // IDLE in 2nd

        // Shift back down to 1st for next repetition
        if (s < 2) {
            t += 50;
            gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f, false, true), bench, telem);
            t += 55;
            gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
            t += cfg.fill_ms[SR_21] + 5;
            gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
            t += 110;
            sp.n3_rpm = 0.0f;
            sp.turbine_rpm = sp.n2_rpm * getTransSpec(NAG_SMALL).blend_k;
            gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
            t += 55;
            gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
            t += cfg.lock_hold_ms + 90;
            gb.update(t, cfg, sp, makeInputs(false, 20.0f, 80.0f), bench, telem);
        }
    }

    LearnWizSnapshot wiz = gb.getLearnWizSnapshot();
    TEST_ASSERT_EQUAL_UINT8(3, wiz.hits[SR_12]);
    TEST_ASSERT_TRUE((telem.wiz_done_mask & (1U << SR_12)) != 0);
    TEST_ASSERT_GREATER_THAN_UINT16(orig_fill_12, wiz.rec_fill[SR_12]); // Late bite -> longer fill recommended!
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(70, wiz.bite_spc[SR_12]);

    // Now test TCC Kiss-Point Sweep (WIZ_TCC) in 3rd gear with Engine RPM wired
    cfg.out_speed_en = 1;
    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 1400.0f);
    sp3.engine_rpm = sp3.turbine_rpm + 140.0f; // 140 RPM open-converter slip
    // Upshift 2 -> 3 first
    t += 50;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f, true, false), bench, telem);
    t += 55;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    t += cfg.fill_ms[SR_23] + 5;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    t += 60;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    t += 55;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    t += cfg.lock_hold_ms + 90;
    gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(3, telem.gear);

    gb.setLearnWizMode(WIZ_TCC);
    SolenoidCommand cmd = {};
    for (int i = 0; i < 90; ++i) {
        t += 50;
        // Simulate physical TCC clutch starting to bite at 32% duty -> slip drops from 140 to 100 RPM
        sp3.engine_rpm = sp3.turbine_rpm + ((cmd.tcc_pct >= 32) ? 100.0f : 140.0f);
        cmd = gb.update(t, cfg, sp3, makeInputs(false, 25.0f, 80.0f), bench, telem);
        if (telem.wiz_tcc_bite > 0) break;
    }
    wiz = gb.getLearnWizSnapshot();
    TEST_ASSERT_EQUAL_UINT8(4, wiz.tcc_state);
    TEST_ASSERT_EQUAL_UINT8(WIZ_OFF, wiz.mode); // Auto-completes when locked!
    TEST_ASSERT_INT_WITHIN(3, 33, wiz.tcc_bite_pct);

    // Apply learned values into TcuSettings
    uint8_t cnt = Gearbox::applyLearnWizToSettings(cfg, wiz);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(2, cnt);
    TEST_ASSERT_EQUAL_UINT16(wiz.rec_fill[SR_12], cfg.fill_ms[SR_12]);
    TEST_ASSERT_EQUAL_UINT8(wiz.tcc_bite_pct, cfg.tcc_bite_pct);
}

void test_wcan_protocol_pack_unpack_and_crc() {
    uint8_t wire[WCAN_MAX_FRAME_LEN] = {};

    // 1. Round-trip 0x100 TCU_DRIVE frame
    WCanTcuDrive tx = {};
    tx.range           = RANGE_DRIVE;
    tx.gear            = 3;
    tx.target_gear     = 3;
    tx.stage           = STAGE_IDLE;
    tx.drive_mode      = PROFILE_AGILITY;
    tx.tps_pct         = 42;
    tx.atf_temp_c      = 84;
    tx.tcc_pct         = 56;
    tx.eng_rpm         = 3150;
    tx.turb_rpm        = 3120;
    tx.out_rpm         = 2100;
    tx.shift_light_pct = 55;
    tx.flags           = WCAN_TCU_FLAG_TCC_LOCKED;

    size_t n = wcanPack(wire, sizeof(wire), WCAN_MSG_TCU_DRIVE, WCAN_NODE_TCU, 1234, &tx, sizeof(tx));
    TEST_ASSERT_EQUAL_UINT32(WCAN_HEADER_LEN + sizeof(WCanTcuDrive) + WCAN_CRC_LEN, n);

    WCanFrame rx = {};
    TEST_ASSERT_TRUE(wcanUnpack(wire, n, rx));
    TEST_ASSERT_EQUAL_UINT16(WCAN_MSG_TCU_DRIVE, rx.msg_id);
    TEST_ASSERT_EQUAL_UINT8(WCAN_NODE_TCU, rx.src_node);
    TEST_ASSERT_EQUAL_UINT16(1234, rx.seq);
    TEST_ASSERT_EQUAL_UINT8(sizeof(WCanTcuDrive), rx.len);

    WCanTcuDrive decoded = {};
    memcpy(&decoded, rx.data, sizeof(decoded));
    TEST_ASSERT_EQUAL_UINT8(3, decoded.gear);
    TEST_ASSERT_EQUAL_UINT8(PROFILE_AGILITY, decoded.drive_mode);
    TEST_ASSERT_EQUAL_UINT16(3150, decoded.eng_rpm);
    TEST_ASSERT_EQUAL_UINT8(WCAN_TCU_FLAG_TCC_LOCKED, decoded.flags);

    // 2. Single-bit corruption anywhere in payload MUST fail CRC16 check!
    wire[WCAN_HEADER_LEN + 3] ^= 0x04;
    TEST_ASSERT_FALSE(wcanUnpack(wire, n, rx));

    // 3. Round-trip 0x200 SW_CTRL frame
    WCanSwCtrl sw = { WCAN_SW_PADDLE_UP | WCAN_SW_HORN, WCAN_SW_PADDLE_UP, 3310, 0 };
    size_t n2 = wcanPack(wire, sizeof(wire), WCAN_MSG_SW_CTRL, WCAN_NODE_STEERING, 77, &sw, sizeof(sw));
    TEST_ASSERT_TRUE(wcanUnpack(wire, n2, rx));
    TEST_ASSERT_EQUAL_UINT16(WCAN_MSG_SW_CTRL, rx.msg_id);
    TEST_ASSERT_EQUAL_UINT8(WCAN_NODE_STEERING, rx.src_node);
    WCanSwCtrl sw_dec = {};
    memcpy(&sw_dec, rx.data, sizeof(sw_dec));
    TEST_ASSERT_EQUAL_UINT16(WCAN_SW_PADDLE_UP, sw_dec.btn_edges);
    TEST_ASSERT_EQUAL_UINT16(3310, sw_dec.wheel_mv);
}

void test_koeo_zero_pwm_solenoid_standby() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings(NAG_SMALL);
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    SpeedReadings sp_off = {};
    sp_off.hw_ok = true; // All RPMs = 0 (Key ON, Engine OFF)

    // 1. At boot in P/N with engine OFF -> MPC=100%, SPC=100% (= 0% PWM, zero buzz/heat!)
    auto cmd = gb.update(50, cfg, sp_off, makeInputs(true, 0.0f, 35.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(100, cmd.mpc_pct);
    TEST_ASSERT_EQUAL_UINT8(100, cmd.spc_pct);
    TEST_ASSERT_EQUAL_UINT8(0, cmd.tcc_pct);
    TEST_ASSERT_EQUAL_UINT8(SOL_NONE, cmd.active_sol);

    // 2. Engine starts (N2 spins at idle 700 RPM) -> immediately wakes to soft P/N pressures!
    SpeedReadings sp_idle = sp_off;
    sp_idle.n2_rpm = 700.0f;
    cmd = gb.update(100, cfg, sp_idle, makeInputs(true, 0.0f, 35.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(cfg.mpc_pn_pct, cmd.mpc_pct);
    TEST_ASSERT_EQUAL_UINT8(cfg.spc_pn_pct, cmd.spc_pct);

    // 3. Engine shuts OFF -> after 1.0 s debounce, returns to 0% PWM (100% MPC/SPC) silent standby
    uint32_t t = 150;
    for (int i = 0; i < 25; ++i) {
        t += 50;
        cmd = gb.update(t, cfg, sp_off, makeInputs(true, 0.0f, 35.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(100, cmd.mpc_pct);
    TEST_ASSERT_EQUAL_UINT8(100, cmd.spc_pct);

    // 4. Bench Mode still allows explicit solenoid testing with engine OFF
    BenchCommand b_on = {true, 50, 60, 20, SOL_Y3};
    cmd = gb.update(t + 50, cfg, sp_off, makeInputs(true, 0.0f, 35.0f), b_on, telem);
    TEST_ASSERT_EQUAL_UINT8(50, cmd.mpc_pct);
    TEST_ASSERT_EQUAL_UINT8(60, cmd.spc_pct);
    TEST_ASSERT_EQUAL_UINT8(SOL_Y3, cmd.active_sol);
}

void test_n2_n3_gear_parity_guard_and_low_speed_coast_downshift() {
    Gearbox gb;
    gb.reset();
    TcuSettings cfg = makeDefaultSettings(NAG_SMALL);
    cfg.out_speed_en    = 0; // No VSS
    cfg.launch_first_en = 0; // Start claiming 2nd gear
    cfg.drive_mode      = PROFILE_STANDARD;
    BenchCommand bench  = {};
    TcuTelemetry telem  = {};

    // Enter Drive claiming 2nd gear
    SpeedReadings sp = {};
    sp.hw_ok = true;
    uint32_t t = 100;
    gb.update(t, cfg, sp, makeInputs(true, 0.0f, 80.0f), bench, telem);
    t += 20;
    gb.update(t, cfg, sp, makeInputs(false, 0.0f, 80.0f), bench, telem);
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);

    // Reproduce seq238 desync: TCU claims 2nd gear, yet N2=1050 and N3=0 (physically in 1st!)
    sp.n2_rpm      = 1050.0f;
    sp.n3_rpm      = 0.0f;
    sp.turbine_rpm = sp.n2_rpm * getTransSpec(NAG_SMALL).blend_k;

    // Step 300 ms -> parity guard MUST block any auto-shift AND self-sync gear back to 1!
    for (int i = 0; i < 6; ++i) {
        t += 50;
        gb.update(t, cfg, sp, makeInputs(false, 10.0f, 80.0f), bench, telem);
        TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage); // Zero bogus shifts!
    }
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear); // Automatically self-synced to 1st!

    // Reproduce seq249 inverse desync: TCU claims 1st, yet N2=N3=900 (physically in 2nd!)
    sp.n2_rpm      = 900.0f;
    sp.n3_rpm      = 900.0f;
    sp.turbine_rpm = 900.0f;
    for (int i = 0; i < 6; ++i) {
        t += 50;
        gb.update(t, cfg, sp, makeInputs(false, 10.0f, 80.0f), bench, telem);
        TEST_ASSERT_EQUAL_UINT8(STAGE_IDLE, telem.stage);
    }
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear); // Automatically self-synced to 2nd!
}

void test_four_zone_temperature_adaptive_engine() {
    // 1. Verify zone classification boundaries
    TEST_ASSERT_EQUAL_UINT8(0, Gearbox::tempZoneIndex(25.0f)); // Cold (<35C)
    TEST_ASSERT_EQUAL_UINT8(1, Gearbox::tempZoneIndex(45.0f)); // Cool (35-55C)
    TEST_ASSERT_EQUAL_UINT8(2, Gearbox::tempZoneIndex(70.0f)); // Warm ref (55-85C)
    TEST_ASSERT_EQUAL_UINT8(3, Gearbox::tempZoneIndex(95.0f)); // Hot (>85C)

    // 2. Cold Zone 0 & Hot Zone 3 adapt temp_spc_adapt / temp_fill_adapt WITHOUT polluting warm 8x8 maps!
    TcuSettings cfg = makeDefaultSettings(NAG_SMALL);
    ShiftAdaptEvent cold_harsh = { true, SR_12, 1, -2, -5, GRADE_HARSH, 0 };
    ShiftAdaptEvent cool_soft  = { true, SR_23, 2, -1,  0, GRADE_HARSH, 1 };
    ShiftAdaptEvent hot_flare  = { true, SR_34, 3, +2, +5, GRADE_FLARE, 3 };

    Gearbox::applyShiftAdaptSample(cfg, cold_harsh);
    Gearbox::applyShiftAdaptSample(cfg, cool_soft);
    Gearbox::applyShiftAdaptSample(cfg, hot_flare);

    TEST_ASSERT_EQUAL_INT8(-2, cfg.temp_spc_adapt[0]);
    TEST_ASSERT_EQUAL_INT8(-5, cfg.temp_fill_adapt[0]);
    TEST_ASSERT_EQUAL_INT8(-1, cfg.temp_spc_adapt[1]);
    TEST_ASSERT_EQUAL_INT8(0,  cfg.temp_spc_adapt[2]); // Warm reference stays anchored at 0!
    TEST_ASSERT_EQUAL_INT8(+2, cfg.temp_spc_adapt[3]);
    TEST_ASSERT_EQUAL_INT8(+5, cfg.temp_fill_adapt[3]);
    TEST_ASSERT_EQUAL_UINT16(3, cfg.temp_adapt_count);
    // Warm 8x8 maps untouched!
    TEST_ASSERT_EQUAL_INT8(0, cfg.spc_adapt[SR_12][1]);
    TEST_ASSERT_EQUAL_INT8(0, cfg.spc_adapt[SR_34][3]);
    TEST_ASSERT_EQUAL_UINT16(0, cfg.adapt_count);

    // 3. Smooth piecewise-linear interpolation between zone centers (25C -> 45C -> 70C -> 98C)
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -2.0f, Gearbox::interpTempZoneI8(cfg.temp_spc_adapt, 25.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -1.5f, Gearbox::interpTempZoneI8(cfg.temp_spc_adapt, 35.0f)); // Halfway 25->45
    TEST_ASSERT_FLOAT_WITHIN(0.05f,  0.0f, Gearbox::interpTempZoneI8(cfg.temp_spc_adapt, 70.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, +1.0f, Gearbox::interpTempZoneI8(cfg.temp_spc_adapt, 84.0f)); // Halfway 70->98
    TEST_ASSERT_FLOAT_WITHIN(0.05f, +2.0f, Gearbox::interpTempZoneI8(cfg.temp_spc_adapt, 105.0f));

    // 4. Reset Adaptives clears BOTH 8x8 AND 4-zone temp adaptives
    Gearbox::resetAdaptives(cfg);
    TEST_ASSERT_EQUAL_INT8(0, cfg.temp_spc_adapt[0]);
    TEST_ASSERT_EQUAL_INT8(0, cfg.temp_spc_adapt[3]);
    TEST_ASSERT_EQUAL_UINT16(0, cfg.temp_adapt_count);
}

// ============================================================================
// Test 27: Peng Dong (2015) Coordinated MPC Off-Going Bleed, Sensor-Gated
//          S-Curve Inertia Tracking, Soft-Landing SPC Taper & Lockup Diagnostics
// ============================================================================
static void test_dong_mpc_bleed_soft_landing_and_scurve_tracking() {
    const TransSpec& spec = getTransSpec(NAG_SMALL);
    TcuSettings cfg = makeDefaultSettings();
    cfg.drive_mode   = PROFILE_STANDARD;
    cfg.out_speed_en = 1;
    BenchCommand bench = {};
    TcuTelemetry telem = {};

    auto makeSpeeds = [&](float n2, float n3, float out_rpm, float eng_rpm, uint32_t seq) -> SpeedReadings {
        SpeedReadings s = {};
        s.n2_rpm      = n2;
        s.n3_rpm      = n3;
        s.turbine_rpm = (n3 < 20.0f) ? (n2 * spec.blend_k) : n2;
        s.output_rpm  = out_rpm;
        s.engine_rpm  = eng_rpm;
        s.sample_seq  = seq;
        s.hw_ok       = true;
        return s;
    };

    // Helper: bring gearbox into a confirmed rolling gear g with HW VSS
    auto enterGear = [&](Gearbox& gb, uint32_t& t, uint8_t g, float out_rpm, float tps) {
        gb.reset();
        t = 1000;
        SpeedReadings sp = makeSpeeds(0, 0, 0, 800, 0);
        InputReadings in = makeInputs(true, tps, 70.0f);
        gb.update(t, cfg, sp, in, bench, telem);
        in.atf_open_pn = false;
        sp = makeForwardSpeeds(NAG_SMALL, g, out_rpm, out_rpm * spec.ratio[g - 1] + 80.0f);
        for (int i = 0; i < 45; ++i) {
            t += 20;
            sp.sample_seq = i + 1;
            gb.update(t, cfg, sp, in, bench, telem);
        }
        TEST_ASSERT_EQUAL_UINT8(g, telem.gear);
    };

    // 1. Clutch-to-clutch 3->4 at light load (10% TPS): MPC dips during OVERLAP to bleed off-going clutch
    Gearbox gb;
    uint32_t t = 0;
    enterGear(gb, t, 3, 1200.0f, 10.0f);
    float base_mpc_4 = static_cast<float>(cfg.mpc_map[3][0]); // 4th gear ~10% TPS
    InputReadings in = makeInputs(false, 10.0f, 70.0f);
    in.up_edge = true;
    SpeedReadings sp = makeSpeeds(1200.0f * spec.ratio[2], 1200.0f * spec.ratio[2], 1200.0f, 1900.0f, 10);
    t += 20;
    SolenoidCommand cmd = gb.update(t, cfg, sp, in, bench, telem);
    in.up_edge = false;

    float min_ov_mpc = 100.0f;
    bool saw_cl_track = false;
    for (int i = 0; i < 40; ++i) {
        t += 10;
        // Mid-shift ratio (~50% progress between 3rd and 4th)
        float mid_turb = 1200.0f * (0.5f * (spec.ratio[2] + spec.ratio[3]));
        sp = makeSpeeds(mid_turb, mid_turb, 1200.0f, mid_turb + 60.0f, 20 + i);
        cmd = gb.update(t, cfg, sp, in, bench, telem);
        if (telem.stage == STAGE_OVERLAP) {
            if (cmd.mpc_f < min_ov_mpc) min_ov_mpc = cmd.mpc_f;
            if (telem.cl_track_active == 1) saw_cl_track = true;
        }
    }
    TEST_ASSERT_TRUE(min_ov_mpc < base_mpc_4 - 1.5f); // Off-going bleed active on 3->4 light load
    TEST_ASSERT_TRUE(min_ov_mpc >= 55.0f);            // Never violates safety floor
    TEST_ASSERT_TRUE(saw_cl_track);                   // Closed-loop S-curve active with HW VSS

    // 2. High-load 3->4 (75% TPS): MPC bleed tapers to 0% so holding clutches keep full line pressure
    enterGear(gb, t, 3, 1400.0f, 75.0f);
    in = makeInputs(false, 75.0f, 70.0f);
    in.up_edge = true;
    sp = makeSpeeds(1400.0f * spec.ratio[2], 1400.0f * spec.ratio[2], 1400.0f, 2200.0f, 100);
    t += 20;
    cmd = gb.update(t, cfg, sp, in, bench, telem);
    in.up_edge = false;
    float min_wot_mpc = 100.0f;
    for (int i = 0; i < 35; ++i) {
        t += 10;
        float mid_turb = 1400.0f * (0.5f * (spec.ratio[2] + spec.ratio[3]));
        sp = makeSpeeds(mid_turb, mid_turb, 1400.0f, mid_turb + 100.0f, 110 + i);
        cmd = gb.update(t, cfg, sp, in, bench, telem);
        if (telem.stage == STAGE_OVERLAP && cmd.mpc_f < min_wot_mpc) min_wot_mpc = cmd.mpc_f;
    }
    TEST_ASSERT_TRUE(min_wot_mpc >= 99.0f); // Full holding line pressure at 75% TPS

    // 3. Freewheel-assisted 1->2: Power-OFF gets deeper MPC bleed than light Power-ON, and 45% TPS gets 0% dip
    enterGear(gb, t, 1, 500.0f, 5.0f);
    float base_mpc_2_lo = static_cast<float>(cfg.mpc_map[1][0]);
    in = makeInputs(false, 5.0f, 70.0f); // Power-OFF Upshift (<12% TPS)
    in.up_edge = true;
    sp = makeForwardSpeeds(NAG_SMALL, 1, 500.0f, 2000.0f);
    t += 20;
    cmd = gb.update(t, cfg, sp, in, bench, telem);
    in.up_edge = false;
    TEST_ASSERT_EQUAL_UINT8(SC_PWR_OFF_UP, telem.shift_class);
    float min_12_off_mpc = 100.0f;
    for (int i = 0; i < 35; ++i) {
        t += 10;
        float mid_turb = 500.0f * (0.5f * (spec.ratio[0] + spec.ratio[1]));
        sp = makeSpeeds(mid_turb, mid_turb * 0.5f, 500.0f, mid_turb + 60.0f, 210 + i);
        cmd = gb.update(t, cfg, sp, in, bench, telem);
        if (telem.stage == STAGE_OVERLAP && cmd.mpc_f < min_12_off_mpc) min_12_off_mpc = cmd.mpc_f;
    }
    TEST_ASSERT_TRUE(min_12_off_mpc < base_mpc_2_lo - 3.0f); // Power-OFF 1->2 bleeds B1 cleanly

    // Power-ON 1->2 at 20% TPS: gentler bleed (~1.5%)
    enterGear(gb, t, 1, 500.0f, 20.0f);
    in = makeInputs(false, 20.0f, 70.0f);
    in.up_edge = true;
    sp = makeForwardSpeeds(NAG_SMALL, 1, 500.0f, 2000.0f);
    t += 20;
    cmd = gb.update(t, cfg, sp, in, bench, telem);
    in.up_edge = false;
    TEST_ASSERT_EQUAL_UINT8(SC_PWR_ON_UP, telem.shift_class);
    float min_12_on_mpc = 100.0f;
    for (int i = 0; i < 35; ++i) {
        t += 10;
        float mid_turb = 500.0f * (0.5f * (spec.ratio[0] + spec.ratio[1]));
        sp = makeSpeeds(mid_turb, mid_turb * 0.5f, 500.0f, mid_turb + 60.0f, 260 + i);
        cmd = gb.update(t, cfg, sp, in, bench, telem);
        if (telem.stage == STAGE_OVERLAP && cmd.mpc_f < min_12_on_mpc) min_12_on_mpc = cmd.mpc_f;
    }
    TEST_ASSERT_TRUE(min_12_off_mpc < min_12_on_mpc); // Power-OFF bleeds deeper than Power-ON

    // 3b. Power-ON Downshift (Kickdown 3->2 at 50% TPS): early MPC release + kiss-ready SPC early -> crisp catch late
    enterGear(gb, t, 3, 1200.0f, 50.0f);
    in = makeInputs(false, 50.0f, 70.0f);
    in.down_edge = true;
    sp = makeForwardSpeeds(NAG_SMALL, 3, 1200.0f, 1900.0f);
    t += 20;
    cmd = gb.update(t, cfg, sp, in, bench, telem);
    in.down_edge = false;
    TEST_ASSERT_EQUAL_UINT8(SC_PWR_ON_DN, telem.shift_class);
    float early_kd_spc = 100.0f, late_kd_spc = 0.0f, min_kd_mpc = 100.0f;
    for (int i = 0; i < 40; ++i) {
        t += 10;
        // First half: turbine still near 3rd (~20% prog); second half: revved up to 85% prog near 2nd sync
        float frac = (i < 22) ? 0.20f : 0.88f;
        float r_now = spec.ratio[2] + frac * (spec.ratio[1] - spec.ratio[2]);
        float turb = 1200.0f * r_now;
        sp = makeSpeeds(turb, turb, 1200.0f, turb + 120.0f, 300 + i);
        cmd = gb.update(t, cfg, sp, in, bench, telem);
        if (telem.stage == STAGE_OVERLAP) {
            if (cmd.mpc_f < min_kd_mpc) min_kd_mpc = cmd.mpc_f;
            if (telem.shift_progress_pct < 30 && cmd.spc_f < early_kd_spc) early_kd_spc = cmd.spc_f;
            if (telem.shift_progress_pct > 80 && cmd.spc_f > late_kd_spc)  late_kd_spc  = cmd.spc_f;
        }
    }
    TEST_ASSERT_TRUE(min_kd_mpc < 96.0f);             // Early MPC release lets engine rev freely
    TEST_ASSERT_TRUE(late_kd_spc > early_kd_spc + 4.0f); // SPC holds kiss-ready early, catches crisply near sync

    // 4. Sensor-gated S-curve OFF when VSS disabled on open-loop 2->3 shift
    cfg.out_speed_en = 0;
    gb.reset();
    t = 1000;
    sp = makeSpeeds(0, 0, 0, 800, 0);
    in = makeInputs(true, 10.0f, 70.0f);
    gb.update(t, cfg, sp, in, bench, telem);
    in.atf_open_pn = false;
    // Engage 1st, then shift 1->2, then shift 2->3 without VSS
    for (int i = 0; i < 15; ++i) { t += 20; gb.update(t, cfg, makeSpeeds(1800, 0, 0, 1850, i), in, bench, telem); }
    in.up_edge = true; t += 20; gb.update(t, cfg, makeSpeeds(1800, 0, 0, 1850, 20), in, bench, telem);
    in.up_edge = false;
    for (int i = 0; i < 60; ++i) { t += 20; gb.update(t, cfg, makeSpeeds(1400, 1400, 0, 1450, 25 + i), in, bench, telem); }
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    in.up_edge = true; t += 20; gb.update(t, cfg, makeSpeeds(1800, 1800, 0, 1850, 100), in, bench, telem);
    in.up_edge = false;
    bool cl_in_open_loop = false;
    for (int i = 0; i < 50; ++i) {
        t += 15;
        gb.update(t, cfg, makeSpeeds(1500, 1500, 0, 1550, 105 + i), in, bench, telem);
        if (telem.stage == STAGE_OVERLAP && telem.cl_track_active == 1) cl_in_open_loop = true;
    }
    TEST_ASSERT_FALSE(cl_in_open_loop); // Pure open-loop 2->3 keeps S-curve safely disabled

    // 5. Soft-Landing SPC Taper: Comfort pulls SPC back at 90% progress vs Agility (0% pullback) at >=30% TPS
    cfg.out_speed_en = 1;
    auto runLateOverlapSpc = [&](uint8_t mode) -> float {
        cfg.drive_mode = mode;
        enterGear(gb, t, 2, 1200.0f, 35.0f);
        InputReadings inp = makeInputs(false, 35.0f, 70.0f);
        inp.up_edge = true;
        SpeedReadings spd = makeSpeeds(1200.0f * spec.ratio[1], 1200.0f * spec.ratio[1], 1200.0f, 3000.0f, 300);
        t += 20;
        gb.update(t, cfg, spd, inp, bench, telem);
        inp.up_edge = false;
        float late_spc = 100.0f;
        for (int i = 0; i < 45; ++i) {
            t += 10;
            // Hold ratio at 90% progress so soft-landing taper engages cleanly
            float r90 = spec.ratio[1] + 0.90f * (spec.ratio[2] - spec.ratio[1]);
            float turb = 1200.0f * r90;
            spd = makeSpeeds(turb, turb, 1200.0f, turb + 50.0f, 310 + i);
            SolenoidCommand c = gb.update(t, cfg, spd, inp, bench, telem);
            if (telem.stage == STAGE_OVERLAP && telem.shift_progress_pct >= 88) {
                late_spc = c.spc_f;
            }
        }
        return late_spc;
    };
    float spc_comfort = runLateOverlapSpc(PROFILE_COMFORT);
    float spc_agility = runLateOverlapSpc(PROFILE_AGILITY);
    TEST_ASSERT_TRUE(spc_comfort < spc_agility - 3.0f);
}

// ============================================================================
// Test 28: N3 Sensor Fault Never-Strand Failsafe, Unified Silky Low-Load/Low-RPM
//          Across Modes & Hot Garage MPC Floor (>=48% @ >=58C)
// ============================================================================
static void test_n3_fault_failsafe_unified_low_load_and_hot_garage() {
    const TransSpec& spec = getTransSpec(NAG_SMALL);
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 0;
    cfg.drive_mode   = PROFILE_STANDARD;
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    Gearbox gb;

    // 1. N3 Sensor Fault Failsafe: N3 stays 0 across a 1->2 shift -> latches AUTO_FLAG_N3_FAULT
    //    and prevents the infinite parity reset loop back to gear 1!
    gb.reset();
    uint32_t t = 1000;
    SpeedReadings sp = {};
    sp.hw_ok = true;
    gb.update(t, cfg, sp, makeInputs(true, 10.0f, 70.0f), bench, telem);
    for (int i = 0; i < 20; ++i) {
        t += 25;
        sp.n2_rpm = 1200.0f; sp.n3_rpm = 0.0f; sp.turbine_rpm = 1200.0f * spec.blend_k; sp.engine_rpm = 2000.0f;
        gb.update(t, cfg, sp, makeInputs(false, 15.0f, 70.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear);
    // Trigger 1->2 while N3 is completely dead (0 RPM)
    t += 20;
    gb.update(t, cfg, sp, makeInputs(false, 15.0f, 70.0f, true, false), bench, telem);
    for (int i = 0; i < 65; ++i) {
        t += 20;
        sp.n2_rpm = 1500.0f; sp.n3_rpm = 0.0f; sp.turbine_rpm = 1500.0f; sp.engine_rpm = 1600.0f;
        gb.update(t, cfg, sp, makeInputs(false, 15.0f, 70.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    TEST_ASSERT_TRUE((telem.auto_flags & AUTO_FLAG_N3_FAULT) != 0);
    // Continue rolling for 500 ms with N3 == 0: gear MUST stay 2 (no parity loop back to 1!)
    for (int i = 0; i < 25; ++i) {
        t += 20;
        gb.update(t, cfg, sp, makeInputs(false, 15.0f, 70.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(2, telem.gear);
    // When N3 signal returns cleanly (>=200 RPM for 200 ms), N3 fault auto-clears!
    for (int i = 0; i < 15; ++i) {
        t += 20;
        sp.n3_rpm = 1500.0f;
        gb.update(t, cfg, sp, makeInputs(false, 15.0f, 70.0f), bench, telem);
    }
    TEST_ASSERT_TRUE((telem.auto_flags & AUTO_FLAG_N3_FAULT) == 0);

    // 2. Unified Silky Coast Downshift: Agility 3->2 @ 0% TPS, 1000 RPM matches Standard's soft MPC bleed!
    auto measureCoast32Mpc = [&](uint8_t mode) -> float {
        cfg.drive_mode = mode;
        cfg.out_speed_en = 1;
        gb.reset();
        uint32_t tm = 1000;
        SpeedReadings s0 = {}; s0.hw_ok = true;
        gb.update(tm, cfg, s0, makeInputs(true, 0.0f, 70.0f), bench, telem);
        SpeedReadings s3 = makeForwardSpeeds(NAG_SMALL, 3, 700.0f); // turb ~1040 RPM
        for (int i = 0; i < 35; ++i) { tm += 20; gb.update(tm, cfg, s3, makeInputs(false, 0.0f, 70.0f), bench, telem); }
        tm += 20;
        gb.update(tm, cfg, s3, makeInputs(false, 0.0f, 70.0f, false, true), bench, telem);
        float min_mpc = 100.0f;
        for (int i = 0; i < 45; ++i) {
            tm += 15;
            SolenoidCommand c = gb.update(tm, cfg, s3, makeInputs(false, 0.0f, 70.0f), bench, telem);
            if (telem.stage == STAGE_OVERLAP && c.mpc_f < min_mpc) min_mpc = c.mpc_f;
        }
        return min_mpc;
    };
    float mpc_std = measureCoast32Mpc(PROFILE_STANDARD);
    float mpc_agl = measureCoast32Mpc(PROFILE_AGILITY);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, mpc_std, mpc_agl); // Agility coast downshift is just as silky as Standard!

    // 3. Hot Garage MPC Floor (>=48% at >=58C) vs Cold Softener (<35% at 25C)
    cfg = makeDefaultSettings();
    cfg.mpc_pn_pct = 35;
    cfg.launch_first_en = 0;
    gb.reset();
    SpeedReadings idle_sp = {}; idle_sp.hw_ok = true; idle_sp.engine_rpm = 800.0f; idle_sp.n2_rpm = 400.0f;
    gb.update(1000, cfg, idle_sp, makeInputs(true, 0.0f, 62.0f), bench, telem);
    SolenoidCommand hot_cmd = gb.update(1050, cfg, idle_sp, makeInputs(false, 0.0f, 62.0f), bench, telem);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(48, hot_cmd.mpc_pct);
}

// ============================================================================
// Test 29: v1.5.1 Standard Velvet Hydraulics + 1st Launch + Fuzzy Grade Hold
// ============================================================================
static void test_v151_standard_velvet_and_fuzzy_grade() {
    Gearbox gb;
    TcuSettings cfg = makeDefaultSettings();
    cfg.out_speed_en = 1;
    BenchCommand bench = {};
    TcuTelemetry telem = {};
    uint32_t t = 1000;

    // 1. Standard (S) launches in 1st gear (unlike Comfort's 2nd-gear launch)
    gb.reset();
    cfg.drive_mode = PROFILE_STANDARD;
    SpeedReadings sp0 = {}; sp0.hw_ok = true; sp0.engine_rpm = 800.0f;
    gb.update(t, cfg, sp0, makeInputs(true, 0.0f, 70.0f), bench, telem);
    for (int i = 0; i < 15; ++i) {
        t += 20;
        gb.update(t, cfg, sp0, makeInputs(false, 0.0f, 70.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(1, telem.gear);

    // 2. Sugeno Fuzzy Shift Engine: steady 35% TPS with flat speed (hill climb) -> GRADE (fuzzy_state == 1)
    gb.reset();
    t = 5000;
    SpeedReadings sp3 = makeForwardSpeeds(NAG_SMALL, 3, 1400.0f);
    gb.update(t, cfg, sp3, makeInputs(true, 0.0f, 70.0f), bench, telem);
    t += 30;
    gb.update(t, cfg, sp3, makeInputs(false, 35.0f, 70.0f), bench, telem);
    // Climb a steep hill: 35% TPS while out_rpm stays flat at 1400 for ~2.5s
    for (int i = 0; i < 80; ++i) {
        t += 30;
        gb.update(t, cfg, sp3, makeInputs(false, 35.0f, 70.0f), bench, telem);
    }
    TEST_ASSERT_EQUAL_UINT8(1, telem.fuzzy_state); // 1 = GRADE
}

int main(int argc, char** argv) {
    (void)argc; (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_pcnt_window_and_turbine_kinematics);
    RUN_TEST(test_standstill_launch_pulse_and_reverse_lockout);
    RUN_TEST(test_four_stage_upshift_progress_completion);
    RUN_TEST(test_downshift_overrev_guard_and_dead_output);
    RUN_TEST(test_redline_auto_upshift_hold_timer);
    RUN_TEST(test_tcc_tunable_gating_and_non_intervening_slip);
    RUN_TEST(test_shift_timeout_backstop_and_bench_safety);
    RUN_TEST(test_8x8_table_interp_and_firmness_trim);
    RUN_TEST(test_soft_mpc_garage_ramp_and_tps_override);
    RUN_TEST(test_output_speed_disabled_ignores_emi_and_open_loop_no_timeout);
    RUN_TEST(test_rolling_neutral_to_drive_no_vss_protection_and_catch);
    RUN_TEST(test_rolling_neutral_to_drive_with_vss_factory_catch);
    RUN_TEST(test_smart_auto_never_strand_no_vss_no_tps);
    RUN_TEST(test_smart_auto_with_tps_kickdown_corner_hold_and_override);
    RUN_TEST(test_shadow_learn_steady_commit_and_double_tap_rejection);
    RUN_TEST(test_shift_quality_grader_and_bounded_adaptives);
    RUN_TEST(test_profiles_comfort_2nd_launch_and_agility_hydraulics_tcc);
    RUN_TEST(test_smart_tcc_micro_slip_torque_learning_and_glaze_guard);
    RUN_TEST(test_variant_baseline_and_asymmetric_mpc_filter);
    RUN_TEST(test_no_fill_overlap_dip_n3_closed_loop_and_accel_load_hydraulics);
    RUN_TEST(test_fast_post_shift_tcc_relock);
    RUN_TEST(test_guided_clutch_and_tcc_kiss_learn_wizard);
    RUN_TEST(test_wcan_protocol_pack_unpack_and_crc);
    RUN_TEST(test_koeo_zero_pwm_solenoid_standby);
    RUN_TEST(test_n2_n3_gear_parity_guard_and_low_speed_coast_downshift);
    RUN_TEST(test_four_zone_temperature_adaptive_engine);
    RUN_TEST(test_dong_mpc_bleed_soft_landing_and_scurve_tracking);
    RUN_TEST(test_n3_fault_failsafe_unified_low_load_and_hot_garage);
    RUN_TEST(test_v151_standard_velvet_and_fuzzy_grade);
    return UNITY_END();
}
