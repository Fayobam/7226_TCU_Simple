#include <Arduino.h>
#include <esp_task_wdt.h>
#include "Config.h"
#include "SettingsStore.h"
#include "Solenoids.h"
#include "SpeedSensors.h"
#include "Inputs.h"
#include "Gearbox.h"
#include "WebUI.h"

static Solenoids    g_solenoids;
static SpeedSensors g_speeds;
static Inputs       g_inputs;
static Gearbox      g_gearbox;
static WebUI        g_web;
static ShiftTraceBuffer g_rec = {}; // Core 1 private 200 Hz shift-capture scratch buffer

// ============================================================================
// Onboard Blue Status LED (GPIO 2, active HIGH)
//   - Fault / Slip warning : rapid 10 Hz flash (50 ms on / 50 ms off)
//   - Active shift         : fast blink (60 ms on / 65 ms off)
//   - Bench mode           : double-blink every 1 s
//   - In gear (Drive / R)  : solid ON
//   - P/N (Idle)           : slow heartbeat (120 ms on every 1500 ms)
// ============================================================================
static void updateStatusLed(uint32_t now_ms, bool speeds_ok, const TcuTelemetry& telem) {
    static bool last_state = false;
    bool led_on = false;

    if (!speeds_ok || telem.slip_warning) {
        led_on = ((now_ms % 100) < 50);
    } else if (telem.stage != STAGE_IDLE) {
        led_on = ((now_ms % 125) < 60);
    } else if (telem.bench_mode) {
        uint32_t phase = now_ms % 1000;
        led_on = (phase < 100) || (phase >= 200 && phase < 300);
    } else if (telem.range != RANGE_PN) {
        led_on = true;
    } else {
        led_on = ((now_ms % 1500) < 120);
    }

    if (led_on != last_state) {
        last_state = led_on;
        digitalWrite(PIN_STATUS_LED, led_on ? HIGH : LOW);
    }
}

// ============================================================================
// Core 1 Physics Task — 1 kHz deterministic control loop + 250 ms Task WDT
// ============================================================================
static void physicsTask(void* arg) {
    (void)arg;
    esp_task_wdt_add(nullptr);

    SpeedReadings speeds = {};
    InputReadings inputs = {};
    inputs.atf_open_pn = true;
    inputs.atf_temp_c  = 40.0f;
    TcuSettings   cfg    = makeDefaultSettings();
    BenchCommand  bench  = {};
    TcuTelemetry  telem  = {};

    uint32_t loop_max_us = 0;
    uint32_t last_pub_ms = 0;
    uint32_t trace_seq   = g_web.latestTraceSeq();

    // 200 Hz (5 ms) high-res shift recorder state (active ONLY during shifts + 150 ms tail)
    bool     rec_active   = false;
    bool     rec_in_tail  = false;
    uint32_t rec_start_ms = 0;
    uint32_t rec_last_ms  = 0;
    uint32_t rec_tail_ms  = 0;
    uint8_t  prev_stage   = STAGE_IDLE;

    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        if (g_web.isOtaActive()) {
            // Hold solenoids safely de-energized (0% PWM) & yield Core 1 during SPI flash writes
            g_solenoids.apply(millis(), 100.0f, 100.0f, 0.0f, SOL_NONE, 100, 150, 65);
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(25));
            last_wake = xTaskGetTickCount();
            continue;
        }
        uint32_t t0_us  = micros();
        uint32_t now_ms = millis();

        bool web_up = false, web_down = false;
        bool wcan_up_held = false, wcan_dn_held = false;
        g_web.readControlInputs(cfg, bench, web_up, web_down, wcan_up_held, wcan_dn_held);
        uint8_t wiz_mode = WIZ_OFF;
        bool wiz_reset = false;
        if (g_web.popWizCommand(wiz_mode, wiz_reset)) {
            if (wiz_reset) g_gearbox.resetLearnWiz();
            g_gearbox.setLearnWizMode(wiz_mode);
        }
        g_inputs.update(now_ms, cfg, inputs);
        if (web_up)       inputs.up_edge   = true;
        if (web_down)     inputs.down_edge = true;
        if (wcan_up_held) inputs.up_raw    = true;
        if (wcan_dn_held) inputs.down_raw  = true;
        g_speeds.update(now_ms, cfg, speeds);

        AutoLearnEvent  learn_ev = {};
        ShiftAdaptEvent adapt_ev = {};
        TccAdaptEvent   tcc_ev   = {};
        SolenoidCommand cmd = g_gearbox.update(now_ms, cfg, speeds, inputs, bench, telem, &learn_ev, &adapt_ev, &tcc_ev);
        if (learn_ev.valid) {
            g_web.ingestAutoLearn(learn_ev);
        }
        if (adapt_ev.valid) {
            g_web.ingestShiftAdapt(adapt_ev);
        }
        if (tcc_ev.valid) {
            g_web.ingestTccAdapt(tcc_ev);
        }
        float sol_temp_c = (!telem.bench_mode && (inputs.atf_valid || inputs.atf_open_pn))
                               ? inputs.atf_temp_c : 65.0f;
        g_solenoids.apply(now_ms, cmd.mpc_f, cmd.spc_f, cmd.tcc_f, cmd.active_sol,
                          cfg.sol_kick_pct, cfg.sol_kick_ms, cfg.sol_hold_pct, sol_temp_c);
        updateStatusLed(now_ms, speeds.hw_ok, telem);

        // --- High-res 200 Hz (5 ms) shift-only recorder ---
        if (rec_active && rec_in_tail && telem.stage != STAGE_IDLE) {
            // Back-to-back shift started during post-shift tail (e.g. rolling N->D auto-catch):
            // publish completed trace first so the new shift gets a clean recording.
            g_rec.seq         = ++trace_seq;
            g_rec.duration_ms = telem.last_shift_ms;
            g_rec.peak_flare  = telem.last_shift_peak_flare;
            g_rec.timed_out   = telem.last_shift_timed_out;
            g_rec.grade       = telem.last_shift_grade;
            g_rec.xfer_ms     = telem.last_transfer_ms;
            if (telem.last_shift_row < SHIFT_ROW_COUNT) {
                g_rec.row     = telem.last_shift_row;
                g_rec.tps_bin = telem.last_shift_tps_bin;
            }
            g_web.publishShiftTrace(g_rec);
            rec_active = false;
            prev_stage = STAGE_IDLE;
        }
        if (!rec_active && prev_stage == STAGE_IDLE && telem.stage != STAGE_IDLE) {
            rec_active   = true;
            rec_in_tail  = false;
            rec_start_ms = now_ms;
            rec_last_ms  = now_ms - SHIFT_TRACE_STEP_MS; // Capture tick 0 immediately
            g_rec.count     = 0;
            g_rec.row       = telem.active_shift_row;
            g_rec.tps_bin   = telem.active_tps_bin;
            g_rec.from_gear   = telem.gear;
            g_rec.to_gear     = telem.target_gear;
            g_rec.atf_c       = telem.atf_temp_c;
            g_rec.drive_mode  = telem.drive_mode;
            g_rec.shift_class = telem.shift_class;
        }
        if (rec_active) {
            if (!rec_in_tail && telem.stage == STAGE_IDLE) {
                rec_in_tail = true;
                rec_tail_ms = now_ms;
            }
            if ((now_ms - rec_last_ms) >= SHIFT_TRACE_STEP_MS && g_rec.count < SHIFT_TRACE_MAX_SAMPLES) {
                rec_last_ms = now_ms;
                ShiftTraceSample& smp = g_rec.samples[g_rec.count++];
                uint32_t dt = now_ms - rec_start_ms;
                smp.dt_ms = (dt > 65535) ? 65535 : static_cast<uint16_t>(dt);
                smp.eng   = (telem.engine_rpm  > 0.0f) ? static_cast<uint16_t>(telem.engine_rpm  + 0.5f) : 0;
                smp.turb  = (telem.turbine_rpm > 0.0f) ? static_cast<uint16_t>(telem.turbine_rpm + 0.5f) : 0;
                smp.n2    = (telem.n2_rpm      > 0.0f) ? static_cast<uint16_t>(telem.n2_rpm      + 0.5f) : 0;
                smp.n3    = (telem.n3_rpm      > 0.0f) ? static_cast<uint16_t>(telem.n3_rpm      + 0.5f) : 0;
                smp.out   = (telem.output_rpm  > 0.0f) ? static_cast<uint16_t>(telem.output_rpm  + 0.5f) : 0;
                smp.tps   = (telem.tps_pct     > 0.0f) ? static_cast<uint8_t>(constrain((int)(telem.tps_pct + 0.5f), 0, 100)) : 0;
                smp.spc   = telem.spc_pct;
                smp.mpc   = telem.mpc_pct;
                smp.stage = telem.stage;
            }
            bool tail_done = rec_in_tail && ((now_ms - rec_tail_ms) >= 150);
            if (tail_done || g_rec.count >= SHIFT_TRACE_MAX_SAMPLES) {
                g_rec.seq         = ++trace_seq;
                g_rec.duration_ms = telem.last_shift_ms;
                g_rec.peak_flare  = telem.last_shift_peak_flare;
                g_rec.timed_out   = telem.last_shift_timed_out;
                g_rec.grade       = telem.last_shift_grade;
                g_rec.xfer_ms     = telem.last_transfer_ms;
                g_rec.lockup_jerk = telem.last_lockup_jerk;
                if (telem.last_shift_row < SHIFT_ROW_COUNT) {
                    g_rec.row     = telem.last_shift_row;
                    g_rec.tps_bin = telem.last_shift_tps_bin;
                }
                g_web.publishShiftTrace(g_rec);
                rec_active = false;
            }
        }
        prev_stage = telem.stage;
        telem.trace_seq = trace_seq;

        uint32_t dt_us = micros() - t0_us;
        if (dt_us > loop_max_us) loop_max_us = dt_us;
        telem.loop_us_max = loop_max_us;

        // Publish telemetry & wizard snapshot to Core 0 every 25 ms (40 Hz)
        if ((now_ms - last_pub_ms) >= 25) {
            last_pub_ms = now_ms;
            g_web.publishTelemetry(telem);
            g_web.publishLearnWiz(g_gearbox.getLearnWizSnapshot());
        }

        esp_task_wdt_reset();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1));
    }
}

// ============================================================================
// Core 0 Web Service Task — JSON telemetry, settings & NVS saves off Core 1
// ============================================================================
static void webTask(void* arg) {
    (void)arg;
    for (;;) {
        g_web.loop();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void setup() {
    Serial.begin(115200);
    delay(150);
    Serial.println("\n=== 7226_TCU_Simple booting ===");

    // 1. Safe de-energized boot outputs & status LED first
    g_solenoids.begin();
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    // 2. Load NVS settings
    TcuSettings cfg = makeDefaultSettings();
    if (SettingsStore::load(cfg)) {
        Serial.println("SettingsStore: loaded NVS settings.");
    } else {
        Serial.println("SettingsStore: using defaults.");
        SettingsStore::save(cfg);
    }

    // 3. Init inputs & 4x hardware PCNT speed sensors
    g_inputs.begin();
    g_speeds.begin();
    g_gearbox.reset();

    // 4. Configure 250 ms task watchdog for Core 1 physics loop
    esp_task_wdt_config_t wdt_cfg = {};
    wdt_cfg.timeout_ms     = 250;
    wdt_cfg.idle_core_mask = 0;
    wdt_cfg.trigger_panic  = true;
    esp_task_wdt_reconfigure(&wdt_cfg);

    // 5. Start Core 0 AP-only web interface & service task
    g_web.begin(cfg);
    xTaskCreatePinnedToCore(
        webTask,
        "TCU_Web",
        10240,
        nullptr,
        2,
        nullptr,
        0
    );

    // 6. Launch Core 1 real-time physics task
    xTaskCreatePinnedToCore(
        physicsTask,
        "TCU_Physics",
        8192,
        nullptr,
        5,
        nullptr,
        1
    );

    // 3 quick blue LED blinks to confirm boot complete
    for (int i = 0; i < 3; ++i) {
        digitalWrite(PIN_STATUS_LED, HIGH);
        delay(60);
        digitalWrite(PIN_STATUS_LED, LOW);
        delay(60);
    }

    Serial.println("=== 7226_TCU_Simple ready (AP: SIMPLETCU / SIMPLETCU -> http://192.168.4.1) ===");
}

void loop() {
    // All work runs in pinned FreeRTOS tasks (TCU_Physics on Core 1, TCU_Web on Core 0)
    vTaskDelay(pdMS_TO_TICKS(1000));
}
