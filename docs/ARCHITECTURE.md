# 7226_TCU_Simple — System Architecture & Tuning Reference (`v1.5.3`)

> **Target:** Mercedes-Benz 722.6 / NAG1 (W5A330 Small NAG & W5A580 Big NAG) on ESP32 DevKit V1 (`FayobamTCU` PCB)  
> **Design Philosophy:** Deterministic 1 kHz real-time hydraulic control on Core 1, zero-dependency Wi-Fi Studio + W-CAN on Core 0, and **never-strand graceful degradation** for every optional sensor.

---

## 1. Dual-Core Real-Time Architecture

```mermaid
flowchart LR
  subgraph C1["Core 1 — TCU_Physics (1 kHz, Priority 5, 250 ms WDT)"]
    IN["Inputs (500 Hz ADC + 1 kHz Paddles)"] --> GB["Gearbox::update()"]
    SP["SpeedSensors (4x HW PCNT, 20 ms)"] --> GB
    GB --> SOL["Solenoids::apply() (10-bit LEDC)"]
    GB --> REC["200 Hz Shift Trace Recorder"]
  end

  subgraph C0["Core 0 — TCU_Web (100 Hz, Priority 2, No WDT)"]
    WS["AsyncWebServer + WebSocket (20 Hz)"]
    NVS["SettingsStore (NVS cfg_v11)"]
    WCAN["WCanBus (ESP-NOW Ch 6)"]
    OTA["Standstill-Interlocked OTA"]
  end

  C1 -- "portMUX spinlock snapshots (40 Hz)" --> C0
  C0 -- "Settings / Bench / Web & W-CAN Paddles" --> C1
```

- **Core 1 (`TCU_Physics`, 8 KB stack):** Runs every `1 ms` via `vTaskDelayUntil`. Never allocates heap, never touches Wi-Fi, never writes NVS. Protected by a `250 ms` ESP-IDF Task Watchdog (`esp_task_wdt`).
- **Core 0 (`TCU_Web`, 10 KB stack):** Handles SoftAP (`SIMPLETCU` / `192.168.4.1`), Captive DNS, WebSockets (`20 Hz` telemetry), HTTP API (`/api/status`, `/api/settings`, `/api/trace`, `/api/traces`, `/api/learn_wiz`, `/api/ota`), lazy NVS writes (on `P/N` or every `45 s`), and W-CAN ESP-NOW broadcasts (`20 Hz` drive + `2 Hz` diag).
- **OTA Quiesce:** During `/api/ota`, `isOtaActive()` holds all solenoids de-energized (`0%` PWM), relaxes Core 1's WDT (`250 ms → 15 s`), and pauses WebSockets, DNS, NVS, and W-CAN until flash completes (or auto-recovers after `8 s` of inactivity if Wi-Fi drops).

---

## 2. Hardware Pinout & Solenoid Drive

| Signal | GPIO | Mode / Hardware | Notes |
| :--- | :---: | :--- | :--- |
| `MPC` (Line Pressure) | `26` | LEDC 1 kHz, **10-bit INVERTED** | `100%` pressure = `0` PWM (fail-safe max line pressure) |
| `SPC` (Shift Pressure) | `25` | LEDC 1 kHz, **10-bit INVERTED** | `100%` pressure = `0` PWM (`0.1%` micro-step feathering) |
| `TCC` (Lockup) | `27` | LEDC 100 Hz, **10-bit NORMAL** | `0%` = unlocked (`0` PWM), `100%` = max lockup |
| `Y3` (1–2 / 4–5) | `14` | LEDC 1 kHz, 8-bit | Kick (`100%` for `150 ms`) → Hold (`65%`); mutually exclusive |
| `Y5` (2–3) | `19` | LEDC 1 kHz, 8-bit | Kick → Hold; at most one shift valve energized at once |
| `Y4` (3–4) | `18` | LEDC 1 kHz, 8-bit | Kick → Hold; at most one shift valve energized at once |
| `N2` / `N3` Speed | `34` / `35` | HW PCNT Units 0 & 1 | 60 teeth, both edges, `1.2 µs` glitch filter, `5 × 20 ms` window |
| `OUT_SPEED` (VSS) | `23` | HW PCNT Unit 2 | Optional (`out_speed_en`), default `24 PPR` |
| `ENG_SPEED` (Tach) | `32` | HW PCNT Unit 3 | Optional (`eng_ppr`), default `2 PPR` (4-cyl coil/ECU tach) |
| `PADDLE_UP` / `DOWN` | `21` / `22` | `INPUT_PULLDOWN`, `50 ms` debounce | Active HIGH; OR'd with Web UI & W-CAN wireless paddles |
| `TPS` | `36` | ADC1_CH0 (`500 Hz`) | 3K/3K divider (`0.25–2.25 V`), 3-sample median + asymmetric EMA |
| `ATF_TEMP` + `P/N` | `39` | ADC1_CH3 (`500 Hz`) | `2.7K` pull-up; `> 3.0 V` = `P/N` (`100 ms` debounce), `0.1–3.0 V` = PTC temp |
| `STATUS_LED` | `2` | Active HIGH | Heartbeat = P/N, Solid = Gear, Fast = Shift, Double = Bench, Rapid = Slip/Fault |

### Standstill & Garage-Shift Hydraulics
- **Copper-Coil ATF Temp Compensation (`Solenoids::copperTempScale`):** Scales `MPC`, `SPC`, and `TCC` PWM duty by $R(T)/R(65\,^\circ\text{C})$ (`+0.393%/°C` copper tempco, clamped `10–120 °C`, bypassed in Bench Mode) so solenoid milliamps stay constant as ATF heats up (`0%` PWM stays strictly `0%`).
- **KOEO Zero-PWM Standby:** In `P/N` with engine and shafts stopped (`< 150 RPM`), `MPC` and `SPC` command `100%` (= `0%` PWM) so all 6 solenoids stay completely silent and cool.
- **Pure-Hydraulic Velvet Garage Ramp (`900 ms`):** On standstill `P/N → D/R`, `MPC` & `SPC` hold soft for `250 ms` then glide to cruise pressure over `650 ms` (cancelled immediately if `TPS > 25%`).
  - **Cold oil (`< 45 °C`):** Softens garage `MPC` up to `−10%` and launch `SPC` up to `−12%` to prevent cold clunk.
  - **Hot oil (`≥ 58 °C`):** Enforces a `≥ 48%` `MPC` floor (`≥ 50%` on `Y3` 1st-gear launch pulse) so hot `D/R` loads positively on the first try.

---

## 3. Sensor Pipeline & Never-Strand Fallback Matrix

| Sensor | Wired & Healthy | Missing / Faulted Fallback |
| :--- | :--- | :--- |
| **Output Speed (`VSS`)** | **Tier 1:** Exact ratio closed-loop on all 8 shifts, live slip monitor, rolling `N→D` catch | **Tier 2 (`1↔2`, `4↔5`):** `N3/N2` planetary closed-loop (`N3=0` in 1st/5th, `N3=N2` in 2nd/3rd/4th).<br>**Tier 3 (`2↔3`, `3↔4`):** Timed open-loop overlap + virtual VSS (`turbine / ratio[gear]`). |
| **`N3` Drum Sensor** | Planetary turbine blend (`N2·K − N3·(K−1)`), `N2/N3` gear-parity self-sync | **N3 Fault Failsafe (`AUTO_FLAG_N3_FAULT`):** Latches if `N3 < 80` after `1→2` or on 2 parity trips in `15 s`; bypasses parity reset loop & pauses Auto-Adapt; auto-clears once `N3 ≥ 200` for `200 ms`. |
| **`N2` Drum Sensor** | Primary turbine speed | In gears `2/3/4`, if `N2 < 40` while `N3 > 250`, uses `N3` directly (`_n2_dropout_guard`) and inhibits auto downshifts. |
| **`TPS`** | Live `0–100%` load, `300 ms` Auto filter, `250 ms` delta-TPS intent | **Accel-Load Fallback (`AUTO_FLAG_ACCEL_LOAD`):** Infers `0–45%` load from output shaft acceleration. |
| **Engine RPM** | Closed-loop micro-slip TCC PI + Engine Torque Learning + Redline upshift | **Open-Loop TCC Map:** Smoothly tracks `4×8` `tcc_map + tcc_adapt`; redline upshift stays safely inactive. |
| **ATF Temp** | Viscosity scaling, 4-zone temp adaptives, hot-ATF TCC cooling | Holds last valid reading in `P/N`; defaults to `40 °C` if open/shorted. |

---

## 4. 4-Stage Shift Machine & 4-Quadrant Hydraulics

Every shift runs through 4 deterministic stages (`BLEED` → `FILL` → `OVERLAP` → `FINISH`) and is classified on entry into one of **4 quadrants** (Peng Dong, RUB 2015):
- `SC_PWR_ON_UP` (accelerating upshift, `TPS ≥ 12%`)
- `SC_PWR_OFF_UP` (lift-off upshift, `TPS < 12%`)
- `SC_PWR_OFF_DN` (coasting downshift, `TPS < 15%`)
- `SC_PWR_ON_DN` (kickdown, `TPS ≥ 15%`)

1. **`STAGE_BLEED` (`50 ms`):** Immediately drops `TCC = 0%`, lowers `SPC` to `bleed_spc_pct` (`60%`), keeps shift solenoid OFF.
2. **`STAGE_FILL` (`fill_ms[row] + adapt + temp_zone`, cold-scaled):** Energizes `Y3`/`Y5`/`Y4` with kick→hold PWM.
   - **UN52 Coast Fill Drain:** On low-speed `SC_PWR_OFF_DN` (`TPS < 8%`, `< 1600 RPM`), starts draining `MPC` during `FILL` (`−7%` to `−8.5%`) and drops fill `SPC` by `−8%` so the off-going clutch releases cleanly without tie-up.
3. **`STAGE_OVERLAP`:** Ramps `SPC` across `[target − span, target + span/2]` with 10-bit `0.1%` resolution:
   - **Sensor-Gated S-Curve Tracking:** Tracks cosine reference `0.5·(1 − cos(π·t))` with bounded `±4–5%` trim whenever Tier 1 (VSS) or Tier 2 (`N3/N2`) is active.
   - **Coordinated `MPC` Off-Going Bleed:** Dips `MPC` along a quadrant-shaped envelope (up to `−12%` on velvet coast downshifts, early-peaking on kickdowns, tapered to `0%` above `40–55%` TPS on power-on upshifts; immediately aborts on flare).
   - **Soft-Landing `SPC` Taper:** Eases `SPC` slightly in the final `78–94%` of inertia transfer to cancel lockup jerk.
   - **Kickdown Sequencing (`SC_PWR_ON_DN`):** Holds `SPC` kiss-ready while `MPC` bleeds so the engine revs freely, then catches cleanly above `60%` progress (or immediately if flare `≥ 80 RPM`).
4. **`STAGE_FINISH` (`lock_hold_ms + 80 ms settle`):** Holds shift solenoid ON while `SPC` latches to `100%` (gliding smoothly over `240 ms` on downshifts and `90–100 ms` on light-load/soft-landed upshifts), then releases the solenoid for `80 ms`.

---

## 5. Drive Profiles (`M` / `C` / `S` / `A`) & Sugeno Fuzzy Scheduler

| Profile | Launch | Hydraulics (`SPC` / `MPC` / Ramp) | Coast `2→1` | Fast TCC Re-Lock | Character |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **`M` Manual** | 1st | `0%` / `0%` / `0.92×` | Manual | Full (`2.0×`) | Pure paddle control, exact `8×8` maps |
| **`C` Comfort** | **2nd (W/C)** | `−4%` / `0%` / `1.32×` | Skipped (`<65%` TPS) | OFF | Plush 2nd-gear town cruiser, early `0.88×` shifts |
| **`S` Standard** | **1st** | `−4%` / `0%` / `1.32×` | **Dead-stop only** (`<110` out_rpm) | Gentle (`1.35×`) | Everyday daily: Comfort velvet + 1st launch |
| **`A` Agility** | **1st** | `+4%` / `+4%` / `0.72×` | Rolling | Full (`2.0×`) | Calm `<20%` TPS, full sport snap `≥30%` TPS |

- **NA Calm-to-Sport Blend (`< 20% → 30%` TPS):** Below `20%` TPS, `C`/`S`/`A` share calm city shift points and velvet low-load hydraulics; across `20% → 30%` TPS, `Agility` smoothly wakes up to full sport snap.
- **Anti-Busy-Downshift Filter:** Uses `300 ms` filtered TPS (`_auto_tps_filt`), `250 ms` `ΔTPS`, and `dTPS/dt` stab rate. Gentle mid-throttle tip-in multiplies downshift RPM by `0.86×` and requires `520 ms` dwell; true kickdowns (`TPS ≥ 65%` or `ΔTPS ≥ 22%` & `≥ 110%/s`) respond in `100 ms`.
- **6-Rule Sugeno Fuzzy Shift-Point Engine:** Blends `CRUISE` (`0.95×`), `GRADE` (`+18%` hill-climb gear hold when moderate TPS yields flat/falling acceleration), `SPIRITED` (`+6%`), and `DECEL`, streaming `fState` (`0..3`) to the dashboard.

---

## 6. Smart Micro-Slip TCC, Adaptives & NVS `v11`

- **Smart TCC (`4×8` map + PI micro-slip):** Targets tight `20–28 RPM` slip at light cruise and progressively yields more slip (`50–200 RPM`) as load rises to protect the 722.6 lockup clutch. Includes **2.0 s Glaze-Guard** (`5 s` cooldown on runaway slip), **Hot-ATF Cooling** (`≥ 112 °C` tightens cruise slip by `40%`), and **Engine-Torque Learning** into `tcc_adapt[4][8]`.
- **4-Zone Temperature-Adaptive Engine:**
  - **Zone 2 (`55–85 °C` Warm reference):** Updates the master `8×8` `spc_adapt` (`[−5%, +12%]`) and `fill_adapt_ms` (`[−25, +35 ms]`).
  - **Zones 0 (`<35 °C`), 1 (`35–55 °C`), 3 (`>85 °C`):** Update independent `temp_spc_adapt` / `temp_fill_adapt` arrays interpolated linearly across `{25, 45, 70, 98} °C` with Zone 2 anchored at `0` (zero double-counting).
- **NVS `cfg_v11`:** Uses non-linear OEM `TPS_AXIS = {0, 5, 12, 22, 35, 50, 70, 100}` for 3× resolution in `0–35%` daily driving, with automatic lossless migration from `v5–v10`.

---

## 7. W-CAN v1.0 & 200 Hz Shift Trace Vault

- **W-CAN (`WCanBus`):** Runs ESP-NOW broadcast (`FF:FF:FF:FF:FF:FF`) on SoftAP Channel 6 simultaneously with the Web Studio. Broadcasts `0x100 TCU_DRIVE` (`20 Hz` + instant on gear change) and `0x101 TCU_DIAG` (`2 Hz`), and receives wireless steering-wheel paddles (`0x200 SW_CTRL` with `3×` burst dedup + `180 ms` hold dead-man).
- **200 Hz Shift Vault:** Records `5 ms` samples (`dt, eng, turb, n2, n3, out, tps, spc, mpc, stage`) during shifts + `150 ms` tail into an 8-shift `.noinit` SRAM ring buffer (`~43 KB`) with FNV-1a checksum that survives warm resets with zero Flash wear. The browser caches up to 100 shifts in IndexedDB/memory with batch CSV export.

---

## 8. Compiled Footprint (`v1.5.1`)

| Component | Flash (`.text`) | Static RAM (`.bss` + `.data`) | Notes |
| :--- | :---: | :---: | :--- |
| `Gearbox.cpp` | `24.0 KB` | `0 B` (instance in `main`) | Entire shift/auto/TCC/fuzzy/adapt engine |
| `Inputs` + `Speeds` + `Solenoids` + `Settings` + `WCan` + `main` | `15.6 KB` | `27.4 KB` | Includes `g_rec` 200 Hz scratch buffer |
| `WebUI.cpp` (incl. `44.0 KB` gzipped UI) | `101.6 KB` | `48.8 KB` | Includes `g_trace_ring` (8-shift `.noinit`) |
| ESP-IDF Wi-Fi / TCP / AsyncWebServer / Arduino | `~1,063 KB` | `~44.6 KB` | Framework stack |
| **Total (`esp32doit-devkit-v1`)** | **`1,204 KB / 1,311 KB (91.9%)`** | **`120.8 KB / 327.7 KB (36.9%)`** | Default partition table reserves `1.44 MB` unused SPIFFS |
