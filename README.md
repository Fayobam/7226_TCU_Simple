# 7226_TCU_Simple

[![Build & Test](https://github.com/fayobam/7226_TCU_Simple/actions/workflows/ci.yml/badge.svg)](https://github.com/fayobam/7226_TCU_Simple/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

A road-proven, open-source **Mercedes-Benz 722.6 (NAG1 / W5A330 / W5A580)** Transmission Control Unit (TCU) firmware, embedded Web Studio UI, W-CAN wireless steering bus, and KiCad hardware schematics for the **ESP32 DevKit V1**.

Built for clarity, tunability, and fail-safe drivability—combining crisp manual paddle shifting, a smart never-strand Automatic mode, 10-bit fractional solenoid control, 4-zone temperature adaptation, and a mobile-first 200 Hz telemetry studio hosted directly on the ESP32.

---

## Key Features

### Shift Control & Hydraulics
- **10-Bit (`0..1023`, `0.1%`) Fractional LEDC PWM** on `MPC` (`1 kHz`), `SPC` (`1 kHz`), and `TCC` (`100 Hz`) for smooth light-load clutch feathering across the `69–77%` SPC sweet spot without coarse 8-bit stair-stepping, while preserving crisp mid/high-throttle shifts.
- **4-Stage Shift State Machine:** `BLEED → FILL → OVERLAP → FINISH` with continuous ratio-progress tracking, smooth overlap-to-finish glide, and `N2/N3` gear-parity self-sync guard.
- **Pure-Hydraulic Garage Engagement:** Full-range cold-to-hot MPC/SPC compensation (`900 ms` controlled glide) without requiring solenoid-pulsing workarounds.
- **KOEO Zero-PWM Solenoid Standby:** In `P/N` with engine and shafts stopped, `MPC` and `SPC` command `0%` PWM (`0 mA`) to keep solenoids silent and cool until the engine starts.
- **Variant-Aware Baselines (`W5A330` Small NAG & `W5A580` Big NAG):** One-click transmission baseline loader that preserves your vehicle's TPS/PPR/redline wiring calibration.

### Manual + Smart Auto Mode (Never-Strand Architecture)
- **Drive Profiles:** **Comfort**, **Standard**, and **Agility** profiles plus full **Manual** paddle mode (`GPIO 21 / 22` or wireless W-CAN paddles).
- **3-Tier Never-Strand Speed Fallback:** Automatically uses Hardware VSS (`OUT_SPEED`) when wired, seamlessly degrades to internal `N2/N3` drum-ratio synthesis if VSS is absent or unplugged, and handles missing TPS via RPM-based load fallback.
- **ATF-Only Lever Detection:** Uses the conductor-plate ATF temperature / P-N series contact (`GPIO 39`)—no external PRND switch required.
- **Protections:** Downshift overrev (money-shift) guard, tunable redline auto-upshift, and non-intervening slip/flare diagnostics (never forces limp mode).

### 4-Zone Temperature-Adaptive Engine & Learn Wizard
- **4-Zone Temperature Adaptation (NVS `v10`):** Independent cold (`<35 °C`), cool (`35–55 °C`), warm reference (`55–85 °C`), and hot (`>85 °C`) trims with smooth piecewise-linear interpolation and bounded safety limits.
- **200 Hz Shift Quality Grader:** Scores every shift for flare, tie-up/bind, and duration, nudging fill time and SPC automatically (when enabled) or via one-tap `−2% Softer` / `+2% Firmer` live cockpit buttons.
- **Guided Kiss-Point & Fill-Time Learn Wizard:** Built-in interactive calibration routines for clutch bite/fill convergence and steady-cruise TCC kiss-point detection.

### Smart TCC Control
- **Load-Scaled Slip Targeting & Torque Learning:** Targets tighter lockup at light cruise and controlled slip under load to protect the 722.6 converter while improving fuel economy and ATF temperatures.
- **Fast Post-Shift Re-Lock:** Drops TCC during `OVERLAP` to cushion the inertia step, then pre-jumps to `tcc_bite_pct - 4%` and ramps back into lockup as soon as `N2 ≈ N3` in `IDLE`.

### Embedded Motorsport Studio Web UI & W-CAN v1.0 Bus
- **Zero-SPIFFS Embedded Gzipped UI:** Captive-portal Wi-Fi AP (`SSID: SIMPLETCU`, `PASS: SIMPLETCU`, `http://192.168.4.1`) with dual-ring tachometer, live 5-channel oscilloscope, drag-editable `8×8` SPC & `5×8` MPC heatmaps, **100-shift browser vault**, **200 Hz shift trace viewer**, one-click batch CSV export, and standstill Bench mode.
- **W-CAN v1.0 Wireless Car Bus (ESP-NOW):** Runs alongside the SoftAP on Wi-Fi Channel 6 (Core 0, zero Core 1 timing overhead) for wireless steering-wheel paddles, AC/body modules, and telemetry broadcast. See [docs/W-CAN_v1.0_Protocol_Spec.pdf](docs/W-CAN_v1.0_Protocol_Spec.pdf) and the reference node sketch in [extras/wcan_steering_node/](extras/wcan_steering_node/wcan_steering_node.ino).

---

## Hardware & Schematics

Both KiCad projects and ready-to-view **PDF schematics** are included in [`hardware/`](hardware/):

| Board | Files | Notes |
|---|---|---|
| **FayobamTCU** *(Road-Proven)* | [KiCad Project](hardware/FayobamTCU/) · [Schematic PDF](hardware/FayobamTCU/FayobamTCU_schematic.pdf) | Actively road-tested PCB matching the default pinout and divider values in `src/Config.h`. |
| **SimpleTCU_v2** | [KiCad Project](hardware/SimpleTCU_v2/) · [Schematic PDF](hardware/SimpleTCU_v2/SimpleTCU_v2_schematic.pdf) | Alternate/compact schematic revision. |

### ESP32 DevKit V1 Pinout (`src/Config.h`)

| Function | GPIO | Notes |
|---|---|---|
| `MPC` (Modulating / Line Pressure) | `26` | 1 kHz, 10-bit LEDC, **inverted** (`100%` = 0 PWM) |
| `SPC` (Shift Pressure) | `25` | 1 kHz, 10-bit LEDC, **inverted** (`100%` = 0 PWM) |
| `TCC` (Torque Converter Clutch) | `27` | 100 Hz, 10-bit LEDC, normal |
| `Y3` (1-2 / 4-5 Shift Solenoid) | `14` | 1 kHz, 8-bit LEDC, kick + hold |
| `Y5` (2-3 Shift Solenoid) | `19` | 1 kHz, 8-bit LEDC, kick + hold |
| `Y4` (3-4 Shift Solenoid) | `18` | 1 kHz, 8-bit LEDC, kick + hold |
| `N2` Drum Speed (60 teeth) | `34` | Hardware PCNT unit 0 (input-only) |
| `N3` Drum Speed (60 teeth) | `35` | Hardware PCNT unit 1 (input-only) |
| `OUT_SPEED` (Yoke / Diff VSS) | `23` | Hardware PCNT unit 2 (`10 kΩ` pull-up to 3.3V) |
| `ENG_SPEED` (Tach / RPM) | `32` | Hardware PCNT unit 3 (`10 kΩ` pull-up to 3.3V) |
| `PADDLE_UP` / `PADDLE_DOWN` | `21` / `22` | Active HIGH (`INPUT_PULLDOWN`) |
| `TPS` (Throttle / APP1) | `36` | `ADC1_CH0` (`3 kΩ / 3 kΩ` 2:1 divider → `0.25–2.25V`) |
| `ATF_TEMP` (+ P/N Series Switch) | `39` | `ADC1_CH3` (`2.7 kΩ` pull-up to 3.3V; `>3.0V` = P/N) |
| `STATUS_LED` | `2` | Onboard blue LED (heartbeat / in-gear / shifting / bench / fault) |

> **ECU Speed/Tach Wiring Tip (e.g. rusEFI uaEFI):** Because `J10` (`GPIO 32`) and `J18` (`GPIO 23`) have onboard `10 kΩ` pull-ups to `3.3V` directly into the ESP32, any `5V` push-pull ECU output must use a **single inline blocking diode (cathode/stripe toward the ECU)** so the ECU pulls the line LOW without ever back-feeding `5V` into the ESP32.

---

## Build, Test, Preview & Flash

Requires [PlatformIO](https://platformio.org/) (CLI or VS Code extension) and Python 3.

```bash
# Run all 26 host-side Unity unit tests (no ESP32 required)
pio test -e native

# Build ESP32 firmware (automatically gzips data/ into include/tcu_index_html.h and refreshes preview.html)
pio run

# Flash to ESP32 DevKit V1
pio run -t upload
```

- **Offline UI Preview:** After running `pio run` (or `python tools/build_preview.py`), open `preview.html` in any browser to test the full Web Studio UI with simulated 722.6 telemetry.
- **Sample 200 Hz Road Log:** A real anonymized 200 Hz `2→3` shift capture is included at [docs/sample_200Hz_2-3_shift.csv](docs/sample_200Hz_2-3_shift.csv).

---

## Safety Disclaimer

This project is open-source experimental automotive software and hardware. **Always bench-verify solenoid polarities, current limiting, PCNT speed signals, TPS calibration, and ATF/P-N voltages before driving.** Test first in a safe, controlled area. You assume all risk and responsibility for installation, tuning, and vehicle operation.

## License

Released under the [MIT License](LICENSE).
