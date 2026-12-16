#pragma once
#include <Arduino.h>
#include "Config.h"

// ============================================================================
// Solenoid PWM Output Driver (Matches 7226_TCU_Core board wiring & polarities)
//   - MPC / SPC: 1 kHz, 10-bit (0..1023), INVERTED (100.0% pressure = 0 PWM / de-energized)
//   - TCC:       100 Hz, 10-bit (0..1023), NORMAL  (0.0% = 0 PWM / unlocked, 100.0% = 1023)
//   - Y3/Y4/Y5:  1 kHz, 8-bit, 100% kick for 150 ms -> 65% hold (strong open-loop latch)
// ============================================================================
class Solenoids {
  public:
    void begin();
    void apply(uint32_t now_ms, float mpc_pct, float spc_pct, float tcc_pct,
               uint8_t active_sol, uint8_t kick_pct = 100, uint16_t kick_ms = 150,
               uint8_t hold_pct = 65);

  private:
    void writeShiftSol(uint8_t sol_id, uint8_t duty);

    uint8_t  _last_sol = SOL_NONE;
    uint32_t _sol_kick_start_ms = 0;
    bool     _sol_holding = false;
};
