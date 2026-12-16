#include "Solenoids.h"

void Solenoids::begin() {
    // 10-bit LEDC (0..1023) on proportional EDS solenoids for smooth 0.1% clutch feathering
    ledcAttach(PIN_MPC, 1000, 10);
    ledcAttach(PIN_SPC, 1000, 10);
    ledcAttach(PIN_TCC, 100,  10);
    ledcAttach(PIN_Y3,  1000, 8);
    ledcAttach(PIN_Y5,  1000, 8);
    ledcAttach(PIN_Y4,  1000, 8);

    // Boot de-energized (100% pressure = 0 coil current on MPC/SPC; 0 on TCC & shift valves)
    apply(millis(), 100.0f, 100.0f, 0.0f, SOL_NONE);
}

void Solenoids::writeShiftSol(uint8_t sol_id, uint8_t duty) {
    if (sol_id == SOL_Y3)      ledcWrite(PIN_Y3, duty);
    else if (sol_id == SOL_Y5) ledcWrite(PIN_Y5, duty);
    else if (sol_id == SOL_Y4) ledcWrite(PIN_Y4, duty);
}

void Solenoids::apply(uint32_t now_ms, float mpc_pct, float spc_pct, float tcc_pct,
                      uint8_t active_sol, uint8_t kick_pct, uint16_t kick_ms, uint8_t hold_pct) {
    if (mpc_pct < 0.0f)    mpc_pct  = 0.0f;
    if (mpc_pct > 100.0f)  mpc_pct  = 100.0f;
    if (spc_pct < 0.0f)    spc_pct  = 0.0f;
    if (spc_pct > 100.0f)  spc_pct  = 100.0f;
    if (tcc_pct < 0.0f)    tcc_pct  = 0.0f;
    if (tcc_pct > 100.0f)  tcc_pct  = 100.0f;
    if (kick_pct > 100)    kick_pct = 100;
    if (hold_pct > 100)    hold_pct = 100;

    // 10-bit Inverted logic for MPC & SPC: 100.0% pressure => 0 PWM duty
    uint16_t mpc_duty = static_cast<uint16_t>(((100.0f - mpc_pct) * 1023.0f / 100.0f) + 0.5f);
    uint16_t spc_duty = static_cast<uint16_t>(((100.0f - spc_pct) * 1023.0f / 100.0f) + 0.5f);
    // 10-bit Normal logic for TCC: 0.0% => 0 PWM duty, 100.0% => 1023 PWM duty
    uint16_t tcc_duty = static_cast<uint16_t>((tcc_pct * 1023.0f / 100.0f) + 0.5f);
    uint8_t kick_duty = static_cast<uint8_t>((kick_pct * 255) / 100);
    uint8_t hold_duty = static_cast<uint8_t>((hold_pct * 255) / 100);

    ledcWrite(PIN_MPC, mpc_duty);
    ledcWrite(PIN_SPC, spc_duty);
    ledcWrite(PIN_TCC, tcc_duty);

    // Ensure at most ONE routing solenoid can ever be energized at once
    if (active_sol != _last_sol) {
        ledcWrite(PIN_Y3, 0);
        ledcWrite(PIN_Y5, 0);
        ledcWrite(PIN_Y4, 0);
        _last_sol = active_sol;
        _sol_holding = false;
        if (active_sol != SOL_NONE) {
            _sol_kick_start_ms = now_ms;
            writeShiftSol(active_sol, kick_duty);
        }
        return;
    }

    if (active_sol != SOL_NONE && !_sol_holding) {
        if ((now_ms - _sol_kick_start_ms) >= kick_ms) {
            writeShiftSol(active_sol, hold_duty);
            _sol_holding = true;
        }
    }
}
