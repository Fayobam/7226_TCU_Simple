#include "SpeedMath.h"
#include <math.h>

void PcntWindow::reset() {
    for (uint8_t i = 0; i < PCNT_WINDOW_SLOTS; ++i) {
        slots[i] = 0;
        dt_ms[i] = 0;
    }
    idx = 0;
    filled = 0;
    sum_edges = 0;
    sum_ms = 0;
}

float PcntWindow::push(uint16_t edges, uint32_t sample_dt_ms, float pulses_per_rev, float max_rpm) {
    if (sample_dt_ms == 0 || pulses_per_rev < 1.0f) return 0.0f;

    sum_edges -= slots[idx];
    sum_ms    -= dt_ms[idx];

    slots[idx] = edges;
    dt_ms[idx] = sample_dt_ms;

    sum_edges += edges;
    sum_ms    += sample_dt_ms;

    idx = (idx + 1) % PCNT_WINDOW_SLOTS;
    if (filled < PCNT_WINDOW_SLOTS) filled++;

    if (sum_ms == 0 || sum_edges == 0) return 0.0f;

    // Edges per revolution = pulses_per_rev * 2 (rising + falling)
    float revs = static_cast<float>(sum_edges) / (pulses_per_rev * static_cast<float>(PCNT_EDGES_PER_PULSE));
    float rpm  = revs * (60000.0f / static_cast<float>(sum_ms));

    if (rpm < 0.0f) rpm = 0.0f;
    if (rpm > max_rpm) rpm = max_rpm;
    return rpm;
}

float computeTurbineRpm(float n2_rpm, float n3_rpm, float blend_k) {
    if (n2_rpm <= 0.0f) return 0.0f;
    float t = (n2_rpm * blend_k) - (n3_rpm * (blend_k - 1.0f));
    return (t > 0.0f) ? t : 0.0f;
}
