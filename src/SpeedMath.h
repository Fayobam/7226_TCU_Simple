#pragma once
#include <stdint.h>

// ============================================================================
// Pure PCNT Sliding-Window RPM & 722.6 Planetary Kinematics
// Hardware-independent so it is directly unit-tested on the host.
// ============================================================================

constexpr uint8_t  PCNT_WINDOW_SLOTS   = 5;   // 5 x 20 ms = 100 ms rolling window
constexpr uint32_t PCNT_SAMPLE_MS      = 20;  // 50 Hz refresh rate
constexpr uint8_t  PCNT_EDGES_PER_PULSE = 2;  // Count both rising & falling edges (2x resolution)

struct PcntWindow {
    uint16_t slots[PCNT_WINDOW_SLOTS] = {};
    uint32_t dt_ms[PCNT_WINDOW_SLOTS] = {};
    uint8_t  idx = 0;
    uint8_t  filled = 0;
    uint32_t sum_edges = 0;
    uint32_t sum_ms = 0;

    void reset();
    float push(uint16_t edges, uint32_t sample_dt_ms, float pulses_per_rev, float max_rpm);
};

// Unified NAG52 planetary turbine equation:
//   turbine = (N2 * K) - (N3 * (K - 1))
// Works across all forward gears (N3=0 in 1st/5th, N2==N3 in 2nd/3rd/4th).
float computeTurbineRpm(float n2_rpm, float n3_rpm, float blend_k);
