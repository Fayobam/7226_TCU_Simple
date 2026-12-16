#pragma once
#include <Arduino.h>
#include "Config.h"

class Inputs {
  public:
    void begin();
    void update(uint32_t now_ms, const TcuSettings& cfg, InputReadings& out);

  private:
    void readButtons(uint32_t now_ms, InputReadings& out);
    void readTps(const TcuSettings& cfg, InputReadings& out);
    void readAtf(uint32_t now_ms, InputReadings& out);

    bool     _up_prev = false;
    bool     _down_prev = false;
    uint32_t _last_up_ms = 0;
    uint32_t _last_down_ms = 0;

    float    _tps_v = 0.0f;
    float    _tps_win[3] = {0.0f, 0.0f, 0.0f};
    uint8_t  _tps_win_idx = 0;
    bool     _tps_win_init = false;
    float    _tps_filt = 0.0f;
    bool     _tps_valid = false;
    float    _atf_v = 3.3f;
    float    _atf_temp_c = 40.0f;
    bool     _atf_valid = false;

    // 100 ms debounce on ATF P/N open vs engaged circuit
    bool     _pn_state = true;       // Start safe in P/N until engaged confirmed
    bool     _pn_candidate = true;
    uint32_t _pn_since_ms = 0;

    uint8_t  _adc_phase = 0;         // Alternate TPS / ATF each 1 ms tick (500 Hz each)
};
