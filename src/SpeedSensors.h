#pragma once
#include <Arduino.h>
#include "driver/pulse_cnt.h"
#include "Config.h"
#include "SpeedMath.h"

class SpeedSensors {
  public:
    bool begin();
    // Call from the 1 ms Core 1 loop; updates every PCNT_SAMPLE_MS (20 ms).
    bool update(uint32_t now_ms, const TcuSettings& cfg, SpeedReadings& out);

  private:
    bool initUnit(pcnt_unit_handle_t* unit_out, uint8_t pin);
    int  readAndClear(pcnt_unit_handle_t unit);

    pcnt_unit_handle_t _u_n2  = nullptr;
    pcnt_unit_handle_t _u_n3  = nullptr;
    pcnt_unit_handle_t _u_out = nullptr;
    pcnt_unit_handle_t _u_eng = nullptr;

    PcntWindow _win_n2;
    PcntWindow _win_n3;
    PcntWindow _win_out;
    PcntWindow _win_eng;

    uint32_t _last_ms = 0;
    uint32_t _seq = 0;
    bool     _hw_ok = false;
};
