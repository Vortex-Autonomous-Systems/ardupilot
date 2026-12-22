#pragma once

#include <stdint.h>
#include <AP_Math/AP_Math.h>

/*
  Vortex: the window of samples of the late calibration of a baro
  (BARO-1). See AP_Baro::update_late_calibration(). The class uses only its
  arguments (also for the time), so that a unit test can prove it.

  One sample is not enough: a sensor can start with a wrong first
  value. The late calibration takes the mean of the window of good
  samples, as the boot calibration does. The rules are:
   - the window has at least MIN_MS of time and
     MIN_SAMPLES samples. A sample is new when last_update_ms
     changes. The slowest vehicle task that calls update() runs at
     5 Hz, so the time limit gives at least 10 samples.
   - the window starts again on a sample that is not good: the sensor
     is not healthy, the altitude is not ok, or the pressure is not a
     positive finite number.
   - the window starts again when its spread (highest minus lowest
     pressure) is more than MAX_SPREAD_PA. A vehicle at rest
     on the ground sees a few Pascal of noise and a slow weather change
     (about 100 Pa in one hour). 1 m of height is 12 Pa
     (air density 1.225 kg/m3 times 9.81 m/s2), so 50 Pa is about 4 m,
     more than the noise of a baro and a gust, and less than a floor of
     a building and a vehicle that is carried.
 */
class AP_Baro_LateCal {
public:
    static constexpr uint32_t MIN_MS = 2000;
    static constexpr uint16_t MIN_SAMPLES = 8;
    static constexpr float MAX_SPREAD_PA = 50.0f;

    // start the window again
    void restart() { count = 0; }

    /*
      one call for each update of the baro. good is false if the sensor is
      not healthy or its altitude is not ok. stamp_ms is the time of the
      sample, and pressure is in Pascal. Returns true when the window is
      complete. mean_pressure then has the mean, and the window starts again
     */
    bool sample(bool good, uint32_t stamp_ms, float pressure, float &mean_pressure)
    {
        if (!good) {
            restart();
            return false;
        }
        if (count != 0 && stamp_ms == last_ms) {
            // no new sample since the last call
            return false;
        }
        if (isnan(pressure) || isinf(pressure) || !is_positive(pressure)) {
            restart();
            return false;
        }
        last_ms = stamp_ms;
        if (count == 0) {
            // the first sample of a window
            start_ms = stamp_ms;
            first = pressure;
            sum = 0;
            lowest = 0;
            highest = 0;
            count = 1;
            return false;
        }
        const float deviation = pressure - first;
        sum += deviation;
        lowest = MIN(lowest, deviation);
        highest = MAX(highest, deviation);
        if (count < UINT16_MAX) {
            count++;
        }
        if (highest - lowest > MAX_SPREAD_PA) {
            // the pressure moves too much for a vehicle at rest
            restart();
            return false;
        }
        if (stamp_ms - start_ms < MIN_MS || count < MIN_SAMPLES) {
            return false;
        }
        mean_pressure = first + sum / count;
        restart();
        return true;
    }

private:
    uint16_t count = 0;     // number of good samples in the window, 0: no window
    uint32_t start_ms = 0;  // time of the first sample
    uint32_t last_ms = 0;   // time of the last sample
    float first = 0;        // pressure of the first sample
    float sum = 0;          // sum of (pressure - first)
    float lowest = 0;       // lowest (pressure - first)
    float highest = 0;      // highest (pressure - first)
};
