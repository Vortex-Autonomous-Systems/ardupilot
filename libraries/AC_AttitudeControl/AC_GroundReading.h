#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex: do the downward rangefinders show that the vehicle is on the ground?
  See Copter::update_land_detector().

  A sensor shows the ground if its reading is not more than its reading on the
  ground plus MARGIN_M. The reading on the ground is the lower one of
  RNGFNDx_GNDCLR and the last reading before the takeoff. So a value of
  RNGFNDx_GNDCLR that is too high cannot increase the limit.

  A sensor can show a low value all the time (dirt, a cable, a part of the
  airframe). So these conditions must also be true for the sensor in this
  flight:
  - It showed the ground before the takeoff. If not, RNGFNDx_GNDCLR or the
    place of the takeoff does not agree with the sensor.
  - It then showed clearly more, for HIGH_MS with no interruption.
  - Its reading came down with no step. A step of more than STEP_M is a fault
    or a different object. The sensor must then show clearly more again.

  Each downward sensor with a valid reading must show the ground. A sensor with
  no valid reading has no effect. This is also true for a reading below the
  range of the sensor: many sensors give it on the ground, but some also give it
  when they get no echo at a large height, or with a cable fault.

  The class uses only its arguments (also for the time), so that a unit test
  can prove it.
 */
class AC_GroundReading {
public:
    // The maximum number of sensors
    static constexpr uint8_t SENSORS = 10;

    // 0.1 m for the noise and the resolution of usual sensors, and 0.15 m for
    // an uneven ground. If the detection is wrong, the vehicle falls less than
    // this height
    static constexpr float MARGIN_M = 0.25f;

    // clearly more than the limit of the ground: 5 times the noise
    static constexpr float HIGH_M = 0.5f;
    static constexpr uint32_t HIGH_MS = 1000;

    // a sensor with 10 readings in each second shows a descent of 5 m/s with
    // steps of this size
    static constexpr float STEP_M = 0.5f;

    enum class Reading : uint8_t {
        NONE,       // no valid reading, also below the range of the sensor
        VALID,
        ABOVE_RANGE, // above the range of the sensor
    };

    // Call it in each loop before add(). landed: the vehicle landed or it is
    // disarmed
    void start(bool vehicle_landed, uint32_t time_ms)
    {
        if (vehicle_landed && !landed) {
            for (auto &s : sensors) {
                s = {};
            }
        }
        landed = vehicle_landed;
        now_ms = time_ms;
        ground = false;
        other = false;
    }

    // one downward sensor. clearance_m: RNGFNDx_GNDCLR
    void add(uint8_t sensor, Reading reading, float distance_m, float clearance_m)
    {
        if (sensor >= SENSORS || reading == Reading::NONE) {
            return;
        }
        Sensor &s = sensors[sensor];
        if (reading == Reading::ABOVE_RANGE || !isfinite(distance_m) || !isfinite(clearance_m)) {
            s.above = false;
            other = true;
            return;
        }
        if (landed) {
            s.on_ground = true;
            s.ground_m = distance_m;
            s.last_m = distance_m;
            return;
        }

        if (s.last_m - distance_m > STEP_M) {
            s.high = false;
            s.above = false;
        }
        s.last_m = distance_m;

        const float limit_m = MIN(clearance_m, s.ground_m) + MARGIN_M;
        if (distance_m <= limit_m + HIGH_M) {
            s.above = false;
        } else if (!s.above) {
            s.above = true;
            s.above_ms = now_ms;
        } else if (now_ms - s.above_ms >= HIGH_MS) {
            s.high = true;
        }

        if (s.on_ground && s.ground_m <= clearance_m + MARGIN_M && s.high && distance_m <= limit_m) {
            ground = true;
        } else {
            other = true;
        }
    }

    // call it after add() for each downward sensor
    bool shows_ground() const { return ground && !other; }

private:
    struct Sensor {
        bool on_ground;     // there was a reading before the takeoff
        float ground_m;     // the last reading before the takeoff
        float last_m;       // the last reading
        bool above;         // the reading is clearly more than on the ground
        uint32_t above_ms;  // since this time
        bool high;          // it was so for HIGH_MS in this flight
    };
    Sensor sensors[SENSORS] {};

    bool landed = false;
    uint32_t now_ms = 0;
    bool ground = false;    // a sensor shows the ground
    bool other = false;     // a sensor shows something else
};
