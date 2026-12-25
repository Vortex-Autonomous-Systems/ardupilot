#pragma once

#include <stdint.h>
#include <AP_Math/AP_Math.h>

/*
  Vortex S-150: the values of the update lock (DDS_UPD_LOCK).

  - 0: no lock.
  - 1 to MAX_S: a lease in seconds. The vehicle counts it down.
  - HOLD, only this one value: the update is not complete. There is no count
    and no end by time. A write of 0 removes the lock.
  - Each other value above MAX_S is MAX_S. Each value below 0 is 0.

  HOLD is a large value above 0 by design: each firmware version has a lock
  with it.

  While the vehicle is armed no write starts a lock. The lock must not be in
  storage in flight: a restart in the air must permit an arm.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AP_ExternalControl_UpdateLock
{
public:
    // the longest lease, s
    static constexpr int16_t MAX_S = 1800;
    // the lock with no end by time
    static constexpr int16_t HOLD = 30000;

    // the value that the vehicle uses for a value in the parameter
    static int16_t used(const int16_t value, const bool armed)
    {
        if (armed || value <= 0) {
            return 0;
        }
        if (value == HOLD) {
            return HOLD;
        }
        // the casts give values: a reference to MAX_S needs a definition of it
        return value > int16_t(MAX_S) ? int16_t(MAX_S) : value;
    }

    // true if a source that is not the companion can write value now. A value
    // that is not a number is not zero. The check for NaN is before each
    // comparison: a comparison with NaN stops a simulator
    static bool write_permitted(const float value, const bool armed)
    {
        return !armed || (!isnan(value) && is_zero(value));
    }

    // true if the companion can write value now. present is the value of the
    // parameter. A lease must not replace HOLD: a program that renews a lease
    // does not know that a different update is not complete. Only 0 ends HOLD
    static bool companion_write_permitted(const float value, const bool armed, const float present)
    {
        if (!write_permitted(value, armed)) {
            return false;
        }
        if (!is_equal(present, float(HOLD))) {
            return true;
        }
        return !isnan(value) && (is_zero(value) || is_equal(value, float(HOLD)));
    }
};
