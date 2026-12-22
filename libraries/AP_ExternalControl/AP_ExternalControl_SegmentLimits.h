#pragma once

#include <stdint.h>
#include <AP_Math/AP_Math.h>

/*
  Vortex F-10, F-22: the limits of a companion segment of Plane
  (MAV_CMD_DO_GUIDED_LIMITS). Plane::nav_guided_limit_tripped() uses it.
  The class uses only its arguments (also for the time), so that a unit
  test can prove it.
 */
class AP_ExternalControl_SegmentLimits
{
public:
    // The default time limit of a segment. Owner ruling S-106 gives the
    // value of 60 s. A segment must always end, also when the companion does
    // nothing and the mission gives no time limit.
    static constexpr uint32_t DEFAULT_TIMEOUT_MS = 60000;

    // A height or distance limit can be without position data for this time.
    // Then the limit trips. A short gap in the data does not end the segment.
    static constexpr uint32_t NO_POSITION_MS = 2000;

    enum class Trip : uint8_t {
        NONE,
        TIME,
        LOWEST_HEIGHT,
        HIGHEST_HEIGHT,
        DISTANCE,
        POSITION_LOST,
    };

    // the limits of the mission. Zero gives the default time limit, and it
    // disables a height or distance limit
    struct Limits {
        uint32_t timeout_ms;
        float alt_min_m;
        float alt_max_m;
        float horiz_max_m;
    };

    // the position now
    struct Position {
        bool height_valid;
        float height_m;         // above the EKF origin
        bool distance_valid;
        float distance_m;       // horizontal, from the start of the segment
    };

    // each segment has a time limit
    static uint32_t time_limit_ms(uint32_t timeout_ms)
    {
        return timeout_ms > 0 ? timeout_ms : uint32_t(DEFAULT_TIMEOUT_MS);
    }

    // a new segment starts with position data
    void start()
    {
        no_position = false;
    }

    // the first limit that trips
    Trip check(const Limits &limits, const Position &position, uint32_t start_ms, uint32_t now_ms)
    {
        // the time limit always applies
        if (now_ms - start_ms >= time_limit_ms(limits.timeout_ms)) {
            return Trip::TIME;
        }

        // a limit that is set must have its position data
        bool missing = false;

        if (!is_zero(limits.alt_min_m) || !is_zero(limits.alt_max_m)) {
            if (!position.height_valid) {
                missing = true;
            } else if (!is_zero(limits.alt_min_m) && position.height_m < limits.alt_min_m) {
                return Trip::LOWEST_HEIGHT;
            } else if (!is_zero(limits.alt_max_m) && position.height_m > limits.alt_max_m) {
                return Trip::HIGHEST_HEIGHT;
            }
        }

        if (limits.horiz_max_m > 0) {
            if (!position.distance_valid) {
                missing = true;
            } else if (position.distance_m > limits.horiz_max_m) {
                return Trip::DISTANCE;
            }
        }

        if (!missing) {
            no_position = false;
            return Trip::NONE;
        }
        if (!no_position) {
            no_position = true;
            no_position_ms = now_ms;
            return Trip::NONE;
        }
        return now_ms - no_position_ms >= NO_POSITION_MS ? Trip::POSITION_LOST : Trip::NONE;
    }

private:
    bool no_position = false;       // a limit has no position data
    uint32_t no_position_ms = 0;    // since this time
};
