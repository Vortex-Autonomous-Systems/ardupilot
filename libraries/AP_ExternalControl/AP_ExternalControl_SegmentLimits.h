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

/*
  Vortex: the companion segment that did not end, for Copter, Plane and
  Rover.

  The limits belong to the segment: at each start of the item the vehicle
  reads its DO_GUIDED_LIMITS item from the mission
  (AP_Mission::find_guided_limits()). When the mission starts the same item
  again with the same limits (AUTO after a different mode, or a selection of
  the same item), the segment continues: it keeps its start time and its
  start position. A resume must not give the companion more time. With
  different limits it is a new segment. This also applies to an upload while
  the segment runs.
 */
class AP_ExternalControl_SegmentRun
{
public:
    using Limits = AP_ExternalControl_SegmentLimits::Limits;

    // the identity of a segment
    struct Item {
        uint16_t index;     // the mission index
        uint16_t p1;        // the parameter of the item. A mission change can change it
        uint32_t arm_ms;    // the time of the arm: a segment does not continue in the next flight
        Limits limits;      // from the mission, at this start
    };

    // A compare with a value that is not a number is always false: such a
    // limit never trips. The vehicle must not start a segment with it
    static bool valid(const Limits &limits)
    {
        return isfinite(limits.alt_min_m) && isfinite(limits.alt_max_m) && isfinite(limits.horiz_max_m);
    }

    // true if the mission gives no limit
    static bool none(const Limits &limits)
    {
        return equal(limits, Limits {});
    }

    // true if the start of this item continues the segment
    bool continues(const Item &item, bool armed) const
    {
        return same_item(item, armed) && equal(item.limits, last.limits);
    }

    // true if this start is a new segment only because the limits changed
    bool new_limits(const Item &item, bool armed) const
    {
        return same_item(item, armed) && !equal(item.limits, last.limits);
    }

    // mission_ms: the time of the last change of the mission
    void start(const Item &item, uint32_t mission_ms)
    {
        last = item;
        last_mission_ms = mission_ms;
        running = true;
    }

    // Call it regularly in the segment. True one time after each change of
    // the mission: the vehicle then reads the limits again
    bool mission_changed(uint32_t mission_ms)
    {
        if (!running || mission_ms == last_mission_ms) {
            return false;
        }
        last_mission_ms = mission_ms;
        return true;
    }

    // true if these limits are not those of the segment
    bool differs(const Limits &limits) const
    {
        return !equal(limits, last.limits);
    }

    // a limit tripped, or a different navigation item started
    void end()
    {
        running = false;
    }

    // false for an item that the vehicle skipped at its start
    bool active() const
    {
        return running;
    }

private:
    static bool equal(const Limits &a, const Limits &b)
    {
        return a.timeout_ms == b.timeout_ms && is_equal(a.alt_min_m, b.alt_min_m) &&
               is_equal(a.alt_max_m, b.alt_max_m) && is_equal(a.horiz_max_m, b.horiz_max_m);
    }

    bool same_item(const Item &item, bool armed) const
    {
        return running && armed &&
               item.index == last.index && item.p1 == last.p1 && item.arm_ms == last.arm_ms;
    }

    bool running = false;
    Item last {};
    uint32_t last_mission_ms = 0;
};
