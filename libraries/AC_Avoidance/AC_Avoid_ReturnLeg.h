#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex: the start and the heights of the return leg with the obstacle function
  (Copter, RTL_OBS_ENABLE 1). AC_Avoid_Return has the decisions.

  The classes use only their arguments, so that a unit test can prove them.
 */

/*
  The function needs a position for its start. With no position in the first
  loop of the return leg the start stays open, and the vehicle tries it in each
  loop. Until then RTL flies as with no obstacle function.
 */
class AC_Avoid_ReturnStart
{
public:
    static constexpr uint32_t LATE_MS = 1000;   // the time of the EKF failsafe

    // the start was not possible in this loop
    void open(uint32_t now_ms)
    {
        if (!is_open_now) {
            is_open_now = true;
            told = false;
            open_ms = now_ms;
        }
    }
    // the function started, or this leg does not have it
    void close() { is_open_now = false; }
    bool is_open() const { return is_open_now; }

    // true one time if the start is open for a longer time: the pilot gets a text
    bool late(uint32_t now_ms)
    {
        if (!is_open_now || told || now_ms - open_ms < LATE_MS) {
            return false;
        }
        told = true;
        return true;
    }

private:
    bool is_open_now = false;
    bool told = false;
    uint32_t open_ms = 0;
};

// The ceiling of the climbs, and the height of the flight home
class AC_Avoid_ReturnHeight
{
public:
    // The heights are in m above the origin, if there is no other text
    struct Ceiling {
        float up_m;             // the vehicle
        float start_up_m;       // the start of the return leg
        float climb_m;          // RTL_OBS_CLIMB
        bool has_limit;         // the EKF has a limit
        float limit_up_m;
        bool has_fence;         // the altitude fence is on
        bool fence_alt_good;    // the height of the vehicle in the frame of the fence is known
        float fence_m;          // the fence less its margin, in the frame of the fence
        float fence_alt_m;      // the vehicle, in the same frame
        bool has_above;         // a sensor sees an obstacle above the vehicle
        float above_m;          // the distance to it
        float margin_m;         // AVOID_MARGIN
    };

    // The height from the vehicle to the ceiling: the lowest limit applies. It is negative above the ceiling
    static float room_m(const Ceiling &c)
    {
        float room = c.start_up_m + MAX(c.climb_m, 0.0f) - c.up_m;
        if (c.has_limit) {
            room = MIN(room, c.limit_up_m - c.up_m);
        }
        if (c.has_fence) {
            if (!c.fence_alt_good) {
                // a height that is not known gives no climb
                return 0.0f;
            }
            room = MIN(room, c.fence_m - c.fence_alt_m);
        }
        if (c.has_above && is_positive(c.above_m)) {
            room = MIN(room, c.above_m - c.margin_m);
        }
        return room;
    }

    struct Target {
        float alt_m;
        bool from_origin;       // true: above the origin. false: in the frame of the planned height
    };

    // The target of the flight home: the planned height, and not lower than now. height_m is the vehicle in the frame of
    // the planned height. If this height is not known, the vehicle keeps its present height above the origin. offset_m is
    // the offset of the position controller, which it adds itself
    static Target flight_home(float planned_m, bool height_known, float height_m, float up_m, float offset_m)
    {
        if (!height_known) {
            return Target { up_m - offset_m, true };
        }
        return Target { MAX(planned_m, height_m - offset_m), false };
    }
};
