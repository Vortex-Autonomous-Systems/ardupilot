#pragma once

#include <stdint.h>

/*
  Vortex (owner ruling of 2026-12-24): the companion gets control only while
  a fence limits the distance of the vehicle. This class tells if the fence
  that is on now is such a fence.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AP_ExternalControl_FenceRule
{
public:
    // a larger radius is no limit. It is the limit of a position setpoint
    static constexpr float MAX_RADIUS_M = 1.0e6f;

    struct Fence {
        bool action_acts;           // the vehicle does something at a breach: action_acts()
        bool circle_on;             // the circle fence is enabled now
        float circle_radius_m;
        bool polygon_on;            // the polygon fence is enabled now
        bool polygon_loaded;        // its zones are loaded from the storage
        uint16_t inclusion_zones;   // the loaded inclusion polygons and inclusion circles
    };

    /*
      A ceiling, a floor and an exclusion zone give no limit of the distance.
      A fence that only reports a breach stops nothing.
     */
    static bool limits_distance(const Fence &fence)
    {
        if (!fence.action_acts) {
            return false;
        }
        // false also for a radius that is not a number
        if (fence.circle_on && fence.circle_radius_m > 0.0f && fence.circle_radius_m <= MAX_RADIUS_M) {
            return true;
        }
        return fence.polygon_on && fence.polygon_loaded && fence.inclusion_zones > 0;
    }

    /*
      The fence went off in a companion segment of a mission. The vehicle
      holds, and the limits of the segment continue. A segment with no time
      limit would then have no end. true if the loss action must end it now.
      refused_ms: the time since the fence refuses the control.
      timeout_ms: the time limit of the companion heartbeat, 0 for none
     */
    static bool segment_must_end(bool segment, bool time_limit, uint32_t refused_ms, uint32_t timeout_ms)
    {
        return segment && !time_limit && timeout_ms != 0 && refused_ms > timeout_ms;
    }

    enum class Vehicle : uint8_t {
        COPTER,
        PLANE,
        ROVER,
    };

    /*
      true if the vehicle does something at a breach with this FENCE_ACTION.
      The numbers are the cases of fence_check() of each vehicle. A value
      with no case does nothing on a Plane and a Rover. On a Copter it is a
      return.
     */
    static bool action_acts(Vehicle vehicle, int16_t action)
    {
        switch (vehicle) {
        case Vehicle::COPTER:
            return action != 0;
        case Vehicle::PLANE:
            // RTL, guided, guided with the throttle of the pilot, autoland
            return action == 1 || (action >= 6 && action <= 8);
        case Vehicle::ROVER:
            return action >= 1 && action <= 6;
        }
        return false;
    }
};
