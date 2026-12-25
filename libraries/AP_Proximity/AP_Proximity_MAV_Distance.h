#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex: the meaning of one distance of an OBSTACLE_DISTANCE message (owner
  ruling of 2026-12-24). An obstacle that is nearer than the range of the sensor
  is an obstacle at the smallest distance. It must not disappear: the vehicle
  would then fly at it. The vehicle selects this rule with its obstacle functions
  (AP_Proximity::set_near_is_obstacle). Without it the rule of ArduPilot applies:
  a distance that is too near is no data.

  The class uses only its arguments, so that a unit test can prove the rule.
 */
class AP_Proximity_MAV_Distance
{
public:
    static constexpr uint16_t NOT_KNOWN_CM = 65535;

    // True for an obstacle: distance_m is then its distance. min_cm and max_cm
    // are the range in the message. param_min_m is PRX1_MIN, 0 for none
    static bool obstacle(uint16_t distance_cm, uint16_t min_cm, uint16_t max_cm, float param_min_m, bool near_is_obstacle, float &distance_m)
    {
        if (distance_cm == NOT_KNOWN_CM || distance_cm > max_cm) {
            // not known, or no obstacle in the range
            return false;
        }
        if (distance_cm == 0 && min_cm == 0) {
            // a sender with no smallest distance uses 0 for "no data"
            return false;
        }
        if (!near_is_obstacle) {
            distance_m = distance_cm * 0.01f;
            return distance_cm >= min_cm;
        }
        distance_m = MAX(MAX(distance_cm, min_cm) * 0.01f, param_min_m);
        return true;
    }
};
