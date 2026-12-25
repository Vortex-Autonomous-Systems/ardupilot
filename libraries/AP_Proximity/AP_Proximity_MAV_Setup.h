#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex: the setup of the sensor that sends OBSTACLE_DISTANCE (PRXn_TYPE 2), for
  a user that reads the message itself. The Return around obstacles does this
  (AC_Avoid_ReturnView). The values come from the parameters of the instance
  (AP_Proximity::get_mavlink_setup).

  The struct uses only its values, so that a unit test can prove the rules.
 */
struct AP_Proximity_MAV_Setup {
    static constexpr uint8_t ZONES = 4;     // PRXn_IGN_ANG1 to 4

    float yaw_correction_deg = 0.0f;        // PRXn_YAW_CORR
    bool upside_down = false;               // PRXn_ORIENT
    float max_m = 0.0f;                     // PRXn_MAX, 0 for no limit
    float ignore_angle_deg[ZONES] {};       // PRXn_IGN_ANG, the middle of a zone from the nose
    float ignore_width_deg[ZONES] {};       // PRXn_IGN_WID, the full width of a zone, 0 for no zone

    // true if the direction is in a zone in which the data is wrong, for example
    // because a part of the airframe is in the view
    bool ignores(float angle_deg) const
    {
        for (uint8_t i = 0; i < ZONES; i++) {
            if (is_positive(ignore_width_deg[i]) &&
                fabsf(wrap_180(angle_deg - ignore_angle_deg[i])) <= ignore_width_deg[i] * 0.5f) {
                return true;
            }
        }
        return false;
    }

    // the range in which the data is reliable: the smaller one of PRXn_MAX and
    // the range of the message
    float range_m(float message_m) const
    {
        return is_positive(max_m) && max_m < message_m ? max_m : message_m;
    }
};
