#pragma once

#include <AC_AttitudeControl/AC_LandingDemand.h>

/*
  Vortex: what Copter::update_land_detector() gives to AC_LandingDemand. These
  are the decisions between the vehicle and the rules. The classes use only
  their arguments, so that a unit test can prove them.
 */

/*
  The statement of the flight mode in one loop: it goes down and can land there.
  See Copter::descends_to_land()
 */
class AC_LandingStatement {
public:
    // down with no known end
    void state()
    {
        stated = true;
        has_target = false;
        target_d_m = 0.0f;
    }

    // down to this height. Down is positive, with no offset and no terrain
    // altitude, as the desired position of AC_PosControl
    void state_target(float height_d_m)
    {
        stated = true;
        has_target = true;
        target_d_m = height_d_m;
    }

    // the end of the loop, or a mode that uses the code of a different mode
    void clear()
    {
        stated = false;
        has_target = false;
        target_d_m = 0.0f;
    }

    // For a mode that gets its climb rate from a companion or a station.
    // demanded_ms is this rate, and used_ms is the rate that the controller
    // gets: after the timeout of the target it is 0, and the avoidance of
    // obstacles can change it. A descent only to avoid an obstacle is no landing
    static bool goes_down(float demanded_ms, float used_ms)
    {
        return is_negative(demanded_ms) && is_negative(used_ms);
    }

    // For the landing controller. A stick can change the mode in the same loop:
    // the code of the old mode continues to the end of the loop, and the new
    // mode does not land
    static bool lands(float climb_rate_ms, bool mode_is_landing)
    {
        return is_negative(climb_rate_ms) && mode_is_landing;
    }

    // in.height_m must have its value
    void fill(AC_LandingDemand::Input &in, float pos_offset_u_m, float terrain_d_m) const
    {
        in.landing_stated = stated;
        in.has_target = has_target;
        in.target_m = 0.0f;
        in.above_target_m = 0.0f;
        if (has_target) {
            in.target_m = -target_d_m;
            // the target has no offset and no terrain altitude
            in.above_target_m = in.height_m - in.target_m - pos_offset_u_m + terrain_d_m;
        }
    }

private:
    bool stated = false;
    bool has_target = false;
    float target_d_m = 0.0f;
};

/*
  The signs of a landing in one loop
 */
struct AC_LandingSigns {
    bool stays_up;              // a landing on a target that moves climbs or holds its height
    bool releases_load;         // a payload place holds its height while it releases its load
    bool accel_low;             // no acceleration
    bool speed_low;             // a low vertical speed
    bool rangefinder_low;       // no healthy rangefinder shows a large height
    bool weight_on_wheels;      // there is weight on the wheels, or it is not known
    bool motors_low;            // the motors are at the lower limit
    bool mix_at_min;            // the throttle mix is at its minimum
    bool large_angle_request;   // a large lean demand
    bool large_angle_error;     // a large error of the attitude

    // all signs without the motors, the mix and the lean
    bool other() const
    {
        return !stays_up && accel_low && speed_low && rangefinder_low && weight_on_wheels;
    }

    bool level() const { return !large_angle_request && !large_angle_error; }

    // the signs of a landing, for land_complete_maybe
    bool landing() const { return other() && level() && motors_low && mix_at_min; }

    // the signs of a ground contact. The lean is not a condition, because the
    // relax removes it. ne_active, d_active: the position controllers run.
    // permitted: AC_LandingDemand::contact_permitted()
    bool contact(bool ne_active, bool d_active, bool permitted) const
    {
        return other() && motors_low && ne_active && d_active && permitted;
    }

    void fill(AC_LandingDemand::Input &in) const
    {
        in.signs = other() && level();
        in.motors_low = motors_low;
        in.mix_at_min = mix_at_min;
        // a landing in the hold of a payload place stops the mission after a
        // good release
        in.slow_permitted = !releases_load;
    }
};
