/*
  external control library for copter
 */


#include "AP_ExternalControl_Copter.h"
#if AP_EXTERNAL_CONTROL_ENABLED

#include "Copter.h"

/*
  set linear velocity and yaw rate. Pass NaN for yaw_rate_rads to not control yaw
  velocity is in earth frame, NED, m/s
*/
bool AP_ExternalControl_Copter::set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity_ned_ms, float yaw_rate_rads)
{
    if (!ready_for_external_control()) {
        return false;
    }
    const float checked_yaw_rate_rad = isnan(yaw_rate_rads)? 0: yaw_rate_rads;

    // Copter velocity is positive if aircraft is moving up which is opposite the incoming NED frame.
    copter.mode_guided.set_vel_NED_ms(linear_velocity_ned_ms, false, 0, !isnan(yaw_rate_rads), checked_yaw_rate_rad);
    return true;
}

bool AP_ExternalControl_Copter::set_global_position(const Location& loc)
{
    // Check if copter is ready for external control and returns false if it is not.
    if (!ready_for_external_control()) {
        return false;
    }
    return copter.set_target_location(loc);
}

bool AP_ExternalControl_Copter::set_trajectory(const TrajectorySetpoint &sp)
{
    if (!ready_for_external_control()) {
        return false;
    }

    const Vector3f velocity_ned_ms = sp.use_velocity ? sp.velocity_ned_ms : Vector3f();
    const Vector3f acceleration_ned_mss = sp.use_acceleration ? sp.acceleration_ned_mss : Vector3f();
    const bool yaw_relative = false;

    if (sp.use_position) {
        if (!sp.use_velocity && !sp.use_acceleration) {
            // a plain "go to" target
            return copter.mode_guided.set_pos_NED_m(sp.position_ned_m, sp.use_yaw, sp.yaw_rad, sp.use_yaw_rate, sp.yaw_rate_rads, yaw_relative);
        }
        return copter.mode_guided.set_pos_vel_accel_NED_m(sp.position_ned_m, velocity_ned_ms, acceleration_ned_mss, sp.use_yaw, sp.yaw_rad, sp.use_yaw_rate, sp.yaw_rate_rads, yaw_relative);
    }

    if (sp.use_velocity) {
        copter.mode_guided.set_vel_accel_NED_m(velocity_ned_ms, acceleration_ned_mss, sp.use_yaw, sp.yaw_rad, sp.use_yaw_rate, sp.yaw_rate_rads, yaw_relative);
        return true;
    }

    if (sp.use_acceleration) {
        copter.mode_guided.set_accel_NED_mss(acceleration_ned_mss, sp.use_yaw, sp.yaw_rad, sp.use_yaw_rate, sp.yaw_rate_rads, yaw_relative);
        return true;
    }

    return false;
}

bool AP_ExternalControl_Copter::set_attitude(const AttitudeSetpoint &sp)
{
    if (!ready_for_external_control()) {
        return false;
    }

    Quaternion attitude = sp.attitude;
    if (sp.use_body_rates) {
        // guided mode treats a zero quaternion as a request for rate control
        attitude.zero();
    }

    copter.mode_guided.set_angle(attitude, sp.body_rates_rads, sp.use_thrust ? sp.thrust : sp.climb_rate_ms, sp.use_thrust);
    return true;
}

bool AP_ExternalControl_Copter::hold()
{
    if (!copter.flightmode->in_guided_mode()) {
        return false;
    }
    // zero velocity with a yaw rate of zero: a plain hold_position() would
    // leave the vehicle turning at the last yaw rate it was given
    const bool use_yaw = false;
    const bool use_yaw_rate = true;
    copter.mode_guided.set_vel_accel_NED_m(Vector3f(), Vector3f(), use_yaw, 0.0, use_yaw_rate, 0.0);
    return true;
}

bool AP_ExternalControl_Copter::land(ModeReason reason)
{
    return copter.set_mode(Mode::Number::LAND, reason);
}

bool AP_ExternalControl_Copter::return_to_launch(bool smart, ModeReason reason)
{
#if MODE_SMARTRTL_ENABLED
    if (smart && copter.set_mode(Mode::Number::SMART_RTL, reason)) {
        return true;
    }
#endif
#if MODE_RTL_ENABLED
    return copter.set_mode(Mode::Number::RTL, reason);
#else
    return false;
#endif
}

bool AP_ExternalControl_Copter::in_external_control_mode() const
{
    return copter.flightmode->in_guided_mode();
}

bool AP_ExternalControl_Copter::ready_for_external_control()
{
    return copter.flightmode->in_guided_mode() && copter.motors->armed();
}

#endif // AP_EXTERNAL_CONTROL_ENABLED
