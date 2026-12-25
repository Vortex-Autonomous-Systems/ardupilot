/*
  external control library for rover
 */


#include "AP_ExternalControl_Rover.h"
#if AP_EXTERNAL_CONTROL_ENABLED

#include "Rover.h"

#include <AP_ExternalControl/AP_ExternalControl_RoverStop.h>

/*
  set linear velocity and yaw rate. Pass NaN for yaw_rate_rads to not control yaw
  velocity is in earth frame, NED, m/s
*/
bool AP_ExternalControl_Rover::set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity_ned_ms, float yaw_rate_rads)
{
    if (!ready_for_external_control()) {
        return false;
    }

    // rover is commanded in body-frame using FRD convention
    auto &ahrs = AP::ahrs();
    Vector3f linear_velocity_body = ahrs.earth_to_body(linear_velocity_ned_ms);

    const float target_speed = linear_velocity_body.x;
    const float turn_rate_cds = isnan(yaw_rate_rads)? 0: degrees(yaw_rate_rads)*100;

    rover.mode_guided.set_desired_turn_rate_and_speed(turn_rate_cds, target_speed);
    return true;
}

bool AP_ExternalControl_Rover::set_global_position(const Location& loc)
{
    // set_target_location only checks if the rover is in guided mode or
    // not. Vortex F-19 (script item fault): that check is also true in a
    // NAV_SCRIPT_TIME item
    if (!in_external_control_mode()) {
        return false;
    }
    return rover.set_target_location(loc);
}

/*
  Trajectory setpoint.  Only the horizontal components are used.
*/
bool AP_ExternalControl_Rover::set_trajectory(const TrajectorySetpoint &sp)
{
    // Vortex F-19 (script item fault): set_target_location() below also
    // accepts a target in a NAV_SCRIPT_TIME item
    if (sp.use_acceleration || !in_external_control_mode()) {
        return false;
    }

    if (sp.use_position) {
        if (sp.use_velocity) {
            return false;
        }
        // without an origin the offset would be taken from latitude and longitude zero
        Location origin;
        if (!AP::ahrs().get_origin(origin)) {
            return false;
        }
        const Location loc = Location::from_ekf_offset_NED_m(sp.position_ned_m, Location::AltFrame::ABOVE_ORIGIN);
        // set_target_location checks that rover is in guided mode
        return rover.set_target_location(loc);
    }

    if (!sp.use_velocity || !ready_for_external_control()) {
        return false;
    }

    if (sp.use_yaw_rate) {
        // turn rate with the speed along the vehicle's forward axis
        const Vector3f velocity_body = AP::ahrs().earth_to_body(sp.velocity_ned_ms);
        rover.mode_guided.set_desired_turn_rate_and_speed(degrees(sp.yaw_rate_rads) * 100, velocity_body.x);
        return true;
    }

    const float speed_ms = sp.velocity_ned_ms.xy().length();
    if (sp.use_yaw) {
        rover.mode_guided.set_desired_heading_and_speed(wrap_360_cd(degrees(sp.yaw_rad) * 100), speed_ms);
        return true;
    }

    if (speed_ms < 0.05) {
        // too slow to take a heading from the velocity, stop without turning
        rover.mode_guided.set_desired_turn_rate_and_speed(0, 0);
        return true;
    }

    // head along the velocity vector
    const float heading_rad = atan2f(sp.velocity_ned_ms.y, sp.velocity_ned_ms.x);
    rover.mode_guided.set_desired_heading_and_speed(wrap_360_cd(degrees(heading_rad) * 100), speed_ms);
    return true;
}

bool AP_ExternalControl_Rover::hold()
{
    if (!in_external_control_mode()) {
        return false;
    }
    rover.mode_guided.start_stop();
    // Vortex: start_stop() is also a part of the entry into GUIDED, so it
    // does not tell the companion control
    note_vehicle_target();
    return true;
}

bool AP_ExternalControl_Rover::return_to_launch(bool smart, ModeReason reason)
{
    if (smart && rover.set_mode(rover.mode_smartrtl, reason)) {
        return true;
    }
    return rover.set_mode(rover.mode_rtl, reason);
}

/*
  the modes the companion flies: GUIDED, and a companion segment in AUTO.
  Vortex F-19 (script item fault): the guided sub-mode of a NAV_SCRIPT_TIME
  item belongs to the script, not to the companion
 */
bool AP_ExternalControl_Rover::in_external_control_mode() const
{
    return rover.control_mode == &rover.mode_guided || in_companion_segment();
}

/*
  Vortex F-19 (owner ruling S-112 with S-106): a NAV_GUIDED_ENABLE item of
  the mission runs in AUTO. A NAV_SCRIPT_TIME item is not a companion segment
 */
bool AP_ExternalControl_Rover::in_companion_segment() const
{
    return rover.control_mode == &rover.mode_auto && rover.control_mode->in_guided_mode() &&
           rover.mode_auto.mission.get_current_nav_cmd().id == MAV_CMD_NAV_GUIDED_ENABLE;
}

/*
  Vortex F-19 (segment fault): the count of the starts of a
  NAV_GUIDED_ENABLE item. It is a better identity than the mission index:
  a DO_JUMP can start the same item again with no other navigation item
  between, and the index then does not change
 */
uint32_t AP_ExternalControl_Rover::companion_segment_id() const
{
    return rover.mode_auto.nav_guided_starts();
}

/*
  Vortex: a segment of Rover has a time limit only if the mission gives it
 */
uint32_t AP_ExternalControl_Rover::segment_time_limit_ms() const
{
    return rover.mode_guided.limit_timeout_ms();
}

/*
  Vortex F-19 (script item fault): a NAV_SCRIPT_TIME item of the mission
  runs in AUTO. A Lua script drives the vehicle
 */
bool AP_ExternalControl_Rover::in_script_control() const
{
    return rover.control_mode == &rover.mode_auto &&
           rover.mode_auto.mission.get_current_nav_cmd().id == MAV_CMD_NAV_SCRIPT_TIME;
}

// Vortex F-19 (S-125): in each mode, also with the pilot or a failsafe
bool AP_ExternalControl_Rover::landed() const
{
    Vector3f velocity_ned_ms;
    const bool speed_known = AP::ahrs().get_velocity_NED(velocity_ned_ms);
    return AP_ExternalControl_RoverStop::stands(speed_known, velocity_ned_ms.xy().length(),
            rover.g2.attitude_control.get_stop_speed(), rover.g2.motors.active());
}

// Vortex F-18: AUTO. The returns do not use the mission
bool AP_ExternalControl_Rover::flies_mission(bool &landing_sequence) const
{
    if (rover.control_mode != &rover.mode_auto) {
        return false;
    }
    landing_sequence = rover.mode_auto.mission.get_in_landing_sequence_flag() ||
                       rover.mode_auto.mission.get_in_return_path_flag();
    return true;
}

/*
  Vortex F-19 (EC-14): the speed limit of a companion setpoint is the
  speed of the vehicle's own guided navigation. A rover target is on the
  ground: the altitude floor of the companion does not apply.
 */
bool AP_ExternalControl_Rover::get_limits(Limits &limits) const
{
    limits.speed_ne_ms = rover.g2.wp_nav.get_default_speed();
    limits.altitude_floor = false;
    return true;
}

// the guided mode, where the companion takes off
bool AP_ExternalControl_Rover::companion_mode(uint8_t &mode) const
{
    mode = uint8_t(Mode::Number::GUIDED);
    return true;
}

// Vortex F-18, F-19 (owner ruling S-124): the modes that the companion can
// select while the vehicle is armed
bool AP_ExternalControl_Rover::companion_safety_mode(uint8_t mode) const
{
    switch (Mode::Number(mode)) {
    case Mode::Number::HOLD:
    case Mode::Number::RTL:
    case Mode::Number::SMART_RTL:
        return true;
    default:
        break;
    }
    return false;
}

// Vortex: the mode that stops the vehicle at its place
bool AP_ExternalControl_Rover::companion_hold_mode(uint8_t mode) const
{
    return Mode::Number(mode) == Mode::Number::HOLD;
}

bool AP_ExternalControl_Rover::ready_for_external_control()
{
    return in_external_control_mode() && rover.arming.is_armed();
}

#endif // AP_EXTERNAL_CONTROL_ENABLED
