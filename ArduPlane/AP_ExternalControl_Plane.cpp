/*
  external control library for plane
 */


#include "AP_ExternalControl_Plane.h"
#if AP_EXTERNAL_CONTROL_ENABLED

#include "Plane.h"

/*
  Sets the target global position for a loiter point.
*/
bool AP_ExternalControl_Plane::set_global_position(const Location& loc)
{

    // set_target_location already checks if plane is ready for external control.
    // It doesn't check if flying or armed, just that it's in guided mode or
    // in a companion segment in AUTO (Vortex F-10).
    return plane.set_target_location(loc);
}

/*
  Sets the target airspeed.
*/
bool AP_ExternalControl_Plane::set_airspeed(const float airspeed)
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // The command is only valid in guided mode. Vortex F-10: not in a
    // companion segment either, because AUTO does not use the guided
    // airspeed slew
    if (plane.control_mode != &plane.mode_guided) {
        return false;
    }

    // Assume the user wanted maximum acceleration.
    const float acc_instant = 0.0;
    return plane.mode_guided.handle_change_airspeed(airspeed, acc_instant);
#else 
  return false;
#endif
}

/*
  Trajectory setpoint.  Only a position target is supported.
*/
bool AP_ExternalControl_Plane::set_trajectory(const TrajectorySetpoint &sp)
{
    if (!sp.use_position || sp.use_velocity || sp.use_acceleration) {
        return false;
    }
    // without an origin the offset would be taken from latitude and longitude zero
    Location origin;
    if (!AP::ahrs().get_origin(origin)) {
        return false;
    }
    const Location loc = Location::from_ekf_offset_NED_m(sp.position_ned_m, Location::AltFrame::ABOVE_ORIGIN);

    // set_target_location checks that plane is in guided mode
    return plane.set_target_location(loc);
}

/*
  Loiter (or hover) at the current location, staying in guided mode, or in
  the companion segment in AUTO (Vortex F-10).
*/
bool AP_ExternalControl_Plane::hold()
{
    if (plane.nav_guided_active()) {
        // the segment keeps its flight type: a hovering segment hovers
        plane.nav_guided_set_target(plane.current_loc);
        return true;
    }
    if (plane.control_mode != &plane.mode_guided) {
        return false;
    }
#if HAL_QUADPLANE_ENABLED
    // A QuadPlane that is hovering has to stay hovering.  A guided target
    // on its own flies it as a fixed wing unless Q_GUIDED_MODE is set, and
    // a transition to forward flight is no way to stop.
    const bool hovering = plane.quadplane.available() && plane.quadplane.in_vtol_mode();
#endif
    if (!plane.set_target_location(plane.current_loc)) {
        return false;
    }
#if HAL_QUADPLANE_ENABLED
    if (hovering) {
        plane.auto_state.vtol_loiter = true;
        plane.quadplane.guided_start();
    }
#endif
    return true;
}

/*
  Land at the current position.  A fixed wing landing needs a planned
  approach so this is only available on QuadPlanes.
*/
bool AP_ExternalControl_Plane::land(ModeReason reason)
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.available()) {
        return plane.set_mode(plane.mode_qland, reason);
    }
#endif
    return false;
}

/*
  Return to launch.  A QuadPlane in VTOL flight returns as a VTOL.
*/
bool AP_ExternalControl_Plane::return_to_launch(bool smart, ModeReason reason)
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.available() && plane.quadplane.in_vtol_mode()) {
        return plane.set_mode(plane.mode_qrtl, reason);
    }
#endif
    return plane.set_mode(plane.mode_rtl, reason);
}

/*
  the modes the companion flies: GUIDED, and a companion segment in AUTO
  (MAV_CMD_NAV_GUIDED_ENABLE, Vortex F-10)
 */
bool AP_ExternalControl_Plane::in_external_control_mode() const
{
    return plane.control_mode == &plane.mode_guided || plane.nav_guided_active();
}

/*
  Vortex F-19, F-22 (owner ruling S-106): the early end of a companion
  segment. The vehicle refuses when no segment is active. It selects no
  mission item and it changes no flight mode.
 */
bool AP_ExternalControl_Plane::end_segment()
{
    return plane.nav_guided_end_segment();
}

/*
  Vortex F-19 (owner ruling S-112 with S-106): a NAV_GUIDED_ENABLE segment
  of the mission runs in AUTO
 */
bool AP_ExternalControl_Plane::in_companion_segment() const
{
    return plane.nav_guided_active();
}

/*
  Vortex F-19 (segment fault): the count of the new segment starts. It
  follows the segment of F-22: a restart of the item of the active segment
  (a resume of AUTO, a new selection of the same item) continues the same
  segment and does not count. Each other start counts, also a start of the
  same item after its end (a DO_JUMP). The mission index does not see that
 */
uint32_t AP_ExternalControl_Plane::companion_segment_id() const
{
    return plane.nav_guided.starts;
}

/*
  Vortex F-19 (script item fault): a NAV_SCRIPT_TIME item of the mission
  runs in AUTO. A Lua script flies the vehicle. in_external_control_mode()
  is already false there. This check also refuses the commands
 */
bool AP_ExternalControl_Plane::in_script_control() const
{
    return plane.control_mode == &plane.mode_auto &&
           plane.mission.get_current_nav_cmd().id == MAV_CMD_NAV_SCRIPT_TIME;
}

// Vortex F-18: AUTO, and an RTL that goes to AUTO with the landing sequence
// or the return path of the mission (RTL_AUTOLAND)
bool AP_ExternalControl_Plane::flies_mission(bool &landing_sequence) const
{
    if (plane.control_mode == &plane.mode_auto) {
        landing_sequence = plane.failsafe_in_landing_sequence() ||
                           plane.mission.get_in_return_path_flag();
        return true;
    }
    if (plane.control_mode != &plane.mode_rtl || plane.auto_state.checked_for_autoland) {
        return false;
    }
    switch (RtlAutoland(plane.g.rtl_autoland.get())) {
    case RtlAutoland::RTL_THEN_DO_LAND_START:
    case RtlAutoland::RTL_IMMEDIATE_DO_LAND_START:
    case RtlAutoland::DO_RETURN_PATH_START:
        landing_sequence = true;
        return true;
    case RtlAutoland::RTL_DISABLE:
    case RtlAutoland::NO_RTL_GO_AROUND:
        break;
    }
    return false;
}

// the guided mode, where the companion takes off
bool AP_ExternalControl_Plane::companion_mode(uint8_t &mode) const
{
    mode = uint8_t(Mode::Number::GUIDED);
    return true;
}

// a companion disarm is accepted only when the vehicle does not fly
bool AP_ExternalControl_Plane::landed() const
{
    return !plane.is_flying();
}

// Vortex: roll and pitch with the stick mixing (STICK_MIXING), and the yaw of a
// hovering QuadPlane. get_control_in() gives 0 in the dead zone
bool AP_ExternalControl_Plane::pilot_moves_vehicle() const
{
    if (plane.stick_mixing_enabled() &&
        (plane.channel_roll->get_control_in() != 0 || plane.channel_pitch->get_control_in() != 0)) {
        return true;
    }
#if HAL_QUADPLANE_ENABLED
    return rc().has_valid_input() && plane.quadplane.available() && plane.quadplane.in_vtol_mode() &&
           plane.channel_rudder->get_control_in() != 0;
#else
    return false;
#endif
}

// Vortex F-19 (EC-02): the end point of QuadPlane::do_user_takeoff()
bool AP_ExternalControl_Plane::takeoff_target(float alt_m, Location &loc) const
{
    // no takeoff with no position
    if (!get_current_location(loc)) {
        return false;
    }
    loc = plane.current_loc;
    loc.offset_up_m(alt_m);
    return true;
}

// Vortex F-18, F-19 (owner ruling S-124): the modes that the companion can
// select in flight
bool AP_ExternalControl_Plane::companion_safety_mode(uint8_t mode) const
{
    switch (Mode::Number(mode)) {
    case Mode::Number::RTL:
    case Mode::Number::LOITER:
#if HAL_QUADPLANE_ENABLED
    case Mode::Number::QLAND:
    case Mode::Number::QRTL:
    case Mode::Number::QLOITER:
#endif
        return true;
    default:
        break;
    }
    return false;
}

#endif // AP_EXTERNAL_CONTROL_ENABLED
