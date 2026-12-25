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
    if (!ready_for_external_control() || !in_position_control_mode()) {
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
    if (!ready_for_external_control() || !in_position_control_mode()) {
        return false;
    }
    return copter.set_target_location(loc);
}

bool AP_ExternalControl_Copter::set_trajectory(const TrajectorySetpoint &sp)
{
    if (!ready_for_external_control() || !in_position_control_mode()) {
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

    // Vortex F-19 (EC-09): a body-rate stream of the companion has the
    // lean angle limit
    const bool limit_lean = true;
    copter.mode_guided.set_angle(attitude, sp.body_rates_rads, sp.use_thrust ? sp.thrust : sp.climb_rate_ms, sp.use_thrust, limit_lean);
    return true;
}

/*
  Vortex F-19 (EC-09, EC-14, decision Q-8): the limits of a companion
  setpoint. They are the limits of the vehicle's own guided flight.
 */
bool AP_ExternalControl_Copter::get_limits(Limits &limits) const
{
    limits.speed_ne_ms = copter.wp_nav->get_default_speed_NE_ms();
    limits.speed_up_ms = copter.wp_nav->get_default_speed_up_ms();
    limits.speed_down_ms = copter.wp_nav->get_default_speed_down_ms();
    limits.accel_ne_mss = copter.wp_nav->get_wp_acceleration_mss();
    limits.accel_d_mss = copter.wp_nav->get_accel_D_mss();
    limits.lean_max_rad = copter.attitude_control->lean_angle_max_rad();

    // a rate limit parameter of zero means "no limit" to the attitude
    // controller. The companion then gets these fixed limits
    limits.rate_max_rads.x = copter.attitude_control->get_ang_vel_roll_max_rads();
    limits.rate_max_rads.y = copter.attitude_control->get_ang_vel_pitch_max_rads();
    limits.rate_max_rads.z = copter.attitude_control->get_ang_vel_yaw_max_rads();
    if (!is_positive(limits.rate_max_rads.x)) {
        limits.rate_max_rads.x = radians(180.0f);
    }
    if (!is_positive(limits.rate_max_rads.y)) {
        limits.rate_max_rads.y = radians(180.0f);
    }
    if (!is_positive(limits.rate_max_rads.z)) {
        limits.rate_max_rads.z = radians(90.0f);
    }

    // from a thrust that does not lift the vehicle to the thrust at which
    // the attitude controller starts to limit the lean angle
    limits.thrust_min = copter.get_non_takeoff_throttle();
    limits.thrust_max = AC_ATTITUDE_CONTROL_ANGLE_LIMIT_THROTTLE_MAX;
    limits.altitude_floor = true;
    return true;
}

// the guided mode, where the companion takes off
bool AP_ExternalControl_Copter::companion_mode(uint8_t &mode) const
{
    mode = uint8_t(Mode::Number::GUIDED);
    return true;
}

bool AP_ExternalControl_Copter::landed() const
{
    return copter.ap.land_complete;
}

// Vortex F-18, F-19 (owner ruling S-124): the modes that the companion can
// select in flight
bool AP_ExternalControl_Copter::companion_safety_mode(uint8_t mode) const
{
    switch (Mode::Number(mode)) {
    case Mode::Number::LAND:
    case Mode::Number::RTL:
    case Mode::Number::SMART_RTL:
    case Mode::Number::BRAKE:
    case Mode::Number::LOITER:
        return true;
    default:
        break;
    }
    return false;
}

// Vortex: the modes that hold the vehicle at its place
bool AP_ExternalControl_Copter::companion_hold_mode(uint8_t mode) const
{
    return Mode::Number(mode) == Mode::Number::BRAKE || Mode::Number(mode) == Mode::Number::LOITER;
}

/*
  Vortex F-19 (EC-02): the takeoff of the companion has the checks of a
  takeoff command from the station: armed, landed, not downwards, motor
  interlock. The front door made the mode check.
 */
bool AP_ExternalControl_Copter::start_takeoff(float alt_m)
{
    const bool must_navigate = true;
    return copter.flightmode->do_user_takeoff_U_m(alt_m, must_navigate);
}

bool AP_ExternalControl_Copter::takeoff_target(float alt_m, Location &loc) const
{
    // no takeoff with no position
    return get_current_location(loc) && copter.mode_guided.get_takeoff_target(alt_m, loc);
}

bool AP_ExternalControl_Copter::hold()
{
    if (!in_external_control_mode()) {
        return false;
    }
#if MODE_GUIDED_NOGPS_ENABLED
    if (copter.flightmode == &copter.mode_guided_nogps) {
        // GuidedNoGPS only flies attitude targets: level at the current
        // heading, no rotation, no climb
        Quaternion level;
        level.from_euler(0.0, 0.0, AP::ahrs().get_yaw_rad());
        const bool use_thrust = false;
        copter.mode_guided.set_angle(level, Vector3f(), 0.0, use_thrust);
        return true;
    }
#endif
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

/*
  the modes the companion flies. AVOID_ADSB, FOLLOW and the scripted guided
  modes are built on Guided and share its targets, but they belong to ADS-B
  avoidance, the follow library and scripts: entering one ends the control
  of the companion, and the companion's setpoints are refused there.
  Vortex F-19 (script item fault): in AUTO only a companion segment. The
  guided sub-mode of a NAV_SCRIPT_TIME item belongs to the script
 */
bool AP_ExternalControl_Copter::in_external_control_mode() const
{
    // GUIDED_NOGPS is not one of them (S-122): only GUIDED and a companion segment
    return in_position_control_mode();
}

/*
  Vortex F-19 (owner ruling S-112 with S-106): a NAV_GUIDED_ENABLE item of
  the mission runs in AUTO. A NAV_SCRIPT_TIME item is not a companion segment
 */
bool AP_ExternalControl_Copter::in_companion_segment() const
{
#if MODE_AUTO_ENABLED
    const Mode *mode = copter.flightmode;
    return mode == static_cast<const Mode *>(&copter.mode_auto) && mode->in_guided_mode() &&
           copter.mode_auto.mission.get_current_nav_cmd().id == MAV_CMD_NAV_GUIDED_ENABLE;
#else
    return false;
#endif
}

/*
  Vortex F-19 (segment fault): the count of the starts of a
  NAV_GUIDED_ENABLE item. It is a better identity than the mission index:
  a DO_JUMP can start the same item again with no other navigation item
  between, and the index then does not change
 */
uint32_t AP_ExternalControl_Copter::companion_segment_id() const
{
#if MODE_AUTO_ENABLED
    return copter.mode_auto.nav_guided_starts();
#else
    return 0;
#endif
}

/*
  Vortex: the other sticks have no effect in a guided mode. The function of the
  yaw rate gives 0 in the dead zone and with no valid RC input.
  In BRAKE and LOITER also the roll, the pitch and the throttle count. BRAKE does
  not use the throttle, and a stick with no spring stays at each place: there it
  does not count. In LOITER it counts after it was in the middle (climb_stick).
 */
bool AP_ExternalControl_Copter::pilot_moves_vehicle() const
{
    if (copter.flightmode->use_pilot_yaw() && !is_zero(copter.flightmode->get_pilot_desired_yaw_rate_rads())) {
        return true;
    }
    const Mode::Number mode = copter.flightmode->mode_number();
    if (!companion_hold_mode(uint8_t(mode)) || !rc().has_valid_input()) {
        return false;
    }
    if (!is_zero(copter.channel_roll->norm_input_dz()) || !is_zero(copter.channel_pitch->norm_input_dz())) {
        return true;
    }
    return mode == Mode::Number::LOITER && !copter.climb_stick.ignored() &&
           abs(copter.channel_throttle->get_control_in() - copter.get_throttle_mid()) > copter.g.throttle_deadzone;
}

AP_ExternalControl_LossWait::Battery AP_ExternalControl_Copter::loss_wait_battery() const
{
    if (copter.battery.has_failsafed() &&
        copter.battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY) {
        return AP_ExternalControl_LossWait::Battery::LAND;
    }
    return AP_ExternalControl::loss_wait_battery();
}

/*
  Vortex: a segment of Copter has a time limit only if the mission gives it
 */
uint32_t AP_ExternalControl_Copter::segment_time_limit_ms() const
{
#if MODE_AUTO_ENABLED
    return copter.mode_guided.limit_timeout_ms();
#else
    return 0;
#endif
}

/*
  Vortex F-19 (script item fault): a NAV_SCRIPT_TIME item of the mission
  runs in AUTO. A Lua script flies the vehicle
 */
bool AP_ExternalControl_Copter::in_script_control() const
{
#if MODE_AUTO_ENABLED
    return copter.flightmode == static_cast<const Mode *>(&copter.mode_auto) &&
           copter.mode_auto.mission.get_current_nav_cmd().id == MAV_CMD_NAV_SCRIPT_TIME;
#else
    return false;
#endif
}

// Vortex F-18: AUTO, also as AUTO RTL. The other returns do not use the mission
bool AP_ExternalControl_Copter::flies_mission(bool &landing_sequence) const
{
#if MODE_AUTO_ENABLED
    if (copter.flightmode != static_cast<const Mode *>(&copter.mode_auto)) {
        return false;
    }
    landing_sequence = copter.flightmode->mode_number() == Mode::Number::AUTO_RTL ||
                       copter.mode_auto.mission.get_in_landing_sequence_flag() ||
                       copter.mode_auto.mission.get_in_return_path_flag();
    return true;
#else
    return false;
#endif
}

// Guided itself, or a companion segment of an Auto mission (NAV_GUIDED_ENABLE)
bool AP_ExternalControl_Copter::in_position_control_mode() const
{
    if (copter.flightmode == static_cast<const Mode *>(&copter.mode_guided)) {
        return true;
    }
    return in_companion_segment();
}

bool AP_ExternalControl_Copter::ready_for_external_control()
{
    return in_external_control_mode() && copter.motors->armed();
}

#endif // AP_EXTERNAL_CONTROL_ENABLED
