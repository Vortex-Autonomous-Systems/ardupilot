#include "Copter.h"

#if MODE_RTL_ENABLED

// table of user settable parameters
const AP_Param::GroupInfo ModeRTL::var_info[] = {

    // @Param: ALT_M
    // @DisplayName: RTL Altitude
    // @Description: The minimum alt above home the vehicle will climb to before returning. If the vehicle is flying higher than this value it will return at its current altitude.
    // @Units: m
    // @Range: 0.30 3000
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("ALT_M", 1, ModeRTL, altitude_m, RTL_ALT_M_DEFAULT),

    // @Param: ALT_FINAL_M
    // @DisplayName: RTL Final Altitude
    // @Description: Altitude the vehicle will move to as the final stage of Returning to Launch or after completing a mission. Set to zero to land.
    // @Units: m
    // @Range: 0 10
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("ALT_FINAL_M", 2, ModeRTL, alt_final_m, RTL_ALT_FINAL_M_DEFAULT),

    // @Param: CLIMB_MIN_M
    // @DisplayName: RTL minimum climb
    // @Description: The vehicle will climb this many meters during the initial climb portion of the RTL
    // @Units: m
    // @Range: 0 30
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("CLIMB_MIN_M", 3, ModeRTL, climb_min_m, RTL_CLIMB_MIN_M_DEFAULT),

    // @Param: SPEED_MS
    // @DisplayName: RTL speed
    // @Description: The speed in m/s which the aircraft will attempt to maintain horizontally while flying home. If this is set to zero, WP_SPD will be used instead.
    // @Units: m/s
    // @Range: 0 20
    // @Increment: 0.5
    // @User: Standard
    AP_GROUPINFO("SPEED_MS", 4, ModeRTL, speed_ms, 0),

#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    // the Vortex parameters start at index 60 and go down, so that they do not use the next index of upstream

    // @Param: OBS_ENABLE
    // @DisplayName: RTL around obstacles
    // @Description: With 1, RTL stops before an obstacle on its way home. It waits (RTL_OBS_WAIT), flies back on its own track (RTL_OBS_BACK), climbs (RTL_OBS_STEP, up to RTL_OBS_CLIMB), and tries again. The companion computer sends the distances (PRX1_TYPE 2) and can propose a way around the obstacle. Only a critical battery ends the tries: the vehicle lands at that place, also over water. While an obstacle holds the vehicle, this goes before BATT_FS_CRT_ACT, and a low battery changes nothing (BATT_FS_LOW_ACT). If BATT_FS_CRT_ACT is 0, the tries end after 5 minutes with a climb and the flight straight home. With no good data the vehicle flies straight home. If an obstacle stopped it before, it climbs first, and with less height for this climb than RTL_OBS_STEP it stays there until the data is back, the battery is critical, or a person selects straight home or a different mode. The vehicle has no data about obstacles above it. With 0, RTL flies straight home and does not stop
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("OBS_ENABLE", 60, ModeRTL, obs_enable, 0),

    // @Param: OBS_WAIT
    // @DisplayName: RTL wait at an obstacle
    // @Description: The time that RTL waits at an obstacle before it climbs for the next try. The companion computer has this time to propose a way around the obstacle
    // @Units: s
    // @Range: 2 60
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("OBS_WAIT", 59, ModeRTL, obs_wait_s, 5),

    // @Param: OBS_CLIMB
    // @DisplayName: RTL largest climb at obstacles
    // @Description: The largest height that RTL climbs because of obstacles, above the height at the start of the return leg. One climb is RTL_OBS_STEP. A height of less than AVOID_MARGIN gives no climb. The altitude fence and the height limit of the EKF also limit the climb. After a climb RTL flies over the obstacle only with AVOID_MARGIN above it: if this limit is too low, the vehicle stays there. With 0 there is no climb. A vehicle that loses the obstacle data in a stop, and that has less than RTL_OBS_STEP of this height left, stays there
    // @Units: m
    // @Range: 0 100
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("OBS_CLIMB", 58, ModeRTL, obs_climb_m, 30),

    // @Param: OBS_BACK
    // @DisplayName: RTL flight back at an obstacle
    // @Description: The distance that RTL flies back on its own track before it climbs at an obstacle, so that it does not touch a part of the obstacle above it. The speed is AVOID_BACKUP_SPD. A large vehicle needs more. With 0, or with AVOID_BACKUP_SPD 0, there is no flight back: the climb starts at the place of the stop. The vehicle has no data about obstacles above it
    // @Units: m
    // @Range: 0 15
    // @Increment: 0.5
    // @User: Standard
    AP_GROUPINFO("OBS_BACK", 57, ModeRTL, obs_back_m, 5),

    // @Param: OBS_STEP
    // @DisplayName: RTL climb of one try
    // @Description: The height of one climb at an obstacle. After it RTL looks again. The speed is WP_SPD_UP. RTL_OBS_CLIMB limits all climbs: a larger step ends there. The last climb also uses a rest of less than AVOID_MARGIN. A step of less than 1 m is 1 m. This is also the smallest climb before a flight straight home with no obstacle data: with a step that is larger than RTL_OBS_CLIMB, a vehicle that loses the data in a stop always stays there
    // @Units: m
    // @Range: 1 100
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("OBS_STEP", 56, ModeRTL, obs_step_m, 10),

    // @Param: OBS_WAY
    // @DisplayName: RTL longest way around an obstacle
    // @Description: The largest length of a way around an obstacle that the companion computer proposes. RTL refuses a longer way. If no fence limits the distance, this is also the largest sum of all ways from the arm to the disarm. Such a fence is a circle fence or an inclusion zone that is on, with a FENCE_ACTION that is not 0. The full length of a way counts when the vehicle starts to fly it. At the limit RTL refuses all other ways, and the wait, the climbs and the flight straight home do not change. With 0 it refuses each way
    // @Units: m
    // @Range: 0 1000
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("OBS_WAY", 55, ModeRTL, obs_way_m, 200),
#endif

    AP_GROUPEND
};

// constructor
ModeRTL::ModeRTL() : Mode()
{
    // load parameter defaults
    AP_Param::setup_object_defaults(this, var_info);
}

// convert parameters
void ModeRTL::convert_params()
{
    // PARAMETER_CONVERSION - Added: Jan 2026

    // return immediately if parameter conversion has already been performed
    if (altitude_m.configured() || speed_ms.configured() || alt_final_m.configured() || climb_min_m.configured()) {
        return;
    }

    static const AP_Param::ConversionInfo conversion_info[] = {
        { Parameters::k_param_rtl_altitude_cm, 0, AP_PARAM_INT32, "RTL_ALT_M" },        // RTL_ALT moved to RTL_ALT_M
        { Parameters::k_param_rtl_speed_cms, 0, AP_PARAM_INT16, "RTL_SPEED_MS" },       // RTL_SPEED moved to RTL_SPEED_MS
        { Parameters::k_param_rtl_alt_final_cm, 0, AP_PARAM_INT16, "RTL_ALT_FINAL_M" }, // RTL_ALT_FINAL moved to RTL_ALT_FINAL_M
        { Parameters::k_param_rtl_climb_min_cm, 0, AP_PARAM_INT16, "RTL_CLIMB_MIN_M" }, // RTL_CLIMB_MIN moved to RTL_CLIMB_MIN_M
    };
    AP_Param::convert_old_parameters_scaled(conversion_info, ARRAY_SIZE(conversion_info), 0.01, 0);
}

/*
 * Init and run calls for RTL flight mode
 *
 * There are two parts to RTL, the high level decision making which controls which state we are in
 * and the lower implementation of the waypoint or landing controllers within those states
 */

// rtl_init - initialise rtl controller
bool ModeRTL::init(bool ignore_checks)
{
    if (!ignore_checks) {
        if (!AP::ahrs().home_is_set()) {
            return false;
        }
    }
    // initialise waypoint and spline controller
    wp_nav->wp_and_spline_init_m(speed_ms.get());
    _state = SubMode::STARTING;
    _state_complete = true; // see run() method below
    terrain_following_allowed = !copter.failsafe.terrain;
    rally_text_done = false;
    // reset flag indicating if pilot has applied roll or pitch inputs during landing
    copter.ap.land_repo_active = false;

    // this will be set true if prec land is later active
    copter.ap.prec_land_active = false;

#if AC_PRECLAND_ENABLED
    // initialise precland state machine
    copter.precland_statemachine.init();
#endif

#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    obs.rule.stop();
    obs.start.close();
    obs.straight = false;
    obs.speed_ms = is_positive(speed_ms.get()) ? speed_ms.get() : wp_nav->get_default_speed_NE_ms();
#endif

    return true;
}

// re-start RTL with terrain following disabled
void ModeRTL::restart_without_terrain()
{
#if HAL_LOGGING_ENABLED
    LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::RESTARTED_RTL);
#endif
    terrain_following_allowed = false;
    _state = SubMode::STARTING;
    _state_complete = true;
    gcs().send_text(MAV_SEVERITY_CRITICAL,"Restarting RTL - Terrain data missing");
}

ModeRTL::RTLAltType ModeRTL::get_alt_type() const
{
    // sanity check parameter
    switch ((ModeRTL::RTLAltType)g.rtl_alt_type) {
    case RTLAltType::RELATIVE ... RTLAltType::TERRAIN:
        return g.rtl_alt_type;
    }
    // user has an invalid value
    return RTLAltType::RELATIVE;
}

// rtl_run - runs the return-to-launch controller
// should be called at 100hz or more
void ModeRTL::run(bool disarm_on_land)
{
    if (!motors->armed()) {
        return;
    }

    // check if we need to move to next state
    if (_state_complete) {
        switch (_state) {
        case SubMode::STARTING:
            build_path();
            climb_start();
            break;
        case SubMode::INITIAL_CLIMB:
            return_start();
            break;
        case SubMode::RETURN_HOME:
            loiterathome_start();
            break;
        case SubMode::LOITER_AT_HOME:
            if (rtl_path.land || copter.failsafe.radio) {
                land_start();
            } else {
                descent_start();
            }
            break;
        case SubMode::FINAL_DESCENT:
            // do nothing
            break;
        case SubMode::LAND:
            // do nothing - rtl_land_run will take care of disarming motors
            break;
        }
    }

    // call the correct run function
    switch (_state) {

    case SubMode::STARTING:
        // should not be reached:
        _state = SubMode::INITIAL_CLIMB;
        FALLTHROUGH;

    case SubMode::INITIAL_CLIMB:
    case SubMode::RETURN_HOME:
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
        if (obstacles_run()) {
            break;
        }
#endif
        climb_return_run();
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
        if (obstacles_active() && !obs.rule.flies_home()) {
            // the end of a movement at an obstacle is not the end of the return leg
            obs.arrived = _state_complete;
            _state_complete = false;
        }
#endif
        break;

    case SubMode::LOITER_AT_HOME:
        loiterathome_run();
        break;

    case SubMode::FINAL_DESCENT:
        descent_run();
        break;

    case SubMode::LAND:
        land_run(disarm_on_land);
        break;
    }
}

// rtl_climb_start - initialise climb to RTL altitude
void ModeRTL::climb_start()
{
    _state = SubMode::INITIAL_CLIMB;
    _state_complete = false;

    // set the destination
    if (!wp_nav->set_wp_destination_loc(rtl_path.climb_target) || !wp_nav->set_wp_destination_next_loc(rtl_path.return_target)) {
        // this should not happen because rtl_build_path will have checked terrain data was available
        gcs().send_text(MAV_SEVERITY_CRITICAL,"RTL: unexpected error setting climb target");
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_SET_DESTINATION);
        copter.set_mode(Mode::Number::LAND, ModeReason::TERRAIN_FAILSAFE);
        return;
    }

    // hold current yaw during initial climb
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);
}

// rtl_return_start - initialise return to home
void ModeRTL::return_start()
{
    _state = SubMode::RETURN_HOME;
    _state_complete = false;

    if (!wp_nav->set_wp_destination_loc(rtl_path.return_target)) {
        // failure must be caused by missing terrain data, restart RTL
        restart_without_terrain();
    }

    // initialise yaw to point home (maybe)
    auto_yaw.set_mode_to_default(true);

#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    obstacles_start();
#endif
}

// rtl_climb_return_run - implements the initial climb, return home and descent portions of RTL which all rely on the wp controller
//      called by rtl_run at 100hz or more
void ModeRTL::climb_return_run()
{
    // if not armed set throttle to zero and exit immediately
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // run waypoint controller
    copter.failsafe_terrain_set_status(wp_nav->update_wpnav());

    // WP_Nav has set the vertical position control targets
    // run the vertical position controller and set output throttle
    pos_control->D_update_controller();

    // call attitude controller with auto yaw
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());

    // check if we've completed this stage of RTL
    _state_complete = wp_nav->reached_wp_destination();
}

// loiterathome_start - initialise return to home
void ModeRTL::loiterathome_start()
{
    _state = SubMode::LOITER_AT_HOME;
    _state_complete = false;
    _loiter_start_time = millis();

    // yaw back to initial take-off heading yaw unless pilot has already overridden yaw
    if (auto_yaw.default_mode(true) != AutoYaw::Mode::HOLD) {
        auto_yaw.set_mode(AutoYaw::Mode::RESET_TO_ARMED_YAW);
    } else {
        auto_yaw.set_mode(AutoYaw::Mode::HOLD);
    }
}

// rtl_climb_return_descent_run - implements the initial climb, return home and descent portions of RTL which all rely on the wp controller
//      called by rtl_run at 100hz or more
void ModeRTL::loiterathome_run()
{
    // if not armed set throttle to zero and exit immediately
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // run waypoint controller
    copter.failsafe_terrain_set_status(wp_nav->update_wpnav());

    // WP_Nav has set the vertical position control targets
    // run the vertical position controller and set output throttle
    pos_control->D_update_controller();

    // call attitude controller with auto yaw
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());

    // check if we've completed this stage of RTL
    if ((millis() - _loiter_start_time) >= (uint32_t)g.rtl_loiter_time.get()) {
        if (auto_yaw.mode() == AutoYaw::Mode::RESET_TO_ARMED_YAW) {
            // check if heading is within 2 degrees of heading when vehicle was armed
            // todo: Use the target heading instead of the actual heading to allow landing even if yaw control is lost.
            if (fabsf(wrap_PI(ahrs.get_yaw_rad() - copter.initial_armed_bearing_rad)) <= radians(2.0)) {
                _state_complete = true;
            }
        } else {
            // we have loitered long enough
            _state_complete = true;
        }
    }
}

// rtl_descent_start - initialise descent to final alt
void ModeRTL::descent_start()
{
    _state = SubMode::FINAL_DESCENT;
    _state_complete = false;

    // initialise altitude target to stopping point
    pos_control->D_init_controller_stopping_point();

    // initialise yaw
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

#if AP_LANDINGGEAR_ENABLED
    // optionally deploy landing gear
    copter.landinggear.deploy_for_landing();
#endif
}

// rtl_descent_run - implements the final descent to the RTL_ALT_M
//      called by rtl_run at 100hz or more
void ModeRTL::descent_run()
{
    Vector2f vel_correction_ms;

    // if not armed set throttle to zero and exit immediately
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    // process pilot's input
    if (rc().has_valid_input()) {
        if ((g.throttle_behavior & THR_BEHAVE_HIGH_THROTTLE_CANCELS_LAND) != 0 && copter.rc_throttle_control_in_filter.get() > LAND_CANCEL_TRIGGER_THR){
            LOGGER_WRITE_EVENT(LogEvent::LAND_CANCELLED_BY_PILOT);
            // exit land if throttle is high
            if (!copter.set_mode(Mode::Number::LOITER, ModeReason::THROTTLE_LAND_ESCAPE)) {
                copter.set_mode(Mode::Number::ALT_HOLD, ModeReason::THROTTLE_LAND_ESCAPE);
            }
        }

        if (g.land_repositioning) {
            // convert pilot input to reposition velocity
            vel_correction_ms = get_pilot_desired_velocity(wp_nav->get_wp_acceleration_mss() * 0.5);

            // record if pilot has overridden roll or pitch
            if (!vel_correction_ms.is_zero()) {
                if (!copter.ap.land_repo_active) {
                    LOGGER_WRITE_EVENT(LogEvent::LAND_REPO_ACTIVE);
                }
                copter.ap.land_repo_active = true;
            }
        }
    }

    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    Vector2f accel;
    pos_control->input_vel_accel_NE_m(vel_correction_ms, accel);
    pos_control->NE_update_controller();

    // WP_Nav has set the vertical position control targets
    // run the vertical position controller and set output throttle
    pos_control->D_set_alt_target_with_slew_m(rtl_path.descent_target.alt * 0.01);
    pos_control->D_update_controller();

    // roll & pitch from waypoint controller, yaw rate from pilot
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());

    // check if we've reached within 20cm of final altitude
    _state_complete = fabsf(rtl_path.descent_target.alt * 0.01 - pos_control->get_pos_estimate_U_m()) < 0.2;
}

// land_start - initialise controllers to loiter over home
void ModeRTL::land_start()
{
#if AC_PRECLAND_ENABLED
    // Vortex O3: the limits of the landing target start here. A landing that only changes its mode keeps them
    copter.precland_landing_start();
#endif

    _state = SubMode::LAND;
    _state_complete = false;

    // set horizontal speed and acceleration limits
    pos_control->NE_set_max_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());

    // initialise loiter target destination
    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    // initialise the vertical position controller
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    // initialise yaw
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

#if AP_LANDINGGEAR_ENABLED
    // optionally deploy landing gear
    copter.landinggear.deploy_for_landing();
#endif
}

bool ModeRTL::is_landing() const
{
    return _state == SubMode::LAND;
}

// land_run - run the landing controllers to put the aircraft on the ground
// called by rtl_run at 100hz or more
void ModeRTL::land_run(bool disarm_on_land)
{
    // check if we've completed this stage of RTL
    _state_complete = copter.ap.land_complete;

    // disarm when the landing detector says we've landed
    if (disarm_on_land && copter.ap.land_complete && motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE) {
        copter.arming.disarm(AP_Arming::Method::LANDED);
    }

    // if not armed set throttle to zero and exit immediately
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling();
        return;
    }

    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // run normal landing or precision landing (if enabled)
    land_run_normal_or_precland();
}

void ModeRTL::build_path()
{
    // origin point is our stopping point
    rtl_path.origin_point = get_stopping_point();
    rtl_path.origin_point.change_alt_frame(Location::AltFrame::ABOVE_HOME);

    // compute return target
    compute_return_target();

    // climb target is above our origin point at the return altitude
    rtl_path.climb_target = Location(rtl_path.origin_point.lat, rtl_path.origin_point.lng, rtl_path.return_target.alt, rtl_path.return_target.get_alt_frame());

    // descent target is below return target at rtl_alt_final_m
    rtl_path.descent_target = Location(rtl_path.return_target.lat, rtl_path.return_target.lng, alt_final_m.get() * 100, Location::AltFrame::ABOVE_HOME);

    // Target altitude is passed directly to the position controller so must be relative to origin
    rtl_path.descent_target.change_alt_frame(Location::AltFrame::ABOVE_ORIGIN);

    // set land flag
    rtl_path.land = alt_final_m.get() <= 0;
}

bool ModeRTL::set_descent_target_above_home_m(float height_m)
{
    const Location &home = ahrs.get_home();
    rtl_path.descent_target = Location(home.lat, home.lng, height_m * 100, Location::AltFrame::ABOVE_HOME);
    return rtl_path.descent_target.change_alt_frame(Location::AltFrame::ABOVE_ORIGIN);
}

// Vortex: the point to which an RTL returns if it starts now: the nearest rally point or home
Location ModeRTL::return_point() const
{
    Location point = ahrs.get_home();
#if HAL_RALLY_ENABLED
#if AP_FENCE_ENABLED
    // Vortex CR-0026: after a stop at the fence, an RTL of the autopilot uses no rally point
    const bool rally_permitted = !copter.fence_stop_returns_home();
#else
    const bool rally_permitted = true;
#endif
    if (rally_permitted) {
        point = copter.rally.calc_best_rally_or_home_location(copter.current_loc, ahrs.get_home().alt);
        point.change_alt_frame(Location::AltFrame::ABSOLUTE);
    }
#endif
    return point;
}

// compute the return target - home or rally point
//   return target's altitude is updated to a higher altitude that the vehicle can safely return at (frame may also be set)
void ModeRTL::compute_return_target()
{
    // set return target to nearest rally point or home position
    rtl_path.return_target = return_point();
#if HAL_RALLY_ENABLED && AP_FENCE_ENABLED
    // Vortex: one text for each Return. A start again with no terrain data is the same Return
    if (!rally_text_done && !copter.fence_stop_returns_home() && copter.rally.best_rally_refused(copter.current_loc)) {
        rally_text_done = true;
        const bool to_home = rtl_path.return_target.same_latlon_as(ahrs.get_home());
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTL: rally point outside fence, flies %s", to_home ? "home" : "to next");
    }
#endif

    // get position controller Z-axis offset in cm above EKF origin
    float pos_offset_u_m = pos_control->get_pos_offset_U_m();

    // curr_alt_m is current altitude, with any offset removed, above home or above terrain depending upon use_terrain
    float curr_alt_m = copter.current_loc.alt * 0.01 - pos_offset_u_m;

    // determine altitude type of return journey (alt-above-home, alt-above-terrain using range finder or alt-above-terrain using terrain database)
    ReturnTargetAltType alt_type = ReturnTargetAltType::RELATIVE;
    if (terrain_following_allowed && (get_alt_type() == RTLAltType::TERRAIN)) {
        // convert RTL_ALT_TYPE and WP_RFNG_USE parameters to ReturnTargetAltType
        switch (wp_nav->get_terrain_source()) {
        case AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE:
            alt_type = ReturnTargetAltType::RELATIVE;
            LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::RTL_MISSING_RNGFND);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "RTL: no terrain data, using alt-above-home");
            break;
        case AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER:
            alt_type = ReturnTargetAltType::RANGEFINDER;
            break;
        case AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE:
            alt_type = ReturnTargetAltType::TERRAINDATABASE;
            break;
        }
    }

    // set curr_alt_m and return_target.alt from range finder
    if (alt_type == ReturnTargetAltType::RANGEFINDER) {
        if (copter.get_rangefinder_height_interpolated_m(curr_alt_m)) {
            // subtract vertical offset from altitude.
            curr_alt_m -= pos_offset_u_m;
            // set return_target.alt
            rtl_path.return_target.set_alt_m(MAX(curr_alt_m + MAX(0.0f, climb_min_m.get()), MAX(altitude_m.get(), RTL_ALT_MIN_M)), Location::AltFrame::ABOVE_TERRAIN);
        } else {
            // fallback to relative alt and warn user
            alt_type = ReturnTargetAltType::RELATIVE;
            gcs().send_text(MAV_SEVERITY_CRITICAL, "RTL: rangefinder unhealthy, using alt-above-home");
            LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::RTL_MISSING_RNGFND);
        }
    }

    // set curr_alt_m and return_target.alt from terrain database
    if (alt_type == ReturnTargetAltType::TERRAINDATABASE) {
        // set curr_alt_m to current altitude above terrain
        // convert return_target.alt from an abs (above MSL) to altitude above terrain
        //   Note: the return_target may be a rally point with the alt set above the terrain alt (like the top of a building)
        float curr_terr_alt_m;
        if (copter.current_loc.get_alt_m(Location::AltFrame::ABOVE_TERRAIN, curr_terr_alt_m) &&
            rtl_path.return_target.change_alt_frame(Location::AltFrame::ABOVE_TERRAIN)) {
            // subtract vertical offset from altitude.
            curr_alt_m = curr_terr_alt_m - pos_offset_u_m;
        } else {
            // fallback to relative alt and warn user
            alt_type = ReturnTargetAltType::RELATIVE;
            LOGGER_WRITE_ERROR(LogErrorSubsystem::TERRAIN, LogErrorCode::MISSING_TERRAIN_DATA);
            gcs().send_text(MAV_SEVERITY_CRITICAL, "RTL: no terrain data, using alt-above-home");
        }
    }

    // for the default case we must convert return-target alt (which is an absolute alt) to alt-above-home
    if (alt_type == ReturnTargetAltType::RELATIVE) {
        if (!rtl_path.return_target.change_alt_frame(Location::AltFrame::ABOVE_HOME)) {
            // this should never happen but just in case
            rtl_path.return_target.set_alt_m(0, Location::AltFrame::ABOVE_HOME);
            gcs().send_text(MAV_SEVERITY_WARNING, "RTL: unexpected error calculating target alt");
        }
    }

    // set new target altitude to return target altitude
    // Note: this is alt-above-home or terrain-alt depending upon rtl_alt_type
    // Note: ignore negative altitudes which could happen if user enters negative altitude for rally point or terrain is higher at rally point compared to home
    float target_alt_m = MAX(rtl_path.return_target.alt, 0) * 0.01;

    // increase target to maximum of current altitude + climb_min and rtl altitude
    const float min_rtl_alt_m = MAX(RTL_ALT_MIN_M, curr_alt_m + MAX(0.0f, climb_min_m.get()));
    target_alt_m = MAX(target_alt_m, MAX(altitude_m.get(), min_rtl_alt_m));

    // reduce climb if close to return target
    float rtl_return_dist_m = rtl_path.return_target.get_distance(rtl_path.origin_point);
    // don't allow really shallow slopes
    if (g.rtl_cone_slope >= RTL_MIN_CONE_SLOPE) {
        target_alt_m = MIN(target_alt_m, MAX(rtl_return_dist_m * g.rtl_cone_slope, min_rtl_alt_m));
    }

    // set returned target alt to new target_alt_m (don't change altitude type)
    rtl_path.return_target.set_alt_m(target_alt_m, (alt_type == ReturnTargetAltType::RELATIVE) ? Location::AltFrame::ABOVE_HOME : Location::AltFrame::ABOVE_TERRAIN);

#if AP_FENCE_ENABLED
    // ensure not above fence altitude if alt fence is enabled
    // Note: because the rtl_path.climb_target's altitude is simply copied from the return_target's altitude,
    //       if terrain altitudes are being used, the code below which reduces the return_target's altitude can lead to
    //       the vehicle not climbing at all as RTL begins.  This can be overly conservative and it might be better
    //       to apply the fence alt limit independently on the origin_point and return_target
    if ((copter.fence.get_enabled_fences() & AC_FENCE_TYPE_ALT_MAX) != 0) {
        // get return target in max alt frame so it can be compared to fence's alt
        if (rtl_path.return_target.get_alt_m(copter.fence.get_alt_max_frame(), target_alt_m)) {
            float fence_alt_m = copter.fence.get_safe_alt_max_m();
            if (target_alt_m > fence_alt_m) {
                // reduce target alt to the fence alt
                rtl_path.return_target.alt -= (target_alt_m - fence_alt_m) * 100.0;
            }
        }
    }
#endif

    // ensure we do not descend
    rtl_path.return_target.alt = MAX(rtl_path.return_target.alt, curr_alt_m * 100.0);
}

bool ModeRTL::get_wp(Location& destination) const
{
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    if (!obs.rule.flies_home()) {
        // the companion plans to the return point, and not to the place of a wait or a climb
        destination = rtl_path.return_target;
        return true;
    }
#endif

    // provide target in states which use wp_nav
    switch (_state) {
    case SubMode::STARTING:
    case SubMode::INITIAL_CLIMB:
    case SubMode::RETURN_HOME:
    case SubMode::LOITER_AT_HOME:
    case SubMode::FINAL_DESCENT:
        return wp_nav->get_oa_wp_destination(destination);
    case SubMode::LAND:
        return false;
    }

    // we should never get here but just in case
    return false;
}

float ModeRTL::wp_distance_m() const
{
    return wp_nav->get_wp_distance_to_destination_m();
}

float ModeRTL::wp_bearing_deg() const
{
    return degrees(wp_nav->get_wp_bearing_to_destination_rad());
}

// returns true if pilot's yaw input should be used to adjust vehicle's heading
bool ModeRTL::use_pilot_yaw(void) const
{
    // use land mode setting during descent
    if (_state == SubMode::FINAL_DESCENT || _state == SubMode::LAND) {
        return copter.mode_land.use_pilot_yaw();
    }
    return !option_is_enabled(Option::IgnorePilotYaw);
}

bool ModeRTL::set_speed_NE_ms(float speed_ne_ms)
{
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    // the range of the obstacle data can limit it again
    obs.speed_ms = speed_ne_ms;
    obs.speed_set_ms = speed_ne_ms;
#endif
    copter.wp_nav->set_speed_NE_ms(speed_ne_ms);
    return true;
}

bool ModeRTL::set_speed_up_ms(float speed_up_ms)
{
    copter.wp_nav->set_speed_up_ms(speed_up_ms);
    return true;
}

bool ModeRTL::set_speed_down_ms(float speed_down_ms)
{
    copter.wp_nav->set_speed_down_ms(speed_down_ms);
    return true;
}

bool ModeRTL::option_is_enabled(Option option) const
{
    return ((copter.g2.rtl_options & (uint32_t)option) != 0);
}

#endif
