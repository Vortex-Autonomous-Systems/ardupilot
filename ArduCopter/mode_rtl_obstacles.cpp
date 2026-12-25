#include "Copter.h"
#include <AP_RTC/AP_RTC.h>

/*
  Vortex: the Return around obstacles (owner rulings of 2026-12-24,
  RTL_OBS_ENABLE 1). AC_Avoid_Return has the decisions. This file gives it the
  state of the vehicle, and it does the movements.

  The function operates only in the return leg of the mode RTL. The climb at the
  start, the landing at home, SMART_RTL, AUTO and AUTO_RTL do not change. The
  mode stays RTL and its reason stays the same.
 */

#if AP_COPTER_RETURN_OBSTACLES_ENABLED

#include <GCS_MAVLink/GCS_Message_Time.h>

typedef AC_Avoid_Return::State ReturnState;
typedef AC_Avoid_Return::Action ReturnAction;
typedef AC_Avoid_ReturnPath::Result WayResult;

bool ModeRTL::obstacles_active() const
{
    return obs.rule.active() && copter.flightmode == this && _state == SubMode::RETURN_HOME;
}

void ModeRTL::obstacles_status(int32_t &value, uint32_t &start_ms) const
{
    if (obstacles_active()) {
        value = obs.rule.value(obs.way_result);
        start_ms = obs.rule.get_state_ms();
    }
}

// the return leg starts
void ModeRTL::obstacles_start()
{
    obs.rule.stop();
    // AUTO uses the code of RTL for a mission item. The function is off there.
    // With no terrain data RTL starts again, and this is not the return leg
    if (obs_enable <= 0 || copter.flightmode != this || _state != SubMode::RETURN_HOME) {
        obs.start.close();
        return;
    }
    Vector3f here;
    Vector2f home;
    if (!ahrs.get_relative_position_NED_origin_float(here) ||
        !rtl_path.return_target.get_vector_xy_from_origin_NE_m(home)) {
        // obstacles_run() tries it again
        obs.start.open(millis());
        return;
    }
    obs.start.close();
    if (rtl_path.return_target.get_alt_frame() != Location::AltFrame::ABOVE_TERRAIN) {
        // the vehicle can set this target again after a stop. A new home altitude must not change its height
        IGNORE_RETURN(rtl_path.return_target.change_alt_frame(Location::AltFrame::ABOVE_ORIGIN));
    }
    obs.start_up_m = -here.z;
    obs.best_m = FLT_MAX;
    obs.speed_set_ms = 0.0f;
    obs.way_message = 0;
    obs.num_points = 0;
    obs.way_ready = false;
    obs.way_result = WayResult::NONE;
    obs.arrived = false;
    obs.limit_text = false;
    obs.rule.start(millis());
    obstacles_face(home - here.xy());
}

// A stop at an obstacle has its own rules for the battery
AC_Avoid_Return::Battery ModeRTL::obstacles_battery_action() const
{
    if (!obstacles_active()) {
        return AC_Avoid_Return::Battery::PARAMETER;
    }
    bool critical = false;
    for (uint8_t i = 0; i < copter.battery.num_instances(); i++) {
        critical |= copter.battery.critical_failsafe_active(i);
    }
    return obs.rule.battery_action(critical);
}

// the last places of the vehicle, also before the return
void ModeRTL::obstacles_track()
{
    if (!motors->armed()) {
        obs.sum.start();
    }
    Vector2f here;
    if (obs_enable <= 0 || !motors->armed() || copter.ap.land_complete) {
        obs.track.reset();
    } else if (ahrs.get_relative_position_NE_origin_float(here)) {
        obs.track.add(here, obstacles_active() && obs.rule.get_state() == ReturnState::BACK);
    }
}

void ModeRTL::handle_obstacle_distance(const mavlink_message_t &msg)
{
    Vector3f here;
    if (obs_enable <= 0 ||
        mavlink_msg_obstacle_distance_get_frame(&msg) != MAV_FRAME_BODY_FRD ||
        !ahrs.get_relative_position_NED_origin_float(here)) {
        return;
    }
    uint16_t distances[AC_Avoid_ReturnView::NUM];
    static_assert(MAVLINK_MSG_OBSTACLE_DISTANCE_FIELD_DISTANCES_LEN == AC_Avoid_ReturnView::NUM, "the distances of one message");
    mavlink_msg_obstacle_distance_get_distances(&msg, distances);
    // a copy of the message: its numbers can have each address
    mavlink_obstacle_distance_t packet;
    mavlink_msg_obstacle_distance_decode(&msg, &packet);
    if (!isfinite(packet.increment_f)) {
        // the angle between two distances is not known
        return;
    }
    const float width_deg = is_zero(packet.increment_f) ? float(packet.increment) : packet.increment_f;
    // the setup of the sensor: its mount, its range and its ignore zones
    AP_Proximity_MAV_Setup setup;
#if AP_PROXIMITY_MAV_ENABLED
    IGNORE_RETURN(copter.g2.proximity.get_mavlink_setup(setup));
#endif
    Vector2f jump;
    const uint32_t reset_ms = ahrs.getLastPosNorthEastReset(jump);
    obs.view.set(millis(), distances, width_deg, packet.angle_offset, setup,
                 packet.min_distance, packet.max_distance,
                 degrees(ahrs.get_yaw_rad()), here.xy(), reset_ms);
}

// The companion proposes a way. The vehicle takes it only while it waits. The
// checks of the last way must be at their end
void ModeRTL::handle_way(const mavlink_message_t &msg)
{
    if (!obstacles_active() || !obs.rule.takes_way() || obs.num_points > 0) {
        return;
    }
    Vector3f here;
    Vector2f home;
    if (!ahrs.get_relative_position_NED_origin_float(here) ||
        !rtl_path.return_target.get_vector_xy_from_origin_NE_m(home)) {
        return;
    }
    uint64_t utc_us = 0;
#if AP_RTC_ENABLED
    if (!AP::rtc().get_utc_usec(utc_us)) {
        utc_us = 0;
    }
#endif
    if (!AC_Avoid_ReturnPath::in_wait(mavlink_message_time_usec(msg), AP_HAL::micros64(), utc_us,
                                      millis() - obs.rule.get_state_ms())) {
        // a late way of the try before. The result of a new way must not change
        return;
    }
    static_assert(MAVLINK_MSG_TRAJECTORY_REPRESENTATION_WAYPOINTS_FIELD_POS_X_LEN == AC_Avoid_ReturnPath::POINTS, "the points of one message");
    float x[AC_Avoid_ReturnPath::POINTS], y[AC_Avoid_ReturnPath::POINTS], z[AC_Avoid_ReturnPath::POINTS];
    mavlink_msg_trajectory_representation_waypoints_get_pos_x(&msg, x);
    mavlink_msg_trajectory_representation_waypoints_get_pos_y(&msg, y);
    mavlink_msg_trajectory_representation_waypoints_get_pos_z(&msg, z);
    for (uint8_t i = 0; i < AC_Avoid_ReturnPath::POINTS; i++) {
        obs.points[i] = Vector3f(x[i], y[i], z[i]);
    }
    const uint8_t count = mavlink_msg_trajectory_representation_waypoints_get_valid_points(&msg);
    const float up_m = -here.z;
    const bool outer_limit = obstacles_outer_limit();
    obs.way_result = AC_Avoid_ReturnPath::check(obs.points, count, here, home, obs.best_m,
                     MIN(up_m, obs.start_up_m) - 1.0f, up_m + MAX(obstacles_room_m(), 0.0f) + 0.5f,
                     obs.sum.limit_m(obs_way_m.get(), outer_limit), AC_Avoid_ReturnPath::nearer_m(wp_nav->get_wp_radius_m()));
    if (obs.way_result == WayResult::LENGTH) {
        obstacles_sum_text(AC_Avoid_ReturnPath::length(obs.points, count, here), outer_limit);
    }
    if (obs.way_result == WayResult::ACCEPTED) {
        // the fence check comes next, one place in each loop
        obs.way_result = WayResult::NONE;
        obs.num_points = count;
        obs.path_m = AC_Avoid_ReturnPath::length(obs.points, count, here);
        obs.sum.accepted(obs.path_m);
        obs.points_from = here;
        obs.place = 0;
    }
}

void ModeRTL::obstacles_check_way(const Vector3f &here)
{
    if (obs.num_points == 0 || obs.way_ready) {
        return;
    }
    Vector3f place;
    if (!AC_Avoid_ReturnPath::place(obs.points, obs.num_points, obs.points_from, obs.place, place)) {
        obs.way_ready = true;
        obs.way_result = WayResult::ACCEPTED;
        return;
    }
    obs.place++;
    if (!obstacles_fence_ok(place)) {
        obs.num_points = 0;
        obs.way_result = WayResult::FENCE;
    }
}

// true if a fence limits the distance: the rule for the control of the companion
bool ModeRTL::obstacles_outer_limit() const
{
#if AP_EXTERNAL_CONTROL_ENABLED
    return copter.external_control.fence_limits_distance();
#else
    return false;
#endif
}

void ModeRTL::obstacles_sum_text(float way_m, bool outer_limit)
{
    if (obs.sum.refused(way_m, obs_way_m.get(), outer_limit)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Return: ways at limit. Way out: straight home");
    }
}

// true if the place is in the fence, with the margin of the fence and 2 m at least
bool ModeRTL::obstacles_fence_ok(const Vector3f &place) const
{
#if AP_FENCE_ENABLED
    const Location loc(Vector3f(place.x, place.y, -place.z) * 100.0f, Location::AltFrame::ABOVE_ORIGIN);
    if (!copter.fence.check_destination_within_fence(loc)) {
        return false;
    }
    const float margin_m = MAX(copter.fence.get_margin_ne_m(), 2.0f);
    const uint8_t fences = copter.fence.get_enabled_fences();
    if ((fences & AC_FENCE_TYPE_CIRCLE) != 0 &&
        ahrs.get_home().get_distance(loc) > copter.fence.get_radius_m() - margin_m) {
        return false;
    }
    if ((fences & AC_FENCE_TYPE_POLYGON) != 0) {
        float outside_m = -FLT_MAX;
        Vector2f direction;
        if (copter.fence.polyfence().breached(loc, outside_m, direction) || outside_m > -margin_m) {
            return false;
        }
    }
#endif
    return true;
}

// The height to the ceiling. The ceiling is the lowest of RTL_OBS_CLIMB, the
// altitude fence less its margin, the limit of the EKF, and an obstacle above
// the vehicle if a sensor of the autopilot looks up
float ModeRTL::obstacles_room_m() const
{
    float down_m = 0.0f;
    if (!ahrs.get_relative_position_D_origin_float(down_m)) {
        return 0.0f;
    }
    AC_Avoid_ReturnHeight::Ceiling ceiling {};
    ceiling.up_m = -down_m;
    ceiling.start_up_m = obs.start_up_m;
    ceiling.climb_m = obs_climb_m.get();
    ceiling.has_limit = ahrs.get_hgt_ctrl_limit(ceiling.limit_up_m);
#if AP_FENCE_ENABLED
    ceiling.has_fence = (copter.fence.get_enabled_fences() & AC_FENCE_TYPE_ALT_MAX) != 0;
    if (ceiling.has_fence) {
        ceiling.fence_alt_good = copter.current_loc.get_alt_m(copter.fence.get_alt_max_frame(), ceiling.fence_alt_m);
        ceiling.fence_m = copter.fence.get_safe_alt_max_m();
    }
#endif
    ceiling.has_above = copter.g2.proximity.get_upward_distance(ceiling.above_m);
    ceiling.margin_m = copter.avoid.get_margin_m();
    return AC_Avoid_ReturnHeight::room_m(ceiling);
}

// The height of the vehicle in the frame of the return target. False if it is not known. wp_nav uses the same source for a
// height above the terrain
bool ModeRTL::obstacles_height_m(float &height_m) const
{
    const Location::AltFrame frame = rtl_path.return_target.get_alt_frame();
    if (frame == Location::AltFrame::ABOVE_TERRAIN &&
        wp_nav->get_terrain_source() == AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER) {
        return copter.get_rangefinder_height_interpolated_m(height_m);
    }
    return copter.current_loc.get_alt_m(frame, height_m);
}

Vector2f ModeRTL::obstacles_goal(const Vector2f &home) const
{
    switch (obs.rule.goal()) {
    case AC_Avoid_Return::Goal::LEG:
        return obs.points[MIN(obs.rule.get_leg(), AC_Avoid_ReturnPath::POINTS - 1)].xy();
    case AC_Avoid_Return::Goal::BACK:
        return obs.back;
    case AC_Avoid_Return::Goal::HOME:
        break;
    }
    return home;
}

// Call it in each loop of the return leg. Returns true if the vehicle holds
// its place: then wp_nav does not run
bool ModeRTL::obstacles_run()
{
    if (obs.start.is_open()) {
        obstacles_start();
        if (obs.start.late(millis())) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Return: no position, no check of obstacles");
        }
    }
    if (!obstacles_active() || is_disarmed_or_landed()) {
        return false;
    }
    const uint32_t now_ms = millis();
    Vector3f here;
    Vector2f home;
    if (!ahrs.get_relative_position_NED_origin_float(here) ||
        !rtl_path.return_target.get_vector_xy_from_origin_NE_m(home)) {
        // the EKF failsafe has the action for a lost position
        if (!obs.rule.holds()) {
            return false;
        }
        obstacles_hold();
        return true;
    }

    obstacles_check_way(here);
    const bool outer_limit = obs.num_points > 0 && obstacles_outer_limit();
    if (obs.num_points > 0 && !obs.sum.permitted(obs_way_m.get(), outer_limit)) {
        // the fence went off before the flight of this way
        obs.num_points = 0;
        obs.way_ready = false;
        obs.way_result = WayResult::LENGTH;
        obstacles_sum_text(obs.path_m, outer_limit);
    }

    const Vector2f to_goal = obstacles_goal(home) - here.xy();
    if (obs.way_message != obs.view.messages()) {
        // a new message, or a new goal
        obs.way_message = obs.view.messages();
        obs.way = obs.view.way(degrees(to_goal.angle()), MAX(copter.avoid.get_margin_m(), 1.0f), to_goal.length());
    }

    AC_Avoid_Return::Input in {};
    in.avoid = obs_enable > 0 && !obs.straight && copter.avoid.proximity_avoidance_enabled();
    in.data_good = obs.view.good(now_ms);
    in.data_plausible = obs.view.plausible();
    in.messages = obs.view.messages();
    in.way = obs.way;
    in.arrived = obs.arrived;
    in.stands = AC_Avoid_Return::stands(pos_control->get_vel_desired_NED_ms().xy().length());
    in.near_home = (home - here.xy()).length() < AC_Avoid_Return::home_m(copter.avoid.get_margin_m(), wp_nav->get_wp_radius_m());
    in.path_points = obs.way_ready ? obs.num_points : 0;
    in.path_m = obs.path_m;
    in.speed_ms = obstacles_range_speed_ms();
    in.look_ms = AC_Avoid_Return::look_ms(attitude_control->get_slew_yaw_max_rads());
    in.back_m = constrain_float(obs_back_m.get(), 0.0f, AC_Avoid_ReturnTrack::NUM - 1);
    in.back_speed_ms = copter.avoid.get_backup_speed_ms();
    in.step_m = obs_step_m.get();
    in.climb_min_m = MAX(copter.avoid.get_margin_m(), 1.0f);
    in.climb_speed_ms = wp_nav->get_default_speed_up_ms();
    in.wait_ms = uint32_t(constrain_int16(obs_wait_s.get(), 2, 60)) * 1000U;
    for (uint8_t i = 0; i < copter.battery.num_instances(); i++) {
        in.battery_critical |= copter.battery.critical_failsafe_active(i);
        in.battery_ends |= copter.battery.critical_failsafe_ready(i);
    }
    in.up_m = -here.z;
    if (!obs.rule.flies_home()) {
        in.room_m = obstacles_room_m();
    }
    if (obs.rule.get_state() == ReturnState::WAIT) {
        // a vehicle that stands in a zone can go back out of it
        in.can_go_back = is_positive(in.back_speed_ms) && obs.track.back(here.xy(), in.back_m, obs.back) &&
                         (obstacles_fence_ok(Vector3f(obs.back.x, obs.back.y, here.z)) || !obstacles_fence_ok(here));
    }

    const ReturnState before = obs.rule.get_state();
    const AC_Avoid_Return::Cause cause = obs.rule.get_cause();
    const bool to_leg = obs.rule.goal() == AC_Avoid_Return::Goal::LEG;
    const uint8_t tries = obs.rule.get_tries();
    const ReturnAction action = obs.rule.update(now_ms, in);

    // the wait can get a new cause: the data stops, or it comes back
    if (obs.rule.get_state() != before || obs.rule.get_cause() != cause) {
        obs.way_message = 0;
        if (obs.rule.get_state() == ReturnState::WAIT) {
            if (to_leg && before == ReturnState::LOOK && obs.num_points > 0 && obs.rule.takes_way()) {
                obs.way_result = WayResult::WAY;
            }
            obs.num_points = 0;
            obs.way_ready = false;
            obs.best_m = MIN(obs.best_m, (home - here.xy()).length());
        }
        const char *text = obs.rule.text(before, to_leg);
        if (text != nullptr) {
            GCS_SEND_TEXT(obs.rule.is_warning() ? MAV_SEVERITY_WARNING : MAV_SEVERITY_NOTICE, "Return: %s", text);
        }
        if (obs.rule.get_state() == ReturnState::WAIT || obs.rule.get_state() == ReturnState::LOOK) {
            obstacles_face(obstacles_goal(home) - here.xy());
        }
    } else if (obs.rule.no_way_left(tries)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Return: no way, select a mode or straight home");
    }
    if (obs.rule.remind(now_ms)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Return: %s", obs.rule.wait_text());
    }
    if (obs.rule.has_time_limit() && !obs.limit_text) {
        obs.limit_text = true;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Return: no battery limit, straight home in %u s", unsigned(obs.rule.seconds_left()));
    }

    if (action == ReturnAction::FLY_LEG && obs.sum.flies(outer_limit)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Return: fence off, all ways together max %u m", unsigned(obs_way_m.get()));
    }

    obstacles_act(action, home, here.xy());
    if (copter.flightmode != this || _state != SubMode::RETURN_HOME) {
        // A landing, or a new start of RTL with no terrain data. wp_nav does not run in this loop. The position controllers
        // must run in each loop: the new mode found them active, so it did not initialise them
        obs.rule.stop();
        obstacles_hold();
        return true;
    }
    if (obs.rule.holds()) {
        obstacles_hold();
        return true;
    }
    obstacles_speed();
    return false;
}

// Turn the sensor to the direction of the flight. The data tells where the sensor looks. A sensor that sees each side
// needs no turn: then WP_YAW_BEHAVIOR applies
void ModeRTL::obstacles_face(const Vector2f &direction)
{
    float sensor_deg = 0.0f;
    if (obs.view.turn(degrees(direction.angle()), sensor_deg)) {
        auto_yaw.set_yaw_angle_and_rate_rad(wrap_PI(direction.angle() - radians(sensor_deg)), 0.0f);
    } else {
        auto_yaw.set_mode_to_default(true);
    }
}

void ModeRTL::obstacles_act(ReturnAction action, const Vector2f &home, const Vector2f &here)
{
    if (action == ReturnAction::NONE) {
        return;
    }
    obs.arrived = false;

    switch (action) {
    case ReturnAction::NONE:
    case ReturnAction::HOLD:
        return;

    case ReturnAction::FLY_HOME:
        obstacles_fly_home(home - here);
        return;

    case ReturnAction::LAND:
        // the reason is the battery, as for the action of the failsafe
        copter.set_mode_land_with_pause(ModeReason::BATTERY_FAILSAFE);
        return;

    case ReturnAction::FLY_LEG:
    case ReturnAction::FLY_BACK:
    case ReturnAction::CLIMB_STEP:
    case ReturnAction::CLIMB_ALL:
        break;
    }

    // The vehicle stands. The movement starts at the place that the position controller holds, so its target has no step.
    // The stopping point of wp_nav is farther away than the end of the brake
    Vector3p start;
    wp_nav->get_wp_stopping_point_NED_m(start);
    start.xy() = pos_control->get_pos_desired_NED_m().xy();
    wp_nav->wp_and_spline_init_m(obs.speed_ms, start);
    obs.speed_set_ms = obs.speed_ms;
    Vector3p destination = wp_nav->get_wp_destination_NED_m();
    if (action == ReturnAction::FLY_LEG) {
        destination = obs.points[MIN(obs.rule.get_leg(), AC_Avoid_ReturnPath::POINTS - 1)].topostype();
    } else if (action == ReturnAction::FLY_BACK) {
        destination.x = obs.back.x;
        destination.y = obs.back.y;
    } else {
        destination.z -= obs.rule.get_climb_m();
    }
    // this cannot fail: the destination has no terrain altitude
    IGNORE_RETURN(wp_nav->set_wp_destination_NED_m(destination));
    if (action == ReturnAction::FLY_LEG) {
        obstacles_face(obstacles_goal(home) - here);
    }
}

// straight to the return point, not lower than now
void ModeRTL::obstacles_fly_home(const Vector2f &direction)
{
    wp_nav->wp_and_spline_init_m(obs.speed_ms);
    obs.speed_set_ms = obs.speed_ms;
    float height_m = 0.0f;
    const bool known = obstacles_height_m(height_m);
    const AC_Avoid_ReturnHeight::Target target = AC_Avoid_ReturnHeight::flight_home(
                rtl_path.return_target.alt * 0.01f, known, height_m, pos_control->get_pos_estimate_U_m(),
                pos_control->get_pos_offset_U_m());
    rtl_path.return_target.set_alt_m(target.alt_m, target.from_origin ? Location::AltFrame::ABOVE_ORIGIN :
                                     rtl_path.return_target.get_alt_frame());
    if (!wp_nav->set_wp_destination_loc(rtl_path.return_target)) {
        // the same action as at the start of the return leg
        restart_without_terrain();
        return;
    }
    if (obs.rule.get_state() == ReturnState::CLEAR) {
        obstacles_face(direction);
    } else {
        auto_yaw.set_mode_to_default(true);
    }
}

// stop, and hold the place
void ModeRTL::obstacles_hold()
{
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    Vector2f vel_ne_zero, accel_ne_zero;
    pos_control->input_vel_accel_NE_m(vel_ne_zero, accel_ne_zero, false);
    float vel_d_zero = 0.0f;
    pos_control->input_vel_accel_D_m(vel_d_zero, 0.0f, false);
    pos_control->NE_update_controller();
    pos_control->D_update_controller();

    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

// the speed with which the range of the data permits a stop
float ModeRTL::obstacles_range_speed_ms() const
{
    return MIN(obs.speed_ms, copter.avoid.speed_for_range_ms(obs.view.range_m(), wp_nav->get_wp_acceleration_mss()));
}

// fly only as fast as the range of the data permits a stop
void ModeRTL::obstacles_speed()
{
    float limit_ms = obs.speed_ms;
    if (obs.rule.limits_speed()) {
        limit_ms = obstacles_range_speed_ms();
    }
    if (obs.rule.get_state() == ReturnState::BACK) {
        limit_ms = MIN(limit_ms, copter.avoid.get_backup_speed_ms());
    }
    if (fabsf(limit_ms - obs.speed_set_ms) > 0.05f) {
        obs.speed_set_ms = limit_ms;
        wp_nav->set_speed_NE_ms(limit_ms);
    }
}

#endif  // AP_COPTER_RETURN_OBSTACLES_ENABLED
