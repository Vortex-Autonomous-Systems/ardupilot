#include "Copter.h"

/*
 *       This event will be called when the failsafe changes
 *       boolean failsafe reflects the current state
 */

bool Copter::failsafe_option(FailsafeOption opt) const
{
    return (g2.fs_options & (uint32_t)opt);
}

// Vortex: true if a landing is in progress and FS_OPTIONS bit 3 is set. A
// fence breach, dead reckoning or a loss of terrain data must then not start
// a return, a climb or a hold: the battery can be empty. The caller selects
// LAND, as the radio, battery and GCS failsafes do. LAND needs no position
// and no mission item, so a second failure does not stop the landing
bool Copter::landing_continues_in_failsafe() const
{
#if AC_PRECLAND_ENABLED
    if (flightmode->is_landing() && precland_lost.in_last_part()) {
        // no climb from a deck that moves
        return true;
    }
#endif
    return battery_landing_continues() ||
           (failsafe_sees_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING));
}

// Vortex: true if a landing is in progress. A vehicle that lost its landing target climbs or holds, and this is a flight
bool Copter::failsafe_sees_landing() const
{
#if AC_PRECLAND_ENABLED
    if (precland_lost.keeps_flying()) {
        return false;
    }
#endif
    return flightmode->is_landing();
}

// Vortex: true if a battery is at its critical level, and this level has an action
bool Copter::battery_is_critical() const
{
    for (uint8_t i = 0; i < battery.num_instances(); i++) {
        if (battery.critical_failsafe_active(i)) {
            return true;
        }
    }
    return false;
}

// Vortex: true if the vehicle does the landing of a critical battery (AP_Vehicle_BatteryLand). No failsafe changes it, with
// each value of BATT_FS_CRT_ACT and FS_OPTIONS
bool Copter::battery_landing_continues() const
{
    return battery_land.is_active() && failsafe_sees_landing();
}

void Copter::failsafe_radio_on_event()
{
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_OCCURRED);

    // set desired action based on FS_THR_ENABLE parameter
    FailsafeAction desired_action;
    switch (g.failsafe_throttle) {
        case FS_THR_DISABLED:
            desired_action = FailsafeAction::NONE;
            break;
        case FS_THR_ENABLED_ALWAYS_RTL:
        case FS_THR_ENABLED_CONTINUE_MISSION:
            desired_action = FailsafeAction::RTL;
            break;
        case FS_THR_ENABLED_ALWAYS_SMARTRTL_OR_RTL:
            desired_action = FailsafeAction::SMARTRTL;
            break;
        case FS_THR_ENABLED_ALWAYS_SMARTRTL_OR_LAND:
            desired_action = FailsafeAction::SMARTRTL_LAND;
            break;
        case FS_THR_ENABLED_ALWAYS_LAND:
            desired_action = FailsafeAction::LAND;
            break;
        case FS_THR_ENABLED_AUTO_RTL_OR_RTL:
            desired_action = FailsafeAction::AUTO_DO_LAND_START;
            break;
        case FS_THR_ENABLED_BRAKE_OR_LAND:
            desired_action = FailsafeAction::BRAKE_LAND;
            break;
        default:
            desired_action = FailsafeAction::LAND;
    }

    // Conditions to deviate from FS_THR_ENABLE selection and send specific GCS warning
    if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        announce_failsafe("Radio", "Disarming");
        arming.disarm(AP_Arming::Method::RADIOFAILSAFE);
        desired_action = FailsafeAction::NONE;

    } else if (battery_landing_continues() ||
               (failsafe_sees_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY)))) {
        // Allow landing to continue when battery failsafe requires it (not a user option)
        announce_failsafe("Radio + Battery", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (failsafe_sees_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // Allow landing to continue when FS_OPTIONS is set to continue landing
        announce_failsafe("Radio", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->mode_number() == Mode::Number::AUTO && failsafe_option(FailsafeOption::RC_CONTINUE_IF_AUTO)) {
        // Allow mission to continue when FS_OPTIONS is set to continue mission
        announce_failsafe("Radio", "Continuing Auto");
        desired_action = FailsafeAction::NONE;

    } else if ((flightmode->in_guided_mode()) && failsafe_option(FailsafeOption::RC_CONTINUE_IF_GUIDED)) {
        // Allow guided mode to continue when FS_OPTIONS is set to continue in guided mode
        announce_failsafe("Radio", "Continuing Guided Mode");
        desired_action = FailsafeAction::NONE;

    } else {
        announce_failsafe("Radio");
    }

    // Call the failsafe action handler
    do_failsafe_action(desired_action, ModeReason::RADIO_FAILSAFE);
}

// failsafe_off_event - respond to radio contact being regained
void Copter::failsafe_radio_off_event()
{
    // no need to do anything except log the error as resolved
    // user can now override roll, pitch, yaw and throttle and even use flight mode switch to restore previous flight mode
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_RESOLVED);
    gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe Cleared");
}

void Copter::announce_failsafe(const char *type, const char *action_undertaken)
{
    if (action_undertaken != nullptr) {
        gcs().send_text(MAV_SEVERITY_WARNING, "%s Failsafe - %s", type, action_undertaken);
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "%s Failsafe", type);
    }
}

void Copter::handle_battery_failsafe(const char *type_str, const int8_t action)
{
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_BATT, LogErrorCode::FAILSAFE_OCCURRED);

    FailsafeAction desired_action = (FailsafeAction)action;

    // Conditions to deviate from BATT_FS_XXX_ACT parameter setting
    if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
        desired_action = FailsafeAction::NONE;
        announce_failsafe("Battery", "Disarming");

    } else if (failsafe_sees_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING) && desired_action != FailsafeAction::NONE) {
        // Allow landing to continue when FS_OPTIONS is set to continue when landing
        desired_action = FailsafeAction::LAND;
        announce_failsafe("Battery", "Continuing Landing");

    } else if (failsafe_sees_landing() &&
               battery_land.replaces_battery_action(desired_action != FailsafeAction::NONE, desired_action == FailsafeAction::TERMINATE)) {
        // Vortex: a second battery does not change the landing of a critical battery
        desired_action = FailsafeAction::LAND;
        announce_failsafe("Battery", "Continuing Landing");

    } else {
        announce_failsafe("Battery");
    }

    // Battery FS options already use the Failsafe_Options enum. So use them directly.
    do_failsafe_action(desired_action, ModeReason::BATTERY_FAILSAFE);

}

// failsafe_gcs_check - check for ground station failsafe
void Copter::failsafe_gcs_check()
{
    // Bypass GCS failsafe checks if disabled or GCS never connected
    if (g.failsafe_gcs == FS_GCS_DISABLED) {
        return;
    }

    const uint32_t gcs_last_seen_ms = gcs().sysid_mygcs_last_seen_time_ms();
    if (gcs_last_seen_ms == 0) {
        return;
    }

    // calc time since last gcs update
    // note: this only looks at the heartbeat from the device id set by sysid_mygcs
    const uint32_t last_gcs_update_ms = millis() - gcs_last_seen_ms;
    const uint32_t gcs_timeout_ms = uint32_t(constrain_float(g2.fs_gcs_timeout * 1000.0f, 0.0f, UINT32_MAX));

    // Determine which event to trigger
    if (last_gcs_update_ms < gcs_timeout_ms && failsafe.gcs) {
        // Recovery from a GCS failsafe
        set_failsafe_gcs(false);
        failsafe_gcs_off_event();

    } else if (last_gcs_update_ms < gcs_timeout_ms && !failsafe.gcs) {
        // No problem, do nothing

    } else if (last_gcs_update_ms > gcs_timeout_ms && failsafe.gcs) {
        // Already in failsafe, do nothing

    } else if (last_gcs_update_ms > gcs_timeout_ms && !failsafe.gcs) {
        // New GCS failsafe event, trigger events
        set_failsafe_gcs(true);
        failsafe_gcs_on_event();
    }
}

// failsafe_gcs_on_event - actions to take when GCS contact is lost
void Copter::failsafe_gcs_on_event(void)
{
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_OCCURRED);
    RC_Channels::clear_overrides();

    // convert the desired failsafe response to the FailsafeAction enum
    FailsafeAction desired_action;
    switch (g.failsafe_gcs) {
        case FS_GCS_DISABLED:
            desired_action = FailsafeAction::NONE;
            break;
        case FS_GCS_ENABLED_ALWAYS_RTL:
        case FS_GCS_ENABLED_CONTINUE_MISSION:
            desired_action = FailsafeAction::RTL;
            break;
        case FS_GCS_ENABLED_ALWAYS_SMARTRTL_OR_RTL:
            desired_action = FailsafeAction::SMARTRTL;
            break;
        case FS_GCS_ENABLED_ALWAYS_SMARTRTL_OR_LAND:
            desired_action = FailsafeAction::SMARTRTL_LAND;
            break;
        case FS_GCS_ENABLED_ALWAYS_LAND:
            desired_action = FailsafeAction::LAND;
            break;
        case FS_GCS_ENABLED_AUTO_RTL_OR_RTL:
            desired_action = FailsafeAction::AUTO_DO_LAND_START;
            break;
        case FS_GCS_ENABLED_BRAKE_OR_LAND:
            desired_action = FailsafeAction::BRAKE_LAND;
            break;
        default: // if an invalid parameter value is set, the fallback is RTL
            desired_action = FailsafeAction::RTL;
    }

    // Conditions to deviate from FS_GCS_ENABLE parameter setting
    if (!motors->armed()) {
        desired_action = FailsafeAction::NONE;
        announce_failsafe("GCS");

    } else if (should_disarm_on_failsafe()) {
        // should immediately disarm when we're on the ground
        arming.disarm(AP_Arming::Method::GCSFAILSAFE);
        desired_action = FailsafeAction::NONE;
        announce_failsafe("GCS", "Disarming");

    } else if (battery_landing_continues() ||
               (failsafe_sees_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY)))) {
        // Allow landing to continue when battery failsafe requires it (not a user option)
        announce_failsafe("GCS + Battery", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (failsafe_sees_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // Allow landing to continue when FS_OPTIONS is set to continue landing
        announce_failsafe("GCS", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->mode_number() == Mode::Number::AUTO && failsafe_option(FailsafeOption::GCS_CONTINUE_IF_AUTO)) {
        // Allow mission to continue when FS_OPTIONS is set to continue mission
        announce_failsafe("GCS", "Continuing Auto Mode");
        desired_action = FailsafeAction::NONE;

    } else if (failsafe_option(FailsafeOption::GCS_CONTINUE_IF_PILOT_CONTROL) && !flightmode->is_autopilot()) {
        // should continue when in a pilot controlled mode because FS_OPTIONS is set to continue in pilot controlled modes
        announce_failsafe("GCS", "Continuing Pilot Control");
        desired_action = FailsafeAction::NONE;
    } else {
        announce_failsafe("GCS");
    }

    // Call the failsafe action handler
    do_failsafe_action(desired_action, ModeReason::GCS_FAILSAFE);
}

// failsafe_gcs_off_event - actions to take when GCS contact is restored
void Copter::failsafe_gcs_off_event(void)
{
    gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe Cleared");
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_RESOLVED);
}

// executes terrain failsafe if data is missing for longer than a few seconds
void Copter::failsafe_terrain_check()
{
    // trigger within <n> milliseconds of failures while in various modes
    bool timeout = (failsafe.terrain_last_failure_ms - failsafe.terrain_first_failure_ms) > FS_TERRAIN_TIMEOUT_MS;
    bool trigger_event = timeout && flightmode->requires_terrain_failsafe();

    // check for clearing of event
    if (trigger_event != failsafe.terrain) {
        if (trigger_event) {
            failsafe_terrain_on_event();
        } else {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::ERROR_RESOLVED);
            failsafe.terrain = false;
        }
    }
}

// set terrain data status (found or not found)
void Copter::failsafe_terrain_set_status(bool data_ok)
{
    uint32_t now = millis();

    // record time of first and latest failures (i.e. duration of failures)
    if (!data_ok) {
        failsafe.terrain_last_failure_ms = now;
        if (failsafe.terrain_first_failure_ms == 0) {
            failsafe.terrain_first_failure_ms = now;
        }
    } else {
        // failures cleared after 0.1 seconds of persistent successes
        if (now - failsafe.terrain_last_failure_ms > 100) {
            failsafe.terrain_last_failure_ms = 0;
            failsafe.terrain_first_failure_ms = 0;
        }
    }
}

// terrain failsafe action
void Copter::failsafe_terrain_on_event()
{
    failsafe.terrain = true;
    switch (wp_nav->get_terrain_source()) {
    case AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,"Failsafe: Terrain %s", "data missing");
        break;
    case AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,"Failsafe: Terrain %s", "Rangefinder Unhealthy");
        break;
    case AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE:
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL,"Failsafe: Terrain %s", "Unavailable");
        break;
    }

    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::FAILSAFE_OCCURRED);

    if (should_disarm_on_failsafe()) {
        arming.disarm(AP_Arming::Method::TERRAINFAILSAFE);
    } else if (landing_continues_in_failsafe()) {
        // Vortex: this is before the RTL case, because a restart of RTL starts with the climb
        announce_failsafe("Terrain", "Continuing Landing");
        set_mode_land_with_pause(ModeReason::TERRAIN_FAILSAFE);
    } else if (!failsafe_waits_for_landing(AC_LandingFailsafe::Source::TERRAIN, FailsafeAction::RTL)) {
        failsafe_terrain_action();
    }
}

// a return with no terrain data
void Copter::failsafe_terrain_action()
{
#if MODE_RTL_ENABLED
    if (flightmode->mode_number() == Mode::Number::RTL) {
        mode_rtl.restart_without_terrain();
        return;
    }
#endif
    set_mode_RTL_or_land_with_pause(ModeReason::TERRAIN_FAILSAFE);
}

// check for gps glitch failsafe
void Copter::gpsglitch_check()
{
    const bool gps_glitching = AP::ahrs().has_status(AP_AHRS::Status::GPS_GLITCHING);

    // log start or stop of gps glitch.  AP_Notify update is handled from within AP_AHRS
    if (ap.gps_glitching != gps_glitching) {
        ap.gps_glitching = gps_glitching;
        if (gps_glitching) {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::GPS, LogErrorCode::GPS_GLITCH);
            gcs().send_text(MAV_SEVERITY_CRITICAL,"GPS Glitch or Compass error");
        } else {
            LOGGER_WRITE_ERROR(LogErrorSubsystem::GPS, LogErrorCode::ERROR_RESOLVED);
            gcs().send_text(MAV_SEVERITY_CRITICAL,"Glitch cleared");
        }
    }
}

// dead reckoning alert and failsafe
void Copter::failsafe_deadreckon_check()
{
    // update dead reckoning state
    const char* dr_prefix_str = "Dead Reckoning";

    // get EKF filter status
    const bool ekf_dead_reckoning = AP::ahrs().has_status(AP_AHRS::Status::DEAD_RECKONING);

    // alert user to start or stop of dead reckoning
    const uint32_t now_ms = AP_HAL::millis();
    if (dead_reckoning.active != ekf_dead_reckoning) {
        dead_reckoning.active = ekf_dead_reckoning;
        if (dead_reckoning.active) {
            dead_reckoning.start_ms = now_ms;
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s started", dr_prefix_str);
        } else {
            dead_reckoning.start_ms = 0;
            dead_reckoning.timeout = false;
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s stopped", dr_prefix_str);
        }
    }

    // check for timeout
    if (dead_reckoning.active && !dead_reckoning.timeout) {
        const uint32_t dr_timeout_ms = uint32_t(constrain_float(g2.failsafe_dr_timeout * 1000.0f, 0.0f, UINT32_MAX));
        if (now_ms - dead_reckoning.start_ms > dr_timeout_ms) {
            dead_reckoning.timeout = true;
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s timeout", dr_prefix_str);
        }
    }

    // exit immediately if deadreckon failsafe is disabled
    if (g2.failsafe_dr_enable <= 0) {
        failsafe.deadreckon = false;
        return;
    }

    // check for failsafe action
    if (failsafe.deadreckon != ekf_dead_reckoning) {
        failsafe.deadreckon = ekf_dead_reckoning;

        // only take action in modes requiring position estimate
        if (failsafe.deadreckon && copter.flightmode->requires_position()) {

            // log error
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_DEADRECKON, LogErrorCode::FAILSAFE_OCCURRED);

            // immediately disarm while landed
            if (should_disarm_on_failsafe()) {
                arming.disarm(AP_Arming::Method::DEADRECKON_FAILSAFE);
                return;
            }

            // take user specified action
            FailsafeAction desired_action = (FailsafeAction)g2.failsafe_dr_enable.get();
            if (landing_continues_in_failsafe()) {
                // Vortex: allow landing to continue when FS_OPTIONS is set to continue landing
                announce_failsafe(dr_prefix_str, "Continuing Landing");
                desired_action = FailsafeAction::LAND;
            }
            do_failsafe_action(desired_action, ModeReason::DEADRECKON_FAILSAFE);
        }
    }
}

// set_mode_RTL_or_land_with_pause - sets mode to RTL if possible or LAND with 4 second delay before descent starts
//  this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_RTL_or_land_with_pause(ModeReason reason)
{
#if MODE_RTL_ENABLED
    // attempt to switch to RTL, if this fails then switch to Land
    if (set_mode(Mode::Number::RTL, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif
    // set mode to land will trigger mode change notification to pilot
    set_mode_land_with_pause(reason);
}

// set_mode_SmartRTL_or_land_with_pause - sets mode to SMART_RTL if possible or LAND with 4 second delay before descent starts
// this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_SmartRTL_or_land_with_pause(ModeReason reason)
{
#if MODE_SMARTRTL_ENABLED
    // attempt to switch to SMART_RTL, if this failed then switch to Land
    if (set_mode(Mode::Number::SMART_RTL, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif
    gcs().send_text(MAV_SEVERITY_WARNING, "SmartRTL Unavailable, Using Land Mode");
    set_mode_land_with_pause(reason);
}

// set_mode_SmartRTL_or_RTL - sets mode to SMART_RTL if possible or RTL if possible or LAND with 4 second delay before descent starts
// this is always called from a failsafe so we trigger notification to pilot
void Copter::set_mode_SmartRTL_or_RTL(ModeReason reason)
{
#if MODE_SMARTRTL_ENABLED
    // attempt to switch to SmartRTL, if this failed then attempt to RTL
    // if that fails, then land
    if (set_mode(Mode::Number::SMART_RTL, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif
    gcs().send_text(MAV_SEVERITY_WARNING, "SmartRTL Unavailable, Trying RTL Mode");
    set_mode_RTL_or_land_with_pause(reason);
}

// Sets mode to Auto and jumps to DO_LAND_START, as set with AUTO_RTL param
// This can come from failsafe or RC option
void Copter::set_mode_auto_do_land_start_or_RTL(ModeReason reason)
{
#if MODE_AUTO_ENABLED
    if (set_mode(Mode::Number::AUTO_RTL, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif

    gcs().send_text(MAV_SEVERITY_WARNING, "Trying RTL Mode");
    set_mode_RTL_or_land_with_pause(reason);
}

// Sets mode to Brake or LAND with 4 second delay before descent starts
// This can come from failsafe or RC option
void Copter::set_mode_brake_or_land_with_pause(ModeReason reason)
{
#if MODE_BRAKE_ENABLED
    if (set_mode(Mode::Number::BRAKE, reason)) {
        AP_Notify::events.failsafe_mode_change = 1;
        return;
    }
#endif

    gcs().send_text(MAV_SEVERITY_WARNING, "Trying Land Mode");
    set_mode_land_with_pause(reason);
}

bool Copter::should_disarm_on_failsafe() {
    if (ap.in_arming_delay) {
        return true;
    }

    switch (flightmode->mode_number()) {
        case Mode::Number::STABILIZE:
        case Mode::Number::ACRO:
            // if throttle is zero OR vehicle is landed disarm motors
            return ap.throttle_zero || ap.land_complete;
        case Mode::Number::AUTO:
        case Mode::Number::AUTO_RTL:
            // if mission has not started AND vehicle is landed, disarm motors
            return !ap.auto_armed && ap.land_complete;
        default:
            // used for AltHold, Guided, Loiter, RTL, Circle, Drift, Sport, Flip, Autotune, PosHold
            // if landed disarm
            return ap.land_complete;
    }
}


#if AP_VEHICLE_MODE_STATUS_ENABLED
// Vortex CR-0022: the active failsafes, for the station and the companion.
// AP_Vehicle adds the battery and the fence
bool Copter::get_failsafe_status(AP_Vehicle_ModeStatus::Vehicle &v) const
{
    v.set_failsafe(AP_Vehicle_ModeStatus::Class::RC_LOST, failsafe.radio);
    v.set_failsafe(AP_Vehicle_ModeStatus::Class::STATION_LINK_LOST, failsafe.gcs);
    v.set_failsafe(AP_Vehicle_ModeStatus::Class::NAVIGATION, failsafe.ekf || failsafe.deadreckon);
    v.set_failsafe(AP_Vehicle_ModeStatus::Class::TERRAIN, failsafe.terrain);
#if AC_PRECLAND_ENABLED
    v.landing_target_lost = precland_returns;
#endif
#if AP_FENCE_ENABLED
    v.fence_wait_s = fence_wait.seconds_left(AP_HAL::millis(), fence_wait_s());
#endif
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    mode_rtl.obstacles_status(v.return_value, v.return_start_ms);
#endif
    return true;
}
#endif  // AP_VEHICLE_MODE_STATUS_ENABLED

/*
  Vortex (owner ruling of 2026-12-25): a failsafe finishes a landing.
  AC_LandingFailsafe has the rules. The functions below give it the state of
  the vehicle, and they do its steps.
 */

// the mode reason of each failure
static ModeReason landing_failsafe_reason(AC_LandingFailsafe::Source source)
{
    switch (source) {
    case AC_LandingFailsafe::Source::BATTERY:
        return ModeReason::BATTERY_FAILSAFE;
    case AC_LandingFailsafe::Source::RADIO:
        return ModeReason::RADIO_FAILSAFE;
    case AC_LandingFailsafe::Source::STATION:
        return ModeReason::GCS_FAILSAFE;
    case AC_LandingFailsafe::Source::DEAD_RECKONING:
        return ModeReason::DEADRECKON_FAILSAFE;
    case AC_LandingFailsafe::Source::TERRAIN:
        return ModeReason::TERRAIN_FAILSAFE;
    case AC_LandingFailsafe::Source::FENCE:
        break;
    }
    return ModeReason::FENCE_BREACHED;
}

// True if the action must not come now, because the vehicle finishes a landing. Only a return waits: it starts with a
// climb. LAND, BRAKE and the termination do not climb. A critical battery with a return waits too: on the ground the
// motors are at their lower limit and use almost no energy
bool Copter::failsafe_waits_for_landing(AC_LandingFailsafe::Source source, FailsafeAction action)
{
    switch (action) {
    case FailsafeAction::RTL:
    case FailsafeAction::SMARTRTL:
    case FailsafeAction::SMARTRTL_LAND:
    case FailsafeAction::AUTO_DO_LAND_START:
        break;
    case FailsafeAction::NONE:
    case FailsafeAction::LAND:
    case FailsafeAction::TERMINATE:
    case FailsafeAction::BRAKE_LAND:
        return false;
    }
    const bool waited = landing_failsafe.waits();
    if (!landing_failsafe.request(source, AP_HAL::millis())) {
        return false;
    }
    landing_failsafe_actions[uint8_t(source)] = action;
    if (!waited) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Failsafe: landing first");
    }
    return true;
}

// The land detector calls this in each loop. signs, first_signs, descent_stated: refer to AC_LandingFailsafe::Input
void Copter::landing_failsafe_update(bool signs, bool first_signs, bool descent_stated)
{
    // a failure that ended needs no return
    if (!failsafe.radio) {
        landing_failsafe.clear(AC_LandingFailsafe::Source::RADIO);
    }
    if (!failsafe.gcs) {
        landing_failsafe.clear(AC_LandingFailsafe::Source::STATION);
    }
    if (!failsafe.deadreckon) {
        landing_failsafe.clear(AC_LandingFailsafe::Source::DEAD_RECKONING);
    }
    if (!failsafe.terrain) {
        landing_failsafe.clear(AC_LandingFailsafe::Source::TERRAIN);
    }
#if AP_FENCE_ENABLED
    if (fence.get_breaches() == 0) {
        landing_failsafe.clear(AC_LandingFailsafe::Source::FENCE);
    }
#endif

    AC_LandingFailsafe::Input in {};
    in.now_ms = AP_HAL::millis();
    in.armed = motors->armed();
    in.landed = ap.land_complete;
    in.signs = signs;
    in.first_signs = first_signs;
    in.descent_stated = descent_stated;
    // with no position data the speed is only a calculation from the accelerometers
    in.speed_known = !dead_reckoning.active && position_ok();
    in.speed_ne_ms = pos_control->get_vel_estimate_NED_ms().xy().length();
    // not get_pilot_desired_climb_rate_ms(): it states a landing
    in.pilot_climbs = !flightmode->is_autopilot() && rc().has_valid_input() &&
                      channel_throttle->get_control_in() > get_throttle_mid() + g.throttle_deadzone;
    landing_failsafe_ends(landing_failsafe.update(in));

    pos_control->D_set_ground_descent_ms(landing_failsafe.waits() ? mode_land.get_land_speed_ms() : 0.0f);
}

void Copter::landing_failsafe_ends(AC_LandingFailsafe::Step step)
{
    if (step == AC_LandingFailsafe::Step::NOTHING) {
        return;
    }
    const AC_LandingFailsafe::Source source = landing_failsafe.take();
    const ModeReason reason = landing_failsafe_reason(source);
    if (step == AC_LandingFailsafe::Step::LANDED) {
        // LAND does not take off, and it disarms a vehicle that landed. A return from the ground can take off again
        set_mode(Mode::Number::LAND, reason);
        return;
    }
    switch (source) {
    case AC_LandingFailsafe::Source::FENCE:
#if AP_FENCE_ENABLED
        fence_breach_action();
#endif
        break;
    case AC_LandingFailsafe::Source::TERRAIN:
        failsafe_terrain_action();
        break;
    case AC_LandingFailsafe::Source::BATTERY:
    case AC_LandingFailsafe::Source::RADIO:
    case AC_LandingFailsafe::Source::STATION:
    case AC_LandingFailsafe::Source::DEAD_RECKONING:
        do_failsafe_action(landing_failsafe_actions[uint8_t(source)], reason);
        break;
    }
}

// set_mode() calls this after each selection of a mode, also of the same mode. The companion cannot stop a failsafe
void Copter::landing_failsafe_mode_selected(ModeReason reason)
{
    if (!mode_reason_is_companion(reason)) {
        landing_failsafe.cancel();
    }
}

void Copter::do_failsafe_action(FailsafeAction action, ModeReason reason){

#if AP_FENCE_ENABLED
    // Vortex: the vehicle waits after a fence breach, or it is on the return that follows
    if (fence_wait_holds(action, reason)) {
        return;
    }
#endif

#if AC_PRECLAND_ENABLED
    // Vortex: the vehicle lost a landing target that moves, or it is in the last part of the descent to one
    if (precland_holds_failsafe(action, reason)) {
        return;
    }
#endif

#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    // Vortex: a stop of the Return at an obstacle goes before BATT_FS_LOW_ACT and BATT_FS_CRT_ACT
    if (reason == ModeReason::BATTERY_FAILSAFE && action != FailsafeAction::NONE) {
        switch (mode_rtl.obstacles_battery_action()) {
        case AC_Avoid_Return::Battery::PARAMETER:
            break;
        case AC_Avoid_Return::Battery::NONE:
            return;
        case AC_Avoid_Return::Battery::LAND:
            action = FailsafeAction::LAND;
            break;
        }
    }
#endif

    // Vortex: a return waits while the vehicle finishes its landing
    AC_LandingFailsafe::Source source = AC_LandingFailsafe::Source::BATTERY;
    if (reason == ModeReason::RADIO_FAILSAFE) {
        source = AC_LandingFailsafe::Source::RADIO;
    } else if (reason == ModeReason::GCS_FAILSAFE) {
        source = AC_LandingFailsafe::Source::STATION;
    } else if (reason == ModeReason::DEADRECKON_FAILSAFE) {
        source = AC_LandingFailsafe::Source::DEAD_RECKONING;
    }
    if (failsafe_waits_for_landing(source, action)) {
        return;
    }

    // Execute the specified desired_action
    switch (action) {
        case FailsafeAction::NONE:
            return;
        case FailsafeAction::LAND:
            set_mode_land_with_pause(reason);
            break;
        case FailsafeAction::RTL:
            set_mode_RTL_or_land_with_pause(reason);
            break;
        case FailsafeAction::SMARTRTL:
            set_mode_SmartRTL_or_RTL(reason);
            break;
        case FailsafeAction::SMARTRTL_LAND:
            set_mode_SmartRTL_or_land_with_pause(reason);
            break;
        case FailsafeAction::TERMINATE: {
#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
            g2.afs.gcs_terminate(true, "Failsafe");
#else
            arming.disarm(AP_Arming::Method::FAILSAFE_ACTION_TERMINATE);
#endif
            break;
        }
        case FailsafeAction::AUTO_DO_LAND_START:
            set_mode_auto_do_land_start_or_RTL(reason);
            break;
        case FailsafeAction::BRAKE_LAND:
            set_mode_brake_or_land_with_pause(reason);
            break;
    }

#if AP_GRIPPER_ENABLED
    if (failsafe_option(FailsafeOption::RELEASE_GRIPPER)) {
        gripper.release(AP_Gripper::Source::AUTOPILOT);
    }
#endif
}

