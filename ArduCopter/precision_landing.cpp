//
// functions to support precision landing
//

#include "Copter.h"

#if AC_PRECLAND_ENABLED

void Copter::init_precland()
{
    // scheduler table specifies 400Hz, but we can call it no faster
    // than the scheduler loop rate:
    copter.precland.init(MIN(400, scheduler.get_loop_rate_hz()));
}

void Copter::update_precland()
{
    // alt will be unused if we pass false through as the second parameter:
    precland.update(rangefinder_state.alt_glitch_protected_m * 100.0, rangefinder_alt_ok());

    if (!motors->armed()) {
        // Vortex: the new tries and the return count from the arm to the disarm
        precland_lost.start_flight();
    }
    const char *lost_reason = nullptr;
    const char *lost_action = nullptr;
    if (precland_lost.take_report(lost_reason, lost_action)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "PrecLand: %s, %s", lost_reason, lost_action);
    }

    // Vortex D7: one text when a landing does not use the pad any more. AC_PrecLand_Lost gives the text of a target that moves
    const char *reason = AC_PrecLand_Limit::text(precland_limit.take_new_refusal());
    if (reason != nullptr && !precland_lost.obeys_fence()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "PrecLand: %s, %s", reason, precland_limit.action());
    }
}

// Vortex O3: the limits of the landing target start here. A landing that only changes its mode keeps them
void Copter::precland_landing_start()
{
    const bool continues = flightmode->is_landing();
    precland_limit.start(continues);
    precland_lost.start_landing(continues);
    if (!continues) {
        precland_start.loc = current_loc;
        precland_start.alt_m = pos_control->get_pos_estimate_U_m();
    }
}

// Vortex: true if the battery demands a landing now
bool Copter::precland_battery_lands() const
{
    // the battery can also select LAND when its action is a return: a stop of the Return at an obstacle, or a return that
    // cannot start
    if (flightmode == &mode_land && control_mode_reason == ModeReason::BATTERY_FAILSAFE) {
        return true;
    }
    return battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY;
}

// Vortex: the present state of the battery failsafe, and not its event
AC_PrecLand_Lost::Battery Copter::precland_battery() const
{
    bool critical = precland_battery_lands();
    for (uint8_t i = 0; i < battery.num_instances(); i++) {
        critical |= battery.critical_failsafe_active(i);
    }
    if (critical) {
        return AC_PrecLand_Lost::Battery::CRITICAL;
    }
    return battery.has_failsafed() ? AC_PrecLand_Lost::Battery::LOW : AC_PrecLand_Lost::Battery::GOOD;
}

// Vortex: true if a return gives a different landing than the present one. The place is the one that RTL would select now
bool Copter::precland_return_possible() const
{
#if MODE_RTL_ENABLED
    if (flightmode->mode_number() == Mode::Number::RTL || !AP::ahrs().home_is_set()) {
        // an RTL before the landing is the one return
        return false;
    }
    return !AC_PrecLand_Lost::same_place(precland_start.loc.get_distance(mode_rtl.return_point()),
                                         precland.get_limits().distance_m, wp_nav->get_wp_radius_m());
#else
    return false;
#endif
}

// Vortex: the landing target is lost, and the return starts. The companion must not replace it, so its reason is a failsafe
void Copter::precland_return()
{
    precland_sets_mode = true;
    const bool ok = set_mode(Mode::Number::RTL, battery.has_failsafed() ? ModeReason::BATTERY_FAILSAFE : ModeReason::FAILSAFE);
    precland_sets_mode = false;
    precland_lost.return_started(ok);
    if (ok) {
        AP_Notify::events.failsafe_mode_change = 1;
    }
}

// Vortex: true if the action of a radio, station or battery failsafe must not come now. A vehicle that lost its landing target
// examines the present state in each loop (AC_PrecLand_Lost), and nothing stops the last part of the descent. A critical
// battery does not stop a landing that uses the target
bool Copter::precland_holds_failsafe(FailsafeAction action, ModeReason reason)
{
    const bool is_battery = reason == ModeReason::BATTERY_FAILSAFE;
    if (!flightmode->is_landing() || action == FailsafeAction::NONE || action == FailsafeAction::TERMINATE ||
        !(is_battery || reason == ModeReason::RADIO_FAILSAFE || reason == ModeReason::GCS_FAILSAFE)) {
        return false;
    }
    const bool critical = is_battery && precland_battery() == AC_PrecLand_Lost::Battery::CRITICAL;
    if (!precland_lost.keeps_flying() && !precland_lost.in_last_part() && !(critical && precland_lost.uses_target())) {
        return false;
    }
    gcs().send_text(MAV_SEVERITY_WARNING, "PrecLand: failsafe does not change the landing");
    return true;
}

// Vortex: set_mode() calls this after each selection of a mode.
// A person can always demand a landing straight down after a lost target. The companion cannot. The fence and a failsafe
// of the navigation can demand it too: the position of the vehicle is not good for a landing on a target that moves
void Copter::precland_mode_selected(Mode::Number mode, Mode::Number mode_before, ModeReason reason)
{
    precland_returns = precland_sets_mode;
    if (mode != Mode::Number::LAND) {
        return;
    }
    if (mode_reason_is_selected(reason) && !mode_reason_is_companion(reason)) {
        precland_lost.person_selects_land();
    } else if (reason == ModeReason::FENCE_BREACHED || reason == ModeReason::EKF_FAILSAFE ||
               reason == ModeReason::DEADRECKON_FAILSAFE || reason == ModeReason::TERRAIN_FAILSAFE) {
        precland_lost.failsafe_selects_land();
    } else if (reason == ModeReason::BATTERY_FAILSAFE &&
               (mode_before == Mode::Number::RTL || mode_before == Mode::Number::SMART_RTL || mode_before == Mode::Number::AUTO_RTL)) {
        // also the stop of the Return at an obstacle
        precland_lost.battery_ends_return();
    }
}
#endif
