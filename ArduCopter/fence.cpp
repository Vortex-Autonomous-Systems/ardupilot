#include "Copter.h"

// Code to integrate AC_Fence library with main ArduCopter code

#if AP_FENCE_ENABLED

// async fence checking io callback at 1Khz
void Copter::fence_checks_async()
{
    const uint32_t now = AP_HAL::millis();

    if (!AP_HAL::timeout_expired(fence_breaches.last_check_ms, now, 40U)) { // 25Hz update rate
        return;
    }

    if (fence_breaches.have_updates) {
        return; // wait for the main loop to pick up the new breaches before checking again
    }

    fence_breaches.last_check_ms = now;
    const uint8_t orig_breaches = fence.get_breaches();
    bool is_landing_or_landed = flightmode->is_landing() || ap.land_complete  || !motors->armed();

    // check for new breaches; new_breaches is bitmask of fence types breached
    fence_breaches.new_breaches = fence.check(is_landing_or_landed);
    fence_breaches.kept_breaches = fence.get_kept_breaches();

    if (!fence_breaches.new_breaches && orig_breaches && fence.get_breaches() == 0) {
        // Vortex: a fence that went off gives no text. The vehicle can be outside still
        if (!copter.ap.land_complete && fence.enabled()) {
            GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Fence breach cleared");
        }
        // record clearing of breach
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode::ERROR_RESOLVED);
    }
    fence_breaches.have_updates = true; // new breach status latched so main loop will now pick it up
}

// fence_check - ask fence library to check for breaches and initiate the response
// called at 25hz
void Copter::fence_check()
{
    // Vortex: this is first, because the wait and the return must not depend on a new breach
    fence_wait_update();

    // only take action if there is a new breach
    if (!fence_breaches.have_updates) {
        return;
    }

    // Vortex: a return after the wait in BRAKE, or with a low battery, does not stop here
    // A breach that waited for the end of the manual recovery does not stop the return of a failsafe
    const bool kept = fence_breaches.only_kept();
    const auto wait_step = fence_wait.breach(fence_wait_vehicle(), fence_wait_battery(), fence_wait_s(),
                                             fence.get_action() == AC_Fence::Action::BRAKE,
                                             kept && !landing_obeys_fence());

    // Vortex: the action of a new breach can wait a short time for the position. The checks of the fence continue
    const uint8_t active = fence.get_breaches() & fence.get_enabled_fences();
    const bool brake = fence.get_action() == AC_Fence::Action::BRAKE && !landing_continues_in_breach() &&
                       fence.get_breach_distance(active) <= AC_FENCE_GIVE_UP_DISTANCE;
    const uint8_t breaches = fence_wait.due_breaches(AP_HAL::millis(), fence_wait_vehicle(), wait_step, brake,
                                                     position_ok(), fence_breaches.new_breaches, active);

    // we still don't do anything when disarmed, but we do check for fence breaches.
    // fence pre-arm check actually checks if any fence has been breached 
    // that's not ever going to be true if we don't call check on AP_Fence while disarmed.
    if (!motors->armed()) {
        fence_breaches.have_updates = false; // fence checking can now be processed again
        return;
    }

    if (!copter.ap.land_complete) {
        fence.print_fence_message("breached", fence_breaches.new_breaches);
    }

    if (breaches) {
        // if the user wants some kind of response and motors are armed
        const auto fence_act = fence.get_action();
        if (fence_act != AC_Fence::Action::REPORT_ONLY ) {

            // disarm immediately if we think we are on the ground or in a manual flight mode with zero throttle
            // don't disarm if the high-altitude fence has been broken because it's likely the user has pulled their throttle to zero to bring it down
            // Vortex: a kept breach never disarms in flight: the pilot flies the vehicle for 10 s then
            if (ap.land_complete || (fence_breaches.new_breaches && !kept && flightmode->has_manual_throttle() && ap.throttle_zero && !failsafe.radio && ((fence.get_breaches() & AC_FENCE_TYPE_ALT_MAX)== 0))){
                arming.disarm(AP_Arming::Method::FENCEBREACH);

            } else {
                // Vortex: with a zero throttle in a manual throttle mode auto_armed is off, and each mode that the fence
                // selects then keeps the motors at idle. In flight that mode must stop the fall. The signs of the ground
                // come before land_complete: with them the motors stay at idle
                if (flightmode->has_manual_throttle() && ap.throttle_zero && !ap.land_complete_maybe && !ground_reading.shows_ground()) {
                    set_auto_armed(true);
                }
                if (landing_continues_in_breach()) {
                    // Vortex: a landing at a wrong place is a smaller danger than a climb with an empty
                    // battery. If the mode is LAND, only its reason changes: the companion cannot stop
                    // the landing then
                    announce_failsafe("Fence", "Continuing Landing");
                    set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);

                } else if (wait_step != AC_Fence_BrakeWait::Step::NOTHING) {
                    fence_wait_step(wait_step);

                // if more than 100m outside the fence just force a land
                } else if (fence.get_breach_distance(breaches) > AC_FENCE_GIVE_UP_DISTANCE) {
                    set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
                } else if (!failsafe_waits_for_landing(AC_LandingFailsafe::Source::FENCE, fence_return_action())) {
                    fence_breach_action();
                }
            }
        }
    }

    if (fence_breaches.new_breaches) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_FENCE, LogErrorCode(fence_breaches.new_breaches));
    }
    fence_breaches.have_updates = false; // fence checking can now be processed again
}

// Vortex: the return that FENCE_ACTION starts, for failsafe_waits_for_landing(). NONE for an action that does not climb
Copter::FailsafeAction Copter::fence_return_action() const
{
    switch (fence.get_action()) {
    case AC_Fence::Action::ALWAYS_LAND:
    case AC_Fence::Action::BRAKE:
        return FailsafeAction::NONE;
    case AC_Fence::Action::SMART_RTL:
        return FailsafeAction::SMARTRTL;
    case AC_Fence::Action::SMART_RTL_OR_LAND:
        return FailsafeAction::SMARTRTL_LAND;
    default:
        return FailsafeAction::RTL;
    }
}

// the action of FENCE_ACTION for a breach in flight. Vortex: it is a function because it can wait for the end of a landing
void Copter::fence_breach_action()
{
    switch (fence.get_action()) {
    case AC_Fence::Action::RTL_AND_LAND:
    default:
        // switch to RTL, if that fails then Land
        if (!set_mode(Mode::Number::RTL, ModeReason::FENCE_BREACHED)) {
            set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
        }
        break;
    case AC_Fence::Action::ALWAYS_LAND:
        // if always land option mode is specified, land
        set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
        break;
    case AC_Fence::Action::SMART_RTL:
        // Try SmartRTL, if that fails, RTL, if that fails Land
        if (!set_mode(Mode::Number::SMART_RTL, ModeReason::FENCE_BREACHED)) {
            if (!set_mode(Mode::Number::RTL, ModeReason::FENCE_BREACHED)) {
                set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
            }
        }
        break;
    case AC_Fence::Action::BRAKE:
        // Try Brake, if that fails Land
        if (!set_mode(Mode::Number::BRAKE, ModeReason::FENCE_BREACHED)) {
            set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
        } else if (fence_wait.start(AP_HAL::millis(), fence_wait_s())) {
#if MODE_BRAKE_ENABLED
            // a time limit of an older BRAKE must not end the wait
            mode_brake.timeout_to_loiter_ms(0);
#endif
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: select a mode, else return in %u s", unsigned(fence_wait_s()));
        }
        break;
    case AC_Fence::Action::SMART_RTL_OR_LAND:
        // Try SmartRTL, if that fails, Land
        if (!set_mode(Mode::Number::SMART_RTL, ModeReason::FENCE_BREACHED)) {
            set_mode(Mode::Number::LAND, ModeReason::FENCE_BREACHED);
        }
        break;
    }
}

// Vortex: as landing_continues_in_failsafe(). A landing on a target that moves obeys the fence until its last part: a false
// target must not lead the vehicle out of the fence
bool Copter::landing_continues_in_breach() const
{
    return !landing_obeys_fence() && landing_continues_in_failsafe();
}

// Vortex: true in a landing on a target that moves, until its last part
bool Copter::landing_obeys_fence() const
{
#if AC_PRECLAND_ENABLED
    return precland_lost.obeys_fence();
#else
    return false;
#endif
}

/*
  Vortex (owner ruling of 2026-12-24): the wait in BRAKE after a fence breach.
  AC_Fence_BrakeWait has the rules. The functions below give it the state of
  the vehicle, and they do its steps. Only the main loop calls them.
 */

// the wait time in seconds, 0 if the rule is off
uint16_t Copter::fence_wait_s() const
{
    return fence.get_action() == AC_Fence::Action::BRAKE ? fence.get_brake_wait_s() : 0;
}

AC_Fence_BrakeWait::Vehicle Copter::fence_wait_vehicle() const
{
    AC_Fence_BrakeWait::Vehicle v;
    switch (flightmode->mode_number()) {
    case Mode::Number::BRAKE:
        v.flight = AC_Fence_BrakeWait::Flight::BRAKE;
        break;
    case Mode::Number::SMART_RTL:
        v.flight = AC_Fence_BrakeWait::Flight::SMART_RTL;
        break;
    case Mode::Number::RTL:
    case Mode::Number::AUTO_RTL:
        v.flight = AC_Fence_BrakeWait::Flight::RTL;
        break;
    case Mode::Number::LAND:
        v.flight = AC_Fence_BrakeWait::Flight::LAND;
        break;
    default:
        v.flight = AC_Fence_BrakeWait::Flight::OTHER;
        break;
    }
    v.fence_reason = get_control_mode_reason() == ModeReason::FENCE_BREACHED;
    v.selected = mode_reason_is_selected(get_control_mode_reason());
    v.flies = motors->armed() && !ap.land_complete;
    v.landing = flightmode->is_landing() && !landing_obeys_fence();
    return v;
}

// Vortex CR-0026: true if an RTL that starts now must go to home and not to a
// rally point, because the fence stopped the vehicle before
bool Copter::fence_stop_returns_home() const
{
    return fence_wait.returns_home(fence_wait_vehicle());
}

// has_failsafed() counts with each BATT_FS_LOW_ACT, also with 0. It is also
// true for a monitor that gives no data: the charge is then not known, and the
// vehicle must not wait for minutes
AC_Fence_BrakeWait::Battery Copter::fence_wait_battery() const
{
    if (!battery.has_failsafed()) {
        return AC_Fence_BrakeWait::Battery::GOOD;
    }
    if (battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY) {
        return AC_Fence_BrakeWait::Battery::LAND;
    }
    return AC_Fence_BrakeWait::Battery::RETURN;
}

// end the wait, start the return, and tell the pilot the time that is left
void Copter::fence_wait_update()
{
    const uint32_t now_ms = AP_HAL::millis();
    const uint16_t wait_s = fence_wait_s();
    fence_wait_step(fence_wait.update(now_ms, fence_wait_vehicle(), fence_wait_battery(), wait_s));

    const uint16_t left_s = fence_wait.reminder(now_ms, wait_s);
    if (left_s != 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: select a mode, return in %u s", unsigned(left_s));
    }
}

void Copter::fence_wait_step(AC_Fence_BrakeWait::Step step)
{
    switch (step) {
    case AC_Fence_BrakeWait::Step::NOTHING:
        return;

    case AC_Fence_BrakeWait::Step::WAIT_ENDED:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: wait ended, stays in Brake, no return");
        return;

    case AC_Fence_BrakeWait::Step::KEEP_MODE:
        // the same mode again changes only its reason: the companion cannot replace the return
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: return continues, no stop");
        fence_set_mode(flightmode->mode_number());
        return;

    case AC_Fence_BrakeWait::Step::SAME_WAY:
        if (fence_set_mode(Mode::Number::SMART_RTL)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: return on the same way (SmartRTL)");
            return;
        }
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: SmartRTL not possible");
        FALLTHROUGH;

    case AC_Fence_BrakeWait::Step::STRAIGHT:
        if (fence_set_mode(Mode::Number::RTL)) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: straight return (RTL)");
            return;
        }
        FALLTHROUGH;

    case AC_Fence_BrakeWait::Step::LAND:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: no return, landing");
        fence_set_mode(Mode::Number::LAND);
        return;
    }
}

// True if the action of a radio, station or battery failsafe must not come now
bool Copter::fence_wait_holds(FailsafeAction action, ModeReason reason)
{
    AC_Fence_BrakeWait::Source source = AC_Fence_BrakeWait::Source::OTHER;
    if (reason == ModeReason::RADIO_FAILSAFE || reason == ModeReason::GCS_FAILSAFE) {
        source = AC_Fence_BrakeWait::Source::LINK;
    } else if (reason == ModeReason::BATTERY_FAILSAFE) {
        source = AC_Fence_BrakeWait::Source::BATTERY;
    }

    AC_Fence_BrakeWait::Action kind = AC_Fence_BrakeWait::Action::OTHER;
    switch (action) {
    case FailsafeAction::RTL:
    case FailsafeAction::SMARTRTL:
    case FailsafeAction::SMARTRTL_LAND:
    case FailsafeAction::AUTO_DO_LAND_START:
        kind = AC_Fence_BrakeWait::Action::RETURN;
        break;
    case FailsafeAction::BRAKE_LAND:
        kind = AC_Fence_BrakeWait::Action::BRAKE;
        break;
    case FailsafeAction::NONE:
    case FailsafeAction::LAND:
    case FailsafeAction::TERMINATE:
        break;
    }

    if (!fence_wait.holds(fence_wait_vehicle(), fence_wait_s(), source, kind)) {
        return false;
    }
    if (source != AC_Fence_BrakeWait::Source::LINK) {
        // fence_wait_update() gives the text of a low battery
        return true;
    }
    const uint16_t left_s = fence_wait.seconds_left(AP_HAL::millis(), fence_wait_s());
    if (left_s != 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: link lost, return in %u s", unsigned(left_s));
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Fence: link lost, the return continues");
    }
    return true;
}

// Set a mode of the return. FENCE_OPTIONS bit 0 stops each mode change in a
// breach. It must not stop the return, else the vehicle stays in BRAKE until
// the battery is empty
bool Copter::fence_set_mode(Mode::Number mode)
{
    fence_wait_sets_mode = true;
    const bool ret = set_mode(mode, ModeReason::FENCE_BREACHED);
    fence_wait_sets_mode = false;
    if (ret) {
        AP_Notify::events.failsafe_mode_change = 1;
    }
    return ret;
}

#endif
