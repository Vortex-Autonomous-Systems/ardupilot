#include "Copter.h"

/*
  Vortex (owner rulings of 2026-12-25): the EKF failsafe selected ALT_HOLD, and
  no person acts.
  - The vehicle is in the last part of a landing that it flies by itself, or it has
    the first signs of the ground after a descent to land: LAND at once, and not
    ALT_HOLD.
  - No position comes in FS_EKF_HOLD_S: the vehicle lands where it is.
  - The position is good again: the vehicle holds its place in BRAKE, it waits,
    and then it returns. A wait at a fence, or after a lost companion, starts
    again with its own time. If the position is lost on the return after a wait,
    the return starts again with no new wait.
  AP_Vehicle_WaitAgain has the rule. Only the main loop calls these functions.
 */

// The state before the EKF failsafe changes the mode: a wait that runs now, or a flight with no person at the sticks.
// returning: the vehicle is on the return after a wait
AP_Vehicle_WaitAgain::Wait Copter::wait_present(bool &returning) const
{
    returning = false;
#if MODE_BRAKE_ENABLED && AP_FENCE_ENABLED
    const AC_Fence_BrakeWait::Vehicle v = fence_wait_vehicle();
    if (fence_wait.active(v, fence_wait_s())) {
        return AP_Vehicle_WaitAgain::Wait::FENCE;
    }
    if (fence_wait.returns_after_wait(v, fence_wait_s())) {
        returning = true;
        return AP_Vehicle_WaitAgain::Wait::FENCE;
    }
#endif
    if (!motors->armed() || ap.land_complete) {
        return AP_Vehicle_WaitAgain::Wait::NONE;
    }
    const Mode::Number mode = flightmode->mode_number();
    const bool in_return = mode == Mode::Number::SMART_RTL || mode == Mode::Number::RTL;
#if MODE_BRAKE_ENABLED && AP_EXTERNAL_CONTROL_ENABLED
    if (external_control.loss_wait_active()) {
        return AP_Vehicle_WaitAgain::Wait::COMPANION;
    }
    if (in_return && external_control.loss_wait_returns()) {
        returning = true;
        return AP_Vehicle_WaitAgain::Wait::COMPANION;
    }
#endif
    if (throttle_stick_flies(mode) && wait_again.pilot_flies()) {
        return AP_Vehicle_WaitAgain::Wait::NONE;
    }
    // only wait_again_return() gives a return this reason
    returning = in_return && get_control_mode_reason() == ModeReason::EKF_FAILSAFE;
    return AP_Vehicle_WaitAgain::Wait::FLIGHT;
}

// The EKF failsafe selected ALT_HOLD in this state
void Copter::wait_again_note(AP_Vehicle_WaitAgain::Wait wait, bool returning)
{
    if (wait == AP_Vehicle_WaitAgain::Wait::NONE) {
        return;
    }
    wait_again.start(wait, returning);
    if (wait == AP_Vehicle_WaitAgain::Wait::FLIGHT) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No position: holds height, drifts. Take the stick");
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s: no position, the return waits for it", wait_again_name(wait));
    }
}

// The EKF failsafe wants to select ALT_HOLD. In the land part of RTL, SMART_RTL and AUTO the vehicle is above its landing
// place, so the descent continues in LAND with no position and with no pause. Not in this state: the flight to the landing
// place, the descent to RTL_ALT_FINAL_M, a payload place in the air, and a climb or a hold after a lost landing target.
// At the first signs of the ground the landing continues in each mode (AC_LandingFailsafe): a return can come after ALT_HOLD,
// and it climbs
bool Copter::wait_again_continues_landing()
{
    if (!wait_again.continues_landing(failsafe_sees_landing() || landing_failsafe.finishes_landing())) {
        return false;
    }
    if (!set_mode(Mode::Number::LAND, ModeReason::EKF_FAILSAFE)) {
        wait_again.stop();
        return false;
    }
    AP_Notify::events.failsafe_mode_change = 1;
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No position: the landing continues here");
    return true;
}

const char *Copter::wait_again_name(AP_Vehicle_WaitAgain::Wait wait)
{
    switch (wait) {
    case AP_Vehicle_WaitAgain::Wait::FENCE:
        return "Fence";
    case AP_Vehicle_WaitAgain::Wait::COMPANION:
        return "ExtCtrl";
    case AP_Vehicle_WaitAgain::Wait::NONE:
    case AP_Vehicle_WaitAgain::Wait::FLIGHT:
        break;
    }
    return "Nav";
}

// the wait in BRAKE of a flight that had no wait
uint16_t Copter::wait_again_place_s() const
{
#if AP_FENCE_ENABLED
    return fence.get_brake_wait_s();
#else
    return AP_Vehicle_WaitAgain::PLACE_S_DEFAULT;
#endif
}

// called at 10 Hz
void Copter::wait_again_update()
{
    const uint32_t now_ms = AP_HAL::millis();
    AP_Vehicle_WaitAgain::Input in {};
    in.sticks_valid = !failsafe.radio && rc().has_valid_input();
    const RC_Channel *const channels[] = { channel_roll, channel_pitch, channel_yaw };
    for (size_t i = 0; i < ARRAY_SIZE(channels); i++) {
        in.sticks[i] = { channels[i]->get_radio_in(), channels[i]->get_radio_trim(), int16_t(channels[i]->get_dead_zone()) };
    }
    static_assert(ARRAY_SIZE(channels) == AP_Vehicle_WaitAgain::THROTTLE &&
                  ARRAY_SIZE(channels) + 1 == AP_Vehicle_WaitAgain::NUM_STICKS, "one place for the throttle");
    in.sticks[AP_Vehicle_WaitAgain::THROTTLE] = { channel_throttle->get_control_in(), get_throttle_mid(), g.throttle_deadzone.get() };
    wait_again.watch(now_ms, in.sticks_valid, in.sticks, climb_stick.ignored());

    const AP_Vehicle_WaitAgain::Wait wait = wait_again.wait();
    if (wait == AP_Vehicle_WaitAgain::Wait::NONE) {
        return;
    }
    const Mode::Number mode = flightmode->mode_number();
    const bool ekf_reason = get_control_mode_reason() == ModeReason::EKF_FAILSAFE;
    const AP_Vehicle_WaitAgain::Part part = wait_again.part();
    switch (part) {
    case AP_Vehicle_WaitAgain::Part::HEIGHT:
        in.in_hold = mode == Mode::Number::ALT_HOLD && ekf_reason;
        break;
    case AP_Vehicle_WaitAgain::Part::PLACE:
        in.in_hold = mode == Mode::Number::BRAKE && ekf_reason;
        break;
    case AP_Vehicle_WaitAgain::Part::LANDS:
        // a link failsafe can give this landing its own reason
        in.in_hold = mode == Mode::Number::LAND;
        break;
    }
    in.flies = motors->armed() && !ap.land_complete;
    in.selected = mode_reason_is_selected(get_control_mode_reason());
    in.position_good = position_ok();
    in.wait_on = wait == AP_Vehicle_WaitAgain::Wait::FLIGHT;
#if AP_FENCE_ENABLED
    in.wait_on = in.wait_on || (wait == AP_Vehicle_WaitAgain::Wait::FENCE && fence_wait_s() != 0);
#endif
#if AP_EXTERNAL_CONTROL_ENABLED
    in.wait_on = in.wait_on || (wait == AP_Vehicle_WaitAgain::Wait::COMPANION && external_control.loss_wait_on());
#endif
    in.height_s = AP_Vehicle_WaitAgain::limit_height_s(g2.failsafe_ekf_hold_s.get());
    in.place_s = wait_again_place_s();
    in.battery_good = !battery.has_failsafed();

    switch (wait_again.update(now_ms, in)) {
    case AP_Vehicle_WaitAgain::Step::NOTHING:
        return;
    case AP_Vehicle_WaitAgain::Step::ENDED:
        if (wait != AP_Vehicle_WaitAgain::Wait::FLIGHT) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s: wait ended, no return", wait_again_name(wait));
        } else if (part == AP_Vehicle_WaitAgain::Part::PLACE && in.in_hold) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Nav: wait ended, stays in Brake, no return");
        } else if (in.in_hold) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Nav: the pilot flies, no landing and no return");
        }
        return;
    case AP_Vehicle_WaitAgain::Step::WARN:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No position: lands in %u s. Take the stick", unsigned(wait_again.height_left_s(now_ms, in.height_s)));
        return;
    case AP_Vehicle_WaitAgain::Step::REMIND:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Nav: select a mode, return in %u s", unsigned(wait_again.place_left_s(now_ms, in.place_s)));
        return;
    case AP_Vehicle_WaitAgain::Step::LAND:
        set_mode_land_with_pause(ModeReason::EKF_FAILSAFE);
        if (flightmode->mode_number() == Mode::Number::LAND) {
            wait_again.lands();
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No position for %u s: lands here", unsigned(in.height_s));
        }
        return;
    case AP_Vehicle_WaitAgain::Step::LAND_AT_PLACE:
        if (mode_land.use_position()) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Nav: position good, the landing continues");
        }
        return;
    case AP_Vehicle_WaitAgain::Step::RETURN:
        wait_again_return();
        return;
    case AP_Vehicle_WaitAgain::Step::START:
        wait_again_start();
        return;
    }
}

// The start of the return after a wait. The fence and the companion have their own texts
void Copter::wait_again_return()
{
    const AP_Vehicle_WaitAgain::Wait wait = wait_again.wait();
    wait_again.stop();
    switch (wait) {
    case AP_Vehicle_WaitAgain::Wait::NONE:
        return;
    case AP_Vehicle_WaitAgain::Wait::FENCE:
#if AP_FENCE_ENABLED
        fence_wait_step(fence_wait.start_return(fence_wait_vehicle(), fence_wait_battery()));
#endif
        return;
    case AP_Vehicle_WaitAgain::Wait::COMPANION:
#if AP_EXTERNAL_CONTROL_ENABLED
        external_control.start_loss_return_again();
#endif
        return;
    case AP_Vehicle_WaitAgain::Wait::FLIGHT:
        break;
    }
    // A battery failsafe that demanded a landing goes before the return. With a low battery the return is straight
    const bool low = battery.has_failsafed();
    if (!low || battery.get_highest_failsafe_priority() > FAILSAFE_LAND_PRIORITY) {
        if (!low && set_mode(Mode::Number::SMART_RTL, ModeReason::EKF_FAILSAFE)) {
            AP_Notify::events.failsafe_mode_change = 1;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Nav: return on the same way (SmartRTL)");
            return;
        }
        if (set_mode(Mode::Number::RTL, ModeReason::EKF_FAILSAFE)) {
            AP_Notify::events.failsafe_mode_change = 1;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Nav: straight return (RTL)");
            return;
        }
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Nav: no return, landing");
    set_mode_land_with_pause(ModeReason::EKF_FAILSAFE);
}

// The position is good again: BRAKE and a wait with its full time. With a low battery the next run of the wait gives the
// straight return at once. If BRAKE is not possible, the rule tries again
void Copter::wait_again_start()
{
    const AP_Vehicle_WaitAgain::Wait wait = wait_again.wait();
    uint16_t left_s = 0;
    switch (wait) {
    case AP_Vehicle_WaitAgain::Wait::NONE:
        return;
    case AP_Vehicle_WaitAgain::Wait::FENCE:
#if AP_FENCE_ENABLED
        if (!fence_set_mode(Mode::Number::BRAKE)) {
            return;
        }
        wait_again.stop();
        if (fence_wait.start(AP_HAL::millis(), fence_wait_s()) &&
            fence_wait_battery() == AC_Fence_BrakeWait::Battery::GOOD) {
            left_s = fence_wait_s();
        }
#endif
        break;
    case AP_Vehicle_WaitAgain::Wait::COMPANION:
#if AP_EXTERNAL_CONTROL_ENABLED
        if (!set_mode(Mode::Number::BRAKE, ModeReason::FAILSAFE)) {
            return;
        }
        wait_again.stop();
        left_s = external_control.start_loss_wait_again();
#endif
        break;
    case AP_Vehicle_WaitAgain::Wait::FLIGHT:
        if (!set_mode(Mode::Number::BRAKE, ModeReason::EKF_FAILSAFE)) {
            return;
        }
        AP_Notify::events.failsafe_mode_change = 1;
        if (wait_again_place_s() == 0) {
            wait_again.stop();
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Nav: position good, Brake. Select a mode");
            break;
        }
        wait_again.holds_place(AP_HAL::millis());
        left_s = battery.has_failsafed() ? 0 : wait_again_place_s();
        break;
    }
#if MODE_BRAKE_ENABLED
    // a time limit of an older BRAKE must not end the wait
    mode_brake.timeout_to_loiter_ms(0);
#endif
    if (left_s != 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s: position good, home in %u s, select mode", wait_again_name(wait), unsigned(left_s));
    }
}
