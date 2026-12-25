#pragma once

#include <stdint.h>

/*
  Vortex: the wait after the companion stopped (DDS_LOSS_ACT 0, DDS_LOSS_WAIT
  not 0).

  Owner ruling of 2026-12-24: the vehicle holds and waits for a person. If
  nobody acts in this time, the vehicle returns, as with DDS_LOSS_ACT 1. With a
  low battery there is no wait: the vehicle returns on the straight line at
  once. The time is a setting of each model. It is off by default.

  A companion can start again and again. Its heartbeat gives it the control
  back, but the time continues, also through each new loss. The wait ends when
  the companion has control and the vehicle accepted a setpoint or a command of
  it, or when a person acts.

  The wait belongs to the flight mode, or to the segment item, in which it
  started. A different mode, a fence action, a failsafe with an action and the
  end of the segment thus end it.

  On the ground there is no return. A loss can come before the vehicle finds
  that it flies: the wait also runs there, and only a landing after a flight
  ends it.

  The class uses only its arguments, so that a unit test can prove it. The
  caller has a semaphore for it.
 */
class AP_ExternalControl_LossWait
{
public:
    // DDS_LOSS_WAIT in seconds, as FENCE_BRK_WAIT. A person needs some seconds
    // to read the text and to select a mode: the minimum is 10 s
    static constexpr int16_t WAIT_S_MIN = 10;
    static constexpr int16_t WAIT_S_MAX = 900;

    // a stick must be out of its centre for this time: a short pulse is no pilot
    static constexpr uint32_t STICK_MS = 500;

    // The vehicle must be on the ground for this time. A short error of the
    // detection must not stop the return
    static constexpr uint32_t LANDED_MS = 2000;

    enum class Battery : uint8_t {
        GOOD,
        RETURN,         // a battery failsafe came, also if it has no action
        LAND,           // the battery failsafe demanded a landing
    };

    struct Input {
        bool armed;
        bool same_mode;     // the mode, or the segment item, in which the wait started, and no safety reason selected it
        bool landed;
        bool person;        // the station or the pilot gave a target, a takeoff, a pause or the same mode again
        bool sticks;        // the pilot moves the vehicle with a stick
        bool in_control;    // the companion has control
        bool accepted;      // the vehicle accepted a setpoint or a command of the companion in control
        Battery battery;
    };

    enum class Step : uint8_t {
        NOTHING,
        ENDED,              // no return comes. The caller tells it
        RETURN,             // the time ended: as DDS_LOSS_ACT 1
        BATTERY_RETURN,     // the straight line at once
        BATTERY_LAND,
    };

    // The wait time in seconds from the parameter. 0 is off. A negative value
    // is an error: it must not switch the return off, and the return must not
    // come early
    static uint16_t limit_wait_s(int16_t parameter)
    {
        if (parameter == 0) {
            return 0;
        }
        if (parameter < 0 || parameter > WAIT_S_MAX) {
            return uint16_t(WAIT_S_MAX);
        }
        if (parameter < WAIT_S_MIN) {
            return uint16_t(WAIT_S_MIN);
        }
        return uint16_t(parameter);
    }

    // The vehicle holds. A wait that runs continues with its time.
    // fence: the fence ended the control, and not a loss of the companion
    void start(uint32_t now_ms, bool fence)
    {
        if (waiting) {
            // after one loss only an act of the companion ends the wait
            by_fence = by_fence && fence;
            return;
        }
        waiting = true;
        by_fence = fence;
        start_ms = now_ms;
        flew = false;
        stick = false;
        ground = false;
    }

    void stop()
    {
        waiting = false;
    }

    bool active() const
    {
        return waiting;
    }
    bool fence() const
    {
        return by_fence;
    }

    // Call it regularly while a wait is active
    Step update(uint32_t now_ms, const Input &in, uint16_t wait_s)
    {
        if (!waiting) {
            return Step::NOTHING;
        }
        if (!in.armed || !in.same_mode) {
            waiting = false;
            return Step::NOTHING;
        }
        flew = flew || !in.landed;
        const bool on_ground = lasts(in.landed, ground, ground_ms, now_ms, LANDED_MS);
        const bool pilot = lasts(in.sticks, stick, stick_ms, now_ms, STICK_MS);
        // with the fence on again the companion has control as before
        const bool companion = in.in_control && (in.accepted || by_fence);
        if (wait_s == 0 || in.person || pilot || companion || (on_ground && flew)) {
            waiting = false;
            return flew ? Step::ENDED : Step::NOTHING;
        }
        const bool time_over = now_ms - start_ms >= wait_s * 1000U;
        if (in.landed) {
            if (time_over && !flew) {
                waiting = false;
            }
            return Step::NOTHING;
        }
        if (in.battery != Battery::GOOD) {
            waiting = false;
            return in.battery == Battery::LAND ? Step::BATTERY_LAND : Step::BATTERY_RETURN;
        }
        if (time_over) {
            waiting = false;
            return Step::RETURN;
        }
        return Step::NOTHING;
    }

    // the time in seconds to the return, 0 if there is no wait
    uint16_t seconds_left(uint32_t now_ms, uint16_t wait_s) const
    {
        const uint32_t time_ms = now_ms - start_ms;
        if (!waiting || time_ms >= wait_s * 1000U) {
            return 0;
        }
        return uint16_t((wait_s * 1000U - time_ms + 999U) / 1000U);
    }

    // the time for the text at the start
    uint16_t first_text(uint32_t now_ms, uint16_t wait_s)
    {
        told_s = seconds_left(now_ms, wait_s);
        return told_s;
    }

    // The time for a text: at each full minute before the return, at 10 s, and
    // when a new parameter made the time longer. Else 0
    uint16_t reminder(uint32_t now_ms, uint16_t wait_s)
    {
        const uint16_t left_s = seconds_left(now_ms, wait_s);
        if (left_s == 0) {
            return 0;
        }
        const uint16_t mark_s = left_s <= 10 ? 10 : uint16_t((left_s + 59U) / 60U * 60U);
        if (mark_s >= told_s && left_s <= told_s) {
            return 0;
        }
        told_s = left_s;
        return left_s;
    }

private:
    // true if the state is on for the time with no break
    static bool lasts(bool on, bool &was_on, uint32_t &since_ms, uint32_t now_ms, uint32_t time_ms)
    {
        if (!on) {
            was_on = false;
            return false;
        }
        if (!was_on) {
            was_on = true;
            since_ms = now_ms;
        }
        return now_ms - since_ms >= time_ms;
    }

    bool waiting = false;
    bool by_fence = false;
    bool flew = false;          // the vehicle was in flight in this wait
    uint32_t start_ms = 0;
    uint16_t told_s = 0;        // the time in the last text
    bool stick = false;
    uint32_t stick_ms = 0;
    bool ground = false;
    uint32_t ground_ms = 0;
};
