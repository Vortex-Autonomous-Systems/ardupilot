#pragma once

#include <stdint.h>

/*
  Vortex: the rules for the wait in BRAKE after a fence breach (Copter,
  FENCE_ACTION 4, FENCE_BRK_WAIT not 0).

  Owner ruling of 2026-12-24: BRAKE is a wait for the choice of the pilot. If
  the pilot does nothing, the vehicle returns: on the same way (SmartRTL), else
  on the straight line (RTL), else LAND. With a low battery there is no wait:
  the vehicle returns on the straight line at once. The rule for a low battery
  has the priority: it also applies if FENCE_BRK_WAIT is 0, because nobody
  ends a BRAKE that has no wait.

  A second ruling of the same day (CR-0026): after a stop at the fence, each RTL
  that the autopilot starts goes to home, and not to a rally point. returns_home()
  has this rule.

  This class keeps two states: the wait and the stop. The mode and the mode
  reason tell the rest: a wait is BRAKE with the fence reason, and a return is
  RTL, SMART_RTL, AUTO_RTL or LAND with the fence reason. Each other source of a
  mode writes its own reason, also if it selects the same mode again. Thus the
  wait and the return end by themselves. The stop stays longer: a failsafe that
  changes the mode does not end it.

  It also keeps a late breach: the fence action needs a position, and the
  position is not good yet. due_breaches() has this rule.

  The class uses only its arguments, so that a unit test can prove it. Use it
  in the main loop only: it has no semaphore.
 */
class AC_Fence_BrakeWait
{
public:
    // FENCE_BRK_WAIT in seconds. A pilot needs some seconds to read the text
    // and to select a mode: the minimum is 10 s
    // The value depends on the model and its use, so the default of the
    // parameter is "not set". The vehicle does not arm with it. If it comes in
    // flight, the wait is WAIT_S_NOT_SET
    static constexpr int16_t PARAMETER_DEFAULT = -1;
    static constexpr int16_t WAIT_S_NOT_SET = 300;
    static constexpr int16_t WAIT_S_MIN = 10;
    static constexpr int16_t WAIT_S_MAX = 900;

    // The longest delay of a fence action that needs a position. When the GPS
    // comes back, the location is there at once. The EKF failsafe ends after 10
    // good checks at 10 Hz, about 1 s later
    static constexpr uint16_t POSITION_WAIT_MS = 2000;

    // the present mode
    enum class Flight : uint8_t {
        OTHER,
        BRAKE,
        SMART_RTL,      // a return on the same way
        RTL,            // a return on the straight line, also AUTO_RTL
        LAND,
    };

    struct Vehicle {
        Flight flight;
        bool fence_reason;      // the fence action selected the present mode
        bool selected;          // a person or the companion selected the present mode
        bool flies;             // armed, and not landed
        bool landing;           // the mode does its landing part
    };

    enum class Battery : uint8_t {
        GOOD,
        RETURN,         // a low or critical level came, or the monitor gives no data
        LAND,           // the battery failsafe demanded a landing
    };

    // the failsafe that asks for an action
    enum class Source : uint8_t {
        OTHER,
        LINK,           // the RC link or the station
        BATTERY,
    };

    // the action that is configured for that failsafe
    enum class Action : uint8_t {
        OTHER,
        RETURN,
        BRAKE,
    };

    // what the vehicle does now
    enum class Step : uint8_t {
        NOTHING,        // no step of this rule
        WAIT_ENDED,     // the vehicle stays in BRAKE, and no return comes
        KEEP_MODE,      // the present return continues, with the fence reason
        SAME_WAY,       // SmartRTL, else RTL, else LAND
        STRAIGHT,       // RTL, else LAND
        LAND,
    };

    // the wait time in seconds from the parameter. A negative value says "not
    // set": it must not switch the return off
    static uint16_t limit_wait_s(int16_t parameter)
    {
        if (parameter == 0) {
            return 0;
        }
        if (parameter < 0) {
            return uint16_t(WAIT_S_NOT_SET);
        }
        if (parameter < WAIT_S_MIN) {
            return uint16_t(WAIT_S_MIN);
        }
        if (parameter > WAIT_S_MAX) {
            return uint16_t(WAIT_S_MAX);
        }
        return uint16_t(parameter);
    }

    // In each function wait_s is the wait time, or 0 if the rule is off

    // The fence action selected BRAKE: this is the stop, also if the rule of
    // the wait is off. Returns true if a wait starts. A new breach in the wait
    // does not start the time again
    bool start(uint32_t now_ms, uint16_t wait_s)
    {
        stopped = true;
        if (wait_s == 0 || waiting) {
            return false;
        }
        waiting = true;
        start_ms = now_ms;
        reminders = 0;
        return true;
    }

    // Call it regularly, and before breach(). It ends the wait and the state
    // after a stop, and it gives the start of the return
    Step update(uint32_t now_ms, const Vehicle &v, Battery battery, uint16_t wait_s)
    {
        stopped = returns_home(v);
        after_wait = after_wait && returns(v, wait_s);
        if (!waiting) {
            if (battery != Battery::GOOD && returns(v, wait_s) && v.flight == Flight::SMART_RTL && !v.landing) {
                // the battery is low on the way back
                return low_battery(v, battery);
            }
            return Step::NOTHING;
        }
        if (!waits(v, wait_s)) {
            waiting = false;
            return (v.flies && v.flight == Flight::BRAKE) ? Step::WAIT_ENDED : Step::NOTHING;
        }
        if (battery != Battery::GOOD) {
            waiting = false;
            return start_return(v, battery);
        }
        if (now_ms - start_ms >= wait_s * 1000U) {
            waiting = false;
            return start_return(v, battery);
        }
        return Step::NOTHING;
    }

    // The start of the return that follows a wait. The vehicle also calls it
    // when a lost position stopped this return and the position is good again
    Step start_return(const Vehicle &v, Battery battery)
    {
        after_wait = true;
        return battery != Battery::GOOD ? low_battery(v, battery) : Step::SAME_WAY;
    }

    // True on the return that follows a wait, also in its landing part. False
    // for a return with no wait before it, and in LAND
    bool returns_after_wait(const Vehicle &v, uint16_t wait_s) const
    {
        return after_wait && returns(v, wait_s) && v.flight != Flight::LAND;
    }

    // A new breach, in flight. NOTHING: the fence action comes, and then
    // start() if it is BRAKE. brake_action: FENCE_ACTION is BRAKE, with each
    // value of FENCE_BRK_WAIT.
    // kept: the breach came in the manual recovery time, and its action comes
    // at the end of this time. If the autopilot selected a return or a landing
    // in this time (a failsafe), it continues, with each FENCE_ACTION
    Step breach(const Vehicle &v, Battery battery, uint16_t wait_s, bool brake_action, bool kept = false) const
    {
        if (returns(v, wait_s)) {
            return Step::KEEP_MODE;
        }
        if (brake_action && battery != Battery::GOOD) {
            return low_battery(v, battery);
        }
        if (kept && v.flies && !v.selected && goes_down(v)) {
            return Step::KEEP_MODE;
        }
        return Step::NOTHING;
    }

    // True if the action of a different failsafe must not come, because the
    // vehicle waits, or it is on its return. A lost link does not make the
    // wait shorter. A hold (BRAKE) has no effect in the wait, and it must not
    // stop the return
    bool holds(const Vehicle &v, uint16_t wait_s, Source source, Action action) const
    {
        if (!waits(v, wait_s) && !returns(v, wait_s)) {
            return false;
        }
        switch (source) {
        case Source::LINK:
            return action == Action::RETURN || action == Action::BRAKE;
        case Source::BATTERY:
            return action == Action::BRAKE;
        case Source::OTHER:
            break;
        }
        return false;
    }

    // The target of an RTL that starts now. True: home. False: the rule of
    // ArduPilot, which can select a rally point. The state after a stop ends
    // when a person or the companion selects a mode, at the landing and at the
    // disarm. A mode that the autopilot selects does not end it
    bool returns_home(const Vehicle &v) const
    {
        return stopped && v.flies && !v.selected;
    }

    // The breaches whose fence action comes now. The action waits while it
    // needs a position (BRAKE, or RTL with a low battery) and the position is
    // not good. Call it one time in each check of the fence.
    // step: from breach(). brake: the action is BRAKE. fresh: the new
    // breaches. active: the breaches that the fence has now. A new breach that
    // is not active has an unknown altitude: its action comes at once
    uint8_t due_breaches(uint32_t now_ms, const Vehicle &v, Step step, bool brake, bool position_ok,
                         uint8_t fresh, uint8_t active)
    {
        if (late == 0) {
            late_start_ms = now_ms;
        }
        late = (late & active) | fresh;
        const bool needed = step == Step::STRAIGHT || (step == Step::NOTHING && brake && v.flight != Flight::BRAKE);
        if (v.flies && needed && !position_ok && (fresh & ~active) == 0 && now_ms - late_start_ms < POSITION_WAIT_MS) {
            return 0;
        }
        const uint8_t due = v.flies ? late : fresh;
        late = 0;
        return due;
    }

    // A person selected a mode: the late action does not come
    void forget_late() { late = 0; }

    // the time in seconds to the return, 0 if the vehicle does not wait
    uint16_t seconds_left(uint32_t now_ms, uint16_t wait_s) const
    {
        const uint32_t time_ms = now_ms - start_ms;
        if (!waiting || time_ms >= wait_s * 1000U) {
            return 0;
        }
        return uint16_t((wait_s * 1000U - time_ms + 999U) / 1000U);
    }

    // The text before the return: 60 at 60 s, 10 at 10 s, else 0. Each comes
    // one time. A time that is not longer than the start of the wait has none
    uint16_t reminder(uint32_t now_ms, uint16_t wait_s)
    {
        const uint16_t left_s = seconds_left(now_ms, wait_s);
        if (left_s == 0) {
            return 0;
        }
        if (left_s <= 10 && wait_s > 10 && reminders < 2) {
            reminders = 2;
            return 10;
        }
        if (left_s <= 60 && wait_s > 60 && reminders < 1) {
            reminders = 1;
            return 60;
        }
        return 0;
    }

    // true if a wait runs now
    bool active(const Vehicle &v, uint16_t wait_s) const { return waits(v, wait_s); }

private:
    // the vehicle waits for the choice of the pilot
    bool waits(const Vehicle &v, uint16_t wait_s) const
    {
        return waiting && wait_s != 0 && v.flies && v.fence_reason && v.flight == Flight::BRAKE;
    }

    // the vehicle is on the return of this rule
    static bool returns(const Vehicle &v, uint16_t wait_s)
    {
        return wait_s != 0 && v.flies && v.fence_reason && goes_down(v);
    }

    // a return or a landing: each one ends on the ground
    static bool goes_down(const Vehicle &v)
    {
        return v.flight == Flight::SMART_RTL || v.flight == Flight::RTL || v.flight == Flight::LAND;
    }

    // no wait and no stop: there is energy for the straight line only
    static Step low_battery(const Vehicle &v, Battery battery)
    {
        if (v.landing) {
            return Step::LAND;
        }
        if (v.flight == Flight::RTL) {
            return Step::KEEP_MODE;
        }
        return battery == Battery::LAND ? Step::LAND : Step::STRAIGHT;
    }

    bool waiting = false;
    bool after_wait = false;    // the present return follows a wait
    bool stopped = false;       // the fence stopped the vehicle, and no choice came after it
    uint8_t reminders = 0;      // how many reminders came
    uint32_t start_ms = 0;
    uint8_t late = 0;           // the breaches whose action waits for the position
    uint32_t late_start_ms = 0;
};
