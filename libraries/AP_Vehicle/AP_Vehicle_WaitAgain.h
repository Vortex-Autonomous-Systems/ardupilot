#pragma once

#include <stdint.h>

/*
  Vortex: the time after a lost position, in which the vehicle waits for a
  person (Copter).

  Two waits have a return at their end: the wait in BRAKE at a fence
  (AC_Fence_BrakeWait), and the wait after a lost companion
  (AP_ExternalControl_LossWait). In each one the EKF failsafe can select
  ALT_HOLD, because the position is lost.

  Owner ruling of 2026-12-25: when the position is good again, the vehicle
  waits again, and then it returns. Each act of a person stops it.

  The vehicle can have moved with the wind, and the first positions can be
  wrong. So the position must be good for GOOD_MS, and the wait has its full
  time again: a person sees the place before the vehicle flies.

  The position can also be lost on the return that follows the wait. Then the
  return starts again after GOOD_MS, with no new wait: the person had the full
  time for a choice, and a second wait uses the battery that the return needs.

  Two more owner rulings of 2026-12-25 have the same start: the EKF failsafe
  selected ALT_HOLD.
  - "Hold 60 s, then land there": ALT_HOLD holds the height, and the vehicle
    moves with the wind. If no position comes in the time FS_EKF_HOLD_S, the
    vehicle lands. This landing continues when the position is good again.
  - "Stop, wait 5 min, then home": a flight that had no wait gets one when the
    position is good again. Then it returns. This class has the time of this wait.
  "Continue the landing": in the last part of a landing that the vehicle flies by
  itself, it goes on to the ground at once, with each value of FS_EKF_HOLD_S.
  The two rules above apply if the vehicle flew by itself. In a mode with a throttle
  stick, a pilot flies if a stick is out of its middle, or if one moved in the
  last PILOT_MS. A pilot who flies has the vehicle also in ALT_HOLD.

  The acts of a person are a mode, and the movement of a stick. A stick that is
  only out of its middle is no act: the throttle stick can be low since the start
  of an automatic flight, and nobody touches it. A stick acts if it moves by more
  than its dead zone since the entry of the mode, or if it was in its middle at
  the entry and leaves it. The rule does not need to know if the mode uses the
  stick.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AP_Vehicle_WaitAgain
{
public:
    static constexpr uint32_t GOOD_MS = 5000;
    // a shorter pulse is no pilot (as AP_ExternalControl_LossWait)
    static constexpr uint32_t STICK_MS = 500;
    // The noise of a receiver, in us or in 0.1 % of the throttle. A dead zone can be 0
    static constexpr int16_t NOISE = 10;
    static constexpr uint8_t NUM_STICKS = 4;
    static constexpr uint8_t THROTTLE = 3;      // the index of the throttle stick
    // a stick that moved in this time has a pilot
    static constexpr uint32_t PILOT_MS = 10000;
    // the time between two texts while the vehicle has no position
    static constexpr uint32_t WARN_MS = 10000;
    // FS_EKF_HOLD_S in seconds
    static constexpr int16_t HEIGHT_S_DEFAULT = 60;
    static constexpr int16_t HEIGHT_S_MIN = 10;
    static constexpr int16_t HEIGHT_S_MAX = 600;
    // the wait of a flight in a build with no fence
    static constexpr uint16_t PLACE_S_DEFAULT = 300;

    struct Stick {
        int16_t value;
        int16_t middle;         // in the unit of the value
        int16_t dead_zone;      // on each side of the middle
    };

    enum class Wait : uint8_t {
        NONE,
        FENCE,
        COMPANION,
        FLIGHT,         // no wait: the vehicle flew by itself
    };

    // what the vehicle does now
    enum class Part : uint8_t {
        HEIGHT,         // ALT_HOLD: it holds only its height
        PLACE,          // BRAKE: the wait of a flight that had no wait
        LANDS,          // LAND, because no position came
    };

    enum class Step : uint8_t {
        NOTHING,
        ENDED,          // a person acted: no return comes. The caller tells it
        START,          // hold the place, and start the wait. Then call stop() or holds_place()
        RETURN,         // start the return. Then call stop()
        WARN,           // tell the time to the landing
        LAND,           // land here. Then call lands()
        LAND_AT_PLACE,  // the position is good in the landing: hold the place
        REMIND,         // tell the time to the return
    };

    struct Input {
        bool flies;             // armed, and not landed
        bool in_hold;           // the vehicle is in the mode of the present part
        bool selected;          // a person or the companion selected the present mode
        bool wait_on;           // the parameter of the wait is not 0
        bool position_good;     // and the EKF failsafe is at its end
        bool sticks_valid;      // the RC link gives the sticks
        Stick sticks[NUM_STICKS];
        uint16_t height_s;      // limit_height_s()
        uint16_t place_s;       // the wait of a flight that had no wait. 0: no return comes
        bool battery_good;      // no battery failsafe came, also none with no action
    };

    // The time from the parameter. 0 is off. A negative value is an error: it
    // must not switch the landing off
    static uint16_t limit_height_s(int16_t parameter)
    {
        if (parameter == 0) {
            return 0;
        }
        if (parameter < 0) {
            return uint16_t(HEIGHT_S_DEFAULT);
        }
        if (parameter < HEIGHT_S_MIN) {
            return uint16_t(HEIGHT_S_MIN);
        }
        if (parameter > HEIGHT_S_MAX) {
            return uint16_t(HEIGHT_S_MAX);
        }
        return uint16_t(parameter);
    }

    // Call it regularly in each mode. throttle_ignored: the throttle stick has
    // no effect in the present mode, so its place says nothing
    void watch(uint32_t now_ms, bool sticks_valid, const Stick (&sticks)[NUM_STICKS], bool throttle_ignored)
    {
        pilot_out = false;
        if (!sticks_valid) {
            have_place = false;
            pilot_moved = false;
            return;
        }
        for (uint8_t i = 0; i < NUM_STICKS; i++) {
            const Stick &stick = sticks[i];
            if (!have_place) {
                place[i] = stick.value;
            }
            if (distance(stick.value, place[i]) > zone_of(stick)) {
                place[i] = stick.value;
                pilot_moved = true;
                pilot_ms = now_ms;
            }
            const bool acts = i != THROTTLE || !throttle_ignored;
            pilot_out = pilot_out || (acts && distance(stick.value, stick.middle) > zone_of(stick));
        }
        have_place = true;
        if (pilot_moved && now_ms - pilot_ms >= PILOT_MS) {
            pilot_moved = false;
        }
    }

    // a pilot flies with the sticks, in a mode that uses them
    bool pilot_flies() const { return pilot_out || pilot_moved; }

    // The EKF failsafe replaced the mode of this wait. returning: it replaced the return that followed the wait
    void start(Wait w, bool returning)
    {
        present = w;
        returns = returning;
        timed = false;
        enter(Part::HEIGHT);
    }
    // The EKF failsafe came. in_landing: in the last part of a landing that the
    // vehicle flies by itself. True: select LAND now, with no hold and no return
    bool continues_landing(bool in_landing)
    {
        if (!in_landing) {
            return false;
        }
        start(Wait::FLIGHT, false);
        lands();
        return true;
    }
    void stop() { present = Wait::NONE; }
    Wait wait() const { return present; }
    Part part() const { return now_in; }

    // the vehicle holds its place, and the wait of the flight starts
    void holds_place(uint32_t now_ms)
    {
        place_ms = now_ms;
        reminders = 0;
        enter(Part::PLACE);
    }

    // the vehicle lands, because no position came
    void lands() { enter(Part::LANDS); }

    // the time in seconds to the landing, and to the return
    uint16_t height_left_s(uint32_t now_ms, uint16_t height_s) const { return left_s(now_ms - lost_ms, height_s); }
    uint16_t place_left_s(uint32_t now_ms, uint16_t place_s) const { return left_s(now_ms - place_ms, place_s); }

    // Call it regularly
    Step update(uint32_t now_ms, const Input &in)
    {
        if (present == Wait::NONE) {
            return Step::NOTHING;
        }
        if (!in.flies) {
            stop();
            return Step::NOTHING;
        }
        if (!in.in_hold) {
            // a failsafe that selected a mode has its own text
            const bool landing = now_in == Part::LANDS;
            stop();
            return in.selected && !landing ? Step::ENDED : Step::NOTHING;
        }
        if (now_in == Part::LANDS) {
            return position_lasts(now_ms, in.position_good) ? Step::LAND_AT_PLACE : Step::NOTHING;
        }
        if (pilot_acts(now_ms, in)) {
            stop();
            return Step::ENDED;
        }
        return now_in == Part::PLACE ? update_place(now_ms, in) : update_height(now_ms, in);
    }

private:
    void enter(Part p)
    {
        now_in = p;
        good = false;
        moves = false;
        have_entry = false;
    }

    // ALT_HOLD
    Step update_height(uint32_t now_ms, const Input &in)
    {
        if (!in.wait_on) {
            // the wait that stopped is off now: the rule of a flight applies
            present = Wait::FLIGHT;
            returns = false;
        }
        if (position_lasts(now_ms, in.position_good)) {
            // the next loss has the full time
            timed = false;
            const bool home = returns && (present != Wait::FLIGHT || in.place_s != 0);
            return home ? Step::RETURN : Step::START;
        }
        if (in.height_s == 0) {
            timed = false;
            return Step::NOTHING;
        }
        if (in.position_good) {
            // some seconds can show that the vehicle must not land
            return Step::NOTHING;
        }
        if (!timed) {
            timed = true;
            lost_ms = now_ms;
            told_ms = now_ms;
            return Step::WARN;
        }
        if (now_ms - lost_ms >= in.height_s * 1000U) {
            return Step::LAND;
        }
        if (now_ms - told_ms >= WARN_MS) {
            told_ms = now_ms;
            return Step::WARN;
        }
        return Step::NOTHING;
    }

    // BRAKE. A lost position gives ALT_HOLD, and then start()
    Step update_place(uint32_t now_ms, const Input &in)
    {
        if (in.place_s == 0) {
            stop();
            return Step::ENDED;
        }
        if (!in.battery_good || now_ms - place_ms >= in.place_s * 1000U) {
            return Step::RETURN;
        }
        // as the wait at a fence: a text at 60 s and at 10 s
        const uint16_t left = place_left_s(now_ms, in.place_s);
        const uint8_t due = left <= 10 && in.place_s > 10 ? 2 : (left <= 60 && in.place_s > 60 ? 1 : 0);
        if (due > reminders) {
            reminders = due;
            return Step::REMIND;
        }
        return Step::NOTHING;
    }

    // True if the position was good for GOOD_MS with no break. If the vehicle
    // cannot use it now, it is true again after GOOD_MS
    bool position_lasts(uint32_t now_ms, bool position_good)
    {
        if (!position_good) {
            good = false;
            return false;
        }
        if (!good) {
            good = true;
            good_ms = now_ms;
        }
        if (now_ms - good_ms < GOOD_MS) {
            return false;
        }
        good = false;
        return true;
    }

    static uint16_t left_s(uint32_t time_ms, uint16_t full_s)
    {
        const uint32_t full_ms = full_s * 1000U;
        return time_ms >= full_ms ? 0 : uint16_t((full_ms - time_ms + 999U) / 1000U);
    }

    // the noise of a receiver is larger than some dead zones
    static int32_t zone_of(const Stick &stick) { return stick.dead_zone > NOISE ? stick.dead_zone : NOISE; }

    bool pilot_acts(uint32_t now_ms, const Input &in)
    {
        if (!in.sticks_valid) {
            moves = false;
            return false;
        }
        bool act = false;
        for (uint8_t i = 0; i < NUM_STICKS; i++) {
            const Stick &stick = in.sticks[i];
            if (!have_entry) {
                entry[i] = stick.value;
            }
            const int32_t zone = zone_of(stick);
            const int32_t moved = distance(stick.value, entry[i]);
            const bool left_middle = distance(entry[i], stick.middle) <= zone && distance(stick.value, stick.middle) > zone;
            act = act || moved > zone || (left_middle && moved > NOISE);
        }
        have_entry = true;
        if (!act) {
            moves = false;
            return false;
        }
        if (!moves) {
            moves = true;
            moves_ms = now_ms;
        }
        return now_ms - moves_ms >= STICK_MS;
    }

    static int32_t distance(int16_t a, int16_t b)
    {
        return a > b ? int32_t(a) - b : int32_t(b) - a;
    }

    Wait present = Wait::NONE;
    Part now_in = Part::HEIGHT;
    bool returns = false;
    bool good = false;
    uint32_t good_ms = 0;
    bool moves = false;
    uint32_t moves_ms = 0;
    bool have_entry = false;
    int16_t entry[NUM_STICKS] {};   // the first valid values since the start
    bool timed = false;             // lost_ms has the start of the time to the landing
    uint32_t lost_ms = 0;
    uint32_t told_ms = 0;
    uint32_t place_ms = 0;          // the start of the wait in BRAKE
    uint8_t reminders = 0;
    // watch()
    bool pilot_out = false;
    bool pilot_moved = false;
    uint32_t pilot_ms = 0;
    bool have_place = false;
    int16_t place[NUM_STICKS] {};
};
