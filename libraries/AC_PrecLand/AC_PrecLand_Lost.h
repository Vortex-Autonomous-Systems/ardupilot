#pragma once

#include <math.h>
#include <stdint.h>
#include <AC_PrecLand/AC_PrecLand_Limit.h>

/*
  Vortex: what a landing on a target that moves (PLND_OPTIONS bit 0) does when
  it has no target: lost, refused, never seen or never stable.

  The place of such a landing can be water or a road without the target. So
  the vehicle goes down only while it uses the target, and each other way to
  the ground is a choice: of the model (PLND_MOV_LOST, PLND_MOV_BATT), or of
  a person.

  - Never seen: the vehicle goes down to the height where the source can see
    the target (PLND_ALT_MAX), and waits there for PLND_LIM_TIME.
  - Lost: it climbs to the height where the landing started, holds, tries
    again, and then returns or lands straight down. The model selects this.
  - A critical battery: PLND_MOV_BATT applies only if this landing used the
    target. If it did not, there is no return: the vehicle lands.
  - The last part of the descent: nothing stops it, and it has no new data. If
    the vehicle does not touch down, the pilot gets a text and must decide.
    A climb or a stop here can lift the vehicle from the deck, or hold it
    beside the ship with no data.

  A failsafe event comes only one time. The class thus uses the present state
  of the battery in each loop. A lost link changes nothing: it is the usual
  reason for a return, and it is then active in the full landing.

  Each phase has an end. The waits count in the full landing. The tries and
  the one return count from the arm to the disarm.

  The class uses only its arguments. Mode::moving_target_run() does its steps.
 */
class AC_PrecLand_Lost
{
public:
    typedef AC_PrecLand_Limit::Refusal Refusal;

    // PLND_MOV_LOST
    enum class Action : uint8_t {
        NOT_SELECTED = 0,   // a target that moves is not permitted
        ONE_TRY = 1,        // climb, hold, one new try, then return
        HOLD = 2,           // climb, hold, then return
        TRIES = 3,          // climb and fly to the predicted place, some new tries, then return
        LAND = 4,           // straight down
        RETURN = 5,         // return at once
    };

    static constexpr float HOLD_S_DEFAULT = 20.0f;
    static constexpr float HOLD_S_MIN = 1.0f;
    static constexpr float HOLD_S_MAX = 900.0f;
    static constexpr uint8_t TRIES_MAX = 5;
    // The longest hold if no critical battery can end it
    static constexpr uint32_t NO_END_MS = 300000;
    // The estimator needs 2 s and the track needs 1 s before the landing can
    // use a target. With a low or a critical battery, a target in view gets
    // this time and no more
    static constexpr uint32_t BATTERY_WAIT_MS = 4000;
    // In the last part the ground is this much lower than at its start, for
    // this time: there is no deck below the vehicle. A deck that goes down by
    // 2 m gives a smaller difference, because the vehicle goes down too
    static constexpr float NO_DECK_M = 2.0f;
    static constexpr uint32_t NO_DECK_MS = 500;

    // the values of the parameters, inside their ranges
    struct Settings {
        Action action;
        uint32_t hold_ms;
        uint8_t tries;          // for TRIES
        bool battery_returns;   // PLND_MOV_BATT 1: a critical battery with a lost target returns. 0: it lands
        uint32_t search_ms;     // the wait for a target that the landing did not see yet (PLND_LIM_TIME)
    };

    static Settings settings(int8_t action, float hold_s, int8_t tries, int8_t battery, float search_s)
    {
        return Settings {
            action > int8_t(Action::NOT_SELECTED) && action <= int8_t(Action::RETURN) ? Action(action) : Action::NOT_SELECTED,
            milliseconds(hold_s, HOLD_S_MIN, HOLD_S_MAX),
            uint8_t(tries < 1 ? 1 : (tries > int8_t(TRIES_MAX) ? TRIES_MAX : tries)),
            battery == 1,
            milliseconds(search_s, AC_PrecLand_Limit::TIME_S_MIN, AC_PrecLand_Limit::TIME_S_MAX),
        };
    }

    // true if a lost target can end with a return
    static bool can_return(const Settings &set)
    {
        return set.action != Action::NOT_SELECTED && (set.action != Action::LAND || set.battery_returns);
    }

    enum class Pad : uint8_t {
        NONE,           // the source has no target
        SEEN,           // it has one, but the landing cannot use it now
        USED,           // AC_PrecLand_Limit permits it
        LAST_PART,      // the last part of the descent
    };

    enum class Battery : uint8_t {
        GOOD,
        LOW,
        CRITICAL,
    };

    struct Input {
        uint32_t now_ms;
        Pad pad;
        Refusal refusal;            // why the landing cannot use the target any more, else NONE
        bool pilot_moves;           // the pilot moves the landing point with the stick
        Battery battery;            // the present state, and not an event
        bool battery_ends;          // a critical level can come, and it has an action
        bool at_search_height;      // the source can see a target from this height
        bool at_climb_height;       // the vehicle is at the height where the landing started
        uint32_t climb_ms;          // the longest time of a climb that starts now
        bool (*return_possible)();  // a return gives a different landing than this one
        // for the last part of the descent
        AC_PrecLand_Limit::Rangefinder rangefinder;
        float rangefinder_m;        // its reading, for GOOD
        float last_part_m;          // the last part starts at this height or lower (PLND_LIM_ALT)
        uint32_t last_part_ms;      // the vehicle must touch down in this time
    };

    enum class Vertical : uint8_t {
        DESCEND,        // the normal descent of a landing
        STAY,
        CLIMB,
    };

    enum class Horizontal : uint8_t {
        HERE,           // over this place on the earth. The stick of the pilot can move it
        PAD,
        PREDICTED,      // the place where the lost target must be now
    };

    struct Step {
        Vertical vertical;
        Horizontal horizontal;
    };

    enum class Phase : uint8_t {
        APPROACH,       // goes down to a target, or to the height where the source can see one
        SEARCH,         // waits for the first target
        CLIMB,
        HOLD,
        TRY,            // goes down to a target that came back
        STRAIGHT,       // lands with no target. Nothing changes it in this landing
        RETURN,         // the mode must change to a return now
    };

    // the vehicle is not armed: the tries and the return count again
    void start_flight() { *this = AC_PrecLand_Lost(); }

    // A landing starts. continues: the vehicle was in a landing already, and
    // a failsafe or a person only changed the mode
    void start_landing(bool continues)
    {
        if (continues) {
            return;
        }
        const uint8_t old_tries = tries_used;
        const bool old_returned = returned;
        *this = AC_PrecLand_Lost();
        tries_used = old_tries;
        returned = old_returned;
    }

    // One time in each loop of a landing on a target that moves
    Step update(const Input &in, const Settings &set)
    {
        const uint32_t step_ms = running ? in.now_ms - last_ms : 0;
        last_ms = in.now_ms;
        running = true;
        step = next_step(in, set, step_ms);
        return step;
    }

    // This landing has no target that moves, or no position. No step stays
    void stop() { running = false; }

    // Straight down in this landing, for a vehicle with no position
    void land_straight()
    {
        phase = Phase::STRAIGHT;
        running = false;
    }

    // A person selected LAND. After a lost target, and in the wait for the
    // first one, the vehicle lands straight down. It also does so if this
    // landing never sees a target. The companion cannot do this
    void person_selects_land()
    {
        person_lands = true;
        if (!last_part && phase != Phase::STRAIGHT && (was_lost || keeps_flying())) {
            finish(false, "LAND selected", nullptr);
        }
    }

    // The fence or a failsafe of the navigation selected LAND: straight down,
    // also with a target. Only the last part continues
    void failsafe_selects_land()
    {
        person_lands = true;
        if (!last_part && running && phase != Phase::STRAIGHT) {
            finish(false, "failsafe", nullptr);
        }
    }

    // The battery stopped a return, and the vehicle lands where it is. This
    // return was the one return of the flight: a lost target starts no other
    void battery_ends_return() { returned = true; }

    // The mode changed to the return, or the vehicle refused it
    void return_started(bool ok)
    {
        if (ok) {
            returned = true;
            running = false;
            return;
        }
        finish(false, "no return", nullptr);
    }

    bool wants_return() const { return running && phase == Phase::RETURN; }

    // true: the vehicle flies and does not land. A failsafe must not see a
    // landing then
    bool keeps_flying() const
    {
        return running && (phase == Phase::SEARCH || phase == Phase::CLIMB || phase == Phase::HOLD || phase == Phase::TRY);
    }

    // true: the vehicle does not go down now. The land detector must not see
    // a landing then, also not in an updraft
    bool stays_up() const { return vertical() != Vertical::DESCEND; }

    // true: the last part did not start yet, and this is no descent straight
    // down. A breach of the fence then has its action
    bool obeys_fence() const { return running && !last_part && phase != Phase::STRAIGHT; }

    // true: a refusal of the target only means that it is not good yet
    bool looks_for_target() const { return phase == Phase::CLIMB || phase == Phase::HOLD; }

    // true: the landing can use a target now. After the last try, and after
    // the cut-off, the vehicle does not go back to it
    bool wants_target(const Settings &set) const { return !looks_for_target() || can_try(set); }

    bool lands_straight() const { return phase == Phase::STRAIGHT; }
    bool in_last_part() const { return running && last_part; }
    bool uses_target() const { return running && step.horizontal == Horizontal::PAD; }
    Vertical vertical() const { return running ? step.vertical : Vertical::DESCEND; }
    Phase get_phase() const { return phase; }
    uint8_t get_tries() const { return tries_used; }

    // The return point is the place of this landing. A return would only
    // start the same landing again. An RTL starts its landing in the radius of
    // a waypoint around the return point, and a landing uses a target in
    // limit_m (PLND_LIM_DIST). An unknown distance gives no return
    static bool same_place(float distance_m, float limit_m, float waypoint_m)
    {
        if (!isfinite(distance_m) || !isfinite(limit_m) || !isfinite(waypoint_m)) {
            return true;
        }
        return distance_m <= MAX(limit_m, waypoint_m);
    }

    // The new text for the pilot, one time: the reason, and what the vehicle does
    bool take_report(const char *&reason, const char *&what)
    {
        if (report_reason == nullptr) {
            return false;
        }
        reason = report_reason;
        what = report_what;
        report_reason = nullptr;
        return true;
    }

private:
    static uint32_t milliseconds(float seconds, float low, float high)
    {
        if (isnan(seconds) || seconds < low) {
            seconds = low;
        }
        return uint32_t((seconds > high ? high : seconds) * 1000.0f);
    }

    Step next_step(const Input &in, const Settings &set, uint32_t step_ms)
    {
        if (in.pad == Pad::LAST_PART) {
            last_part = true;
            watch_last_part(in, step_ms);
            return Step { Vertical::DESCEND, Horizontal::PAD };
        }
        if (phase == Phase::STRAIGHT) {
            return straight();
        }
        if (phase == Phase::RETURN) {
            return Step { Vertical::STAY, Horizontal::HERE };
        }
        if (set.action == Action::NOT_SELECTED || in.refusal == Refusal::NOT_SET_UP) {
            // this model has no landing on a target that moves
            if (in.refusal == Refusal::NOT_SET_UP) {
                return finish(false, AC_PrecLand_Limit::text(in.refusal), nullptr);
            }
            running = false;
            return straight();
        }
        if (in.refusal == Refusal::CUT_OFF) {
            no_try = true;
        }
        if (looks_for_target()) {
            return hold(in, set, step_ms);
        }
        return approach(in, set, step_ms);
    }

    // One text for the pilot if the vehicle does not touch down. The movement
    // does not change
    void watch_last_part(const Input &in, uint32_t step_ms)
    {
        if (watch_reported) {
            return;
        }
        last_part_used_ms += step_ms;
        const bool ground_low = in.rangefinder == AC_PrecLand_Limit::Rangefinder::HIGH ||
                                (in.rangefinder == AC_PrecLand_Limit::Rangefinder::GOOD && isfinite(in.rangefinder_m) &&
                                 in.rangefinder_m > in.last_part_m + NO_DECK_M);
        no_deck_ms = ground_low ? no_deck_ms + step_ms : 0;
        if (no_deck_ms >= NO_DECK_MS) {
            watch_reported = true;
            report("no deck below", "take control");
        } else if (last_part_used_ms >= in.last_part_ms) {
            watch_reported = true;
            report("no touchdown", "take control");
        }
    }

    static Step straight() { return Step { Vertical::DESCEND, Horizontal::HERE }; }

    // APPROACH, SEARCH and TRY
    Step approach(const Input &in, const Settings &set, uint32_t step_ms)
    {
        if (in.pad == Pad::USED) {
            seen = true;
            if (phase == Phase::SEARCH) {
                phase = Phase::APPROACH;
            }
            return Step { Vertical::DESCEND, Horizontal::PAD };
        }
        if (in.pilot_moves) {
            // The pilot selects the place of the landing. This can be an
            // accident, so the pilot gets one text
            if (!stick_reported) {
                stick_reported = true;
                report("stick moved", "landing with no pad");
            }
            return straight();
        }
        if (in.refusal != Refusal::NONE) {
            return lost(in, set, AC_PrecLand_Limit::text(in.refusal));
        }
        if (!seen && (person_lands || (phase == Phase::APPROACH && !in.at_search_height))) {
            return straight();
        }
        if (phase == Phase::APPROACH) {
            phase = Phase::SEARCH;
        }
        // No descent without a target. This is also a short gap of the
        // rangefinder or of the fence. The time never starts again
        search_ms += step_ms;
        if (search_ms >= set.search_ms ||
            (in.battery == Battery::CRITICAL && (in.pad == Pad::NONE || search_ms >= BATTERY_WAIT_MS))) {
            return lost(in, set, seen ? "pad not usable" : "pad not seen");
        }
        return Step { Vertical::STAY, Horizontal::HERE };
    }

    // The landing has no target any more. reason: the text for the pilot
    Step lost(const Input &in, const Settings &set, const char *reason)
    {
        was_lost = true;
        climbed_ms = 0;
        climb_limit_ms = in.climb_ms;
        held_ms = 0;
        low_ms = 0;
        if (in.battery == Battery::CRITICAL) {
            return finish(set.battery_returns && seen, reason, in.return_possible);
        }
        if (set.action == Action::LAND) {
            return finish(false, reason, nullptr);
        }
        if (set.action == Action::RETURN || (set.action != Action::HOLD && tries_used >= largest_tries(set))) {
            return finish(true, reason, in.return_possible);
        }
        if (in.battery == Battery::LOW && !(can_try(set) && in.pad == Pad::SEEN)) {
            return finish(true, reason, in.return_possible);
        }
        phase = in.battery == Battery::LOW ? Phase::HOLD : Phase::CLIMB;
        report(reason, phase == Phase::HOLD ? "short wait" : "climb");
        return Step { phase == Phase::HOLD ? Vertical::STAY : Vertical::CLIMB, place(set) };
    }

    // CLIMB and HOLD
    Step hold(const Input &in, const Settings &set, uint32_t step_ms)
    {
        if (in.battery == Battery::CRITICAL) {
            return finish(set.battery_returns && seen, "battery critical", in.return_possible);
        }
        if (in.pad == Pad::USED && can_try(set)) {
            tries_used++;
            // with a low battery this is the last one
            no_try = in.battery == Battery::LOW;
            phase = Phase::TRY;
            seen = true;
            report("pad is back", "new try");
            return Step { Vertical::DESCEND, Horizontal::PAD };
        }
        if (in.battery == Battery::LOW) {
            low_ms += step_ms;
            if (!can_try(set) || in.pad == Pad::NONE || low_ms >= BATTERY_WAIT_MS) {
                return finish(true, "battery low", in.return_possible);
            }
            phase = Phase::HOLD;
        }
        if (phase == Phase::CLIMB) {
            climbed_ms += step_ms;
            if (!in.at_climb_height && climbed_ms < climb_limit_ms) {
                return Step { Vertical::CLIMB, place(set) };
            }
            phase = Phase::HOLD;
        }
        held_ms += step_ms;
        if (held_ms >= (in.battery_ends ? set.hold_ms : MIN(set.hold_ms, uint32_t(NO_END_MS)))) {
            return finish(true, "pad not back", in.return_possible);
        }
        return Step { Vertical::STAY, place(set) };
    }

    // The end of the function in this landing. returns: if a return is possible
    Step finish(bool returns, const char *reason, bool (*return_possible)())
    {
        if (returns && !returned && return_possible != nullptr && return_possible()) {
            phase = Phase::RETURN;
            report(reason, "return");
            return Step { Vertical::STAY, Horizontal::HERE };
        }
        phase = Phase::STRAIGHT;
        report(reason, "straight down");
        step = straight();
        return step;
    }

    static uint8_t largest_tries(const Settings &set)
    {
        switch (set.action) {
        case Action::ONE_TRY:
            return 1;
        case Action::TRIES:
            return set.tries;
        case Action::NOT_SELECTED:
        case Action::HOLD:
        case Action::LAND:
        case Action::RETURN:
            break;
        }
        return 0;
    }

    bool can_try(const Settings &set) const { return !no_try && tries_used < largest_tries(set); }

    static Horizontal place(const Settings &set)
    {
        return set.action == Action::TRIES ? Horizontal::PREDICTED : Horizontal::HERE;
    }

    void report(const char *reason, const char *what)
    {
        report_reason = reason != nullptr ? reason : "no pad";
        report_what = what;
    }

    Phase phase = Phase::APPROACH;
    Step step { Vertical::DESCEND, Horizontal::HERE };
    bool running = false;       // update() ran in the last loop of the landing
    bool last_part = false;
    bool watch_reported = false; // the pilot knows that there is no touchdown
    bool seen = false;          // this landing used a target
    bool was_lost = false;      // this landing lost a target
    bool person_lands = false;  // a person selected LAND
    bool no_try = false;        // the pilot used the cut-off, or the last try had a low battery
    bool stick_reported = false; // the pilot knows that the stick selects the place
    bool returned = false;      // the one return of this flight started
    uint8_t tries_used = 0;     // in this flight
    uint32_t last_ms = 0;
    uint32_t search_ms = 0;     // in this landing
    uint32_t last_part_used_ms = 0;
    uint32_t no_deck_ms = 0;
    uint32_t climbed_ms = 0;
    uint32_t climb_limit_ms = 0;
    uint32_t held_ms = 0;
    uint32_t low_ms = 0;        // with a low battery and a target in view
    const char *report_reason = nullptr;
    const char *report_what = nullptr;
};
