#pragma once

#include <AP_Math/AP_Math.h>
#include "AC_Avoid_ReturnView.h"

/*
  Vortex: the decisions of the Return around obstacles (Copter, RTL_OBS_ENABLE 1).

  Owner rulings of 2026-12-24:
  - At an obstacle the vehicle waits a short time, flies 5 m back on its own
    track, climbs, and tries again. A way of the companion around the obstacle
    ends the wait.
  - Only a critical battery ends the tries: the vehicle lands there. A low
    battery changes nothing. This is for a vehicle that an obstacle holds. A
    Return that starts with a critical battery flies home.
  - The pilot can select "straight home, no avoidance" at each time.
  - With no data, or with data that is not plausible, the vehicle flies
    straight home. From a stop it climbs first. If the height for this climb is
    less than one step, it stays in the wait: the obstacle can still be there.

  - Data that comes back in the flight home stops the vehicle at once if it
    shows an obstacle in the way: two good messages, as with no gap. Only
    "the way is free" needs GOOD_MS.
  - After a climb the vehicle flies over the obstacle only with AVOID_MARGIN
    above the last height at which it saw it. If the ceiling does not permit
    this height, the wait goes on.

  A climb, and a leg around the obstacle, start only when the vehicle stands:
  an obstacle can be in front of it, and the start of a movement in the brake
  makes the way to the stop longer.

  If the battery cannot end the tries, a time limit of 5 minutes does it. Thus
  each state has an end.

  The mode stays RTL, and its reason does not change. The class uses only its
  arguments, so that a unit test can prove each step.
 */
class AC_Avoid_Return
{
public:
    static constexpr uint32_t FREE_MS = 2000;       // a free way ends the wait after this time
    static constexpr uint32_t GOOD_MS = 3000;       // data that comes back is good for this time
    static constexpr uint32_t NO_CLIMB_MS = 30000;  // the time between two tries at the ceiling
    static constexpr uint32_t NO_END_MS = 300000;   // the time limit if the battery cannot end the tries
    static constexpr uint32_t REMIND_MS = 60000;    // the text of the wait comes again after this time
    static constexpr float STEP_MIN_M = 1.0f;       // the smallest climb of one try
    static constexpr float HEIGHT_ERROR_M = 1.0f;   // the error of the height after some climbs, or in a hold
    static constexpr float HEIGHT_NEAR_M = 0.3f;    // so much less than the height above an obstacle is no new climb
    static constexpr uint32_t LAND_AGAIN_MS = 1000; // the vehicle asks for the landing again after this time

    // The time limit of a movement: two times the time at its speed, and 10 s for the start, the end and wind
    static uint32_t travel_ms(float distance_m, float speed_ms)
    {
        return 10000U + uint32_t(2000.0f * MAX(distance_m, 0.0f) / MAX(speed_ms, 0.1f));
    }

    // The time to turn the sensor to the way: a half turn, and 5 s for the start, the end and the data
    static uint32_t look_ms(float yaw_rate_rads)
    {
        return 5000U + uint32_t(1000.0f * float(M_PI) / MAX(yaw_rate_rads, 0.05f));
    }

    // The vehicle stands. The speed is the demand of the position controller. It goes to 0 at each brake, also in wind
    static bool stands(float demanded_speed_ms) { return demanded_speed_ms < 0.1f; }

    // Nearer to the return point there is no check: no obstacle stops the landing at home
    static float home_m(float margin_m, float radius_m) { return MAX(margin_m + radius_m, 5.0f); }

    // the numbers are a part of VX_RETURN: do not change them
    enum class State : uint8_t {
        OFF = 0,
        CLEAR = 1,          // flies home, the way is free
        LOOK = 2,           // holds, and turns the sensor to the next leg
        WAIT = 3,           // holds before an obstacle
        DETOUR = 4,         // flies the way of the companion
        BACK = 5,           // flies back on its own track
        CLIMB = 6,          // climbs for the next try
        RISE = 7,           // climbs to the ceiling, then flies straight home
        STRAIGHT = 8,       // flies straight home, because there is no good data
        SWITCHED_OFF = 9,   // flies straight home: a person selected it
        HOME = 10,          // near the return point: no check
        LANDS = 11,         // the battery is critical: lands here
    };

    // why the vehicle is in its state. The numbers are a part of VX_RETURN
    enum class Cause : uint8_t {
        NONE = 0,
        OBSTACLE = 1,
        NO_DATA = 2,
        NOT_KNOWN = 3,      // the data does not have the direction of the way
        NOT_PLAUSIBLE = 4,  // the same distances after a movement that must change them
        SWITCH = 5,
        TIME = 6,           // the time limit
        BATTERY = 7,
    };

    // what the vehicle starts now
    enum class Action : uint8_t {
        NONE,
        HOLD,
        FLY_HOME,
        FLY_LEG,
        FLY_BACK,
        CLIMB_STEP,
        CLIMB_ALL,
        LAND,
    };

    // where the present state wants to fly
    enum class Goal : uint8_t {
        HOME,
        LEG,
        BACK,
    };

    struct Input {
        bool avoid;                         // the function is on, and no person selected "straight home"
        bool data_good;
        bool data_plausible;
        uint32_t messages;                  // the count of the data messages
        AC_Avoid_ReturnView::Way way;       // the way to goal()
        bool arrived;                       // the last movement is at its end
        bool stands;                        // stands(): the brake is at its end
        bool near_home;
        uint8_t path_points;                // the points of a way with correct checks, 0 for none
        float path_m;                       // the length of this way
        float speed_ms;                     // the horizontal speed that the range of the data permits
        uint32_t look_ms;                   // look_ms()
        bool can_go_back;
        float back_m;                       // RTL_OBS_BACK
        float back_speed_ms;                // AVOID_BACKUP_SPD
        float up_m;                         // the height of the vehicle above the origin
        float room_m;                       // the height to the ceiling
        float step_m;                       // RTL_OBS_STEP
        float climb_min_m;                  // AVOID_MARGIN: less room than this is no climb
        float climb_speed_ms;               // WP_SPD_UP
        bool battery_critical;
        bool battery_ends;                  // a critical level can come, and it has an action
        uint32_t wait_ms;                   // the wait before a climb
    };

    void start(uint32_t now_ms)
    {
        *this = AC_Avoid_Return();
        last_ms = now_ms;
        bad_ms = now_ms;
        enter(State::LOOK, Cause::NONE, now_ms);
    }
    void stop() { state = State::OFF; }

    bool active() const { return state != State::OFF; }
    State get_state() const { return state; }
    Cause get_cause() const { return cause; }
    uint8_t get_tries() const { return tries; }
    uint8_t get_leg() const { return leg; }
    uint32_t get_state_ms() const { return state_ms; }
    // the height of the climb that starts now
    float get_climb_m() const { return climb_m; }
    bool has_time_limit() const { return time_limit; }
    // true while a way of the companion can end the wait. The vehicle needs its own data to look at the way
    bool takes_way() const { return state == State::WAIT && (cause == Cause::OBSTACLE || cause == Cause::NOT_KNOWN); }

    // true while the vehicle flies to the return point as with no obstacle function
    bool flies_home() const
    {
        return state == State::OFF || state == State::CLEAR || state == State::STRAIGHT ||
               state == State::SWITCHED_OFF || state == State::HOME;
    }
    // true from the stop at an obstacle until the vehicle flies home again. A look for a direction with no data, also the
    // one at the start, is no stop at an obstacle
    bool held() const { return stopped && !flies_home(); }
    // The action of the battery failsafe. A stop at an obstacle has its own
    // rules (owner ruling): a low battery changes nothing, and a critical
    // battery lands the vehicle there. Thus they go before the parameters
    enum class Battery : uint8_t {
        PARAMETER,      // the action of the parameter
        NONE,
        LAND,
    };
    Battery battery_action(bool critical) const
    {
        if (!held()) {
            return Battery::PARAMETER;
        }
        return critical ? Battery::LAND : Battery::NONE;
    }
    // true while the vehicle brakes, or holds its place. A movement that starts can have the brake first
    // LANDS: until the mode changes, the vehicle must not fly to its last target
    bool holds() const
    {
        return state == State::LOOK || state == State::WAIT || state == State::LANDS || next != Action::NONE;
    }
    // True while the range of the data limits the speed. After a gap the vehicle must be able to stop in this range, so
    // the limit stays in the flight with no check for GOOD_MS after the last data of the way
    bool limits_speed() const
    {
        return state == State::CLEAR || state == State::DETOUR || state == State::BACK ||
               (state == State::STRAIGHT && !given_up && way_seen && last_ms - way_ms < GOOD_MS);
    }

    Goal goal() const
    {
        if (state == State::BACK) {
            return Goal::BACK;
        }
        return to_leg && (state == State::LOOK || state == State::DETOUR) ? Goal::LEG : Goal::HOME;
    }

    // Call it in each loop of the return leg
    Action update(uint32_t now_ms, const Input &in)
    {
        const uint32_t step_ms = MIN(now_ms - last_ms, uint32_t(1000));
        last_ms = now_ms;

        if (state == State::OFF || state == State::HOME) {
            return Action::NONE;
        }
        if (state == State::LANDS) {
            // the mode did not change: ask again
            if (now_ms - move_ms < LAND_AGAIN_MS) {
                return Action::NONE;
            }
            move_ms = now_ms;
            return Action::LAND;
        }
        note(now_ms, in);

        if (in.near_home && (flies_home() || (state == State::LOOK && !stopped))) {
            // no obstacle stops the landing at home
            return fly_home(State::HOME, Cause::NONE, now_ms);
        }
        if (!in.avoid) {
            if (state == State::SWITCHED_OFF) {
                return Action::NONE;
            }
            return fly_home(State::SWITCHED_OFF, Cause::SWITCH, now_ms);
        }
        if (state == State::SWITCHED_OFF) {
            // on again: the same rule as for data that comes back
            bad_ms = now_ms;
            enter(State::STRAIGHT, Cause::SWITCH, now_ms);
        }

        if (!flies_home()) {
            if (in.battery_critical && held()) {
                enter(State::LANDS, Cause::BATTERY, now_ms);
                return Action::LAND;
            }
            time_limit = !in.battery_ends;
            if (time_limit && state != State::RISE) {
                no_end_ms += step_ms;
                if (no_end_ms >= NO_END_MS) {
                    given_up = true;
                    return leave(Cause::TIME, in, now_ms);
                }
            }
        }

        if (state != State::RISE && state != State::STRAIGHT) {
            if (!in.data_good) {
                return leave(Cause::NO_DATA, in, now_ms);
            }
            if (!in.data_plausible) {
                return leave(Cause::NOT_PLAUSIBLE, in, now_ms);
            }
        }

        if (next != Action::NONE) {
            // the time of the movement starts at its start
            move_ms = now_ms;
            if (in.stands) {
                const Action action = next;
                next = Action::NONE;
                return action;
            }
        }

        switch (state) {
        case State::CLEAR:
            if (blocked >= 2) {
                return wait(now_ms);
            }
            if (not_known >= 2) {
                if (in.battery_critical) {
                    // no time for a stop to look
                    return leave(Cause::NOT_KNOWN, in, now_ms);
                }
                enter(State::LOOK, Cause::NONE, now_ms);
                return Action::HOLD;
            }
            break;

        case State::LOOK:
            if (to_leg && in.path_points == 0) {
                // the way is not permitted any more
                return wait(now_ms);
            }
            if (in.way == Way::FREE) {
                if (!to_leg) {
                    return fly_home(State::CLEAR, Cause::NONE, now_ms);
                }
                enter(State::DETOUR, Cause::OBSTACLE, now_ms);
                return stand_first(Action::FLY_LEG, in);
            }
            if (blocked >= 2) {
                return wait(now_ms);
            }
            if (now_ms - state_ms >= in.look_ms) {
                return to_leg ? wait(now_ms) : leave(Cause::NOT_KNOWN, in, now_ms);
            }
            break;

        case State::WAIT:
            if (cause != Cause::OBSTACLE && data_is_back(now_ms)) {
                // the wait starts again, with its normal rules
                cause = Cause::OBSTACLE;
                try_ms = now_ms;
                text_ms = now_ms;
            }
            low = false;
            if (in.way == Way::FREE && now_ms - not_free_ms >= FREE_MS) {
                const float over_m = climbed ? top_m + in.climb_min_m - in.up_m : 0.0f;
                if (over_m <= HEIGHT_NEAR_M) {
                    return fly_home(State::CLEAR, Cause::NONE, now_ms);
                }
                if (in.room_m >= over_m - HEIGHT_NEAR_M) {
                    return climb_over(MIN(over_m, in.room_m), in, now_ms);
                }
                // the ceiling is too low to fly over the obstacle with the margin
                low = true;
            }
            if (in.path_points > 0 && takes_way()) {
                leg = 0;
                to_leg = true;
                detour_ms = now_ms;
                // each leg has a stop, a turn and a look
                detour_limit_ms = travel_ms(in.path_m, in.speed_ms) + in.path_points * (10000U + in.look_ms);
                enter(State::LOOK, Cause::OBSTACLE, now_ms);
                return Action::HOLD;
            }
            if (in.way == Way::NOT_KNOWN && now_ms - known_ms >= in.look_ms) {
                return leave(Cause::NOT_KNOWN, in, now_ms);
            }
            if (cause != Cause::OBSTACLE) {
                // no try to fly back or to climb before the data is good for its full time
                break;
            }
            return next_try(in, now_ms);

        case State::DETOUR:
            if (blocked >= 2 || now_ms - detour_ms >= detour_limit_ms) {
                return wait(now_ms);
            }
            if (in.arrived) {
                leg++;
                to_leg = leg < in.path_points;
                went_back = false;
                enter(State::LOOK, Cause::OBSTACLE, now_ms);
                return Action::HOLD;
            }
            if (not_known >= 2) {
                enter(State::LOOK, Cause::OBSTACLE, now_ms);
                return Action::HOLD;
            }
            break;

        case State::BACK:
            if (in.arrived || blocked >= 2 || now_ms - move_ms >= back_ms) {
                went_back = true;
                if (in.room_m < in.climb_min_m) {
                    // the ceiling came lower in the flight back: no climb
                    enter(State::WAIT, Cause::OBSTACLE, now_ms);
                    try_ms = now_ms;
                    return Action::HOLD;
                }
                return climb(State::CLIMB, Cause::OBSTACLE, in, now_ms);
            }
            break;

        case State::CLIMB:
            if (in.arrived || ceiling_is_lower(in) || now_ms - move_ms >= climb_ms) {
                enter(State::WAIT, Cause::OBSTACLE, now_ms);
                try_ms = now_ms;
                return Action::HOLD;
            }
            break;

        case State::RISE:
            if (ceiling_is_lower(in) && !given_up && in.up_m - from_m < blind_climb_m(in)) {
                // this height does not show that the way is free
                return wait_blind(cause, now_ms);
            }
            if (in.arrived || ceiling_is_lower(in) || now_ms - move_ms >= climb_ms) {
                return fly_home(State::STRAIGHT, cause, now_ms);
            }
            if (data_is_back(now_ms)) {
                enter(State::WAIT, Cause::OBSTACLE, now_ms);
                try_ms = now_ms;
                return Action::HOLD;
            }
            break;

        case State::STRAIGHT:
            if (!given_up && blocked >= 2) {
                // good data shows an obstacle: no time to wait for more of it
                return wait(now_ms);
            }
            if (data_is_back(now_ms) && in.way != Way::BLOCKED) {
                enter(State::CLEAR, Cause::NONE, now_ms);
            }
            break;

        case State::OFF:
        case State::SWITCHED_OFF:
        case State::HOME:
        case State::LANDS:
            break;
        }
        return Action::NONE;
    }

    // The text for a new state, or for a new cause of the wait, nullptr for none. before: the old state.
    // to_leg: the old state had a point of the companion as its goal
    const char *text(State before, bool was_to_leg) const
    {
        switch (state) {
        case State::WAIT:
            if (cause != Cause::OBSTACLE) {
                return wait_text();
            }
            if (before == State::RISE || before == State::WAIT) {
                return "obstacle data is back, wait";
            }
            if (was_to_leg) {
                return "way around is not free, wait";
            }
            return before == State::CLIMB ? nullptr : wait_text();
        case State::DETOUR:
            return leg == 0 ? "way around the obstacle" : nullptr;
        case State::CLIMB:
            return over ? "way is free, climb above the obstacle" : "no way, climb and try again";
        case State::RISE:
        case State::STRAIGHT:
            if (before == State::RISE) {
                // the text came at the start of the climb
                return nullptr;
            }
            switch (cause) {
            case Cause::NO_DATA:
                return "no obstacle data, straight home";
            case Cause::NOT_KNOWN:
                return "no data of the way, straight home";
            case Cause::NOT_PLAUSIBLE:
                return "wrong obstacle data, straight home";
            case Cause::TIME:
                return "wait ended, straight home";
            case Cause::NONE:
            case Cause::OBSTACLE:
            case Cause::SWITCH:
            case Cause::BATTERY:
                break;
            }
            return nullptr;
        case State::CLEAR:
            if (before == State::STRAIGHT) {
                return "obstacle data is back";
            }
            return before == State::WAIT ? "way is free" : nullptr;
        case State::SWITCHED_OFF:
            return "straight home, no avoidance";
        case State::LANDS:
            return "battery critical, land here";
        case State::OFF:
        case State::LOOK:
        case State::BACK:
        case State::HOME:
            break;
        }
        return nullptr;
    }
    // It names the way out: false data can hold the vehicle until the battery is critical. With "Return: " it has 50
    // characters at most, the length of one message
    const char *wait_text() const
    {
        switch (cause) {
        case Cause::NO_DATA:
            return "no data, wait. Way out: straight home";
        case Cause::NOT_KNOWN:
            return "way not seen, wait. Way out: straight home";
        case Cause::NOT_PLAUSIBLE:
            return "wrong data, wait. Way out: straight home";
        case Cause::NONE:
        case Cause::OBSTACLE:
        case Cause::SWITCH:
        case Cause::TIME:
        case Cause::BATTERY:
            break;
        }
        if (low) {
            return "ceiling too low, select a mode";
        }
        return "obstacle, wait. Way out: straight home";
    }

    // true each 60 s while an obstacle holds the vehicle: the text of the wait comes again. The first text for a ceiling
    // that is too low comes at once
    bool remind(uint32_t now_ms)
    {
        if (low && !low_told) {
            low_told = true;
            text_ms = now_ms;
            return true;
        }
        if (!stopped || state == State::RISE || state == State::LANDS || now_ms - text_ms < REMIND_MS) {
            return false;
        }
        text_ms = now_ms;
        return true;
    }
    bool is_warning() const { return state != State::CLEAR && state != State::DETOUR; }

    // true one time at each obstacle: a try ended, and there is no height for a climb
    bool no_way_left(uint8_t tries_before)
    {
        if (state != State::WAIT || tries == tries_before || no_way) {
            return false;
        }
        no_way = true;
        return true;
    }

    // the seconds to the time limit, 0 for no limit
    uint16_t seconds_left() const
    {
        if (!time_limit || flies_home() || no_end_ms >= NO_END_MS) {
            return 0;
        }
        return uint16_t((NO_END_MS - no_end_ms + 999U) / 1000U);
    }

    // VX_RETURN. Bits 29 to 31 are 0
    int32_t value(AC_Avoid_ReturnPath::Result path) const
    {
        return int32_t(uint32_t(state) |
                       (uint32_t(cause) << 4) |
                       (uint32_t(path) << 8) |
                       (uint32_t(tries) << 12) |
                       (uint32_t(seconds_left()) << 20));
    }

private:
    typedef AC_Avoid_ReturnView::Way Way;

    void enter(State s, Cause c, uint32_t now_ms)
    {
        state = s;
        cause = c;
        state_ms = now_ms;
        move_ms = now_ms;
        next = Action::NONE;
        // the way has a new direction: count again
        blocked = 0;
        not_known = 0;
        not_free_ms = now_ms;
        known_ms = now_ms;
        over = false;
        low = false;
        if (s == State::CLEAR || s == State::STRAIGHT || s == State::SWITCHED_OFF) {
            stopped = false;
            went_back = false;
            to_leg = false;
            no_way = false;
            climbed = false;
            low_told = false;
        }
    }

    // the state of the data for the rules with a time
    void note(uint32_t now_ms, const Input &in)
    {
        const bool good = in.data_good && in.data_plausible;
        if (in.messages != seen) {
            // one wrong message does not stop the vehicle, and data that is not good does not count
            seen = in.messages;
            blocked = good && in.way == Way::BLOCKED ? MIN(blocked + 1, 100) : 0;
            not_known = in.way == Way::NOT_KNOWN ? MIN(not_known + 1, 100) : 0;
        }
        const bool climbs = state == State::CLIMB || state == State::RISE;
        if ((climbs || state == State::WAIT) && (blocked >= 2 || (climbs && (!good || not_known >= 2)))) {
            // the obstacle has this height at least. In a climb a height with no data is no height above it
            top_m = in.up_m;
        }
        if (good && in.way != Way::NOT_KNOWN) {
            way_seen = true;
            way_ms = now_ms;
        }
        if (in.way != Way::FREE || !in.data_good || !in.data_plausible) {
            // the last way before the data stopped is no free way
            not_free_ms = now_ms;
        }
        if (in.way != Way::NOT_KNOWN) {
            known_ms = now_ms;
        }
        if (!in.data_good || !in.data_plausible || in.way == Way::NOT_KNOWN) {
            bad_ms = now_ms;
        }
    }

    bool data_is_back(uint32_t now_ms) const
    {
        return !given_up && now_ms - bad_ms >= GOOD_MS;
    }

    // to the return point. A vehicle that flies there needs no new target
    Action fly_home(State s, Cause c, uint32_t now_ms)
    {
        const bool flies = flies_home();
        enter(s, c, now_ms);
        return flies ? Action::NONE : Action::FLY_HOME;
    }

    Action wait(uint32_t now_ms)
    {
        enter(State::WAIT, Cause::OBSTACLE, now_ms);
        if (!to_leg) {
            // A new obstacle. After a way of the companion that fails, the
            // old time continues: wrong ways must not stop the climbs
            try_ms = now_ms;
        }
        if (!stopped) {
            text_ms = now_ms;
        }
        stopped = true;
        to_leg = false;
        return Action::HOLD;
    }

    // the movement of the new state: now, or after the brake
    Action stand_first(Action action, const Input &in)
    {
        if (in.stands) {
            return action;
        }
        next = action;
        return Action::HOLD;
    }

    Action climb(State s, Cause c, const Input &in, uint32_t now_ms)
    {
        enter(s, c, now_ms);
        from_m = in.up_m;
        if (!climbed) {
            // the obstacle stopped the vehicle at this height
            climbed = true;
            top_m = in.up_m;
        }
        climb_m = s == State::CLIMB ? MAX(in.step_m, float(STEP_MIN_M)) : in.room_m;
        if (in.room_m - climb_m < in.climb_min_m) {
            // the step ends above the ceiling, or the rest is too small for one more climb: climb to the ceiling
            climb_m = in.room_m;
        }
        // a climb never goes down
        climb_m = MAX(climb_m, 0.0f);
        climb_ms = travel_ms(climb_m, in.climb_speed_ms);
        return stand_first(s == State::CLIMB ? Action::CLIMB_STEP : Action::CLIMB_ALL, in);
    }

    // An obstacle above the vehicle that its sensor sees only now, or a new limit of the station: the end of this climb is
    // above the ceiling. The climb stops, and the next one has the correct height
    bool ceiling_is_lower(const Input &in) const
    {
        return in.room_m < climb_m - (in.up_m - from_m) - HEIGHT_ERROR_M;
    }

    // the smallest climb after which the vehicle flies home with no new look
    static float blind_climb_m(const Input &in) { return MAX(in.climb_min_m, in.step_m - HEIGHT_ERROR_M); }

    // The way is free, and the vehicle is too near to the top of the obstacle: climb the rest of the margin, and look again
    Action climb_over(float height_m, const Input &in, uint32_t now_ms)
    {
        enter(State::CLIMB, Cause::OBSTACLE, now_ms);
        over = true;
        from_m = in.up_m;
        climb_m = height_m;
        climb_ms = travel_ms(climb_m, in.climb_speed_ms);
        return stand_first(Action::CLIMB_STEP, in);
    }

    // No more checks: straight home. After a stop at an obstacle the vehicle climbs first. With no height for a climb it
    // stays before the obstacle, because nothing shows that the way is free. Only the time limit ends this wait.
    // The vehicle does not look again after this climb. So a climb of less than one step is no climb here. The rest of the
    // height can be exactly one step, and an error of the height must not change the decision
    Action leave(Cause c, const Input &in, uint32_t now_ms)
    {
        if (stopped && in.room_m >= (given_up ? in.climb_min_m : blind_climb_m(in))) {
            return climb(State::RISE, c, in, now_ms);
        }
        if (stopped && !given_up) {
            return wait_blind(c, now_ms);
        }
        return fly_home(State::STRAIGHT, c, now_ms);
    }

    // the wait with no good data: it has the cause of the lost data
    Action wait_blind(Cause c, uint32_t now_ms)
    {
        if (state == State::WAIT) {
            if (cause != c) {
                cause = c;
                text_ms = now_ms;
            }
            return Action::NONE;
        }
        enter(State::WAIT, c, now_ms);
        try_ms = now_ms;
        text_ms = now_ms;
        to_leg = false;
        return Action::HOLD;
    }

    // the wait is at its end: go back one time, then climb. At the ceiling only the wait stays
    Action next_try(const Input &in, uint32_t now_ms)
    {
        const bool can_climb = in.room_m >= in.climb_min_m;
        if (now_ms - try_ms < (can_climb ? in.wait_ms : uint32_t(NO_CLIMB_MS))) {
            return Action::NONE;
        }
        if (!in.stands) {
            // the wait is shorter than the brake. The place for the flight back comes from the place of the stop
            return Action::NONE;
        }
        try_ms = now_ms;
        if (tries < 255) {
            tries++;
        }
        if (!can_climb) {
            return Action::NONE;
        }
        if (in.can_go_back && !went_back) {
            enter(State::BACK, Cause::OBSTACLE, now_ms);
            back_ms = travel_ms(in.back_m, MIN(in.speed_ms, in.back_speed_ms));
            return Action::FLY_BACK;
        }
        return climb(State::CLIMB, Cause::OBSTACLE, in, now_ms);
    }

    State state = State::OFF;
    Cause cause = Cause::NONE;
    uint8_t tries = 0;
    uint8_t leg = 0;
    uint8_t blocked = 0;            // the messages in sequence with an obstacle in the way
    uint8_t not_known = 0;          // the same for a way with no data
    bool to_leg = false;            // the goal is a point of the companion
    bool stopped = false;           // an obstacle stopped the vehicle
    bool went_back = false;         // the vehicle left the place of the stop
    bool no_way = false;            // the text for the last height came
    bool given_up = false;          // the time limit ended the tries
    bool time_limit = false;
    bool climbed = false;           // the vehicle climbed in this stop: top_m applies
    bool over = false;              // the climb to the margin above the obstacle
    bool low = false;               // the way is free, and the ceiling does not permit the margin above the obstacle
    bool low_told = false;
    bool way_seen = false;
    uint32_t way_ms = 0;            // the last good data of the way
    float top_m = 0;                // the last height with the obstacle in the way, above the origin
    float from_m = 0;               // the height at the start of the climb
    uint32_t seen = 0;
    uint32_t last_ms = 0;
    uint32_t state_ms = 0;
    uint32_t move_ms = 0;           // the start of the movement in this state
    Action next = Action::NONE;     // the movement that starts after the brake
    uint32_t try_ms = 0;
    uint32_t text_ms = 0;
    uint32_t detour_ms = 0;
    uint32_t climb_ms = 0;
    uint32_t back_ms = 0;           // the time limits of the flight back and of a way
    uint32_t detour_limit_ms = 0;
    float climb_m = 0;
    uint32_t not_free_ms = 0;
    uint32_t known_ms = 0;
    uint32_t bad_ms = 0;
    uint32_t no_end_ms = 0;
};
