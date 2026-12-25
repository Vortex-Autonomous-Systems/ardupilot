#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex: the descent demand that the land detector of a multicopter needs.
  See Copter::update_land_detector().

  In a strong updraft a vehicle that holds its altitude can show each sign of
  a landing: the motors are at the lower limit, and there is no acceleration
  and almost no vertical speed. So the signs are not sufficient.

  - Ground contact (F-20): it starts only while a real descent is demanded. A
    contact that started continues for HOLD_MS after the end of the demand.
  - Landing: the signs must stay true for the landing time while a real
    descent is demanded, or not later than HOLD_MS after its end. The class
    has its own count for this. The count of the signs without a demand can
    already be at its end when a descent starts.
  - A controller also demands a descent when it comes back to a height that the
    vehicle holds, for example after an updraft. So the desired speed is not
    sufficient: the flight mode must state that it goes down to land. A mode
    with no statement lands only with one of the two landings below.
  - Landing with no demand (slow): the signs without the throttle mix must
    stay true for SLOW_MS, and the height must not change by more than
    SLOW_HEIGHT_M in that time.
  - Landing with the ground reading of a rangefinder (AC_GroundReading): no
    demand is necessary, and the throttle mix is not a condition. The signs and
    the reading must stay true for the landing time.
  - The motors at the lower limit: on the ground this sign can be absent for
    some loops, because the noise of the accelerometers puts the throttle a
    little above zero. The slow landing and the landing with the ground reading
    accept an absence of ABSENT_MS, and in total 1/ABSENT_PART of their time.
    The landing with a demand accepts none: there the demand quickly makes the
    distance to the limit larger than the noise.
  - A height target of a mode with the statement: a target gives no
    demand for a landing after the vehicle was at its height. A target below
    the ground gives a demand, because the vehicle cannot come to its height.

  Without the vertical controller there is no demand: then the signs alone
  give the landing after the landing time.

  The rules do not depend on the airframe, and they need no rangefinder: it
  only makes a landing with no demand faster. If a
  vehicle lands with no demand, or needs more time than HOLD_MS, the slow
  landing has the decision. So an unusual tune can make the landing later.

  The class uses only its arguments (also for the time), so that a unit test
  can prove it.
 */
class AC_LandingDemand {
public:
    // a desired descent speed above this is a real descent demand (m/s). It is
    // a value of the shaped path, not of the vehicle. It is half of the lowest
    // descent speed: 0.1 m/s is the lowest value of WP_SPD_DN and the lowest
    // speed of precision landing. After a descent the desired speed decays to
    // zero and keeps its sign for many seconds, so the sign is not sufficient.
    // A pilot or a companion can demand less: then the slow landing applies
    static constexpr float DESCENT_MIN_MS = 0.05f;

    // the demand can end on the ground, for example when the shaped path
    // comes to a target below the ground. The time is the sum of the times of
    // the land detector: 0.2 s for the ground contact, 1.5 s for the relax of
    // the lean demand (3 of its time constants) and 1 s for the landing. It is
    // short, because the vehicle can also be in the air. A vehicle with a soft
    // tune can need more time to put its motors at the lower limit: then the
    // slow landing applies
    static constexpr uint32_t HOLD_MS = 3000;

    // the landing with no demand: the time, and the maximum change of height.
    // At zero throttle each airframe has the same steady vertical speed: the
    // updraft less the speed at which the drag is equal to the weight. The two
    // numbers permit 0.05 m/s, so a landing in the air needs an updraft that
    // stays that near to this speed for 10 s, for a small and for a large
    // vehicle. On the ground the height changes only by the error of the
    // estimate. A larger error starts the time again
    static constexpr uint32_t SLOW_MS = 10000;
    static constexpr float SLOW_HEIGHT_M = 0.5f;

    // the vehicle is at the height of its target. The controller has an I term,
    // so each vehicle that can hold a height comes this near or goes across it.
    // For a vehicle that does not, the target stays a demand
    static constexpr float TARGET_NEAR_M = 0.3f;
    // a target that moves more than this is a new target. A companion can
    // send the same target many times in each second
    static constexpr float TARGET_SAME_M = 0.1f;

    // The absence of the lower limit of the motors, one time and in total.
    // On the ground the throttle is at zero, and the vertical controller stops
    // its I term there. A peak of the noise that gives a throttle above zero
    // ends the limit, and the I term moves the throttle down a little. So the
    // absences become rare, but they do not stop: without this rule a landing
    // can need more than 30 s. In a model of the controller with its default
    // gains, 99 % of the absences are not longer than 45 ms, and after 3 s they
    // are less than 5 % of the time. This is for a noise of the filtered
    // acceleration up to 0.6 m/s/s and a height target 0.35 m below the vehicle.
    //
    // A vehicle that holds its height in the air with a throttle near zero has
    // the sign for a part of the time only. With 5 % the range of the updraft
    // that gives a landing in the air becomes 0.0525 m/s and not 0.05 m/s. A
    // small throttle as the sign would make this range many times larger. A
    // vehicle that takes off has the throttle above zero for more than 50 ms
    static constexpr uint32_t ABSENT_MS = 50;
    static constexpr uint32_t ABSENT_PART = 20;

    struct Input {
        uint32_t now_ms;
        uint32_t count_limit;   // the landing time, in loops
        uint32_t landing_ms;    // the landing time
        bool controller_active; // the vertical controller runs
        float vel_desired_ms;   // the desired vertical speed, up is positive
        bool landing_stated;    // the mode states that it goes down to land
        float height_m;         // the height of the vehicle, up is positive
        bool has_target;        // with the statement: down to this height only
        float target_m;         // this height
        float above_target_m;   // the height of the vehicle above it
        bool signs;             // all signs of a landing without the two below
        bool motors_low;        // the motors are at the lower limit
        bool mix_at_min;        // the throttle mix is at its minimum
        bool slow_permitted;    // a landing with no demand is possible
        bool ground_shown;      // the downward rangefinders show the ground
    };

    // the vehicle landed, or it is in the air again. The last change of height
    // stays for the log
    void reset()
    {
        descends = false;
        contact_demand = {};
        landing_demand = {};
        intended = false;
        at_target = false;
        count = 0;
        ground_count = 0;
        slow_active = false;
    }

    // the statement and the target of a mode do not continue in a different mode
    void mode_changed()
    {
        intended = false;
        at_target = false;
    }

    // Call it in each loop while the vehicle flies. Returns true if the landing
    // is complete
    bool update(const Input &in)
    {
        now_ms = in.now_ms;
        descends = in.vel_desired_ms < -DESCENT_MIN_MS;
        if (descends) {
            contact_demand.set(now_ms);
        }
        // after the end of the statement the desired speed decays: the same
        // descent continues until its end
        intended = descends && (in.landing_stated || intended);
        update_target(in);
        const bool demanded = intended && !at_target;
        if (demanded) {
            landing_demand.set(now_ms);
        }
        permitted = !in.controller_active || landing_demand.recent(now_ms);

        const bool complete = update_count(in);
        const bool complete_slow = update_slow(in, demanded);
        const bool complete_ground = update_ground(in);

        if (count > 0) {
            height_change_m = in.height_m - count_height_m;
        } else if (slow_active) {
            height_change_m = in.height_m - slow_height_m;
        } else {
            height_change_m = 0.0f;
        }
        return complete || complete_slow || complete_ground;
    }

    // true if the demand permits a ground contact. contact: there is one now
    bool contact_permitted(bool contact) const
    {
        return descends || (contact && contact_demand.recent(now_ms));
    }

    // for the log: the demand permits a landing
    bool landing_permitted() const { return permitted; }
    // for the log: the time of the landing with no demand runs
    bool slow_runs() const { return slow_active; }
    // for the log: the change of height since the start of the landing time (m)
    float get_height_change_m() const { return height_change_m; }

private:
    struct LastTime {
        bool valid;
        uint32_t ms;
        void set(uint32_t time_ms)
        {
            valid = true;
            ms = time_ms;
        }
        bool recent(uint32_t time_ms) const { return valid && time_ms - ms < HOLD_MS; }
    };

    // the absences of the lower limit of the motors in one landing time
    struct Absence {
        uint32_t last_ms;       // the time of the last loop
        uint32_t present_ms;    // the last loop with the sign
        uint32_t total_ms;

        // running: the landing time runs. Returns false if it must stop
        bool permitted(bool present, bool running, uint32_t time_ms, uint32_t landing_ms)
        {
            if (!running) {
                total_ms = 0;
            } else if (!present) {
                total_ms += time_ms - last_ms;
            }
            last_ms = time_ms;
            if (present) {
                present_ms = time_ms;
                return true;
            }
            return running && time_ms - present_ms <= ABSENT_MS && total_ms <= landing_ms / ABSENT_PART;
        }
    };

    void update_target(const Input &in)
    {
        if (!in.landing_stated) {
            // for example a pause: the target can come again
            return;
        }
        if (!in.has_target || (at_target && fabsf(in.target_m - reached_m) > TARGET_SAME_M)) {
            at_target = false;
        }
        if (in.has_target && !at_target && fabsf(in.above_target_m) <= TARGET_NEAR_M) {
            at_target = true;
            reached_m = in.target_m;
        }
    }

    bool update_count(const Input &in)
    {
        if (!in.signs || !in.motors_low || !in.mix_at_min || !permitted) {
            count = 0;
            return false;
        }
        if (count == 0) {
            count_height_m = in.height_m;
        }
        if (count < in.count_limit) {
            count++;
            return false;
        }
        return true;
    }

    bool update_ground(const Input &in)
    {
        if (!in.controller_active || !in.slow_permitted || !in.signs || !in.ground_shown ||
            !ground_absence.permitted(in.motors_low, ground_count > 0, now_ms, in.landing_ms)) {
            ground_count = 0;
            return false;
        }
        if (ground_count < in.count_limit) {
            ground_count++;
            return false;
        }
        return in.motors_low;
    }

    bool update_slow(const Input &in, bool demanded)
    {
        if (!in.controller_active || !in.slow_permitted || !in.signs || demanded ||
            !slow_absence.permitted(in.motors_low, slow_active, now_ms, SLOW_MS)) {
            slow_active = false;
            return false;
        }
        if (!slow_active || fabsf(in.height_m - slow_height_m) > SLOW_HEIGHT_M) {
            slow_active = true;
            slow_start_ms = now_ms;
            slow_height_m = in.height_m;
            slow_absence.total_ms = 0;
        }
        return in.motors_low && now_ms - slow_start_ms >= SLOW_MS;
    }

    uint32_t now_ms = 0;
    bool descends = false;
    LastTime contact_demand {};
    LastTime landing_demand {};
    bool permitted = false;

    bool intended = false;      // the mode stated a landing in this descent
    bool at_target = false;     // the vehicle was at the height of this target
    float reached_m = 0.0f;     // the target at that time

    uint32_t count = 0;         // loops with all signs and a demand
    float count_height_m = 0.0f;
    uint32_t ground_count = 0;  // loops with all signs and the ground reading
    Absence ground_absence {};

    bool slow_active = false;
    uint32_t slow_start_ms = 0;
    Absence slow_absence {};
    float slow_height_m = 0.0f;

    float height_change_m = 0.0f;
};
