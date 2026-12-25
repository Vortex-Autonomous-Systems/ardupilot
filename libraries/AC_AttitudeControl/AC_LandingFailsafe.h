#pragma once

#include <math.h>
#include <stdint.h>

#include <AC_AttitudeControl/AC_LandingDemand.h>

/*
  Vortex (owner ruling of 2026-12-25): a failsafe finishes a landing.

  A vehicle went down to land, and it has the first signs of the ground. The
  land detector needs some seconds more. A failsafe that starts a return in
  this time would climb, and a person can be near the vehicle. So the return
  waits:
  - The landing completes: there is no return. The vehicle selects LAND, and
    LAND disarms it as after each landing.
  - The signs go away, or the pilot climbs, or the time ends: the failsafe
    does its action.
  - The failure ends, or a person selects a mode: there is no action.

  This class never decides that the vehicle landed: only the land detector
  does. In an updraft a vehicle in the air can have the same signs. So the
  wait has a time limit, and the descent that the vehicle demands in it is no
  statement for the land detector (Copter::descends_to_land()).

  In the wait the vehicle demands a descent (AC_PosControl). With no demand
  the noise of the accelerometers ends the lower limit of the motors again and
  again, and the landing does not complete.

  The class uses only its arguments (also for the time), so that a unit test
  can prove it.
 */
class AC_LandingFailsafe {
public:
    // The maximum time of the wait. The slow landing needs 10 s with no stated
    // demand. Before it the demand of the flight mode can continue for a short
    // time, for example to a target below the ground
    static constexpr uint32_t LIMIT_MS = AC_LandingDemand::SLOW_MS + AC_LandingDemand::HOLD_MS;

    // The signs are away after this time without them. On the ground they can
    // be absent for some loops. A model of the controller gives 20 ms at most
    // with the descent demand of the wait
    static constexpr uint32_t GONE_MS = 500;

    // A vehicle with a larger horizontal speed does not stand on the ground
    // (m/s). So a vehicle in the air moves approximately 7 m at most in the
    // wait: this speed in 13 s, and 0.5 s to see the movement
    static constexpr float MOVE_SPEED_MS = 0.5f;

    // the failures. The first one of the list does its action if more than one
    // of them waits: the battery and the links cannot wait for a return of
    // the others
    enum class Source : uint8_t {
        BATTERY,
        RADIO,
        STATION,
        DEAD_RECKONING,
        TERRAIN,
        FENCE,
    };
    static constexpr uint8_t SOURCES = 6;

    struct Input {
        uint32_t now_ms;
        bool armed;
        bool landed;            // the land detector completed the landing
        bool signs;             // no acceleration, a low vertical speed, and the motors at the lower limit
        bool first_signs;       // the land detector has its first signs of the ground
        bool descent_stated;    // the flight mode went down to land, now or shortly before
        bool speed_known;       // the horizontal speed is an estimate that is good
        float speed_ne_ms;      // the horizontal speed
        bool pilot_climbs;      // the pilot demands a climb with the stick
    };

    enum class Step : uint8_t {
        NOTHING,
        LANDED,     // the landing is complete: no return
        ACTION,     // do the action of the failsafe now
    };

    // Call it in each loop, also with no failsafe. After LANDED and ACTION call take()
    Step update(const Input &in)
    {
        if (!in.armed) {
            contact = false;
            cancel();
            return Step::NOTHING;
        }
        if (in.landed) {
            contact = false;
            return waits() ? Step::LANDED : Step::NOTHING;
        }
        // a speed that is not a number is a movement
        const bool stands = in.signs && (!in.speed_known || in.speed_ne_ms <= MOVE_SPEED_MS);
        if (stands) {
            signs_ms = in.now_ms;
            if (in.first_signs && in.descent_stated) {
                contact = true;
            }
        } else if (in.now_ms - signs_ms > GONE_MS) {
            contact = false;
        }
        if (!waits()) {
            return Step::NOTHING;
        }
        if (!contact || in.pilot_climbs || in.now_ms - start_ms >= LIMIT_MS) {
            // the next failsafe does not wait: it needs a new descent
            contact = false;
            return Step::ACTION;
        }
        return Step::NOTHING;
    }

    // A failsafe wants to start a return. Returns true if it must wait. A
    // second failsafe does not make the time longer
    bool request(Source source, uint32_t now_ms)
    {
        if (!contact) {
            return false;
        }
        if (!waits()) {
            start_ms = now_ms;
        }
        pending |= bit(source);
        return true;
    }

    // true if the vehicle finishes a landing: the first signs came in a descent
    // to land, and they continue
    bool finishes_landing() const { return contact; }

    // true while a failsafe waits
    bool waits() const { return pending != 0; }

    // the failure ended
    void clear(Source source) { pending &= uint8_t(~bit(source)); }

    // a person or a different failsafe selected a mode
    void cancel() { pending = 0; }

    // the end of the wait. Returns the failure that gives the action
    Source take()
    {
        uint8_t source = 0;
        while (source < SOURCES - 1 && !(pending & bit(Source(source)))) {
            source++;
        }
        cancel();
        return Source(source);
    }

private:
    static uint8_t bit(Source source) { return uint8_t(1U << uint8_t(source)); }

    bool contact = false;       // the first signs came in a descent to land, and they continue
    uint32_t signs_ms = 0;      // the last loop with the signs
    uint32_t start_ms = 0;      // the start of the wait
    uint8_t pending = 0;        // the failures that wait
};
