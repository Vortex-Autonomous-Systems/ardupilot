#pragma once

#include <math.h>
#include <stdint.h>
#include <AC_PrecLand/AC_PrecLand_Limit.h>

/*
  Vortex: what the descent of a payload place does after AC_PrecLand_Limit
  refused the landing pad (Copter PayloadPlace).

  Owner rulings of 2026-12-24: after a refusal the vehicle uses the planned
  drop point of the mission. It climbs straight up to the height where the
  descent started, because a load can hang on a line. Then it flies back to
  that point, goes down again and releases there. If the climb or the way back
  does not end in the time of way_time_ms(), it does not release. The cut-off switch of the pilot is
  different: straight down at the present place, and release. A place that the
  pilot selects with the stick also stays.

  The class decides one time for each descent. It uses only its arguments.
 */
class AC_PrecLand_Drop
{
public:
    // The time for the climb and for the way back: 1.5 times the time that the
    // distance takes at the commanded speed, plus 5 s to stop, to start and to
    // stop again. It is never less than 20 s. A very small speed does not make
    // it longer than the largest time. The longest way back in the ranges of
    // PLND_LIM_* is 10 m at 0.3 m/s: 55 s. A climb of 300 m at 1.6 m/s has 286 s
    static constexpr float WAY_FACTOR = 1.5f;
    static constexpr float WAY_EXTRA_S = 5.0f;
    static constexpr uint32_t WAY_MIN_MS = 20000;
    static constexpr uint32_t RETURN_MAX_MS = 60000;
    static constexpr uint32_t CLIMB_MAX_MS = 300000;

    enum class Step : uint8_t {
        DESCEND,        // go down, and release on the ground
        CLIMB,          // straight up to the height where the descent started
        RETURN,         // keep the height, and fly to the planned point
        NO_RELEASE,     // the vehicle did not reach the point
    };

    // The vehicle, and the way to the planned point
    struct Way {
        float distance_m;       // horizontal, from the vehicle to the planned point
        float speed_ms;         // the largest speed of the way back
        float climb_m;          // from the vehicle up to the height where the descent started
        float climb_speed_ms;   // the largest speed of the climb
        float reached_m;        // nearer than this, the vehicle is at the height or at the point (PLND_LIM_ERR)
    };

    void start() { *this = AC_PrecLand_Drop(); }

    // One time in each loop of the descent, of the climb and of the way back
    Step update(AC_PrecLand_Limit::Refusal refusal, bool cut_off, bool pilot_moves, const Way &way, uint32_t now_ms)
    {
        typedef AC_PrecLand_Limit::Refusal Refusal;
        switch (phase) {
        case Phase::PAD:
            if (refusal == Refusal::NONE) {
                return Step::DESCEND;
            }
            if (refusal == Refusal::LOW || refusal == Refusal::CUT_OFF) {
                // the vehicle is at the pad, or the pilot decided
                return end();
            }
            if (reached(way.distance_m, way.reached_m)) {
                return end();
            }
            start_way(Phase::CLIMBS, way_time_ms(way.climb_m, way.climb_speed_ms, CLIMB_MAX_MS), now_ms);
            break;
        case Phase::CLIMBS:
        case Phase::RETURNS:
            break;
        case Phase::DECIDED:
            return Step::DESCEND;
        case Phase::FAILED:
            return Step::NO_RELEASE;
        }
        if (cut_off || pilot_moves) {
            return end();
        }
        if (phase == Phase::CLIMBS && reached(way.climb_m, way.reached_m)) {
            start_way(Phase::RETURNS, way_time_ms(way.distance_m, way.speed_ms, RETURN_MAX_MS), now_ms);
        }
        if (phase == Phase::RETURNS && reached(way.distance_m, way.reached_m)) {
            return end();
        }
        if (now_ms - start_ms >= time_ms) {
            phase = Phase::FAILED;
            return Step::NO_RELEASE;
        }
        return phase == Phase::CLIMBS ? Step::CLIMB : Step::RETURN;
    }

    // An unknown distance or speed gives the shortest time
    static uint32_t way_time_ms(float distance_m, float speed_ms, uint32_t max_ms)
    {
        if (!isfinite(distance_m) || !isfinite(speed_ms)) {
            return WAY_MIN_MS;
        }
        // the lowest speed is only for the division
        const float needed_ms = (WAY_FACTOR * distance_m / MAX(speed_ms, 0.01f) + WAY_EXTRA_S) * 1000.0f;
        if (needed_ms <= float(WAY_MIN_MS)) {
            return WAY_MIN_MS;
        }
        return needed_ms >= float(max_ms) ? max_ms : uint32_t(needed_ms);
    }

private:
    enum class Phase : uint8_t {
        PAD,        // no refusal yet
        CLIMBS,
        RETURNS,
        DECIDED,    // the place of the drop is fixed
        FAILED,
    };

    // An unknown distance is not reached
    static bool reached(float distance_m, float reached_m)
    {
        return isfinite(distance_m) && distance_m <= reached_m;
    }

    void start_way(Phase new_phase, uint32_t new_time_ms, uint32_t now_ms)
    {
        phase = new_phase;
        start_ms = now_ms;
        time_ms = new_time_ms;
    }

    Step end()
    {
        phase = Phase::DECIDED;
        return Step::DESCEND;
    }

    Phase phase = Phase::PAD;
    uint32_t start_ms = 0;
    uint32_t time_ms = 0;       // for this climb or this way back
};
