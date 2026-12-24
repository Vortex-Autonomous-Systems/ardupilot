#pragma once

#include <math.h>
#include <stdint.h>
#include <AP_Math/AP_Math.h>

/*
  Vortex: the limits of the landing target in a landing and in the descent of
  a payload place (Copter, PLND_LIM_*).

  Owner rulings O3 and O4 of 2026-12-24: the data of the landing pad moves a
  landing a limited distance from the point where the landing starts, and never
  out of the fence. After a limited time of correction, or if the pad is lost,
  the vehicle lands straight down. The defaults are 5 m and 20 s, and the setup
  of each model selects the values. The cut-off switch of the pilot stops the use at once. The
  data never starts a landing: this class can only refuse.

  A target that is not permitted is not used at all: it is not moved to the
  limit. A refusal is final for this landing. The vehicle then holds its
  horizontal position and goes down.

  The start point is the place where a landing with no target goes down. A
  vehicle that starts LAND at speed first stops, so the class sets the point
  when the speed is low.

  The last part of the descent is always straight down: a sideways movement at
  the touchdown can turn the vehicle over. The class thus needs a downward
  rangefinder: the height in the data of the pad can be false. Before its first
  good reading in this landing, and in a gap of its readings, the pad moves
  nothing. A gap of 1 s ends the use.

  A payload place uses the same limits (start_drop()). There the vehicle does
  not go straight down after a refusal: AC_PrecLand_Drop has that rule.

  A target that moves (PLND_OPTIONS bit 0) has its own function, use_moving().
  The vehicle flies with the velocity of the target, and the limits are
  relative to it. use() does not know that function, so a landing on a fixed
  target does not change. The last part of the descent has the last permitted
  velocity of the target and uses no new data. It is a latch: the vehicle
  always loses the target on the deck, and a deck that moves up and down
  changes the height again.

  The class uses only its arguments, so that a unit test can prove it. Use it
  in the main loop only: it has no semaphore.
 */
class AC_PrecLand_Limit
{
public:
    // the values of the parameters PLND_LIM_*
    struct Limits {
        float distance_m;   // from the start point to the target
        float time_s;       // the time in which the target stops or slows the descent
        float jump_m;       // the largest step of the target
        float speed_ms;     // the horizontal speed to the target
        float height_m;     // below this height the vehicle goes straight down
        float reached_m;    // a vehicle that is nearer than this reached its point
    };

    static constexpr float DISTANCE_M_DEFAULT = 5.0f;
    static constexpr float DISTANCE_M_MIN = 1.0f;
    static constexpr float DISTANCE_M_MAX = 10.0f;
    static constexpr float TIME_S_DEFAULT = 20.0f;
    static constexpr float TIME_S_MIN = 1.0f;
    static constexpr float TIME_S_MAX = 60.0f;
    static constexpr float JUMP_M_DEFAULT = 1.0f;
    static constexpr float JUMP_M_MIN = 0.3f;
    static constexpr float JUMP_M_MAX = 5.0f;
    static constexpr float SPEED_MS_DEFAULT = 1.0f;
    static constexpr float SPEED_MS_MIN = 0.3f;
    static constexpr float SPEED_MS_MAX = 2.0f;
    static constexpr float HEIGHT_M_DEFAULT = 0.5f;
    static constexpr float HEIGHT_M_MIN = 0.3f;
    static constexpr float HEIGHT_M_MAX = 30.0f;
    static constexpr float REACHED_M_DEFAULT = 0.5f;
    static constexpr float REACHED_M_MIN = 0.3f;
    static constexpr float REACHED_M_MAX = 2.0f;

    // the values of the parameters PLND_MOV_*
    struct MovingLimits {
        float speed_ms;             // the speed of the target. 0: a target that moves is not permitted
        float way_m;                // from the start point to the target
        float accel_mss;            // the change of the velocity of the target
        float relative_speed_ms;    // from the vehicle to the target, at the start of the last part
    };

    static constexpr float MOVING_SPEED_MS_MAX = 10.0f;
    static constexpr float MOVING_WAY_M_MAX = 300.0f;
    static constexpr float MOVING_ACCEL_MSS_DEFAULT = 0.5f;
    static constexpr float MOVING_ACCEL_MSS_MIN = 0.1f;
    static constexpr float MOVING_ACCEL_MSS_MAX = 3.0f;
    static constexpr float MOVING_RELATIVE_MS_DEFAULT = 0.3f;
    static constexpr float MOVING_RELATIVE_MS_MIN = 0.1f;
    static constexpr float MOVING_RELATIVE_MS_MAX = 1.0f;

    // The estimate of a good target moves slowly while the vehicle comes
    // nearer, because an error of the angle or of the height gets smaller. A
    // movement that is slower than this is not a jump
    static constexpr float DRIFT_MS = 0.5f;
    // The period of the fence check, and the movement of the target that
    // starts a check at once
    static constexpr uint32_t FENCE_CHECK_MS = 200;
    static constexpr float FENCE_CHECK_M = 0.25f;
    // A longer time between two calls of descent_waits() is not a wait
    static constexpr uint32_t WAIT_GAP_MS = 100;
    // The rangefinder gave data in this landing, and it stopped for this time
    static constexpr uint32_t NO_DATA_MS = 1000;
    // The fence can be off for this time, for example while the station loads
    // a new one. The vehicle does not use the moving target in this time
    static constexpr uint32_t NO_FENCE_MS = 1000;
    // The estimator starts with a target that does not move. The landing uses
    // a target that moves when its velocity was stable for this time
    static constexpr uint32_t TRACK_STABLE_MS = 1000;
    // The estimator predicts for 2 s with no data
    static constexpr uint32_t TRACK_GAP_MS = 2000;

    // why this landing does not use the target any more
    enum class Refusal : uint8_t {
        NONE = 0,
        CUT_OFF,        // the cut-off switch of the pilot
        BAD_DATA,       // the position of the target is not finite
        NO_RANGEFINDER, // the downward rangefinder stopped in this landing
        TOO_FAR,        // too far from the start point
        FENCE,          // the target, or the way to it, is not in the fence
        JUMP,           // the target moved with a step
        TIME,           // the target stopped or slowed the descent for too long
        LOST,           // the landing used the target, and it is lost
        NOT_REACHED,    // the last part of the descent starts, with a large error
        LOW,            // the last part of the descent starts. This is the normal end
        NOT_SET_UP,     // a target that moves is not permitted on this model
        NO_FENCE,       // no fence limits the distance of the vehicle
        TOO_FAST,       // the target is too fast
        WAY,            // the target moved too far from the start point
    };

    // the state of the downward rangefinder, from its driver
    enum class Rangefinder : uint8_t {
        NONE = 0,       // no sensor, not connected, switched off or no data
        LOW,            // nearer than its range: the vehicle is near the ground
        HIGH,           // farther than its range, or not stable yet
        GOOD,
    };

    // true if the straight way from the vehicle to the target is in the fence
    typedef bool (*FenceCheck)(const Vector2p &vehicle_ne_m, const Vector2p &target_ne_m);

    // All positions are in m, north and east of the EKF origin
    struct Target {
        Vector2p pos_ne_m;
        float height_m;             // the height above the target, from the source of the target
        Rangefinder rangefinder;
        float rangefinder_m;        // the reading of the rangefinder, for GOOD
        float ground_reading_m;     // its reading while the vehicle is on the ground (RNGFNDx_GNDCLR)
        float descent_speed_ms;     // the speed of a descent that does not wait for the target, else 0
        float straight_s;           // straight_time_s(), for such a descent
        bool cut_off;               // the cut-off switch of the pilot is on
        FenceCheck way_in_fence;
    };

    // More data for a target that moves
    struct MovingTarget {
        Vector2f vel_ne_ms;             // the velocity of the target over the ground
        Vector2f vehicle_vel_ne_ms;
        uint32_t measured_ms;           // the time of the last measurement that the estimator accepted
        float accel_mss;                // the acceleration and the jerk with which the vehicle can stop
        float jerk_msss;
        bool fence_limits;              // a fence that is on limits the distance of the vehicle
        bool descent_waits;             // the descent can wait for the target
    };

    // What the vehicle does in this loop for a target that moves
    enum class Moving : uint8_t {
        NO_USE,         // no movement for the target
        FOLLOW,         // fly to the target, and go down
        WAIT,           // fly to the target at this height: the last part cannot start yet
        LAST_PART,      // go down with the velocity of the target, with no new data
    };

    // The values of the parameters inside their ranges. A value that is not a
    // number gives the lowest limit. No value switches a limit off
    static Limits limits(float distance_m, float time_s, float jump_m, float speed_ms, float height_m, float reached_m)
    {
        return Limits {
            in_range(distance_m, DISTANCE_M_MIN, DISTANCE_M_MAX),
            in_range(time_s, TIME_S_MIN, TIME_S_MAX),
            in_range(jump_m, JUMP_M_MIN, JUMP_M_MAX),
            in_range(speed_ms, SPEED_MS_MIN, SPEED_MS_MAX),
            // the high limit is the safe one here
            isfinite(height_m) ? in_range(height_m, HEIGHT_M_MIN, HEIGHT_M_MAX) : HEIGHT_M_MAX,
            in_range(reached_m, REACHED_M_MIN, REACHED_M_MAX),
        };
    }

    // 0 for way_m is the distance limit of a fixed target. A value that is not
    // a number gives the lowest limit
    static MovingLimits moving_limits(float speed_ms, float way_m, float accel_mss, float relative_speed_ms, const Limits &limit)
    {
        const float way = in_range(way_m, 0.0f, MOVING_WAY_M_MAX);
        return MovingLimits {
            in_range(speed_ms, 0.0f, MOVING_SPEED_MS_MAX),
            is_positive(way) ? way : limit.distance_m,
            in_range(accel_mss, MOVING_ACCEL_MSS_MIN, MOVING_ACCEL_MSS_MAX),
            in_range(relative_speed_ms, MOVING_RELATIVE_MS_MIN, MOVING_RELATIVE_MS_MAX),
        };
    }

    // The time in which the vehicle stops from this speed. A value that is not
    // a number gives a long time
    static float stop_time_s(float speed_ms, float max_speed_ms, float accel_mss, float jerk_msss)
    {
        const float accel = in_range(accel_mss, 0.1f, 100.0f);
        const float jerk = in_range(jerk_msss, 0.1f, 1000.0f);
        const float speed = isfinite(speed_ms) ? in_range(speed_ms, 0, max_speed_ms) : max_speed_ms;
        // with a small speed the acceleration does not get to its limit
        return speed * jerk >= accel * accel ? speed / accel + accel / jerk : 2.0f * sqrtf(speed / jerk);
    }

    // A descent that does not wait for the target (a payload place, a critical
    // battery) goes straight down in its last seconds: 1.5 times the time that
    // the vehicle needs to stop its speed to the target, plus 1 s because it is
    // behind its commands
    static float straight_time_s(float speed_ms, float accel_mss, float jerk_msss)
    {
        return 1.5f * stop_time_s(speed_ms, SPEED_MS_MAX, accel_mss, jerk_msss) + 1.0f;
    }

    // A landing, or the descent of a payload place, starts. continues: the
    // vehicle was in a landing already, and a failsafe or a person only changed
    // the mode. The same limits then continue: else each mode change would
    // permit the full distance again
    void start(bool continues)
    {
        if (!continues) {
            *this = AC_PrecLand_Limit();
        }
    }

    // The target that moves is lost, and the landing looks for it again. The
    // start point stays, so the way of the target has one limit in the full
    // landing. The last good track stays too: the target must come back near
    // the place that this track predicts
    void start_try()
    {
        end_track();
        const AC_PrecLand_Limit old = *this;
        *this = AC_PrecLand_Limit();
        have_start = old.have_start;
        start_ne_m = old.start_ne_m;
        had_reading = old.had_reading;
        no_data = old.no_data;
        no_data_ms = old.no_data_ms;
        no_fence = old.no_fence;
        no_fence_ms = old.no_fence_ms;
        lost_track = old.lost_track;
    }

    // The descent of a payload place starts
    void start_drop()
    {
        *this = AC_PrecLand_Limit();
        drop = true;
    }

    // One time in each loop of the landing, before use() and retry().
    // pilot_moves: the pilot moves the landing point with the stick. The
    // landing then starts again at the place that the pilot selects. It starts
    // when the horizontal speed is not more than the largest speed to the target
    void update(const Vector2p &vehicle_ne_m, float speed_ms, bool pilot_moves, const Limits &limit)
    {
        if (pilot_moves) {
            have_start = false;
            have_reference = false;
            used = false;
            // the descent does not wait, and the height of the target has no effect
            follows = false;
            waits_for_target = false;
            end_track();
            lost_track.valid = false;
            return;
        }
        if (!have_start && isfinite(speed_ms) && speed_ms <= limit.speed_ms) {
            start_ne_m = vehicle_ne_m;
            have_start = true;
        }
    }

    // One time in each loop of the landing, also with no target
    void update_rangefinder(uint32_t now_ms, Rangefinder state)
    {
        if (state == Rangefinder::GOOD) {
            had_reading = true;
        }
        if (state != Rangefinder::NONE) {
            no_data = false;
        } else if (!no_data) {
            no_data = true;
            no_data_ms = now_ms;
        }
    }

    // The source has a target. Returns true if the landing can use it now
    bool use(uint32_t now_ms, const Vector2p &vehicle_ne_m, const Target &target, const Limits &limit)
    {
        if (!position_permitted(now_ms, vehicle_ne_m, target, limit) || target.rangefinder == Rangefinder::HIGH) {
            return false;
        }
        if (jumped(now_ms, target.pos_ne_m, limit.jump_m)) {
            return refuse(Refusal::JUMP);
        }
        const float straight_m = MAX(limit.height_m, target.descent_speed_ms * target.straight_s);
        if (lowest_height(target) <= straight_m) {
            const float error_m = (target.pos_ne_m - vehicle_ne_m).tofloat().length();
            return refuse(error_m > limit.reached_m ? Refusal::NOT_REACHED : Refusal::LOW);
        }
        used = true;
        return true;
    }

    // The source has a target that moves. The order of the rules: first the
    // pilot and the setup, then the data that is necessary, then the target
    Moving use_moving(uint32_t now_ms, const Vector2p &vehicle_ne_m, const Target &target, const MovingTarget &moving,
                      const Limits &limit, const MovingLimits &moving_limit)
    {
        if (last_part) {
            return Moving::LAST_PART;
        }
        follows = false;
        waits_for_target = false;
        update_rangefinder(now_ms, target.rangefinder);
        update_fence(now_ms, moving.fence_limits);
        if (ended()) {
            return Moving::NO_USE;
        }
        if (target.cut_off) {
            return refuse_moving(Refusal::CUT_OFF);
        }
        if (!is_positive(moving_limit.speed_ms)) {
            return refuse_moving(Refusal::NOT_SET_UP);
        }
        if (no_fence) {
            return now_ms - no_fence_ms >= NO_FENCE_MS ? refuse_moving(Refusal::NO_FENCE) : Moving::NO_USE;
        }
        if (!have_start && isfinite(moving.vel_ne_ms.x) && isfinite(moving.vel_ne_ms.y) &&
            isfinite(moving.vehicle_vel_ne_ms.x) && isfinite(moving.vehicle_vel_ne_ms.y) &&
            (moving.vehicle_vel_ne_ms - moving.vel_ne_ms).length() <= limit.speed_ms) {
            // the vehicle already flies with the target: it does not stop first
            start_ne_m = vehicle_ne_m;
            have_start = true;
        }
        if (!have_start || !had_reading) {
            return Moving::NO_USE;
        }
        if (no_data) {
            return now_ms - no_data_ms >= NO_DATA_MS ? refuse_moving(Refusal::NO_RANGEFINDER) : Moving::NO_USE;
        }
        const Refusal reason = moving_refusal(now_ms, vehicle_ne_m, target, moving, limit, moving_limit);
        if (reason != Refusal::NONE) {
            return refuse_moving(reason);
        }
        if (!track.stable) {
            // this time counts for the time limit, so it has an end
            descent_waits(now_ms, limit);
            return Moving::NO_USE;
        }
        used = true;
        follows = true;
        // the ground can be the deck or the sea. Farther than the range of the
        // sensor is not near the ground, so the height of the target decides
        follow_height_m = target.rangefinder == Rangefinder::HIGH ? target.height_m :
                          MIN(target.height_m, rangefinder_height(target));
        if (follow_height_m > limit.height_m) {
            return Moving::FOLLOW;
        }
        const bool reached = (target.pos_ne_m - vehicle_ne_m).tofloat().length() <= limit.reached_m &&
                             (moving.vehicle_vel_ne_ms - track.vel_ne_ms).length() <= moving_limit.relative_speed_ms;
        if (reached || !moving.descent_waits) {
            last_part = true;
            follows = false;
            return Moving::LAST_PART;
        }
        waits_for_target = true;
        return Moving::WAIT;
    }

    // The velocity for the vehicle in FOLLOW and WAIT: the velocity of the
    // target, and to the target not more than the largest speed. position_p is
    // the gain of the position controller, and max_speed_ms is the largest
    // speed of the vehicle
    Vector2f follow_velocity(const Vector2p &vehicle_ne_m, const Vector2p &target_ne_m, const MovingTarget &moving,
                             const Limits &limit, float position_p, float max_speed_ms) const
    {
        return velocity_to(target_ne_m - vehicle_ne_m, track.vel_ne_ms, moving, limit, position_p, max_speed_ms);
    }

    static Vector2f velocity_to(const Vector2p &way_ne_m, const Vector2f &target_vel_ne_ms, const MovingTarget &moving,
                                const Limits &limit, float position_p, float max_speed_ms)
    {
        const float accel = in_range(moving.accel_mss, 0.1f, 100.0f);
        const float jerk = in_range(moving.jerk_msss, 0.1f, 1000.0f);
        // The velocity follows its command with the gain jerk / accel. This loop
        // is around it, so it has half of that gain at most: else the vehicle
        // goes from side to side over the target. It uses half of the
        // acceleration, and the other half is for the target and the wind
        const float p = MIN(position_p, 0.5f * jerk / accel);
        Vector2f vel_ne_ms = sqrt_controller(way_ne_m.tofloat(), p, 0.5f * accel, 0.0f);
        vel_ne_ms.limit_length(limit.speed_ms);
        vel_ne_ms += target_vel_ne_ms;
        vel_ne_ms.limit_length(max_speed_ms);
        return vel_ne_ms;
    }

    // The velocity for the vehicle to fly to the place where a lost target
    // must be now. Returns false if there is no such place in the limits
    bool lost_velocity(uint32_t now_ms, const Vector2p &vehicle_ne_m, FenceCheck way_in_fence, const MovingTarget &moving,
                       const Limits &limit, const MovingLimits &moving_limit, float position_p, float max_speed_ms, Vector2f &vel_ne_ms)
    {
        if (!lost_track.valid || way_in_fence == nullptr || vehicle_ne_m.is_nan() || vehicle_ne_m.is_inf()) {
            return false;
        }
        const Vector2p place_ne_m = lost_place(now_ms);
        if ((place_ne_m - start_ne_m).tofloat().length() > moving_limit.way_m) {
            return false;
        }
        if (!lost_checked || now_ms - lost_checked_ms >= FENCE_CHECK_MS) {
            lost_checked = true;
            lost_checked_ms = now_ms;
            const float ahead_s = stop_ahead_s(lost_track.vel_ne_ms.length(), moving, limit);
            lost_in_fence = way_in_fence(vehicle_ne_m, place_ne_m) &&
                            way_in_fence(place_ne_m, place_ne_m + (lost_track.vel_ne_ms * ahead_s).topostype());
        }
        if (!lost_in_fence) {
            return false;
        }
        vel_ne_ms = velocity_to(place_ne_m - vehicle_ne_m, lost_track.vel_ne_ms, moving, limit, position_p, max_speed_ms);
        return true;
    }

    // The velocity of the target, with the limit of its change
    const Vector2f &target_velocity() const { return track.vel_ne_ms; }

    // true: the last part of a landing on a target that moves started. Only a
    // new landing ends it
    bool last_part_started() const { return last_part; }

    // true: the descent stops until the last part can start
    bool waits_at_height() const { return waits_for_target; }

    // The height that decides the descent speed. The rangefinder can read the
    // sea near a deck. height_m: the height above the ground from the vehicle
    float landing_height_m(float height_m) const
    {
        if (last_part) {
            return 0;
        }
        return follows ? MIN(height_m, follow_height_m) : height_m;
    }

    // The source has no target. final_loss: a pad that is lost ends the use.
    // If not (PLND_STRICT 1 and 2), the landing can use the pad again. The
    // reference of the jump rule stays: a pad that comes back at a different
    // place jumped
    void no_target(bool final_loss)
    {
        if (used && final_loss) {
            refuse(Refusal::LOST);
        }
        used = false;
        follows = false;
        waits_for_target = false;
        end_track();
    }

    // Returns true if the vehicle can fly to target.pos_ne_m to look for a
    // lost pad again (PLND_STRICT 1 and 2 with PLND_RET_MAX above 0)
    bool retry(uint32_t now_ms, const Vector2p &vehicle_ne_m, const Target &target, const Limits &limit)
    {
        if (!position_permitted(now_ms, vehicle_ne_m, target, limit)) {
            return false;
        }
        // no sideways movement near the ground. The rangefinder can be out of
        // its range here: the retry climbs
        if (target.rangefinder != Rangefinder::HIGH && rangefinder_height(target) <= limit.height_m) {
            return refuse(Refusal::LOW);
        }
        return true;
    }

    // Call it in each loop in which the pad stops or slows the descent. The
    // other loops use no time (D3)
    void descent_waits(uint32_t now_ms, const Limits &limit)
    {
        const uint32_t gap_ms = now_ms - last_wait_ms;
        if (waits && gap_ms <= WAIT_GAP_MS) {
            waited_ms += gap_ms;
        }
        waits = true;
        last_wait_ms = now_ms;
        if (waited_ms > limit.time_s * 1000.0f) {
            refuse(Refusal::TIME);
        }
    }

    // true: the pad does not move, stop or slow this landing any more
    bool ended() const { return refusal != Refusal::NONE; }

    // why the use ended, NONE if it did not end
    Refusal reason() const { return refusal; }

    // the start point. Returns false if there is none
    bool get_start(Vector2p &ne_m) const
    {
        ne_m = start_ne_m;
        return have_start;
    }

    // the text for the pilot: what the vehicle does after a refusal
    const char *action() const
    {
        return drop && refusal != Refusal::CUT_OFF ? "planned point" : "straight down";
    }

    // the reason of a new refusal, one time. NONE if there is none
    Refusal take_new_refusal()
    {
        if (reported) {
            return Refusal::NONE;
        }
        reported = true;
        return refusal;
    }

    // the text for the pilot, nullptr for no text
    static const char *text(Refusal reason)
    {
        switch (reason) {
        case Refusal::NONE:
        case Refusal::LOW:
            break;
        case Refusal::CUT_OFF:
            return "pad cut off";
        case Refusal::BAD_DATA:
            return "pad data not valid";
        case Refusal::NO_RANGEFINDER:
            return "no rangefinder";
        case Refusal::TOO_FAR:
            return "pad too far";
        case Refusal::FENCE:
            return "pad not in fence";
        case Refusal::JUMP:
            return "pad jumped";
        case Refusal::TIME:
            return "pad time limit";
        case Refusal::LOST:
            return "pad lost";
        case Refusal::NOT_REACHED:
            return "pad not reached";
        case Refusal::NOT_SET_UP:
            return "moving pad not set up";
        case Refusal::NO_FENCE:
            return "no fence for moving pad";
        case Refusal::TOO_FAST:
            return "pad too fast";
        case Refusal::WAY:
            return "pad moved too far";
        }
        return nullptr;
    }

private:
    static float in_range(float value, float low, float high)
    {
        if (isnan(value) || value < low) {
            return low;
        }
        return value > high ? high : value;
    }

    // The height above the ground. 0 for each state with no reading
    static float rangefinder_height(const Target &target)
    {
        if (target.rangefinder != Rangefinder::GOOD || !isfinite(target.rangefinder_m)) {
            return 0;
        }
        // the sensor can be high above the ground. This can only make the height smaller
        const float ground_m = isfinite(target.ground_reading_m) ? MAX(target.ground_reading_m, 0.0f) : 0.0f;
        return target.rangefinder_m - ground_m;
    }

    // The lowest height that the data permits. A height that is not a number
    // is low
    static float lowest_height(const Target &target)
    {
        return isfinite(target.height_m) ? MIN(target.height_m, rangefinder_height(target)) : 0;
    }

    // Always returns false. The first refusal stays. Nothing stops the last
    // part of a landing on a target that moves
    bool refuse(Refusal reason)
    {
        if (refusal == Refusal::NONE && !last_part) {
            refusal = reason;
            reported = false;
        }
        return false;
    }

    Moving refuse_moving(Refusal reason)
    {
        refuse(reason);
        return Moving::NO_USE;
    }

    void update_fence(uint32_t now_ms, bool fence_limits)
    {
        if (fence_limits) {
            no_fence = false;
        } else if (!no_fence) {
            no_fence = true;
            no_fence_ms = now_ms;
        }
    }

    // the rules for the data of a target that moves
    Refusal moving_refusal(uint32_t now_ms, const Vector2p &vehicle_ne_m, const Target &target, const MovingTarget &moving,
                           const Limits &limit, const MovingLimits &moving_limit)
    {
        if (target.pos_ne_m.is_nan() || target.pos_ne_m.is_inf() || !isfinite(target.height_m) ||
            moving.vel_ne_ms.is_nan() || moving.vel_ne_ms.is_inf() ||
            moving.vehicle_vel_ne_ms.is_nan() || moving.vehicle_vel_ne_ms.is_inf()) {
            return Refusal::BAD_DATA;
        }
        const bool target_jumped = track_jumped(now_ms, target.pos_ne_m, moving, limit.jump_m, moving_limit.accel_mss);
        if (!track.stable) {
            // no limit applies to a target that the landing does not use yet
            return Refusal::NONE;
        }
        if (!near_lost_track(now_ms, target.pos_ne_m, limit.jump_m, moving_limit.accel_mss)) {
            // this is a different target: its track must not replace the lost one
            track.stable = false;
            return Refusal::JUMP;
        }
        if ((target.pos_ne_m - vehicle_ne_m).tofloat().length() > limit.distance_m) {
            return Refusal::TOO_FAR;
        }
        if ((target.pos_ne_m - start_ne_m).tofloat().length() > moving_limit.way_m) {
            return Refusal::WAY;
        }
        if (target_jumped) {
            return Refusal::JUMP;
        }
        const float speed_ms = track.vel_ne_ms.length();
        if (speed_ms > moving_limit.speed_ms) {
            return Refusal::TOO_FAST;
        }
        if (!fence_checked || now_ms - fence_checked_ms >= FENCE_CHECK_MS) {
            fence_checked = true;
            fence_checked_ms = now_ms;
            const float ahead_s = stop_ahead_s(speed_ms, moving, limit);
            const Vector2p ahead_ne_m = target.pos_ne_m + (track.vel_ne_ms * ahead_s).topostype();
            if (target.way_in_fence == nullptr || !target.way_in_fence(vehicle_ne_m, target.pos_ne_m) ||
                !target.way_in_fence(target.pos_ne_m, ahead_ne_m)) {
                return Refusal::FENCE;
            }
        }
        return Refusal::NONE;
    }

    // The largest difference from the velocity of the target to the estimate,
    // before the use starts. The velocity of the track gets to the estimate
    // with the acceleration limit. In this time its position error becomes
    // speed^2 / (2 * accel), which is then half of the jump limit
    static float track_speed_ms(float jump_m, float accel_mss) { return sqrtf(accel_mss * jump_m); }

    // The track of a target that moves. It predicts the place of the target,
    // and each new measurement corrects it. Its velocity has a limit for its
    // change, so a false velocity becomes an error of the position, and then
    // a jump. Returns true if the target jumped
    bool track_jumped(uint32_t now_ms, const Vector2p &target_ne_m, const MovingTarget &moving, float jump_m, float accel_mss)
    {
        if (!track.valid) {
            start_track(now_ms, target_ne_m, moving);
            return false;
        }
        track.pos_ne_m += (track.vel_ne_ms * ((now_ms - track.predicted_ms) * 0.001f)).topostype();
        track.predicted_ms = now_ms;
        if (moving.measured_ms == track.measured_ms) {
            // the estimate is also only a prediction now
            return false;
        }
        // After a gap in the data the target can have a different speed, and
        // it can be at a different place. The limit of its acceleration
        // decides how much
        const float time_s = MIN(moving.measured_ms - track.measured_ms, uint32_t(TRACK_GAP_MS)) * 0.001f;
        track.measured_ms = moving.measured_ms;
        const float change_ms = accel_mss * time_s;
        Vector2f vel_step_ne_ms = moving.vel_ne_ms - track.vel_ne_ms;
        const float behind_ms = vel_step_ne_ms.length() - change_ms;
        Vector2f step_ne_m = (target_ne_m - track.pos_ne_m).tofloat();
        const float step_m = step_ne_m.length();
        if (track.stable) {
            if (step_m > jump_m + 0.5f * change_ms * time_s) {
                return true;
            }
        } else if (step_m > 0.5f * jump_m || behind_ms > track_speed_ms(jump_m, accel_mss)) {
            // the estimator did not find the velocity yet
            start_track(now_ms, target_ne_m, moving);
            return false;
        } else {
            track.stable = now_ms - track.start_ms >= TRACK_STABLE_MS;
        }
        vel_step_ne_ms.limit_length(change_ms);
        track.vel_ne_ms += vel_step_ne_ms;
        step_ne_m.limit_length(DRIFT_MS * time_s);
        track.pos_ne_m += step_ne_m.topostype();
        return false;
    }

    void start_track(uint32_t now_ms, const Vector2p &target_ne_m, const MovingTarget &moving)
    {
        track.valid = true;
        track.stable = false;
        track.start_ms = now_ms;
        track.predicted_ms = now_ms;
        track.measured_ms = moving.measured_ms;
        track.pos_ne_m = target_ne_m;
        track.vel_ne_ms = moving.vel_ne_ms;
    }

    // The vehicle needs this time to stop when the target goes out of the
    // fence, and the next check comes later
    static float stop_ahead_s(float speed_ms, const MovingTarget &moving, const Limits &limit)
    {
        return stop_time_s(speed_ms + limit.speed_ms, MOVING_SPEED_MS_MAX + SPEED_MS_MAX, moving.accel_mss, moving.jerk_msss) +
               FENCE_CHECK_MS * 0.001f;
    }

    Vector2p lost_place(uint32_t now_ms) const
    {
        return lost_track.pos_ne_m + (lost_track.vel_ne_ms * ((now_ms - lost_track.predicted_ms) * 0.001f)).topostype();
    }

    // true if a target that comes back can be the lost one: the limit of its
    // acceleration decides how far it can be from the predicted place
    bool near_lost_track(uint32_t now_ms, const Vector2p &target_ne_m, float jump_m, float accel_mss)
    {
        if (!lost_track.valid) {
            return true;
        }
        const float time_s = (now_ms - lost_track.predicted_ms) * 0.001f;
        const bool is_near = (target_ne_m - lost_place(now_ms)).tofloat().length() <= jump_m + 0.5f * accel_mss * time_s * time_s;
        // the new track has the rules of a jump from here
        lost_track.valid = !is_near;
        return is_near;
    }

    // A new target, or one that comes back, must be stable again. The last
    // part keeps its velocity
    void end_track()
    {
        if (track.stable) {
            lost_track = track;
        }
        if (!last_part) {
            track.valid = false;
            track.stable = false;
        }
    }

    // the rules for each position that the data of the pad gives
    bool position_permitted(uint32_t now_ms, const Vector2p &vehicle_ne_m, const Target &target, const Limits &limit)
    {
        update_rangefinder(now_ms, target.rangefinder);
        if (ended()) {
            return false;
        }
        if (target.cut_off) {
            return refuse(Refusal::CUT_OFF);
        }
        if (!have_start || !had_reading) {
            // the vehicle is not slow yet, or its rangefinder gave no height
            // yet. This is not a refusal
            return false;
        }
        if (no_data) {
            return now_ms - no_data_ms >= NO_DATA_MS ? refuse(Refusal::NO_RANGEFINDER) : false;
        }
        if (target.pos_ne_m.is_nan() || target.pos_ne_m.is_inf()) {
            return refuse(Refusal::BAD_DATA);
        }
        if ((target.pos_ne_m - start_ne_m).tofloat().length() > limit.distance_m) {
            return refuse(Refusal::TOO_FAR);
        }
        if (fence_check_due(now_ms, target.pos_ne_m)) {
            fence_checked = true;
            fence_checked_ms = now_ms;
            fence_checked_ne_m = target.pos_ne_m;
            if (target.way_in_fence == nullptr || !target.way_in_fence(vehicle_ne_m, target.pos_ne_m)) {
                return refuse(Refusal::FENCE);
            }
        }
        return true;
    }

    bool fence_check_due(uint32_t now_ms, const Vector2p &target_ne_m) const
    {
        return !fence_checked ||
               now_ms - fence_checked_ms >= FENCE_CHECK_MS ||
               (target_ne_m - fence_checked_ne_m).tofloat().length() > FENCE_CHECK_M;
    }

    // The estimator accepts a target that stays at a new place, after 3
    // rejected values. A reference follows the target slowly. If the target
    // is far from the reference, it jumped
    bool jumped(uint32_t now_ms, const Vector2p &target_ne_m, float jump_m)
    {
        const uint32_t time_ms = now_ms - reference_ms;
        reference_ms = now_ms;
        if (!have_reference) {
            have_reference = true;
            reference_ne_m = target_ne_m;
            return false;
        }
        const Vector2f step_ne_m = (target_ne_m - reference_ne_m).tofloat();
        const float step_m = step_ne_m.length();
        if (step_m > jump_m) {
            return true;
        }
        const float drift_m = DRIFT_MS * MIN(time_ms, uint32_t(WAIT_GAP_MS)) * 0.001f;
        if (step_m <= drift_m) {
            reference_ne_m = target_ne_m;
        } else {
            reference_ne_m += (step_ne_m * (drift_m / step_m)).topostype();
        }
        return false;
    }

    Refusal refusal = Refusal::NONE;
    bool reported = true;           // the pilot knows the refusal, or there is none
    bool have_start = false;
    bool drop = false;              // the descent of a payload place
    bool used = false;              // the landing used the target in the last loop
    bool have_reference = false;    // a target came before in this landing
    bool fence_checked = false;
    bool waits = false;             // last_wait_ms is valid
    bool had_reading = false;       // the rangefinder gave a height in this landing
    bool no_data = false;           // the rangefinder gives no data since no_data_ms
    bool no_fence = false;          // no fence limits the distance since no_fence_ms
    bool last_part = false;         // the last part of a landing on a target that moves
    bool follows = false;           // the vehicle flies to a target that moves, follow_height_m is valid
    bool waits_for_target = false;  // the last part cannot start yet
    Vector2p start_ne_m;
    Vector2p reference_ne_m;
    Vector2p fence_checked_ne_m;
    uint32_t reference_ms = 0;
    uint32_t fence_checked_ms = 0;
    uint32_t last_wait_ms = 0;
    uint32_t no_data_ms = 0;
    uint32_t no_fence_ms = 0;
    float follow_height_m = 0;
    uint32_t waited_ms = 0;

    // a target that moves
    struct Track {
        bool valid;
        bool stable;            // the landing can use it
        uint32_t start_ms;      // it is good since this time
        uint32_t predicted_ms;  // the time of pos_ne_m
        uint32_t measured_ms;   // the last measurement that corrected it
        Vector2p pos_ne_m;
        Vector2f vel_ne_ms;
    };
    Track track {};
    Track lost_track {};            // the last stable track of a target that was lost
    bool lost_checked = false;      // lost_in_fence is valid since lost_checked_ms
    bool lost_in_fence = false;
    uint32_t lost_checked_ms = 0;
};
