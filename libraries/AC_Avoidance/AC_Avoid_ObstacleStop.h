#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex: the rules for obstacle distances (Copter, AVOID_OBS_STOP 1).

  Owner ruling of 2026-12-24: the companion computer sends the distances, and
  the autopilot slows or stops when the pilot flies. An obstacle never pushes
  the vehicle.

  The upstream code removes the part of the velocity that points at an
  obstacle, and it adds a speed away from it. Two obstacles thus turn a
  movement to the side into a movement backward. This class only multiplies the
  horizontal velocity by a number from 0 to 1: the vehicle flies where the pilot
  wants to go, or slower, or it stops.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AC_Avoid_ObstacleStop
{
public:
    // The part of the horizontal velocity that remains, from 0 to 1. direction
    // points at the obstacle and has the length 1. It has the same frame as the
    // velocity. max_speed is the largest speed toward this obstacle. With more
    // obstacles, the smallest part applies
    static float part(const Vector2f &velocity, const Vector2f &direction, float max_speed)
    {
        const float toward = velocity * direction;
        if (!is_positive(toward) || toward <= max_speed) {
            // away from the obstacle, along it, or slow enough
            return 1.0f;
        }
        if (!is_positive(max_speed)) {
            return 0.0f;
        }
        return max_speed / toward;
    }

    // The part of the demanded velocity that the vehicle flies now, from 0 to 1.
    // The slow down starts from this speed. If it started from the demanded
    // speed, each new target would push a vehicle that stands at an obstacle
    static float flown_part(const Vector2f &demanded, const Vector2f &flown)
    {
        const float speed_squared = demanded.length_squared();
        if (!is_positive(speed_squared)) {
            return 0.0f;
        }
        return constrain_float((flown * demanded) / speed_squared, 0.0f, 1.0f);
    }

    // The acceleration that the pilot demands, with no part in the direction of
    // the demanded velocity. The velocity stops at an obstacle, but the lean of
    // the stick would push the vehicle about 2 m past the stop. When the pilot
    // releases the stick, it would come back
    static Vector2f accel_with_no_push(const Vector2f &accel, const Vector2f &velocity)
    {
        if (velocity.is_zero()) {
            return accel;
        }
        const Vector2f direction = velocity.normalized();
        const float forward = accel * direction;
        if (!is_positive(forward)) {
            return accel;
        }
        return accel - direction * forward;
    }

    static constexpr float SPEED_MIN_MS = 1.0f;
    static constexpr float SPEED_SLOWEST_MS = 0.2f;     // as LOITER_SPEED_MIN_MS

    // The largest speed in m/s from which the vehicle stops before an obstacle
    // that comes into the range now. range is the range of the data in m,
    // margin is AVOID_MARGIN, delay is AVOID_OBS_DELAY, accel is the largest
    // deceleration in m/s/s. With a short range the vehicle flies with 1 m/s
    // or less: it then stops in the range, but not at the margin. It is never
    // 0, so that the pilot can fly away. range_is_short() is then true, and
    // the pilot gets a text
    static float speed_for_range(float range, float margin, float delay, float accel)
    {
        const float speed = stop_speed(range - margin, delay, accel);
        if (speed > SPEED_MIN_MS) {
            return speed;
        }
        return constrain_float(stop_speed(range, delay, accel), SPEED_SLOWEST_MS, SPEED_MIN_MS);
    }

    // true if the range permits less than 1 m/s for a stop at the margin
    static bool range_is_short(float range, float margin, float delay, float accel)
    {
        return stop_speed(range - margin, delay, accel) < SPEED_MIN_MS;
    }

    // the deceleration at an obstacle. limit is AVOID_ACCEL_MAX, 0 for no
    // limit. accel is the acceleration of the mode
    static float accel_max(float limit, float accel)
    {
        return is_positive(limit) && limit < accel ? limit : accel;
    }

    // The time in s for a value of AVOID_OBS_DELAY that is not measured: the
    // largest value of its range. The vehicle is then slow
    static constexpr float DELAY_NOT_SET_S = 5.0f;

    // AVOID_OBS_DELAY in s. A vehicle always needs some time. The default 0
    // says "not measured". The vehicle does not arm with it, and in flight it
    // must not give a high speed
    static float reaction_time(float delay)
    {
        if (!is_positive(delay)) {
            return DELAY_NOT_SET_S;
        }
        return delay > 0.1f ? delay : 0.1f;
    }

    // It solves distance = speed * delay + speed^2 / (2 * accel). The delay is
    // the age of the data, the change of the lean and the lag of the position
    // controller. It is a property of the airframe and of the sensor
    static float stop_speed(float distance, float delay, float accel)
    {
        if (!is_positive(distance) || !is_positive(accel)) {
            return 0.0f;
        }
        const float t = reaction_time(delay);
        return accel * (sqrtf(t * t + 2.0f * distance / accel) - t);
    }

    // The largest speed in m/s toward an obstacle now. distance is the distance
    // to it less the margin, in m. flown is the speed to it that the vehicle
    // flies now, from toward_speed(). The vehicle flies on with this speed for
    // the delay, and then it slows: flown * delay + speed^2 / (2 * accel) <=
    // distance. stop_speed() alone uses the lower speed for the delay, and a
    // slow vehicle then passes the margin
    static float speed_at_distance(float distance, float flown, float delay, float accel)
    {
        const float left = distance - flown * reaction_time(delay);
        if (!is_positive(left) || !is_positive(accel)) {
            return 0.0f;
        }
        const float speed = stop_speed(distance, delay, accel);
        const float speed_flown = sqrtf(2.0f * accel * left);
        return speed < speed_flown ? speed : speed_flown;
    }

    // The speed to an obstacle for speed_at_distance(), never negative: a
    // vehicle that flies away or along the obstacle does not become slow. good
    // is false if there is no velocity estimate. Then the larger one of the
    // flown and the commanded speed counts, if it is a number
    static float toward_speed(bool good, float flown, float commanded)
    {
        float speed = 0.0f;
        if (isfinite(flown) && flown > speed) {
            speed = flown;
        }
        if (!(good && isfinite(flown)) && isfinite(commanded) && commanded > speed) {
            speed = commanded;
        }
        return speed;
    }

    // The speed limit for this time step. When the limit becomes lower in flight,
    // the vehicle slows with 1 m/s/s and not in one step
    static float limit_for_step(float limit, float speed, float dt)
    {
        const float slower = speed - 1.0f * dt;
        return slower > limit ? slower : limit;
    }

    // The part of the drag of Loiter that comes only from the lower speed limit.
    // It is no drag of the air, so the controller must not hold a lean against
    // it. drag is the complete drag, limit < configured
    static float drag_of_limit(float drag, float limit, float configured)
    {
        if (limit >= configured) {
            return 0.0f;
        }
        return drag * (1.0f - limit / configured);
    }
};

/*
  Vortex: the speed limit of Loiter when the obstacle data stops. The vehicle
  must not accelerate by itself while the pilot holds the stick. The last limit
  stays until the pilot demands less speed than the limit one time, or switches
  the stop off.
 */
class AC_Avoid_RangeLimit
{
public:
    // limit: the limit of the good data in m/s, 0 if the data is not good,
    // FLT_MAX if the stop at obstacles is off. demand: the speed that the stick
    // demands. Returns the limit that applies
    float update(float limit, float demand)
    {
        if (is_positive(limit)) {
            held = limit;
        } else if (demand < held) {
            held = FLT_MAX;
        }
        return held;
    }

    void reset() { held = FLT_MAX; }

private:
    float held = FLT_MAX;
};

/*
  Vortex: one text in each flight if the range of the data is too short for a
  stop at AVOID_MARGIN. The vehicle is then slow, and the pilot must know why.
 */
class AC_Avoid_ShortRange
{
public:
    // used: the vehicle is armed, and an obstacle function is on. True: send the text
    bool update(bool used, bool is_short)
    {
        if (!used) {
            told = false;
            return false;
        }
        if (!is_short || told) {
            return false;
        }
        told = true;
        return true;
    }

private:
    bool told = false;
};

/*
  Vortex: one text at the arm if there is no obstacle data, one text when the
  data stops, and one text when it comes back. The vehicle flies with no data as
  a vehicle with no sensor. The data is back when it is good for BACK_MS: a link
  with gaps gives at most one pair of texts in this time.
 */
class AC_Avoid_DataWatch
{
public:
    static constexpr uint16_t BACK_MS = 3000;

    enum class Event : uint8_t {
        NONE,
        ABSENT,     // no data at the arm, or when the pilot switches the stop on
        STOPPED,
        BACK,
    };

    // used: the vehicle is armed, and the stop at obstacles is on
    Event update(uint32_t now_ms, bool used, bool good)
    {
        if (!used) {
            in_use = false;
            stopped = false;
            return Event::NONE;
        }
        const bool start = !in_use;
        in_use = true;
        if (!good) {
            last_bad_ms = now_ms;
            if (stopped) {
                return Event::NONE;
            }
            stopped = true;
            return start ? Event::ABSENT : Event::STOPPED;
        }
        if (stopped && now_ms - last_bad_ms >= BACK_MS) {
            stopped = false;
            return Event::BACK;
        }
        return Event::NONE;
    }

private:
    bool in_use = false;
    bool stopped = false;       // there is no data, and its text came
    uint32_t last_bad_ms = 0;
};
