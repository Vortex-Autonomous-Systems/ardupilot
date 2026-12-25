/*
  Vortex: the rules for obstacle distances (owner ruling of 2026-12-24): slow
  and stop, and never push. The second class gives the texts when the data
  stops and comes back.
 */
#include <AP_gtest.h>

#include <float.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AC_Avoidance/AC_Avoid_ObstacleStop.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_Avoid_ObstacleStop Stop;
typedef AC_Avoid_DataWatch Watch;
typedef Watch::Event Event;

static Vector2f heading(float angle_deg)
{
    return Vector2f(cosf(radians(angle_deg)), sinf(radians(angle_deg)));
}

// ---------------------------------------------------------------------
// the velocity
// ---------------------------------------------------------------------

TEST(ObstacleStop, StraightAtTheObstacle)
{
    const Vector2f ahead(1, 0);
    // the speed goes down to the largest permitted speed
    EXPECT_NEAR(Stop::part(Vector2f(500, 0), ahead, 100), 0.2f, 1e-6f);
    EXPECT_NEAR(Stop::part(Vector2f(500, 0), ahead, 499), 0.998f, 1e-6f);
    // a slow vehicle does not change
    EXPECT_FLOAT_EQ(Stop::part(Vector2f(500, 0), ahead, 500), 1);
    EXPECT_FLOAT_EQ(Stop::part(Vector2f(50, 0), ahead, 100), 1);
    // at the margin or nearer: stop
    EXPECT_FLOAT_EQ(Stop::part(Vector2f(500, 0), ahead, 0), 0);
    EXPECT_FLOAT_EQ(Stop::part(Vector2f(1, 0), ahead, 0), 0);
    EXPECT_FLOAT_EQ(Stop::part(Vector2f(500, 0), ahead, -20), 0);
}

TEST(ObstacleStop, AwayFromTheObstacleIsFree)
{
    // the obstacle is at the margin. Each direction with a part away from it stays open
    for (int16_t angle = -180; angle <= 180; angle += 5) {
        SCOPED_TRACE(angle);
        const float part = Stop::part(heading(angle) * 300, Vector2f(1, 0), 0);
        if (fabsf(angle) < 90) {
            EXPECT_FLOAT_EQ(part, 0);
        } else if (fabsf(angle) > 90) {
            EXPECT_FLOAT_EQ(part, 1);
        }
    }
    EXPECT_FLOAT_EQ(Stop::part(Vector2f(0, 0), Vector2f(1, 0), 0), 1);
    // the same nearer than the margin
    EXPECT_FLOAT_EQ(Stop::part(Vector2f(-10, 0), Vector2f(1, 0), -20), 1);
    EXPECT_FLOAT_EQ(Stop::part(Vector2f(0, 0), Vector2f(1, 0), -20), 1);
}

TEST(ObstacleStop, OnlyTheSpeedTowardTheObstacleCounts)
{
    // 60 degrees from the obstacle: half of the speed is toward it
    EXPECT_NEAR(Stop::part(heading(60) * 400, Vector2f(1, 0), 100), 0.5f, 1e-5f);
    EXPECT_NEAR(Stop::part(heading(60) * 400, Vector2f(1, 0), 201), 1, 1e-5f);
    // the same with the obstacle in each direction
    for (int16_t obstacle = 0; obstacle < 360; obstacle += 15) {
        EXPECT_NEAR(Stop::part(heading(obstacle + 60) * 400, heading(obstacle), 100), 0.5f, 1e-4f) << obstacle;
        EXPECT_NEAR(Stop::part(heading(obstacle - 60) * 400, heading(obstacle), 100), 0.5f, 1e-4f) << obstacle;
    }
}

/*
  The property of the ruling. Each velocity, with three obstacles in different
  directions, used as AC_Avoid::limit_speed_to_obstacles() does it: the result
  has the direction of the demand, it is never faster, and its speed toward each
  obstacle is not more than the permitted speed. A vehicle with no demand gets no
  movement.
 */
TEST(ObstacleStop, NeverAPush)
{
    const float limits[] = { 0, 30, 200 };
    uint32_t stopped = 0;
    uint32_t slowed = 0;
    uint32_t cases = 0;
    for (int16_t wanted = 0; wanted < 360; wanted += 10) {
        for (int16_t first = 0; first < 360; first += 30) {
            for (int16_t second = 0; second < 360; second += 30) {
                for (const float limit1 : limits) {
                    for (const float limit2 : limits) {
                        const Vector2f velocity = heading(wanted) * 500;
                        const Vector2f d[] = { heading(first), heading(second), heading(first + 45) };
                        const float limit[] = { limit1, limit2, 200 };
                        float part = 1;
                        for (uint8_t i = 0; i < 3; i++) {
                            part = MIN(part, Stop::part(velocity, d[i], limit[i]));
                        }
                        ASSERT_GE(part, 0);
                        ASSERT_LE(part, 1);
                        const Vector2f result = velocity * part;
                        ASSERT_GE(result * velocity, 0);
                        for (uint8_t i = 0; i < 3; i++) {
                            ASSERT_LE(result * d[i], limit[i] + 0.1f);
                        }
                        const Vector2f no_demand;
                        ASSERT_TRUE((no_demand * Stop::part(no_demand, d[0], limit1)).is_zero());
                        cases++;
                        stopped += is_zero(part) ? 1 : 0;
                        slowed += (part > 0 && part < 1) ? 1 : 0;
                    }
                }
            }
        }
    }
    // the sweep has each kind of result
    EXPECT_GT(stopped, cases / 10);
    EXPECT_GT(slowed, cases / 10);
    EXPECT_LT(stopped + slowed, cases);
}

// ---------------------------------------------------------------------
// the acceleration of the stick
// ---------------------------------------------------------------------

TEST(ObstacleStop, StickDoesNotPushPastTheStop)
{
    // the full stick forward: nothing remains
    EXPECT_NEAR(Stop::accel_with_no_push(Vector2f(3.5f, 0), Vector2f(2, 0)).length(), 0, 1e-6f);
    EXPECT_NEAR(Stop::accel_with_no_push(heading(37) * 3.5f, heading(37) * 0.01f).length(), 0, 1e-5f);
    // the part to the side stays
    const Vector2f side = Stop::accel_with_no_push(Vector2f(3, 1), Vector2f(5, 0));
    EXPECT_NEAR(side.x, 0, 1e-6f);
    EXPECT_NEAR(side.y, 1, 1e-6f);
}

TEST(ObstacleStop, BrakeOfTheStickStays)
{
    const Vector2f brake = Stop::accel_with_no_push(Vector2f(-2, 0.5f), Vector2f(5, 0));
    EXPECT_FLOAT_EQ(brake.x, -2);
    EXPECT_FLOAT_EQ(brake.y, 0.5f);
    // no velocity: no direction to remove
    const Vector2f start = Stop::accel_with_no_push(Vector2f(3, 1), Vector2f(0, 0));
    EXPECT_FLOAT_EQ(start.x, 3);
    EXPECT_FLOAT_EQ(start.y, 1);
}

TEST(ObstacleStop, AccelerationIsNeverForwardAndNeverLarger)
{
    for (int16_t v = 0; v < 360; v += 15) {
        for (int16_t a = 0; a < 360; a += 15) {
            const Vector2f accel = heading(a) * 3;
            const Vector2f result = Stop::accel_with_no_push(accel, heading(v) * 4);
            EXPECT_LE(result * heading(v), 1e-5f) << v << " " << a;
            EXPECT_LE(result.length(), accel.length() + 1e-5f) << v << " " << a;
        }
    }
}

// the slow down starts from the speed of the vehicle, and never from a speed that it does not have
TEST(ObstacleStop, StartsFromTheFlownSpeed)
{
    const Vector2f demanded = heading(30) * 300;
    EXPECT_NEAR(Stop::flown_part(demanded, demanded), 1, 1e-5f);
    EXPECT_NEAR(Stop::flown_part(demanded, demanded * 0.5f), 0.5f, 1e-5f);
    // the vehicle stands: a new target gives no speed
    EXPECT_FLOAT_EQ(Stop::flown_part(demanded, Vector2f()), 0);
    // faster than the target: not more than the target
    EXPECT_FLOAT_EQ(Stop::flown_part(demanded, demanded * 2), 1);
    // a movement away from the target, or across it
    EXPECT_FLOAT_EQ(Stop::flown_part(demanded, demanded * -1), 0);
    EXPECT_NEAR(Stop::flown_part(demanded, heading(120) * 300), 0, 1e-5f);
    EXPECT_FLOAT_EQ(Stop::flown_part(Vector2f(), demanded), 0);
}

// ---------------------------------------------------------------------
// the speed for the range of the data
// ---------------------------------------------------------------------

TEST(ObstacleRange, SpeedOfEachRange)
{
    // the margin is 2 m, the deceleration 3 m/s/s
    const struct {
        float range;
        float speed;
    } table[] = { { 5, 2.20f }, { 10, 4.55f }, { 15, 6.33f }, { 20, 7.82f }, { 30, 10.31f }, { 40, 12.39f } };
    for (const auto &row : table) {
        EXPECT_NEAR(Stop::speed_for_range(row.range, 2, 1, 3), row.speed, 0.01f) << row.range;
    }
}

TEST(ObstacleRange, StopsInTheDistance)
{
    float last = 0;
    for (float distance = 2; distance < 100; distance += 0.5f) {
        for (const float accel : { 0.5f, 1.0f, 2.5f, 3.0f }) {
            const float speed = Stop::speed_for_range(distance, 0, 1, accel);
            if (speed > 1) {
                // one second with no change, then the deceleration
                EXPECT_NEAR(speed + speed * speed / (2 * accel), distance, 0.01f) << distance << " " << accel;
            }
        }
        // a longer range is never slower
        EXPECT_GE(Stop::speed_for_range(distance, 0, 1, 3), last);
        last = Stop::speed_for_range(distance, 0, 1, 3);
    }
    // AVOID_ACCEL_MAX and the acceleration of the mode: the smaller one applies. 0 is no limit
    EXPECT_FLOAT_EQ(Stop::accel_max(3, 5), 3);
    EXPECT_FLOAT_EQ(Stop::accel_max(3, 2), 2);
    EXPECT_FLOAT_EQ(Stop::accel_max(0, 5), 5);
    EXPECT_FLOAT_EQ(Stop::accel_max(-1, 5), 5);
    // a vehicle with a slow reaction flies slower: 30 m of range, 2 m of margin
    EXPECT_NEAR(Stop::speed_for_range(30, 2, 1, 3), 10.31f, 0.01f);
    EXPECT_NEAR(Stop::speed_for_range(30, 2, 2, 3), 8.28f, 0.01f);
    EXPECT_NEAR(Stop::speed_for_range(30, 2, 2, 1.5f), 6.64f, 0.01f);
}

TEST(ObstacleRange, ShortRangeIsSlowAndNeverStops)
{
    for (const float margin : { 0.0f, 1.0f, 2.0f, 10.0f }) {
        for (const float accel : { 0.5f, 1.0f, 3.0f, 9.0f }) {
            for (const float delay : { 0.3f, 1.0f, 3.0f }) {
                float last = 0;
                for (float range = 0.01f; range < 15; range += 0.02f) {
                    const float speed = Stop::speed_for_range(range, margin, delay, accel);
                    // never 0, and a longer range is never slower
                    ASSERT_GE(speed, 0.2f) << range;
                    ASSERT_GE(speed, last - 1e-4f) << range << " " << margin << " " << accel << " " << delay;
                    last = speed;
                    if (speed > 0.201f) {
                        // the vehicle always stops in the range
                        ASSERT_LE(speed * delay + speed * speed / (2 * accel), range + 0.01f) << range << " " << margin << " " << accel << " " << delay;
                    }
                    if (Stop::range_is_short(range, margin, delay, accel)) {
                        // the pilot gets the text, and the vehicle is slow
                        ASSERT_LE(speed, 1.0f) << range;
                    } else {
                        ASSERT_GE(speed, 1.0f) << range;
                    }
                }
            }
        }
    }
    // the defaults: 1 m/s needs 1.17 m more than the margin
    EXPECT_TRUE(Stop::range_is_short(3.16f, 2, 1, 3));
    EXPECT_FALSE(Stop::range_is_short(3.17f, 2, 1, 3));
    EXPECT_FLOAT_EQ(Stop::speed_for_range(3, 2, 1, 3), 1);
    EXPECT_NEAR(Stop::speed_for_range(1, 2, 1, 3), 0.873f, 0.001f);
    // wrong values are slow and not fast
    EXPECT_FLOAT_EQ(Stop::speed_for_range(-1, 2, 1, 3), 0.2f);
    EXPECT_FLOAT_EQ(Stop::speed_for_range(20, 2, 1, 0), 0.2f);
    EXPECT_FLOAT_EQ(Stop::speed_for_range(20, 2, 1, -1), 0.2f);
    // a delay that is not set (0), a negative one and one that is not a number give the speed of 5 s: 3.25 m/s, and not
    // the 10.1 m/s of 0.1 s
    for (const float delay : { 0.0f, -0.1f, -5.0f, float(NAN) }) {
        EXPECT_NEAR(Stop::speed_for_range(20, 2, delay, 3), 3.248f, 0.01f) << delay;
        EXPECT_FLOAT_EQ(Stop::speed_for_range(20, 2, delay, 3), Stop::speed_for_range(20, 2, 5, 3)) << delay;
        // the vehicle flies 2 m/s toward an obstacle 9 m away: it needs 10 m for the delay, so it stops now
        EXPECT_FLOAT_EQ(Stop::speed_at_distance(9, 2, delay, 3), 0) << delay;
    }
    // a small value is a value: 0.1 s at least
    EXPECT_FLOAT_EQ(Stop::speed_for_range(20, 2, 0.05f, 3), Stop::speed_for_range(20, 2, 0.1f, 3));
}

TEST(ObstacleRange, OneTextForAShortRange)
{
    AC_Avoid_ShortRange s;
    EXPECT_FALSE(s.update(false, true));
    EXPECT_FALSE(s.update(true, false));
    EXPECT_TRUE(s.update(true, true));
    EXPECT_FALSE(s.update(true, true));
    EXPECT_FALSE(s.update(true, false));
    EXPECT_FALSE(s.update(true, true));
    // the next flight
    EXPECT_FALSE(s.update(false, true));
    EXPECT_TRUE(s.update(true, true));
}

TEST(ObstacleRange, NoStepWhenTheLimitComes)
{
    // 12 m/s, and the limit is 5 m/s now: 7 s
    const float dt = 0.01f;
    float speed = 12;
    uint32_t steps = 0;
    while (speed > 5.0001f && steps < 2000) {
        const float limit = Stop::limit_for_step(5, speed, dt);
        ASSERT_NEAR(limit, MAX(speed - 0.01f, 5.0f), 1e-4f);
        speed = limit;
        steps++;
    }
    EXPECT_NEAR(steps, 700, 2);
    // a slower vehicle gets the limit, and no data gives no limit
    EXPECT_FLOAT_EQ(Stop::limit_for_step(5, 2, dt), 5);
    EXPECT_FLOAT_EQ(Stop::limit_for_step(FLT_MAX, 12, dt), FLT_MAX);
}

TEST(ObstacleRange, DragOfTheLimit)
{
    // Loiter: drag = accel * speed / limit. The part of the air is accel * speed / configured
    const float accel = 3.5f;
    for (const float limit : { 1.0f, 4.55f, 10.0f }) {
        const float speed = limit * 0.8f;
        const float drag = accel * speed / limit;
        EXPECT_NEAR(drag - Stop::drag_of_limit(drag, limit, 12.5f), accel * speed / 12.5f, 1e-4f) << limit;
    }
    // no limit of the range: exactly no change
    EXPECT_FLOAT_EQ(Stop::drag_of_limit(3, 12.5f, 12.5f), 0);
    EXPECT_FLOAT_EQ(Stop::drag_of_limit(3, 20, 12.5f), 0);
}

// AVOID_OBS_STOP 0 gives FLT_MAX for the range. Each number of Loiter is then exactly the number of ArduPilot
TEST(ObstacleRange, OffChangesNothing)
{
    AC_Avoid_RangeLimit l;
    for (const float configured : { 0.2f, 5.0f, 12.5f, 35.0f }) {
        for (const float speed : { 0.0f, 3.0f, 12.5f, 60.0f }) {
            for (const float demand : { 0.0f, 12.5f }) {
                const float limit = Stop::limit_for_step(l.update(FLT_MAX, demand), speed, 0.0025f);
                const float used = MIN(configured, limit);
                // exact, with no tolerance
                EXPECT_TRUE(used >= configured && used <= configured) << configured << " " << speed;
                const float drag = Stop::drag_of_limit(3.5f, used, configured);
                EXPECT_TRUE(drag >= 0.0f && drag <= 0.0f) << configured << " " << speed;
            }
        }
    }
}

TEST(ObstacleRange, LimitStaysWhenTheDataStops)
{
    AC_Avoid_RangeLimit l;
    // no data since the start: no limit, with each stick
    EXPECT_FLOAT_EQ(l.update(0, 12), FLT_MAX);
    // good data, also with less range
    EXPECT_FLOAT_EQ(l.update(8, 12), 8);
    EXPECT_FLOAT_EQ(l.update(5, 12), 5);
    // the data stops, and the stick stays
    EXPECT_FLOAT_EQ(l.update(0, 12), 5);
    EXPECT_FLOAT_EQ(l.update(0, 5), 5);
    // the stick comes back one time. Then the vehicle flies as with no sensor
    EXPECT_FLOAT_EQ(l.update(0, 4.9f), FLT_MAX);
    EXPECT_FLOAT_EQ(l.update(0, 12), FLT_MAX);
    // the data comes back
    EXPECT_FLOAT_EQ(l.update(5, 12), 5);
    // a small stick with good data does not end the limit
    EXPECT_FLOAT_EQ(l.update(5, 1), 5);
    // the switch ends it, and it does not come back with the switch
    EXPECT_FLOAT_EQ(l.update(FLT_MAX, 12), FLT_MAX);
    EXPECT_FLOAT_EQ(l.update(0, 12), FLT_MAX);
    // a new start of the mode ends it
    EXPECT_FLOAT_EQ(l.update(5, 12), 5);
    l.reset();
    EXPECT_FLOAT_EQ(l.update(0, 12), FLT_MAX);
}

// ---------------------------------------------------------------------
// the stop of a slow vehicle
// ---------------------------------------------------------------------

TEST(ObstacleReaction, FlownSpeed)
{
    // a vehicle that flies with the permitted speed: exactly the inequality
    for (const float delay : { 0.5f, 1.0f, 3.0f }) {
        for (float distance = 0.5f; distance < 60; distance += 0.5f) {
            const float speed = Stop::stop_speed(distance, delay, 2);
            EXPECT_NEAR(Stop::speed_at_distance(distance, speed, delay, 2), speed, 0.01f) << distance << " " << delay;
            // a slower vehicle can become as fast as this, and not faster
            EXPECT_NEAR(Stop::speed_at_distance(distance, 0, delay, 2), speed, 1e-4f) << distance << " " << delay;
            // a faster vehicle must slow more
            EXPECT_LT(Stop::speed_at_distance(distance, speed + 0.5f, delay, 2), speed) << distance << " " << delay;
        }
    }
    // it cannot stop any more, and it is at the margin or behind it: 0, and never a push
    EXPECT_FLOAT_EQ(Stop::speed_at_distance(2, 3, 1, 3), 0);
    EXPECT_FLOAT_EQ(Stop::speed_at_distance(0, 0, 1, 3), 0);
    EXPECT_FLOAT_EQ(Stop::speed_at_distance(-1, 0, 1, 3), 0);
    EXPECT_FLOAT_EQ(Stop::speed_at_distance(5, 0, 1, 0), 0);
}

TEST(ObstacleReaction, SpeedToTheObstacle)
{
    // a good estimate: only the speed to the obstacle counts, not the command
    EXPECT_FLOAT_EQ(Stop::toward_speed(true, 3, 9), 3);
    EXPECT_FLOAT_EQ(Stop::toward_speed(true, 0, 9), 0);
    // away from the obstacle
    EXPECT_FLOAT_EQ(Stop::toward_speed(true, -3, 9), 0);
    EXPECT_FLOAT_EQ(Stop::toward_speed(true, -3, -9), 0);
    // no good estimate: the larger one
    EXPECT_FLOAT_EQ(Stop::toward_speed(false, 3, 9), 9);
    EXPECT_FLOAT_EQ(Stop::toward_speed(false, 9, 3), 9);
    EXPECT_FLOAT_EQ(Stop::toward_speed(false, -1, -2), 0);
    // the result is always a number
    for (const float bad : { NAN, INFINITY, -INFINITY }) {
        EXPECT_FLOAT_EQ(Stop::toward_speed(true, bad, 4), 4);
        EXPECT_FLOAT_EQ(Stop::toward_speed(false, bad, 4), 4);
        EXPECT_FLOAT_EQ(Stop::toward_speed(false, 2, bad), 2);
        EXPECT_FLOAT_EQ(Stop::toward_speed(false, bad, bad), 0);
    }
}

// the pilot can always fly away and along the obstacle, at each distance and with each flown speed
TEST(ObstacleReaction, AwayIsAlwaysFree)
{
    const Vector2f north(1, 0);
    for (const float distance : { -2.0f, 0.0f, 0.5f, 10.0f }) {
        for (const float flown : { -3.0f, 0.0f, 5.0f }) {
            const float limit = Stop::speed_at_distance(distance, Stop::toward_speed(true, flown, 0), 2, 3);
            EXPECT_FLOAT_EQ(Stop::part(Vector2f(-4, 0), north, limit), 1) << distance << " " << flown;
            EXPECT_FLOAT_EQ(Stop::part(Vector2f(-4, 3), north, limit), 1) << distance << " " << flown;
            EXPECT_FLOAT_EQ(Stop::part(Vector2f(0, 3), north, limit), 1) << distance << " " << flown;
        }
    }
}

// A closed loop: the pilot holds the full stick at a wall for 90 s. The command
// acts after the real delay, the distance is new each 0.1 s, and the measured
// speed has noise
struct ReactionLoop {
    float nearest = 0;      // the smallest distance to the wall in m
    uint16_t swings = 0;    // the changes of the command of more than 0.2 m/s near the margin
    float arrival_s = -1;   // the time to 1 m before the margin

    ReactionLoop(float range, float margin, float delay, float real_delay, float accel, float noise)
    {
        const float dt = 0.01f;
        const uint16_t num = uint16_t(real_delay / dt + 0.5f);
        const float start = MIN(Stop::speed_for_range(range, margin, delay, accel), 12.5f);
        float pipe[400];
        for (float &p : pipe) {
            p = start;
        }
        float speed = start, command = start, position = 0, left = range - margin, n = 0, extreme = start;
        bool up = false;
        uint32_t seed = 1;
        nearest = range;
        for (uint32_t k = 0; k < 9000; k++) {
            if (k % 10 == 0) {
                left = range - position - margin;
            }
            seed = seed * 1103515245U + 12345U;
            n = 0.98f * n + 0.2f * noise * (float((seed >> 16) & 0x7fff) / 16383.5f - 1.0f);
            // the limit of ArduPilot with a gain of 1 and 1 m/s/s
            const float ardupilot = left <= 0 ? 0 : (left > 1 ? sqrtf(2 * (left - 0.5f)) : left);
            const float flown = Stop::toward_speed(true, speed + n, 0);
            const float limit = MIN(MIN(ardupilot, Stop::speed_at_distance(left, flown, delay, accel)), start);
            command = limit < command ? MAX(limit, command - accel * dt) : MIN(limit, command + accel * dt);
            const float acts = pipe[k % num];
            pipe[k % num] = command;
            speed = acts < speed ? MAX(acts, speed - accel * dt) : MIN(acts, speed + accel * dt);
            position += speed * dt;
            nearest = MIN(nearest, range - position);
            if (left >= 1) {
                continue;
            }
            if (arrival_s < 0) {
                arrival_s = k * dt;
                extreme = command;
            }
            extreme = up ? MAX(extreme, command) : MIN(extreme, command);
            if (fabsf(command - extreme) > 0.2f) {
                up = !up;
                extreme = command;
                swings++;
            }
        }
    }
};

static const struct {
    float delay, accel;
} reaction_vehicles[] = {
    { 0.3f, 3 }, { 0.5f, 3 }, { 1, 3 }, { 1, 1.5f }, { 1.5f, 3 }, { 2, 3 }, { 2, 1.5f }, { 3, 1 }
};

// the same loop in Python gives 1.88 m at least with a margin of 2 m, and 1.51 m for 3 s with 5 m of range. There the
// smallest speed of 1 m/s is too fast. It gives 4 swings at most
TEST(ObstacleReaction, StopsWithTheMeasuredDelay)
{
    for (const float range : { 5.0f, 10.0f, 20.0f, 30.0f }) {
        for (const auto &v : reaction_vehicles) {
            // the setup has 25 % more than the measurement
            for (const float noise : { 0.0f, 0.3f, 0.6f }) {
                const ReactionLoop loop(range, 2, 1.25f * v.delay, v.delay, v.accel, noise);
                EXPECT_GT(loop.nearest, v.delay > 2.5f && range < 6 ? 1.4f : 1.8f) << range << " m, " << v.delay << " s, " << v.accel << ", noise " << noise;
                EXPECT_LE(loop.swings, 6) << range << " m, " << v.delay << " s, " << v.accel << ", noise " << noise;
                // it comes to the margin: 13.6 s at most
                EXPECT_GE(loop.arrival_s, 0) << range << " m, " << v.delay << " s, " << v.accel << ", noise " << noise;
                EXPECT_LT(loop.arrival_s, 16) << range << " m, " << v.delay << " s, " << v.accel << ", noise " << noise;
            }
            // the exact value: no contact, with less than the full margin (1.37 m in Python)
            EXPECT_GT(ReactionLoop(range, 2, v.delay, v.delay, v.accel, 0).nearest, 1.2f) << range << " m, " << v.delay << " s, " << v.accel;
        }
    }
}

// a value that is too small is dangerous with each rule: 2 s, and the setup has 1 s
TEST(ObstacleReaction, DelayThatIsTooSmallHits)
{
    EXPECT_LT(ReactionLoop(30, 2, 1, 2, 3, 0).nearest, -5);
    EXPECT_GT(ReactionLoop(30, 2, 2.5f, 2, 3, 0).nearest, 1.8f);
}

// ---------------------------------------------------------------------
// the texts
// ---------------------------------------------------------------------

TEST(ObstacleDataWatch, OneTextForEachChange)
{
    Watch w;
    uint32_t now = 1000;
    for (; now < 10000; now += 333) {
        ASSERT_EQ(Event::NONE, w.update(now, true, true));
    }
    EXPECT_EQ(Event::STOPPED, w.update(now, true, false));
    const uint32_t end = now + 60000;
    for (; now < end; now += 333) {
        ASSERT_EQ(Event::NONE, w.update(now, true, false));
    }
    const uint32_t last_bad = now - 333;
    EXPECT_EQ(Event::NONE, w.update(last_bad + 2999, true, true));
    EXPECT_EQ(Event::BACK, w.update(last_bad + 3000, true, true));
    EXPECT_EQ(Event::NONE, w.update(last_bad + 3001, true, true));
    EXPECT_EQ(Event::NONE, w.update(last_bad + 90000, true, true));
    // the next stop has its own text
    EXPECT_EQ(Event::STOPPED, w.update(last_bad + 90333, true, false));
}

TEST(ObstacleDataWatch, GapsGiveNoFloodOfTexts)
{
    // the data is bad for one check in each second, for one minute
    Watch w;
    uint32_t texts = 0;
    for (uint32_t i = 0; i < 180; i++) {
        texts += w.update(5000 + i * 333, true, i % 3 != 0) != Event::NONE ? 1 : 0;
    }
    EXPECT_EQ(texts, 1U);
}

TEST(ObstacleDataWatch, OnlyWhileItIsUsed)
{
    Watch w;
    // on the ground, or with the switch of the pilot off: no text
    EXPECT_EQ(Event::NONE, w.update(1000, false, false));
    EXPECT_EQ(Event::NONE, w.update(9000, false, true));
    // the arm, or the switch goes on, with no data: one text, and it is not the text of a stop
    EXPECT_EQ(Event::ABSENT, w.update(10000, true, false));
    EXPECT_EQ(Event::NONE, w.update(10333, true, false));
    // the disarm ends it with no text. The next flight starts new
    EXPECT_EQ(Event::NONE, w.update(11000, false, false));
    EXPECT_EQ(Event::NONE, w.update(20000, true, true));
    EXPECT_EQ(Event::NONE, w.update(30000, true, true));
    EXPECT_EQ(Event::STOPPED, w.update(30333, true, false));
    // each arm with no data has its text
    EXPECT_EQ(Event::NONE, w.update(31000, false, false));
    EXPECT_EQ(Event::ABSENT, w.update(32000, true, false));
    EXPECT_EQ(Event::NONE, w.update(33000, false, false));
    EXPECT_EQ(Event::ABSENT, w.update(34000, true, false));
}

TEST(ObstacleDataWatch, DataComesAfterTheArm)
{
    Watch w;
    EXPECT_EQ(Event::ABSENT, w.update(1000, true, false));
    EXPECT_EQ(Event::NONE, w.update(3999, true, true));
    EXPECT_EQ(Event::BACK, w.update(4000, true, true));
    EXPECT_EQ(Event::STOPPED, w.update(5000, true, false));
}

TEST(ObstacleDataWatch, MillisecondCounterWrap)
{
    Watch w;
    const uint32_t start = UINT32_MAX - 1000;
    EXPECT_EQ(Event::ABSENT, w.update(start, true, false));
    EXPECT_EQ(Event::NONE, w.update(start + 2999, true, true));
    EXPECT_EQ(Event::BACK, w.update(start + 3000, true, true));
}

AP_GTEST_MAIN()
