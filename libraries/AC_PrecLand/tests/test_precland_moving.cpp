/*
  Vortex: a landing on a target that moves (PLND_OPTIONS bit 0). The numbers
  are here as values, and not as names of the header: a test must fail when
  somebody changes them.
 */
#include <AP_gtest.h>

#include <fenv.h>
#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_PrecLand/AC_PrecLand_Limit.h>
#include <AC_PrecLand/PosVelEKF.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_PrecLand_Limit Limit;
typedef Limit::Refusal Refusal;
typedef Limit::Rangefinder Rangefinder;
typedef Limit::Moving Moving;

// the fence of the tests: the ground with less than fence_north_m to the north
static float fence_north_m;
static uint32_t fence_checks;
static float farthest_north_m;

static bool way_in_fence(const Vector2p &from, const Vector2p &to)
{
    fence_checks++;
    farthest_north_m = MAX(farthest_north_m, float(to.x));
    return from.x < fence_north_m && to.x < fence_north_m;
}

// A vehicle in a landing, with a loop of 10 ms. The target moves with
// pad_vel, and the vehicle is always at the target less offset
class MovingLanding : public testing::Test
{
protected:
    void SetUp() override
    {
        fence_north_m = 10000;
        fence_checks = 0;
        farthest_north_m = -10000;
        values = Limit::limits(5, 20, 1, 1, 0.5, 0.5);
        moving_values = Limit::moving_limits(6, 200, 0.5, 0.3, values);
        begin();
    }

    // A landing starts at 100 m north and 200 m east of the EKF origin. The
    // target comes to this place. stable: its velocity was stable for 990 ms,
    // so the landing uses it in the next loop
    void begin(bool stable = true)
    {
        limit.start(false);
        pad = Vector2p(100, 200);
        offset = Vector2f(0, 0);
        error = Vector2f(0, 0);
        measures = true;
        limit.update(vehicle(), 0, false, values);
        target = Limit::Target {};
        target.height_m = 10;
        target.rangefinder = Rangefinder::GOOD;
        target.rangefinder_m = 100;
        target.way_in_fence = way_in_fence;
        data = Limit::MovingTarget {};
        data.vel_ne_ms = pad_vel;
        data.vehicle_vel_ne_ms = pad_vel;
        data.accel_mss = 2.5;
        data.jerk_msss = 5;
        data.fence_limits = true;
        data.descent_waits = true;
        if (stable) {
            pad -= pad_vel.topostype();
            run(1, Moving::NO_USE);
        }
    }

    Vector2p vehicle() const { return pad - offset.topostype(); }

    // one loop with the data as it is
    Moving step()
    {
        now_ms += 10;
        pad += (pad_vel * 0.01f).topostype();
        target.pos_ne_m = pad + error.topostype();
        if (measures) {
            data.measured_ms = now_ms;
        }
        return limit.use_moving(now_ms, vehicle(), target, data, values, moving_values);
    }

    void run(float seconds, Moving want)
    {
        for (uint32_t i = 0; i < uint32_t(seconds * 100); i++) {
            ASSERT_EQ(int(step()), int(want)) << i;
        }
    }

    // the loops until a refusal, in s
    float time_to_refusal(Refusal reason)
    {
        for (uint32_t i = 0; i < 10000; i++) {
            if (step() == Moving::NO_USE) {
                EXPECT_EQ(int(limit.reason()), int(reason));
                return i * 0.01f;
            }
        }
        ADD_FAILURE() << "no refusal";
        return 100;
    }

    void expect_refused(Refusal reason)
    {
        EXPECT_EQ(int(step()), int(Moving::NO_USE));
        EXPECT_EQ(int(limit.take_new_refusal()), int(reason));
        EXPECT_EQ(int(limit.take_new_refusal()), int(Refusal::NONE));
    }

    // the target is this low
    void set_height(float height_m)
    {
        target.height_m = height_m;
        target.rangefinder_m = height_m;
    }

    Limit limit;
    Limit::Limits values;
    Limit::MovingLimits moving_values;
    Limit::Target target;
    Limit::MovingTarget data;
    Vector2p pad;
    Vector2f pad_vel { 3, 4 };
    Vector2f offset;            // from the vehicle to the target
    Vector2f error;             // of the position data
    bool measures = true;       // each loop has a new measurement
    uint32_t now_ms = 5000;
};

TEST_F(MovingLanding, FollowsTheTarget)
{
    // 5 m/s for 30 s: 150 m
    run(30, Moving::FOLLOW);
    EXPECT_FALSE(limit.ended());
    EXPECT_NEAR(limit.target_velocity().x, 3, 0.001);
    EXPECT_NEAR(limit.target_velocity().y, 4, 0.001);
    EXPECT_FALSE(limit.last_part_started());
    EXPECT_FALSE(limit.waits_at_height());
}

TEST_F(MovingLanding, AFixedTargetIsAlsoPermitted)
{
    pad_vel = Vector2f(0, 0);
    begin();
    run(30, Moving::FOLLOW);
}

TEST_F(MovingLanding, NotSetUp)
{
    moving_values = Limit::moving_limits(0, 200, 0.5, 0.3, values);
    expect_refused(Refusal::NOT_SET_UP);
    // also a target that does not move
    pad_vel = Vector2f(0, 0);
    begin();
    expect_refused(Refusal::NOT_SET_UP);
}

TEST_F(MovingLanding, CutOffIsFirst)
{
    run(1, Moving::FOLLOW);
    target.cut_off = true;
    data.fence_limits = false;
    expect_refused(Refusal::CUT_OFF);
    limit.start(false);
    moving_values = Limit::moving_limits(0, 200, 0.5, 0.3, values);
    expect_refused(Refusal::CUT_OFF);
}

// the station can load a new fence in the landing
TEST_F(MovingLanding, NoFence)
{
    run(1, Moving::FOLLOW);
    for (uint8_t i = 0; i < 5; i++) {
        data.fence_limits = false;
        run(0.99, Moving::NO_USE);
        EXPECT_FALSE(limit.ended());
        data.fence_limits = true;
        run(0.1, Moving::FOLLOW);
    }
    data.fence_limits = false;
    run(1, Moving::NO_USE);
    EXPECT_FALSE(limit.ended());
    expect_refused(Refusal::NO_FENCE);
}

TEST_F(MovingLanding, NothingBeforeTheFirstGoodReading)
{
    for (const Rangefinder state : { Rangefinder::NONE, Rangefinder::HIGH, Rangefinder::LOW }) {
        begin(false);
        target.rangefinder = state;
        run(5, Moving::NO_USE);
        EXPECT_FALSE(limit.ended()) << int(state);
        target.rangefinder = Rangefinder::GOOD;
        run(1, Moving::NO_USE);
        EXPECT_EQ(int(step()), int(Moving::FOLLOW));
    }
}

TEST_F(MovingLanding, GapOfTheRangefinder)
{
    run(1, Moving::FOLLOW);
    target.rangefinder = Rangefinder::NONE;
    run(1, Moving::NO_USE);
    EXPECT_FALSE(limit.ended());
    expect_refused(Refusal::NO_RANGEFINDER);
}

TEST_F(MovingLanding, StartPoint)
{
    // the vehicle comes from the other side: it first stops, or it first has
    // the velocity of the target
    limit.start(false);
    data.vehicle_vel_ne_ms = Vector2f(-3, -4);
    run(1, Moving::NO_USE);
    EXPECT_FALSE(limit.ended());
    data.vehicle_vel_ne_ms = Vector2f(3, 2.9);
    run(1, Moving::NO_USE);
    data.vehicle_vel_ne_ms = Vector2f(3, 3.1);
    // the track of the target starts here
    run(1, Moving::NO_USE);
    run(1, Moving::FOLLOW);
}

TEST_F(MovingLanding, DistanceIsFromTheVehicle)
{
    offset = Vector2f(4.9, 0);
    run(5, Moving::FOLLOW);
    offset = Vector2f(5.1, 0);
    expect_refused(Refusal::TOO_FAR);
}

TEST_F(MovingLanding, WayIsFromTheStartPoint)
{
    moving_values = Limit::moving_limits(6, 50, 0.5, 0.3, values);
    // 50 m at 5 m/s
    EXPECT_NEAR(time_to_refusal(Refusal::WAY), 10, 0.1);

    // with 0 the distance limit applies: 5 m
    begin();
    moving_values = Limit::moving_limits(6, 0, 0.5, 0.3, values);
    EXPECT_NEAR(time_to_refusal(Refusal::WAY), 1, 0.05);
}

TEST_F(MovingLanding, JumpIsFromThePredictedPlace)
{
    run(5, Moving::FOLLOW);
    error = Vector2f(0, 0.9);
    EXPECT_EQ(int(step()), int(Moving::FOLLOW));
    begin();
    run(5, Moving::FOLLOW);
    error = Vector2f(0, 1.1);
    expect_refused(Refusal::JUMP);
}

// the target stops at once: after 0.2 s it is 1 m from the predicted place
TEST_F(MovingLanding, SuddenStopIsAJump)
{
    run(5, Moving::FOLLOW);
    pad_vel = Vector2f(0, 0);
    data.vel_ne_ms = pad_vel;
    EXPECT_NEAR(time_to_refusal(Refusal::JUMP), 0.22, 0.05);
}

// the position and the velocity do not agree
TEST_F(MovingLanding, FalseVelocityIsAJump)
{
    pad_vel = Vector2f(0, 0);
    begin();
    run(5, Moving::FOLLOW);
    data.vel_ne_ms = Vector2f(3, 0);
    // The reference gets 0.5 m/s in each second, and it can correct 0.5 m/s.
    // From 1 s its error is 0.25 * (t - 1)^2
    EXPECT_NEAR(time_to_refusal(Refusal::JUMP), 3, 0.1);
    EXPECT_LT(limit.target_velocity().length(), 1.8);
}

TEST_F(MovingLanding, AccelerationOfTheTarget)
{
    // 0.4 m/s/s is less than the limit
    pad_vel = Vector2f(0, 0);
    begin();
    for (uint16_t i = 0; i < 1000; i++) {
        pad_vel.x += 0.004;
        data.vel_ne_ms = pad_vel;
        data.vehicle_vel_ne_ms = pad_vel;
        ASSERT_EQ(int(step()), int(Moving::FOLLOW)) << i;
    }
    // 3 m/s/s is not
    pad_vel = Vector2f(0, 0);
    begin();
    uint16_t loops = 0;
    while (loops < 1000) {
        pad_vel.x += 0.03;
        data.vel_ne_ms = pad_vel;
        data.vehicle_vel_ne_ms = pad_vel;
        if (step() == Moving::NO_USE) {
            break;
        }
        loops++;
    }
    EXPECT_LT(loops, 150);
    expect_refused(Refusal::JUMP);
}

TEST_F(MovingLanding, TooFast)
{
    moving_values = Limit::moving_limits(4, 200, 0.5, 0.3, values);
    expect_refused(Refusal::TOO_FAST);

    // slowly from 3 m/s to more than 4 m/s
    pad_vel = Vector2f(3, 0);
    begin();
    uint16_t loops = 0;
    while (loops < 1000) {
        pad_vel.x += 0.003;
        data.vel_ne_ms = pad_vel;
        if (step() == Moving::NO_USE) {
            break;
        }
        loops++;
    }
    EXPECT_NEAR(pad_vel.x, 4, 0.01);
    expect_refused(Refusal::TOO_FAST);
}

// before the track is stable, no limit applies
TEST_F(MovingLanding, NoRefusalBeforeTheTrackIsStable)
{
    begin(false);
    offset = Vector2f(50, 0);
    fence_north_m = 0;
    moving_values = Limit::moving_limits(1, 1, 0.5, 0.3, values);
    run(0.9, Moving::NO_USE);
    EXPECT_FALSE(limit.ended());
    EXPECT_EQ(fence_checks, 0U);
    // and then each limit applies at once
    run(0.1, Moving::NO_USE);
    EXPECT_FALSE(limit.ended());
    expect_refused(Refusal::TOO_FAR);
}

// the velocity of the estimate changes by 1.6 m/s, ten times in each second
TEST_F(MovingLanding, ATrackThatNeverGetsStableHasAnEnd)
{
    pad_vel = Vector2f(3, 0);
    begin(false);
    uint16_t loops = 0;
    while (loops < 5000 && !limit.ended()) {
        data.vel_ne_ms.x = (loops / 10) % 2 == 0 ? 2.2f : 3.8f;
        ASSERT_EQ(int(step()), int(Moving::NO_USE)) << loops;
        loops++;
    }
    // PLND_LIM_TIME
    EXPECT_NEAR(loops, 2000, 5);
    expect_refused(Refusal::TIME);
}

// the position of the estimate changes by 0.8 m, two times in each second
TEST_F(MovingLanding, APositionThatIsNotStable)
{
    begin(false);
    for (uint16_t i = 0; i < 500; i++) {
        error.y = (i / 50) % 2 == 0 ? 0.0f : 0.8f;
        ASSERT_EQ(int(step()), int(Moving::NO_USE)) << i;
    }
    EXPECT_FALSE(limit.ended());
    error.y = 0;
    run(1, Moving::NO_USE);
    run(1, Moving::FOLLOW);
}

// With no new measurement for 2 s the target can have 1 m/s more, and it can
// be 1 m farther: 0.5 * 0.5 m/s/s * (2 s)^2. The limit is then 2 m
TEST_F(MovingLanding, AGapInTheMeasurements)
{
    for (const float error_m : { 1.9f, 2.1f }) {
        begin();
        run(1, Moving::FOLLOW);
        measures = false;
        run(1.99, Moving::FOLLOW);
        measures = true;
        error = Vector2f(error_m * 0.6f, error_m * 0.8f);
        data.vel_ne_ms = pad_vel * 1.18f;
        if (error_m > 2) {
            expect_refused(Refusal::JUMP);
            continue;
        }
        EXPECT_EQ(int(step()), int(Moving::FOLLOW));
        EXPECT_NEAR(limit.target_velocity().length(), 5.9, 0.001);
    }
    // a longer gap permits no more
    begin();
    run(1, Moving::FOLLOW);
    measures = false;
    run(4, Moving::FOLLOW);
    measures = true;
    error = Vector2f(0, 2.1);
    expect_refused(Refusal::JUMP);
}

// The estimator of AC_PrecLand with a target on a line to the north. It uses
// the same equations and values: 400 Hz, the start with a target that does
// not move, the rule for a value that does not agree, and 2 s with no output
class Estimator
{
public:
    explicit Estimator(uint32_t init_ms) : no_output_ms(init_ms) {}

    // one loop of 2.5 ms. measured: a new measurement
    void update(uint32_t now_ms, bool measured, float pos_m)
    {
        const float pos_var = 0.1f * 0.1f;  // 8 m above the target
        if (!started) {
            started = true;
            start_ms = now_ms;
            measured_ms = now_ms;
            ekf.init(pos_m, pos_var, 0, 2.0f * 2.0f);
            return;
        }
        ekf.predict(0.0025f, 0, 2.5f * 0.0025f);
        if (!measured) {
            return;
        }
        if (ekf.getPosNIS(pos_m, pos_var) < 3.0f || rejected >= 3) {
            rejected = 0;
            measured_ms = now_ms;
            ekf.fusePos(pos_m, pos_var);
        } else {
            rejected++;
        }
    }

    bool has_output(uint32_t now_ms) const { return started && now_ms - start_ms >= no_output_ms; }

    PosVelEKF ekf {};
    uint32_t measured_ms = 0;

private:
    bool started = false;
    uint32_t start_ms = 0;
    uint32_t no_output_ms;
    uint8_t rejected = 0;
};

// The estimate starts with 0 m/s. With 2 s and with no time before its first
// output the landing uses the target only with the correct velocity, and a
// correct target never jumps
TEST_F(MovingLanding, EstimateThatStartsWithATargetAtRest)
{
    moving_values = Limit::moving_limits(10, 300, 0.5, 0.3, values);
    // the estimate can go over 10 m/s by some mm/s
    moving_values.speed_ms = 10.5;
    for (const uint32_t init_ms : { 2000U, 0U }) {
        for (const float speed : { 1.0f, 3.0f, 6.0f, 10.0f }) {
            begin(false);
            Estimator estimator(init_ms);
            float first_use_s = 0;
            for (uint32_t i = 0; i < 4000; i++) {
                const float time_s = i * 0.0025f;
                const uint32_t loop_ms = now_ms + (i * 5) / 2;
                // 20 measurements in each second
                estimator.update(loop_ms, i % 20 == 0, speed * time_s);
                if (!estimator.has_output(loop_ms)) {
                    continue;
                }
                target.pos_ne_m = Vector2p(100 + estimator.ekf.getPos(), 200);
                data.vel_ne_ms = Vector2f(estimator.ekf.getVel(), 0);
                data.vehicle_vel_ne_ms = Vector2f(speed, 0);
                data.measured_ms = estimator.measured_ms;
                const Moving state = limit.use_moving(loop_ms, Vector2p(100 + speed * time_s, 200), target, data, values, moving_values);
                ASSERT_FALSE(limit.ended()) << speed << " m/s, " << time_s << " s, reason " << int(limit.reason());
                if (first_use_s > 0) {
                    ASSERT_EQ(int(state), int(Moving::FOLLOW)) << speed << " m/s, " << time_s << " s";
                } else if (state == Moving::FOLLOW) {
                    first_use_s = time_s;
                }
                if (state == Moving::FOLLOW) {
                    ASSERT_NEAR(limit.target_velocity().x, speed, 0.1) << speed << " m/s, " << time_s << " s";
                }
            }
            EXPECT_GE(first_use_s, init_ms * 0.001f + 0.99f) << speed;
            EXPECT_LE(first_use_s, init_ms * 0.001f + 1.6f) << speed;
            now_ms += 20000;
        }
    }
}

// ---- a new try after a loss (AC_PrecLand_Lost) ----

// the target must come back near the place that the lost track predicts
TEST_F(MovingLanding, ANewTryNeedsTheLostTarget)
{
    for (const float error_m : { 0.0f, 4.0f, 12.0f }) {
        begin();
        run(1, Moving::FOLLOW);
        limit.no_target(true);
        EXPECT_TRUE(limit.ended());
        limit.start_try();
        EXPECT_FALSE(limit.ended());
        // no data for 3 s
        for (uint16_t i = 0; i < 300; i++) {
            now_ms += 10;
            pad += (pad_vel * 0.01f).topostype();
            limit.no_target(true);
        }
        EXPECT_FALSE(limit.ended());
        pad.x += error_m;
        run(1, Moving::NO_USE);
        if (error_m < 5) {
            // after 4 s the limit is 1 m + 0.5 * 0.5 m/s/s * (4 s)^2 = 5 m
            run(1, Moving::FOLLOW);
            continue;
        }
        expect_refused(Refusal::JUMP);
        // the track of the false target does not replace the lost one
        limit.start_try();
        run(1, Moving::NO_USE);
        expect_refused(Refusal::JUMP);
    }
}

// each refusal can start a new try, and the way has one limit
TEST_F(MovingLanding, ANewTryKeepsTheStartPoint)
{
    moving_values = Limit::moving_limits(6, 50, 0.5, 0.3, values);
    begin();
    run(5, Moving::FOLLOW);
    target.cut_off = true;
    expect_refused(Refusal::CUT_OFF);
    limit.start_try();
    target.cut_off = false;
    run(1, Moving::NO_USE);
    // 50 m at 5 m/s, and 6 s are over
    EXPECT_NEAR(time_to_refusal(Refusal::WAY), 4, 0.1);
}

// a rangefinder that gave a height before can be above its range in the hold
TEST_F(MovingLanding, ANewTryKeepsTheReading)
{
    run(1, Moving::FOLLOW);
    limit.no_target(true);
    limit.start_try();
    target.rangefinder = Rangefinder::HIGH;
    run(1, Moving::NO_USE);
    run(1, Moving::FOLLOW);
}

TEST_F(MovingLanding, FliesToThePredictedPlace)
{
    Vector2f vel;
    const Vector2p here(100, 200);
    EXPECT_FALSE(limit.lost_velocity(now_ms, here, way_in_fence, data, values, moving_values, 1, 10, vel));
    run(1, Moving::FOLLOW);
    const Vector2p last = pad;
    const uint32_t last_ms = now_ms;
    limit.no_target(true);
    limit.start_try();
    // after 2 s the target is 10 m farther
    const Vector2p place = last + (pad_vel * 2.0f).topostype();
    ASSERT_TRUE(limit.lost_velocity(last_ms + 2000, place, way_in_fence, data, values, moving_values, 1, 10, vel));
    EXPECT_NEAR(vel.x, 3, 0.01);
    EXPECT_NEAR(vel.y, 4, 0.01);
    ASSERT_TRUE(limit.lost_velocity(last_ms + 2000, place - Vector2p(3, 0), way_in_fence, data, values, moving_values, 1, 10, vel));
    EXPECT_NEAR(vel.x, 4, 0.01);
    // a place that is out of the fence, or too far from the start point
    fence_north_m = 50;
    EXPECT_FALSE(limit.lost_velocity(last_ms + 2200, place, way_in_fence, data, values, moving_values, 1, 10, vel));
    fence_north_m = 10000;
    EXPECT_TRUE(limit.lost_velocity(last_ms + 2400, place, way_in_fence, data, values, moving_values, 1, 10, vel));
    // 200 m at 5 m/s
    EXPECT_FALSE(limit.lost_velocity(last_ms + 40000, place, way_in_fence, data, values, moving_values, 1, 10, vel));
    // the pilot moves the landing point: there is no predicted place any more
    limit.update(vehicle(), 0, true, values);
    EXPECT_FALSE(limit.lost_velocity(last_ms + 2600, place, way_in_fence, data, values, moving_values, 1, 10, vel));
}

// the noise of the estimate: 0.2 m and 0.5 m/s
TEST_F(MovingLanding, NoiseIsNoRefusal)
{
    for (uint16_t i = 0; i < 3000; i++) {
        error = Vector2f(0.2f * sinf(i * 0.37f), 0.2f * cosf(i * 0.53f));
        data.vel_ne_ms = pad_vel + Vector2f(0.5f * sinf(i * 0.41f), 0.5f * cosf(i * 0.29f));
        ASSERT_EQ(int(step()), int(Moving::FOLLOW)) << i;
        // the vehicle does not get this noise
        EXPECT_LT((limit.target_velocity() - pad_vel).length(), 0.55);
    }
}

TEST_F(MovingLanding, FenceAheadOfTheTarget)
{
    pad_vel = Vector2f(5, 0);
    begin();
    fence_north_m = 200;
    time_to_refusal(Refusal::FENCE);
    // The vehicle can have 6 m/s: it needs 2.9 s to stop, and a check comes
    // each 0.2 s. 5 m/s for 3.1 s are 15.5 m, and 1 m to the next check
    EXPECT_NEAR(float(pad.x), 185, 0.6);
    // no point of a target that was permitted is out of the fence
    EXPECT_LT(float(pad.x), 200);
}

TEST_F(MovingLanding, FenceUsesTheWayOfTheVehicleAndOfTheTarget)
{
    pad_vel = Vector2f(0, 0);
    begin();
    // only the vehicle is out of the fence
    offset = Vector2f(-3, 0);
    fence_north_m = 102;
    expect_refused(Refusal::FENCE);
    begin();
    target.way_in_fence = nullptr;
    expect_refused(Refusal::FENCE);
}

TEST_F(MovingLanding, FenceIsCheckedFiveTimesInASecond)
{
    run(2, Moving::FOLLOW);
    // two ways for each check
    EXPECT_EQ(fence_checks, 20U);
    EXPECT_GT(farthest_north_m, float(pad.x) + 5);
}

TEST_F(MovingLanding, LostTarget)
{
    run(1, Moving::FOLLOW);
    limit.no_target(true);
    expect_refused(Refusal::LOST);
}

TEST_F(MovingLanding, ATargetThatTheLandingDidNotUseIsNotLost)
{
    limit.no_target(true);
    EXPECT_FALSE(limit.ended());
    // it must be stable again
    run(1, Moving::NO_USE);
    run(1, Moving::FOLLOW);
}

TEST_F(MovingLanding, LastPartNeedsTheTargetBelowTheVehicle)
{
    set_height(0.51);
    run(1, Moving::FOLLOW);
    set_height(0.49);
    // too far from the target
    offset = Vector2f(0.6, 0);
    run(1, Moving::WAIT);
    EXPECT_TRUE(limit.waits_at_height());
    EXPECT_FALSE(limit.last_part_started());
    // too fast for the target
    offset = Vector2f(0.4, 0);
    data.vehicle_vel_ne_ms = pad_vel + Vector2f(0.4, 0);
    run(1, Moving::WAIT);
    data.vehicle_vel_ne_ms = pad_vel + Vector2f(0.2, 0);
    EXPECT_EQ(int(step()), int(Moving::LAST_PART));
    EXPECT_TRUE(limit.last_part_started());
    EXPECT_FALSE(limit.waits_at_height());
    EXPECT_FALSE(limit.ended());
}

// a deck that moves up lifts the target into the last part, and down out of it
TEST_F(MovingLanding, WaitEndsWhenTheHeightIsLargeAgain)
{
    offset = Vector2f(0.6, 0);
    set_height(0.4);
    run(0.1, Moving::WAIT);
    set_height(0.9);
    run(0.1, Moving::FOLLOW);
    EXPECT_FALSE(limit.waits_at_height());
}

TEST_F(MovingLanding, CriticalBatteryDoesNotWait)
{
    data.descent_waits = false;
    offset = Vector2f(3, 0);
    set_height(0.51);
    run(1, Moving::FOLLOW);
    set_height(0.49);
    EXPECT_EQ(int(step()), int(Moving::LAST_PART));
}

TEST_F(MovingLanding, WaitHasTheTimeLimit)
{
    set_height(0.4);
    offset = Vector2f(1, 0);
    // begin() used 1 s of the 20 s
    for (uint16_t i = 0; i < 1900; i++) {
        ASSERT_EQ(int(step()), int(Moving::WAIT)) << i;
        limit.descent_waits(now_ms, values);
    }
    for (uint8_t i = 0; i < 10; i++) {
        step();
        limit.descent_waits(now_ms, values);
    }
    expect_refused(Refusal::TIME);
}

// the vehicle always loses the target on the deck, and a deck that moves up
// and down changes the height: nothing ends the last part
TEST_F(MovingLanding, LastPartIsALatch)
{
    run(1, Moving::FOLLOW);
    set_height(0.4);
    EXPECT_EQ(int(step()), int(Moving::LAST_PART));
    const Vector2f vel = limit.target_velocity();

    set_height(3);
    run(1, Moving::LAST_PART);
    target.cut_off = true;
    data.fence_limits = false;
    target.rangefinder = Rangefinder::NONE;
    run(3, Moving::LAST_PART);
    offset = Vector2f(50, 0);
    error = Vector2f(NAN, 0);
    data.vel_ne_ms = Vector2f(20, 0);
    run(1, Moving::LAST_PART);
    limit.no_target(true);
    for (uint16_t i = 0; i < 3000; i++) {
        now_ms += 10;
        limit.descent_waits(now_ms, values);
    }
    // the stick of the pilot
    limit.update(vehicle(), 5, true, values);
    // a failsafe changes the mode in the landing
    limit.start(true);
    EXPECT_FALSE(limit.ended());
    EXPECT_TRUE(limit.last_part_started());
    EXPECT_EQ(int(step()), int(Moving::LAST_PART));
    EXPECT_EQ(int(limit.take_new_refusal()), int(Refusal::NONE));
    // the velocity stays, with no new data
    EXPECT_FLOAT_EQ(limit.target_velocity().x, vel.x);
    EXPECT_FLOAT_EQ(limit.target_velocity().y, vel.y);

    // a new landing
    limit.start(false);
    EXPECT_FALSE(limit.last_part_started());
    EXPECT_FLOAT_EQ(limit.target_velocity().length(), 0);
    begin();
    run(1, Moving::FOLLOW);
}

// above the sea the rangefinder reads more than the height above the deck
TEST_F(MovingLanding, LowerHeightDecides)
{
    target.height_m = 3;
    target.rangefinder_m = 15;
    run(0.1, Moving::FOLLOW);
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 3);
    EXPECT_FLOAT_EQ(limit.landing_height_m(2), 2);
    // the data of the target is false: the rangefinder reads the deck
    target.height_m = 30;
    target.rangefinder_m = 2;
    target.ground_reading_m = 0.2;
    run(0.1, Moving::FOLLOW);
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 1.8);
    // the sea is farther than the range of the sensor
    target.height_m = 3;
    target.rangefinder = Rangefinder::HIGH;
    run(0.1, Moving::FOLLOW);
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 3);
    target.height_m = 0.4;
    EXPECT_EQ(int(step()), int(Moving::LAST_PART));
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 0);
}

TEST_F(MovingLanding, OutOfRangeLowIsTheDeck)
{
    run(0.1, Moving::FOLLOW);
    target.rangefinder = Rangefinder::LOW;
    EXPECT_EQ(int(step()), int(Moving::LAST_PART));
}

// with no target the height of the vehicle decides, as for a fixed target
TEST_F(MovingLanding, LandingHeightWithNoTarget)
{
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 15);
    target.height_m = 3;
    run(0.1, Moving::FOLLOW);
    limit.no_target(false);
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 15);
    run(1, Moving::NO_USE);
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 15);
    run(0.1, Moving::FOLLOW);
    data.fence_limits = false;
    step();
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 15);

    // a fixed target
    Limit fixed;
    fixed.start(false);
    fixed.update(Vector2p(100, 200), 0, false, values);
    target.pos_ne_m = Vector2p(100, 200);
    target.rangefinder = Rangefinder::GOOD;
    target.rangefinder_m = 10;
    EXPECT_TRUE(fixed.use(now_ms, Vector2p(100, 200), target, values));
    EXPECT_FLOAT_EQ(fixed.landing_height_m(15), 15);
    EXPECT_FALSE(fixed.waits_at_height());
    EXPECT_FALSE(fixed.last_part_started());
}

TEST_F(MovingLanding, FollowVelocity)
{
    run(1, Moving::FOLLOW);
    const Vector2p here(100, 200);
    // at the target: only its velocity
    Vector2f vel = limit.follow_velocity(here, here, data, values, 1, 10);
    EXPECT_NEAR(vel.x, 3, 0.001);
    EXPECT_NEAR(vel.y, 4, 0.001);
    // far from it: 1 m/s more at most, in each direction
    for (const Vector2f &way : { Vector2f(4, 0), Vector2f(-4, 0), Vector2f(0, 5), Vector2f(-3, -3) }) {
        vel = limit.follow_velocity(here, here + way.topostype(), data, values, 1, 10) - pad_vel;
        EXPECT_NEAR(vel.length(), 1, 0.001);
        EXPECT_NEAR(vel * way, way.length(), 0.01);
    }
    // near it: slower
    vel = limit.follow_velocity(here, here + Vector2p(0.3, 0), data, values, 1, 10) - pad_vel;
    EXPECT_NEAR(vel.x, 0.3, 0.001);
    vel = limit.follow_velocity(here, here + Vector2p(0.3, 0), data, values, 0.5, 10) - pad_vel;
    EXPECT_NEAR(vel.x, 0.15, 0.001);
    // a large gain of the position controller: half of 5 / 2.5 is the largest
    vel = limit.follow_velocity(here, here + Vector2p(0.3, 0), data, values, 3, 10) - pad_vel;
    EXPECT_NEAR(vel.x, 0.3, 0.001);
    // the vehicle never gets a command for more than its largest speed
    vel = limit.follow_velocity(here, here + Vector2p(3, 4), data, values, 1, 5.5);
    EXPECT_NEAR(vel.length(), 5.5, 0.001);
    vel = limit.follow_velocity(here, here, data, values, 1, 2);
    EXPECT_NEAR(vel.length(), 2, 0.001);
    // It uses half of 1 m/s/s to stop: sqrt(2 * 0.5 * (1.5 - 0.25)) m/s
    values = Limit::limits(5, 20, 1, 2, 0.5, 0.5);
    data.accel_mss = 1;
    data.jerk_msss = 10;
    vel = limit.follow_velocity(here, here + Vector2p(1.5, 0), data, values, 1, 10) - pad_vel;
    EXPECT_NEAR(vel.x, 1.118, 0.001);
}

// the pilot moves the landing point: the descent does not wait, and the
// height of the target has no effect
TEST_F(MovingLanding, StickOfThePilot)
{
    set_height(0.4);
    offset = Vector2f(1, 0);
    run(0.1, Moving::WAIT);
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 0.4);
    limit.update(vehicle(), 5, true, values);
    EXPECT_FALSE(limit.waits_at_height());
    EXPECT_FLOAT_EQ(limit.landing_height_m(15), 15);
    EXPECT_FALSE(limit.ended());
    // the limits start again when the pilot stops
    set_height(5);
    run(1, Moving::NO_USE);
    run(0.1, Moving::FOLLOW);
}

// The full approach. The model of the vehicle: its velocity follows the
// command with 0.3 s and 2.5 m/s/s. It has no other error
TEST_F(MovingLanding, ApproachWithAModelOfTheVehicle)
{
    for (const float speed : { 0.0f, 1.0f, 3.0f, 5.0f }) {
        values = Limit::limits(10, 20, 1, 1, 0.5, 0.5);
        pad_vel = Vector2f(speed, 0);
        begin(false);
        Vector2p pos(100, 200);
        Vector2f vel;
        float height_m = 8;
        // The target comes from behind. It is there when its track is stable,
        // and the vehicle then needs 2 s to have 5 m/s
        pad = pos + Vector2p(speed * -1.5f, 3);
        Moving state = Moving::NO_USE;
        uint16_t loops = 0;
        while (state != Moving::LAST_PART && loops < 6000) {
            loops++;
            now_ms += 10;
            pad += (pad_vel * 0.01f).topostype();
            target.pos_ne_m = pad;
            set_height(height_m);
            data.vehicle_vel_ne_ms = vel;
            data.measured_ms = now_ms;
            state = limit.use_moving(now_ms, pos, target, data, values, moving_values);
            if (loops <= 100) {
                ASSERT_EQ(int(state), int(Moving::NO_USE)) << speed << " m/s, " << loops;
                continue;
            }
            ASSERT_NE(int(state), int(Moving::NO_USE)) << speed << " m/s, " << loops << ", reason " << int(limit.reason());
            Vector2f step_ms = limit.follow_velocity(pos, pad, data, values, 1, 10) - vel;
            step_ms *= 0.01f / 0.3f;
            step_ms.limit_length(0.025);
            vel += step_ms;
            pos += (vel * 0.01f).topostype();
            if (state == Moving::FOLLOW) {
                height_m -= 0.005;
            }
        }
        // 1 s for the track, and 7.5 m of descent at 0.5 m/s
        EXPECT_NEAR(loops, 1600, 100) << speed;
        EXPECT_LT((pad - pos).tofloat().length(), 0.5) << speed;
        EXPECT_LT((vel - pad_vel).length(), 0.3) << speed;
    }
}

TEST_F(MovingLanding, TimeWrap)
{
    now_ms = UINT32_MAX - 2000;
    begin();
    run(5, Moving::FOLLOW);
    now_ms = UINT32_MAX - 500;
    begin();
    run(0.1, Moving::FOLLOW);
    data.fence_limits = false;
    run(1, Moving::NO_USE);
    EXPECT_FALSE(limit.ended());
    expect_refused(Refusal::NO_FENCE);
}

TEST_F(MovingLanding, NotFinite)
{
    for (const float bad : { NAN, INFINITY, -INFINITY }) {
        for (uint8_t i = 0; i < 4; i++) {
            begin();
            run(0.1, Moving::FOLLOW);
            switch (i) {
            case 0:
                error.x = bad;
                break;
            case 1:
                data.vel_ne_ms.y = bad;
                break;
            case 2:
                data.vehicle_vel_ne_ms.x = bad;
                break;
            case 3:
                target.height_m = bad;
                break;
            }
            now_ms += 10;
            target.pos_ne_m = pad + error.topostype();
            feclearexcept(FE_INVALID);
            // volatile: the compiler must not move the calculation behind the next call
            volatile int state = int(limit.use_moving(now_ms, vehicle(), target, data, values, moving_values));
            EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad << " " << int(i);
            EXPECT_EQ(int(state), int(Moving::NO_USE));
            EXPECT_EQ(int(limit.reason()), int(Refusal::BAD_DATA)) << bad << " " << int(i);
        }
    }
}

// a velocity that is not a number gives no start point
TEST_F(MovingLanding, NotFiniteBeforeTheStart)
{
    limit.start(false);
    data.vel_ne_ms.x = NAN;
    feclearexcept(FE_INVALID);
    volatile int state = int(step());
    EXPECT_EQ(fetestexcept(FE_INVALID), 0);
    EXPECT_EQ(int(state), int(Moving::NO_USE));
    EXPECT_FALSE(limit.ended());
}

TEST(MovingLimits, Ranges)
{
    const Limit::Limits values = Limit::limits(5, 20, 1, 1, 0.5, 0.5);
    const Limit::MovingLimits low = Limit::moving_limits(-1, -1, 0, 0, values);
    EXPECT_FLOAT_EQ(low.speed_ms, 0);
    EXPECT_FLOAT_EQ(low.way_m, 5);
    EXPECT_FLOAT_EQ(low.accel_mss, 0.1);
    EXPECT_FLOAT_EQ(low.relative_speed_ms, 0.1);
    const Limit::MovingLimits high = Limit::moving_limits(1000, INFINITY, 1000, 1000, values);
    EXPECT_FLOAT_EQ(high.speed_ms, 10);
    EXPECT_FLOAT_EQ(high.way_m, 300);
    EXPECT_FLOAT_EQ(high.accel_mss, 3);
    EXPECT_FLOAT_EQ(high.relative_speed_ms, 1);
    const Limit::MovingLimits normal = Limit::moving_limits(4, 3, 0.5, 0.3, values);
    EXPECT_FLOAT_EQ(normal.speed_ms, 4);
    EXPECT_FLOAT_EQ(normal.way_m, 3);
    EXPECT_FLOAT_EQ(normal.accel_mss, 0.5);
    EXPECT_FLOAT_EQ(normal.relative_speed_ms, 0.3);

    feclearexcept(FE_INVALID);
    const Limit::MovingLimits unknown = Limit::moving_limits(NAN, NAN, NAN, NAN, values);
    volatile float sum = unknown.speed_ms + unknown.way_m;
    EXPECT_EQ(fetestexcept(FE_INVALID), 0);
    // a target that moves is not permitted
    EXPECT_FLOAT_EQ(float(sum), 5);
    EXPECT_FLOAT_EQ(unknown.accel_mss, 0.1);
    EXPECT_FLOAT_EQ(unknown.relative_speed_ms, 0.1);
    EXPECT_FLOAT_EQ(float(Limit::MOVING_ACCEL_MSS_DEFAULT), 0.5);
    EXPECT_FLOAT_EQ(float(Limit::MOVING_RELATIVE_MS_DEFAULT), 0.3);
}

TEST(MovingLimits, StopTime)
{
    // 6 m/s with 2.5 m/s/s and 5 m/s/s/s: 2.4 s + 0.5 s
    EXPECT_NEAR(Limit::stop_time_s(6, 12, 2.5, 5), 2.9, 0.001);
    EXPECT_NEAR(Limit::stop_time_s(20, 12, 2.5, 5), 5.3, 0.001);
    EXPECT_NEAR(Limit::stop_time_s(NAN, 12, 2.5, 5), 5.3, 0.001);
}

TEST(MovingLimits, EachRefusalHasItsText)
{
    EXPECT_STREQ(Limit::text(Refusal::NOT_SET_UP), "moving pad not set up");
    EXPECT_STREQ(Limit::text(Refusal::NO_FENCE), "no fence for moving pad");
    EXPECT_STREQ(Limit::text(Refusal::TOO_FAST), "pad too fast");
    EXPECT_STREQ(Limit::text(Refusal::WAY), "pad moved too far");
}

AP_GTEST_MAIN()
