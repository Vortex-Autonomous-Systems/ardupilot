/*
  Vortex O3, O4: the limits of the landing target in a landing and in the
  descent of a payload place. The numbers are here as values, and not as names
  of the header: a test must fail when somebody changes them.
 */
#include <AP_gtest.h>

#include <fenv.h>
#include <math.h>
#include <string.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_PrecLand/AC_PrecLand_Limit.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_PrecLand_Limit Limit;
typedef Limit::Refusal Refusal;
typedef Limit::Rangefinder Rangefinder;

// the fence of the tests: the ground with less than fence_north_m to the north.
// It also counts the checks and keeps the last way
static float fence_north_m;
static uint32_t fence_checks;
static Vector2p fence_from;

static bool way_in_fence(const Vector2p &vehicle, const Vector2p &target)
{
    fence_checks++;
    fence_from = vehicle;
    return target.x < fence_north_m;
}

// a vehicle in a landing, with a loop of 10 ms
class LandingTarget : public testing::Test
{
protected:
    void SetUp() override
    {
        fence_north_m = 1000;
        fence_checks = 0;
        values = Limit::limits(5, 20, 1, 1, 0.5, 0.5);
        begin();
    }

    // a landing starts at 100 m north and 200 m east of the EKF origin
    void begin()
    {
        limit.start(false);
        vehicle = Vector2p(100, 200);
        limit.update(vehicle, 0, false, values);
    }

    Limit::Target at(float north, float east) const
    {
        Limit::Target target {};
        target.pos_ne_m = Vector2p(100 + north, 200 + east);
        target.height_m = 10;
        target.rangefinder = Rangefinder::GOOD;
        target.rangefinder_m = 100;
        target.straight_s = 4;
        target.way_in_fence = way_in_fence;
        return target;
    }

    bool use(const Limit::Target &target)
    {
        now_ms += 10;
        return limit.use(now_ms, vehicle, target, values);
    }

    // the loops of this time, with a target or with no target
    void rangefinder_for(Rangefinder state, uint32_t time_ms, bool with_target = true)
    {
        Limit::Target target = at(1, 0);
        target.rangefinder = state;
        for (uint32_t t = 0; t < time_ms; t += 10) {
            if (with_target) {
                EXPECT_FALSE(use(target));
            } else {
                now_ms += 10;
                limit.update_rangefinder(now_ms, state);
            }
        }
    }

    bool use(float north, float east) { return use(at(north, east)); }

    // the landing uses no target, for this reason
    void expect_refused(Refusal reason)
    {
        EXPECT_TRUE(limit.ended());
        EXPECT_EQ(int(limit.take_new_refusal()), int(reason));
        // the pilot gets one text
        EXPECT_EQ(int(limit.take_new_refusal()), int(Refusal::NONE));
        // a good target does not come back in this landing
        for (uint8_t i = 0; i < 200; i++) {
            EXPECT_FALSE(use(0, 0));
        }
        EXPECT_FALSE(limit.retry(now_ms, vehicle, at(0, 0), values));
        // the first reason stays
        Limit::Target cut_off = at(0, 0);
        cut_off.cut_off = true;
        EXPECT_FALSE(use(cut_off));
        limit.no_target(true);
        wait(21000);
        EXPECT_EQ(int(limit.take_new_refusal()), int(Refusal::NONE));
    }

    // the pad stops the descent for this time
    void wait(uint32_t time_ms, uint32_t step_ms = 10)
    {
        for (uint32_t t = 0; t < time_ms; t += step_ms) {
            now_ms += step_ms;
            limit.descent_waits(now_ms, values);
        }
    }

    Limit limit;
    Limit::Limits values;
    Vector2p vehicle;
    uint32_t now_ms = 5000;
};

struct RetryCase {
    Refusal reason;
    uint32_t time_ms;   // the time until the refusal
};

TEST_F(LandingTarget, UsesANearTarget)
{
    for (uint16_t i = 0; i < 1000; i++) {
        ASSERT_TRUE(use(3, -3)) << i;
    }
    EXPECT_FALSE(limit.ended());
    EXPECT_EQ(int(limit.take_new_refusal()), int(Refusal::NONE));
}

TEST_F(LandingTarget, DistanceIsFromTheStartPoint)
{
    EXPECT_TRUE(use(4.9, 0));
    // the vehicle is at the target now. The limit does not move with it
    vehicle = Vector2p(104.9, 200);
    limit.update(vehicle, 0, false, values);
    EXPECT_TRUE(use(4.95, 0));
    EXPECT_FALSE(use(5.1, 0));
    expect_refused(Refusal::TOO_FAR);
}

TEST_F(LandingTarget, DistanceIsTheLengthOfTheTwoAxes)
{
    EXPECT_FALSE(use(-4, 4));
    expect_refused(Refusal::TOO_FAR);
}

TEST_F(LandingTarget, StartPointIsThePlaceOfTheStop)
{
    limit.start(false);
    // LAND starts at 8 m/s: no use, and no refusal
    limit.update(Vector2p(80, 200), 8, false, values);
    EXPECT_FALSE(use(0, 0));
    limit.update(Vector2p(90, 200), 1.1, false, values);
    EXPECT_FALSE(use(0, 0));
    EXPECT_FALSE(limit.retry(now_ms, vehicle, at(0, 0), values));
    EXPECT_FALSE(limit.ended());
    limit.update(Vector2p(100, 200), 1.0, false, values);
    // the point does not move after that
    limit.update(Vector2p(104, 200), 0, false, values);
    EXPECT_TRUE(use(-4.9, 0));
    EXPECT_FALSE(use(-5.1, 0));
    expect_refused(Refusal::TOO_FAR);
}

// PLND_LIM_SPD of the model
TEST_F(LandingTarget, StartSpeedIsTheLargestSpeedToTheTarget)
{
    values.speed_ms = 0.3;
    limit.start(false);
    limit.update(vehicle, 0.4, false, values);
    EXPECT_FALSE(use(1, 0));
    EXPECT_FALSE(limit.ended());
    limit.update(vehicle, 0.29, false, values);
    EXPECT_TRUE(use(1, 0));

    values.speed_ms = 2;
    limit.start(false);
    limit.update(vehicle, 1.9, false, values);
    EXPECT_TRUE(use(1, 0));
}

TEST_F(LandingTarget, AnUnknownSpeedGivesNoStartPoint)
{
    limit.start(false);
    limit.update(vehicle, NAN, false, values);
    EXPECT_FALSE(use(0, 0));
    EXPECT_FALSE(limit.ended());
}

TEST_F(LandingTarget, NotFinite)
{
    for (const float bad : { NAN, INFINITY, -INFINITY }) {
        begin();
        EXPECT_TRUE(use(1, 1));
        EXPECT_FALSE(use(bad, 1));
        expect_refused(Refusal::BAD_DATA);
        begin();
        EXPECT_FALSE(use(1, bad));
        expect_refused(Refusal::BAD_DATA);
    }
}

TEST_F(LandingTarget, CutOffStopsTheUseAtOnce)
{
    EXPECT_TRUE(use(1, 1));
    Limit::Target target = at(1, 1);
    target.cut_off = true;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::CUT_OFF);
    // also before the vehicle is slow
    limit.start(false);
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::CUT_OFF);
}

TEST_F(LandingTarget, Fence)
{
    fence_north_m = 103;
    EXPECT_TRUE(use(2.9, 0));
    EXPECT_FALSE(use(3.1, 0) && use(3.4, 0));
    expect_refused(Refusal::FENCE);
}

TEST_F(LandingTarget, FenceCheckUsesTheWayFromTheVehicle)
{
    vehicle = Vector2p(101, 202);
    EXPECT_TRUE(use(2, 0));
    EXPECT_EQ(fence_checks, 1U);
    EXPECT_FLOAT_EQ(float(fence_from.x), 101);
    EXPECT_FLOAT_EQ(float(fence_from.y), 202);
}

TEST_F(LandingTarget, FenceIsCheckedFiveTimesInASecond)
{
    // a target that does not move: the station can change the fence
    for (uint16_t i = 0; i < 100; i++) {
        EXPECT_TRUE(use(2, 0));
    }
    EXPECT_EQ(fence_checks, 5U);
    fence_north_m = 0;
    uint16_t loops = 0;
    while (use(2, 0) && loops < 100) {
        loops++;
    }
    EXPECT_LE(loops, 20U);
    expect_refused(Refusal::FENCE);
}

TEST_F(LandingTarget, FenceIsCheckedAtOnceForATargetThatMoves)
{
    EXPECT_TRUE(use(2, 0));
    EXPECT_TRUE(use(2.2, 0));
    EXPECT_EQ(fence_checks, 1U);
    EXPECT_TRUE(use(2.3, 0));
    EXPECT_EQ(fence_checks, 2U);
}

TEST_F(LandingTarget, NoFenceFunctionIsARefusal)
{
    Limit::Target target = at(1, 0);
    target.way_in_fence = nullptr;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::FENCE);
}

TEST_F(LandingTarget, Jump)
{
    EXPECT_TRUE(use(1, 0));
    EXPECT_FALSE(use(1, 1.1));
    expect_refused(Refusal::JUMP);
}

TEST_F(LandingTarget, SmallStepIsNotAJump)
{
    EXPECT_TRUE(use(1, 0));
    EXPECT_TRUE(use(1, 0.9));
    // the reference is near the first place: a second small step is a jump
    EXPECT_FALSE(use(1, 1.8));
    expect_refused(Refusal::JUMP);
}

// the estimator goes to a new place in some steps, each smaller than the
// limit, with some time between them
TEST_F(LandingTarget, JumpInSteps)
{
    EXPECT_TRUE(use(0, 0));
    float east = 0;
    uint16_t loops = 0;
    while (loops < 200) {
        if (loops % 10 == 0) {
            east += 0.3;    // 3 m/s
        }
        if (!use(0, east)) {
            break;
        }
        loops++;
    }
    EXPECT_LT(east, 1.6);
    expect_refused(Refusal::JUMP);
}

TEST_F(LandingTarget, SlowDriftIsNotAJump)
{
    // 0.4 m/s for 10 s, from -2 m to 2 m
    for (uint16_t i = 0; i <= 1000; i++) {
        ASSERT_TRUE(use(0, -2 + 0.004 * i)) << i;
    }
    // after it a jump is a jump
    EXPECT_FALSE(use(0, 3.1));
    expect_refused(Refusal::JUMP);
}

TEST_F(LandingTarget, DriftDoesNotGoOverTheDistance)
{
    float east = 0;
    while (use(0, east) && east < 20) {
        east += 0.004;
    }
    EXPECT_NEAR(east, 5, 0.01);
    expect_refused(Refusal::TOO_FAR);
}

TEST_F(LandingTarget, LostPadIsFinal)
{
    EXPECT_TRUE(use(1, 1));
    limit.no_target(true);
    expect_refused(Refusal::LOST);
}

TEST_F(LandingTarget, PadThatTheLandingDidNotUseIsNotLost)
{
    for (uint8_t i = 0; i < 100; i++) {
        limit.no_target(true);
    }
    EXPECT_FALSE(limit.ended());
    EXPECT_TRUE(use(1, 1));
}

// PLND_STRICT 1 and 2
TEST_F(LandingTarget, LostPadCanComeBackWhenItIsNotFinal)
{
    EXPECT_TRUE(use(1, 1));
    limit.no_target(false);
    EXPECT_FALSE(limit.ended());
    now_ms += 5000;
    EXPECT_TRUE(use(1.4, 1));
    EXPECT_TRUE(use(1, 1));
}

// a different pad after the gap: the target before the gap is the reference
TEST_F(LandingTarget, PadThatComesBackAtADifferentPlaceJumped)
{
    EXPECT_TRUE(use(1, 1));
    for (uint8_t i = 0; i < 100; i++) {
        now_ms += 100;
        limit.no_target(false);
    }
    EXPECT_FALSE(use(-0.2, 1));
    expect_refused(Refusal::JUMP);
}

// the pilot selected a new place, so a different pad is correct
TEST_F(LandingTarget, PilotStartsTheReferenceAgain)
{
    EXPECT_TRUE(use(1, 1));
    limit.update(vehicle, 0, true, values);
    limit.update(vehicle, 0, false, values);
    EXPECT_TRUE(use(-2, 1));
}

// a landing that keeps its limits also keeps the reference
TEST_F(LandingTarget, ModeChangeKeepsTheReference)
{
    EXPECT_TRUE(use(1, 1));
    limit.start(true);
    EXPECT_FALSE(use(-2, 1));
    expect_refused(Refusal::JUMP);
}

TEST_F(LandingTarget, RetryHasTheLimitsOfTheTarget)
{
    EXPECT_TRUE(limit.retry(now_ms, vehicle, at(4.9, 0), values));
    // the retry position is not the target: no jump
    EXPECT_TRUE(use(1, 0));
    limit.no_target(false);
    EXPECT_TRUE(limit.retry(now_ms, vehicle, at(4, 0), values));
    limit.no_target(false);
    EXPECT_TRUE(use(1, 0));
    EXPECT_FALSE(limit.retry(now_ms, vehicle, at(5.1, 0), values));
    expect_refused(Refusal::TOO_FAR);

    begin();
    fence_north_m = 0;
    EXPECT_FALSE(limit.retry(now_ms, vehicle, at(1, 0), values));
    expect_refused(Refusal::FENCE);

    begin();
    fence_north_m = 1000;
    Limit::Target target = at(1, 0);
    target.cut_off = true;
    EXPECT_FALSE(limit.retry(now_ms, vehicle, target, values));
    expect_refused(Refusal::CUT_OFF);
}

// PLND_STRICT 0 to 2 and PLND_RET_MAX 0 to 10. The state machine loses the pad
// again and again: it goes down for 4 s, then it climbs to the last place, and
// at the end it holds. It never stops by itself here: only the limits stop it
// With PLND_RET_BEHAVE 0 the retry flies back to the place of the vehicle at
// the last measurement. This place is behind the vehicle, and it is not the
// place of the target
TEST_F(LandingTarget, RetryToThePlaceOfTheVehicleHasTheSameLimits)
{
    const RetryCase cases[] = {
        { Refusal::NONE, 0 },
        { Refusal::TOO_FAR, 0 },
        { Refusal::FENCE, 0 },
        { Refusal::CUT_OFF, 0 },
        { Refusal::LOW, 0 },
        { Refusal::NO_RANGEFINDER, 1000 },
    };
    for (const RetryCase &c : cases) {
        fence_north_m = 1000;
        begin();
        // the last measurement was at 1.8 m, and the vehicle continued to 2.4 m
        EXPECT_TRUE(use(4, 0));
        vehicle = Vector2p(102.4, 200);
        limit.no_target(false);
        Limit::Target place = at(1.8, 0);
        switch (c.reason) {
        case Refusal::TOO_FAR:
            // the wind moved the vehicle before the last measurement
            place = at(-5.1, 0);
            break;
        case Refusal::FENCE:
            fence_north_m = 101;
            break;
        case Refusal::CUT_OFF:
            place.cut_off = true;
            break;
        case Refusal::LOW:
            place.rangefinder_m = 0.4;
            break;
        case Refusal::NO_RANGEFINDER:
            place.rangefinder = Rangefinder::NONE;
            break;
        default:
            break;
        }
        const bool permitted = limit.retry(now_ms + 10, vehicle, place, values);
        if (c.reason == Refusal::NONE) {
            EXPECT_TRUE(permitted);
            // the time of the retry has the limit too
            wait(20100);
            EXPECT_FALSE(limit.retry(now_ms, vehicle, place, values));
            EXPECT_EQ(int(limit.reason()), int(Refusal::TIME));
            continue;
        }
        EXPECT_FALSE(permitted) << int(c.reason);
        EXPECT_FALSE(limit.retry(now_ms + 10 + c.time_ms, vehicle, place, values)) << int(c.reason);
        EXPECT_EQ(int(limit.reason()), int(c.reason));
    }
}

TEST_F(LandingTarget, LimitsHoldForEachStrictnessAndRetry)
{
    for (uint8_t strictness = 0; strictness <= 2; strictness++) {
        for (uint8_t retries = 0; retries <= 10; retries++) {
            begin();
            uint32_t waited_ms = 0;
            const auto loop = [&](bool waits) {
                now_ms += 10;
                if (waits) {
                    limit.descent_waits(now_ms, values);
                    waited_ms += 10;
                }
            };
            for (uint8_t i = 0; i <= retries && !limit.ended(); i++) {
                // the pad is in view for 1 s
                for (uint8_t j = 0; j < 100; j++) {
                    EXPECT_TRUE(use(2, 0));
                }
                // it is lost: 4 s of descent
                for (uint16_t j = 0; j < 400; j++) {
                    limit.no_target(strictness == 0);
                    loop(false);
                }
                if (strictness == 0) {
                    EXPECT_EQ(int(limit.reason()), int(Refusal::LOST));
                    break;
                }
                if (i == retries) {
                    break;
                }
                // 3 s of climb to the last place
                for (uint16_t j = 0; j < 300 && !limit.ended(); j++) {
                    limit.retry(now_ms, vehicle, at(2, 0), values);
                    loop(true);
                }
            }
            // the hold at the end
            for (uint32_t j = 0; j < 100000 && !limit.ended(); j++) {
                limit.no_target(false);
                loop(true);
            }
            EXPECT_TRUE(limit.ended()) << int(strictness) << " " << int(retries);
            if (strictness != 0) {
                EXPECT_EQ(int(limit.reason()), int(Refusal::TIME));
            }
            // 20 s, and one loop for the first call of each wait
            EXPECT_LE(waited_ms, 20000U + 10U * (retries + 3U)) << int(strictness) << " " << int(retries);
            EXPECT_FALSE(limit.retry(now_ms, vehicle, at(0, 0), values));
            EXPECT_FALSE(use(0, 0));
        }
    }
}

TEST_F(LandingTarget, TimeOfTheWait)
{
    EXPECT_TRUE(use(1, 1));
    wait(20000);
    EXPECT_FALSE(limit.ended());
    EXPECT_TRUE(use(1, 1));
    wait(100);
    expect_refused(Refusal::TIME);
}

// D3: only the time in which the pad stops or slows the descent
TEST_F(LandingTarget, NormalDescentUsesNoTime)
{
    for (uint8_t i = 0; i < 10; i++) {
        wait(1900);
        // 60 s of normal descent
        for (uint16_t k = 0; k < 6000; k++) {
            ASSERT_TRUE(use(1, 1));
        }
    }
    EXPECT_FALSE(limit.ended());
    wait(1200);
    expect_refused(Refusal::TIME);
}

TEST_F(LandingTarget, TimeWithNoTarget)
{
    // PLND_STRICT 2 holds the vehicle while it has no target
    wait(20200);
    expect_refused(Refusal::TIME);
}

TEST_F(LandingTarget, StraightDownNearTheGround)
{
    Limit::Target target = at(0.4, 0);
    target.height_m = 0.51;
    EXPECT_TRUE(use(target));
    target.height_m = 0.49;
    EXPECT_FALSE(use(target));
    // the normal end of a landing on the pad
    expect_refused(Refusal::LOW);
}

TEST_F(LandingTarget, PadNotReachedNearTheGround)
{
    Limit::Target target = at(0.6, 0);
    target.height_m = 0.4;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::NOT_REACHED);

    // PLND_LIM_ERR of the model
    values.reached_m = 1.5;
    begin();
    target = at(1.4, 0);
    target.height_m = 0.4;
    EXPECT_FALSE(use(target));
    EXPECT_EQ(int(limit.reason()), int(Refusal::LOW));
    begin();
    target = at(1.6, 0);
    target.height_m = 0.4;
    EXPECT_FALSE(use(target));
    EXPECT_EQ(int(limit.reason()), int(Refusal::NOT_REACHED));
}

TEST_F(LandingTarget, UnknownHeightIsLow)
{
    Limit::Target target = at(0, 0);
    target.height_m = NAN;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);
}

// no sensor, or the vehicle is above its range: straight down with no refusal
TEST_F(LandingTarget, NothingBeforeTheFirstGoodReading)
{
    rangefinder_for(Rangefinder::NONE, 30000);
    rangefinder_for(Rangefinder::HIGH, 30000);
    rangefinder_for(Rangefinder::NONE, 30000, false);
    rangefinder_for(Rangefinder::LOW, 3000);
    EXPECT_FALSE(limit.ended());
    begin();
    Limit::Target target = at(1, 0);
    target.rangefinder = Rangefinder::NONE;
    EXPECT_FALSE(limit.retry(now_ms, vehicle, target, values));
    target.rangefinder = Rangefinder::HIGH;
    EXPECT_FALSE(limit.retry(now_ms, vehicle, target, values));
    // a target that is too far is also no refusal before the reading
    target = at(6, 0);
    target.rangefinder = Rangefinder::HIGH;
    EXPECT_FALSE(use(target));
    EXPECT_FALSE(limit.ended());
    EXPECT_EQ(int(limit.take_new_refusal()), int(Refusal::NONE));
    // the first good reading
    EXPECT_TRUE(use(1, 0));
}

// a structure with no value is the safe one
TEST_F(LandingTarget, EmptyTargetIsNotUsed)
{
    Limit::Target target {};
    target.pos_ne_m = vehicle;
    target.height_m = 10;
    target.way_in_fence = way_in_fence;
    EXPECT_FALSE(use(target));
    EXPECT_TRUE(use(1, 0));
    EXPECT_FALSE(use(target));
}

TEST_F(LandingTarget, ShortGapOfTheRangefinder)
{
    EXPECT_TRUE(use(1, 0));
    // each gap is less than 1 s
    for (uint8_t i = 0; i < 20; i++) {
        rangefinder_for(Rangefinder::NONE, 990, i % 2 == 0);
        EXPECT_FALSE(limit.ended()) << int(i);
        EXPECT_TRUE(use(1, 0)) << int(i);
    }
    // the reference of the jump rule stays
    rangefinder_for(Rangefinder::NONE, 500);
    EXPECT_FALSE(use(-0.2, 0));
    expect_refused(Refusal::JUMP);
}

TEST_F(LandingTarget, LongGapOfTheRangefinder)
{
    EXPECT_TRUE(use(1, 0));
    rangefinder_for(Rangefinder::NONE, 1000);
    EXPECT_FALSE(limit.ended());
    rangefinder_for(Rangefinder::NONE, 10);
    expect_refused(Refusal::NO_RANGEFINDER);

    // the time also runs while the pad is not in view. The refusal comes with the next target
    begin();
    EXPECT_TRUE(use(1, 0));
    limit.no_target(false);
    rangefinder_for(Rangefinder::NONE, 5000, false);
    EXPECT_FALSE(limit.ended());
    rangefinder_for(Rangefinder::NONE, 10);
    expect_refused(Refusal::NO_RANGEFINDER);

    // a retry has the same rule
    begin();
    EXPECT_TRUE(use(1, 0));
    Limit::Target target = at(1, 0);
    target.rangefinder = Rangefinder::NONE;
    EXPECT_FALSE(limit.retry(now_ms + 10, vehicle, target, values));
    EXPECT_FALSE(limit.ended());
    EXPECT_FALSE(limit.retry(now_ms + 1010, vehicle, target, values));
    expect_refused(Refusal::NO_RANGEFINDER);

    // the time wraps in the gap
    begin();
    now_ms = UINT32_MAX - 500;
    EXPECT_TRUE(use(1, 0));
    rangefinder_for(Rangefinder::NONE, 1000);
    EXPECT_FALSE(limit.ended());
    rangefinder_for(Rangefinder::NONE, 10);
    expect_refused(Refusal::NO_RANGEFINDER);
}

TEST_F(LandingTarget, OutOfRangeHighIsOnlyNoCorrection)
{
    EXPECT_TRUE(use(1, 0));
    rangefinder_for(Rangefinder::HIGH, 60000);
    EXPECT_FALSE(limit.ended());
    EXPECT_TRUE(use(1, 0));
    // the source of the pad says that the ground is near: the pad does not decide this alone
    Limit::Target target = at(1, 0);
    target.rangefinder = Rangefinder::HIGH;
    target.height_m = 0.4;
    EXPECT_FALSE(use(target));
    EXPECT_FALSE(limit.ended());
    // it ends a gap
    rangefinder_for(Rangefinder::NONE, 900);
    rangefinder_for(Rangefinder::HIGH, 10);
    rangefinder_for(Rangefinder::NONE, 900);
    EXPECT_FALSE(limit.ended());
    // a retry climbs, so it can be above the range
    target = at(1, 0);
    target.rangefinder = Rangefinder::HIGH;
    EXPECT_TRUE(limit.retry(now_ms, vehicle, target, values));
}

// a new landing needs a new reading. A change of the mode in a landing does not
TEST_F(LandingTarget, ReadingBelongsToOneLanding)
{
    EXPECT_TRUE(use(1, 0));
    limit.start(true);
    rangefinder_for(Rangefinder::NONE, 1010);
    expect_refused(Refusal::NO_RANGEFINDER);
    begin();
    rangefinder_for(Rangefinder::NONE, 5000);
    EXPECT_FALSE(limit.ended());
}

TEST_F(LandingTarget, NoRetryNearTheGround)
{
    EXPECT_TRUE(use(1, 0));
    Limit::Target target = at(1, 0);
    target.rangefinder_m = 0.51;
    EXPECT_TRUE(limit.retry(now_ms, vehicle, target, values));
    target.rangefinder_m = 0.49;
    EXPECT_FALSE(limit.retry(now_ms, vehicle, target, values));
    expect_refused(Refusal::LOW);
    begin();
    EXPECT_TRUE(use(1, 0));
    target.rangefinder = Rangefinder::LOW;
    EXPECT_FALSE(limit.retry(now_ms, vehicle, target, values));
    expect_refused(Refusal::LOW);
}

TEST_F(LandingTarget, OutOfRangeLowIsNearTheGround)
{
    EXPECT_TRUE(use(0, 0));
    Limit::Target target = at(0, 0);
    target.rangefinder = Rangefinder::LOW;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);
}

// the height in the data of the pad is false
TEST_F(LandingTarget, RangefinderLimitsTheHeightOfThePad)
{
    Limit::Target target = at(0, 0);
    target.height_m = 50;
    target.rangefinder_m = 0.51;
    EXPECT_TRUE(use(target));
    target.rangefinder_m = 0.49;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);

    begin();
    target.rangefinder_m = NAN;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);
}

// RNGFNDx_GNDCLR: the sensor is high above the ground
TEST_F(LandingTarget, GroundReadingOfTheRangefinder)
{
    Limit::Target target = at(0, 0);
    target.ground_reading_m = 0.6;
    target.rangefinder_m = 1.11;
    EXPECT_TRUE(use(target));
    target.rangefinder_m = 1.09;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);

    // the 4 s rule uses the same height
    begin();
    target.descent_speed_ms = 1;
    target.rangefinder_m = 4.61;
    EXPECT_TRUE(use(target));
    target.rangefinder_m = 4.59;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);

    // the vehicle is on the ground, or the parameter is too large
    begin();
    target.descent_speed_ms = 0;
    target.rangefinder_m = 0.2;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);

    // it does not change the height in the data of the pad
    begin();
    target.rangefinder_m = 10;
    target.height_m = 0.51;
    EXPECT_TRUE(use(target));
}

// a value that is not good counts as 0. It never makes the height larger
TEST_F(LandingTarget, GroundReadingThatIsNotValid)
{
    for (const float bad : { NAN, INFINITY, -INFINITY, -0.6f, 0.0f }) {
        begin();
        Limit::Target target = at(0, 0);
        target.ground_reading_m = bad;
        target.rangefinder_m = 0.51;
        feclearexcept(FE_INVALID);
        // volatile: the compiler must not move the calculation behind the next call
        volatile bool used = use(target);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad;
        EXPECT_TRUE(used) << bad;
        target.rangefinder_m = 0.49;
        EXPECT_FALSE(use(target)) << bad;
        expect_refused(Refusal::LOW);
    }
}

// a payload place and a critical battery: here 4 s of descent
TEST_F(LandingTarget, DescentThatDoesNotWaitNeedsMoreHeight)
{
    Limit::Target target = at(0, 0);
    target.descent_speed_ms = 1;
    target.height_m = 4.1;
    EXPECT_TRUE(use(target));
    target.height_m = 3.9;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);

    // the parameter is the lowest value
    begin();
    target.descent_speed_ms = 0.1;
    target.height_m = 0.51;
    EXPECT_TRUE(use(target));
    target.height_m = 0.49;
    EXPECT_FALSE(use(target));
    expect_refused(Refusal::LOW);
}

TEST_F(LandingTarget, NewLandingStartsAgain)
{
    EXPECT_FALSE(use(6, 0));
    expect_refused(Refusal::TOO_FAR);
    wait(15000);
    limit.start(false);
    EXPECT_FALSE(limit.ended());
    EXPECT_FALSE(use(1, 0)) << "the new landing has no start point yet";
    vehicle = Vector2p(106, 200);
    limit.update(vehicle, 0, false, values);
    EXPECT_TRUE(use(6, 0));
    wait(15000);
    EXPECT_FALSE(limit.ended());
}

// a failsafe changes RTL to LAND in the landing: no new 5 m, no new time and
// no new chance for a pad that was refused
TEST_F(LandingTarget, ModeChangeInALandingKeepsTheLimits)
{
    EXPECT_TRUE(use(4, 0));
    wait(15000);
    vehicle = Vector2p(104, 200);
    limit.start(true);
    limit.update(vehicle, 0, false, values);
    EXPECT_FALSE(limit.ended());
    wait(5200);
    expect_refused(Refusal::TIME);
    limit.start(true);
    EXPECT_TRUE(limit.ended());

    begin();
    EXPECT_TRUE(use(4, 0));
    limit.start(true);
    limit.update(vehicle, 0, false, values);
    EXPECT_FALSE(use(6, 0));
    expect_refused(Refusal::TOO_FAR);
}

TEST_F(LandingTarget, PilotSelectsANewStartPoint)
{
    EXPECT_TRUE(use(1, 0));
    vehicle = Vector2p(120, 200);
    limit.update(vehicle, 1, true, values);
    EXPECT_FALSE(use(20, 0));
    EXPECT_FALSE(limit.ended());
    limit.update(vehicle, 0, false, values);
    EXPECT_TRUE(use(24.9, 0));
    // a refusal stays
    EXPECT_FALSE(use(25.1, 0));
    limit.update(vehicle, 0, true, values);
    limit.update(vehicle, 0, false, values);
    expect_refused(Refusal::TOO_FAR);
}

// SITL stops at a comparison of a value that is not a number. A GTest does
// not, so it looks at the flag of the processor
TEST_F(LandingTarget, NotANumberIsNoFloatingPointException)
{
    for (const float bad : { NAN, INFINITY, -INFINITY }) {
        begin();
        Limit::Target target = at(bad, 1);
        feclearexcept(FE_INVALID);
        // volatile: the compiler must not move the calculation behind the next call
        volatile bool used = use(target);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad;
        EXPECT_FALSE(used);

        begin();
        target = at(1, 1);
        target.height_m = bad;
        target.rangefinder_m = bad;
        feclearexcept(FE_INVALID);
        used = use(target);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad;
        EXPECT_FALSE(used);

        feclearexcept(FE_INVALID);
        limit.start(false);
        limit.update(vehicle, bad, false, values);
        const Limit::Limits limits = Limit::limits(bad, bad, bad, bad, bad, bad);
        volatile float sum = limits.distance_m + limits.time_s + limits.jump_m + limits.speed_ms + limits.height_m + limits.reached_m;
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad;
        EXPECT_GT(float(sum), 0);
    }
}

TEST_F(LandingTarget, PayloadPlace)
{
    // the text of a landing
    EXPECT_FALSE(use(6, 0));
    EXPECT_STREQ(limit.action(), "straight down");

    // a place has the same limits and a different text
    limit.start_drop();
    EXPECT_FALSE(limit.ended());
    EXPECT_EQ(int(limit.reason()), int(Refusal::NONE));
    Vector2p start;
    EXPECT_FALSE(limit.get_start(start));
    limit.update(vehicle, 0, false, values);
    ASSERT_TRUE(limit.get_start(start));
    EXPECT_FLOAT_EQ(float(start.x), 100);
    EXPECT_FLOAT_EQ(float(start.y), 200);
    EXPECT_FALSE(use(6, 0));
    EXPECT_EQ(int(limit.reason()), int(Refusal::TOO_FAR));
    EXPECT_STREQ(limit.action(), "planned point");

    // the cut-off: straight down, and release
    limit.start_drop();
    Limit::Target target = at(1, 0);
    target.cut_off = true;
    EXPECT_FALSE(use(target));
    EXPECT_STREQ(limit.action(), "straight down");

    // the next landing is not a place
    limit.start(false);
    limit.update(vehicle, 0, false, values);
    EXPECT_FALSE(use(6, 0));
    EXPECT_STREQ(limit.action(), "straight down");
}

TEST_F(LandingTarget, TimeWrap)
{
    now_ms = UINT32_MAX - 1000;
    EXPECT_TRUE(use(1, 1));
    wait(19000);
    EXPECT_TRUE(use(1, 1));
    EXPECT_FALSE(limit.ended());
    wait(1200);
    expect_refused(Refusal::TIME);
}

// a model with the largest values
TEST_F(LandingTarget, LargestDistanceAndTime)
{
    values = Limit::limits(10, 60, 1, 1, 0.5, 0.5);
    EXPECT_TRUE(use(9.9, 0));
    wait(60000);
    EXPECT_FALSE(limit.ended());
    wait(100);
    expect_refused(Refusal::TIME);

    begin();
    EXPECT_FALSE(use(10.1, 0));
    expect_refused(Refusal::TOO_FAR);
}

TEST(LandingTargetLimits, ValuesOutsideTheRange)
{
    const Limit::Limits low = Limit::limits(0, 0, 0, 0, 0, 0);
    EXPECT_FLOAT_EQ(low.distance_m, 1);
    EXPECT_FLOAT_EQ(low.time_s, 1);
    EXPECT_FLOAT_EQ(low.jump_m, 0.3);
    EXPECT_FLOAT_EQ(low.speed_ms, 0.3);
    EXPECT_FLOAT_EQ(low.height_m, 0.3);
    EXPECT_FLOAT_EQ(low.reached_m, 0.3);
    const Limit::Limits negative = Limit::limits(-5, -20, -1, -1, -1, -1);
    EXPECT_FLOAT_EQ(negative.distance_m, 1);
    EXPECT_FLOAT_EQ(negative.speed_ms, 0.3);
    const Limit::Limits high = Limit::limits(1000, 1000, INFINITY, 1000, 1000, 1000);
    EXPECT_FLOAT_EQ(high.distance_m, 10);
    EXPECT_FLOAT_EQ(high.time_s, 60);
    EXPECT_FLOAT_EQ(high.jump_m, 5);
    EXPECT_FLOAT_EQ(high.speed_ms, 2);
    EXPECT_FLOAT_EQ(high.height_m, 30);
    EXPECT_FLOAT_EQ(high.reached_m, 2);
    // not a number: the safe end of each range
    const Limit::Limits unknown = Limit::limits(NAN, NAN, NAN, NAN, NAN, NAN);
    EXPECT_FLOAT_EQ(unknown.distance_m, 1);
    EXPECT_FLOAT_EQ(unknown.time_s, 1);
    EXPECT_FLOAT_EQ(unknown.jump_m, 0.3);
    EXPECT_FLOAT_EQ(unknown.speed_ms, 0.3);
    EXPECT_FLOAT_EQ(unknown.height_m, 30);
    EXPECT_FLOAT_EQ(unknown.reached_m, 0.3);
    const Limit::Limits normal = Limit::limits(5, 20, 1, 1, 0.5, 0.5);
    EXPECT_FLOAT_EQ(normal.distance_m, 5);
    EXPECT_FLOAT_EQ(normal.time_s, 20);
    EXPECT_FLOAT_EQ(normal.jump_m, 1);
    EXPECT_FLOAT_EQ(normal.speed_ms, 1);
    EXPECT_FLOAT_EQ(normal.height_m, 0.5);
    EXPECT_FLOAT_EQ(normal.reached_m, 0.5);
}

TEST(LandingTargetLimits, Defaults)
{
    EXPECT_FLOAT_EQ(float(Limit::DISTANCE_M_DEFAULT), 5);
    EXPECT_FLOAT_EQ(float(Limit::TIME_S_DEFAULT), 20);
    EXPECT_FLOAT_EQ(float(Limit::JUMP_M_DEFAULT), 1);
    EXPECT_FLOAT_EQ(float(Limit::SPEED_MS_DEFAULT), 1);
    EXPECT_FLOAT_EQ(float(Limit::HEIGHT_M_DEFAULT), 0.5);
    EXPECT_FLOAT_EQ(float(Limit::REACHED_M_DEFAULT), 0.5);
}

// 1.5 times the time of the stop, plus 1 s
TEST(LandingTargetLimits, StraightTime)
{
    // The ArduPilot defaults: 1 m/s, 2.5 m/s/s, 5 m/s/s/s. The acceleration does not get to its limit, because
    // 1 * 5 is less than 2.5 * 2.5. The stop takes 2 * sqrt(1 / 5) = 0.894 s
    EXPECT_NEAR(Limit::straight_time_s(1, 2.5, 5), 2.3416, 0.001);
    EXPECT_NEAR(Limit::straight_time_s(2, 2.5, 5), 2.95, 0.001);
    // a slow model: 4 s + 0.5 s
    EXPECT_NEAR(Limit::straight_time_s(2, 0.5, 1), 7.75, 0.001);
    // the acceleration does not get to its limit: 2 * sqrt(0.3 / 5)
    EXPECT_NEAR(Limit::straight_time_s(0.3, 5, 5), 1.7348, 0.001);
    // the two rules agree at speed * jerk = acceleration * acceleration
    EXPECT_NEAR(Limit::straight_time_s(1, 2, 4), 2.5, 0.001);
    EXPECT_NEAR(Limit::straight_time_s(0.9999, 2, 4), 2.5, 0.001);
    EXPECT_FLOAT_EQ(Limit::straight_time_s(0, 2.5, 5), 1);
    // values that are not good give a finite time, and never a short one
    for (const float bad : { NAN, 0.0f, -1.0f }) {
        feclearexcept(FE_ALL_EXCEPT);
        // volatile: the compiler must not move the calculation behind the next call
        volatile float accel_s = Limit::straight_time_s(1, bad, 5);
        volatile float jerk_s = Limit::straight_time_s(1, 2.5, bad);
        EXPECT_EQ(fetestexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW), 0) << bad;
        EXPECT_GT(float(accel_s), 10) << bad;
        EXPECT_GT(float(jerk_s), 10) << bad;
        EXPECT_LT(float(accel_s), 40) << bad;
        EXPECT_LT(float(jerk_s), 40) << bad;
    }
    EXPECT_NEAR(Limit::straight_time_s(NAN, 2.5, 5), 2.95, 0.001);
    EXPECT_NEAR(Limit::straight_time_s(INFINITY, 2.5, 5), 2.95, 0.001);
}

TEST(LandingTargetLimits, EachRefusalHasItsText)
{
    EXPECT_TRUE(Limit::text(Refusal::NONE) == nullptr);
    EXPECT_TRUE(Limit::text(Refusal::LOW) == nullptr);
    EXPECT_STREQ(Limit::text(Refusal::CUT_OFF), "pad cut off");
    EXPECT_STREQ(Limit::text(Refusal::BAD_DATA), "pad data not valid");
    EXPECT_STREQ(Limit::text(Refusal::NO_RANGEFINDER), "no rangefinder");
    EXPECT_STREQ(Limit::text(Refusal::TOO_FAR), "pad too far");
    EXPECT_STREQ(Limit::text(Refusal::FENCE), "pad not in fence");
    EXPECT_STREQ(Limit::text(Refusal::JUMP), "pad jumped");
    EXPECT_STREQ(Limit::text(Refusal::TIME), "pad time limit");
    EXPECT_STREQ(Limit::text(Refusal::LOST), "pad lost");
    EXPECT_STREQ(Limit::text(Refusal::NOT_REACHED), "pad not reached");
    // a new landing has no text
    Limit limit;
    EXPECT_EQ(int(limit.take_new_refusal()), int(Refusal::NONE));
}

AP_GTEST_MAIN()
