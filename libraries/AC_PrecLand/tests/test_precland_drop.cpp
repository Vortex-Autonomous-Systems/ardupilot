/*
  Vortex O4: a payload place after a refusal of the landing pad. The numbers
  are here as values, and not as names of the header.
 */
#include <AP_gtest.h>

#include <fenv.h>
#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_PrecLand/AC_PrecLand_Drop.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_PrecLand_Drop Drop;
typedef AC_PrecLand_Limit::Refusal Refusal;

// one descent, with a loop of 10 ms. The vehicle is 6 m below the height where
// the descent started
class PayloadDrop : public testing::Test
{
protected:
    char step(Refusal refusal, float distance_m, bool cut_off = false, bool pilot_moves = false)
    {
        now_ms += 10;
        way.distance_m = distance_m;
        switch (drop.update(refusal, cut_off, pilot_moves, way, now_ms)) {
        case Drop::Step::DESCEND:
            return 'd';
        case Drop::Step::CLIMB:
            return 'c';
        case Drop::Step::RETURN:
            return 'r';
        case Drop::Step::NO_RELEASE:
            return 'n';
        }
        return '?';
    }

    // the refusal, and the climb to the height of the start
    void climb(Refusal refusal, float distance_m)
    {
        way.climb_m = 6;
        EXPECT_EQ(step(refusal, distance_m), 'c');
        way.climb_m = 0.4;
    }

    Drop drop;
    Drop::Way way { 0, 1, 6, 2.5, 0.5 };
    uint32_t now_ms = 5000;
};

static const Refusal fallbacks[] = {
    Refusal::BAD_DATA, Refusal::NO_RANGEFINDER, Refusal::TOO_FAR, Refusal::FENCE,
    Refusal::JUMP, Refusal::TIME, Refusal::LOST, Refusal::NOT_REACHED,
};

TEST_F(PayloadDrop, DescentToThePad)
{
    for (uint16_t i = 0; i < 3000; i++) {
        ASSERT_EQ(step(Refusal::NONE, 4), 'd');
    }
    // the vehicle is at the pad, 4 m from the planned point
    EXPECT_EQ(step(Refusal::LOW, 4), 'd');
    EXPECT_EQ(step(Refusal::LOW, 4), 'd');
}

TEST_F(PayloadDrop, EachOtherRefusalGoesToThePlannedPoint)
{
    for (const Refusal refusal : fallbacks) {
        drop.start();
        EXPECT_EQ(step(Refusal::NONE, 3), 'd');
        climb(refusal, 3);
        for (uint16_t i = 0; i < 300; i++) {
            ASSERT_EQ(step(refusal, 3), 'r') << int(refusal);
        }
        EXPECT_EQ(step(refusal, 0.51), 'r') << int(refusal);
        EXPECT_EQ(step(refusal, 0.49), 'd') << int(refusal);
        // the decision is final: a gust does not start it again
        EXPECT_EQ(step(refusal, 0.6), 'd') << int(refusal);
        EXPECT_EQ(step(refusal, 3), 'd') << int(refusal);
    }
}

// a load can hang on a line: no way back below the height of the start
TEST_F(PayloadDrop, ClimbsBeforeTheWayBack)
{
    for (const float climb_m : { 6.0f, 3.0f, 0.51f }) {
        way.climb_m = climb_m;
        EXPECT_EQ(step(Refusal::JUMP, 3), 'c') << climb_m;
        // the wind moves the vehicle over the planned point: the climb continues
        EXPECT_EQ(step(Refusal::JUMP, 0.1), 'c') << climb_m;
    }
    way.climb_m = 0.49;
    EXPECT_EQ(step(Refusal::JUMP, 3), 'r');
    // the height is not a new decision on the way back
    way.climb_m = 0.7;
    EXPECT_EQ(step(Refusal::JUMP, 3), 'r');
    EXPECT_EQ(step(Refusal::JUMP, 0.4), 'd');

    // the vehicle is higher than the start, or it is there already
    drop.start();
    way.climb_m = -1;
    EXPECT_EQ(step(Refusal::JUMP, 3), 'r');
}

TEST_F(PayloadDrop, WindAtTheEndOfTheClimb)
{
    way.climb_m = 6;
    EXPECT_EQ(step(Refusal::JUMP, 3), 'c');
    way.climb_m = 0.4;
    EXPECT_EQ(step(Refusal::JUMP, 0.4), 'd');
}

TEST_F(PayloadDrop, NoStopNearThePlannedPoint)
{
    EXPECT_EQ(step(Refusal::TOO_FAR, 0.49), 'd');
    EXPECT_EQ(step(Refusal::TOO_FAR, 0.51), 'd');
}

// PLND_LIM_ERR of the model
TEST_F(PayloadDrop, ReachedIsAValueOfTheModel)
{
    way.reached_m = 1.5;
    EXPECT_EQ(step(Refusal::TOO_FAR, 1.4), 'd');
    drop.start();
    way.climb_m = 1.6;
    EXPECT_EQ(step(Refusal::TOO_FAR, 1.6), 'c');
    way.climb_m = 1.4;
    EXPECT_EQ(step(Refusal::TOO_FAR, 1.6), 'r');
    EXPECT_EQ(step(Refusal::TOO_FAR, 1.4), 'd');
}

TEST_F(PayloadDrop, CutOffIsStraightDown)
{
    EXPECT_EQ(step(Refusal::CUT_OFF, 4), 'd');
    EXPECT_EQ(step(Refusal::CUT_OFF, 4), 'd');
    // also in the climb
    drop.start();
    EXPECT_EQ(step(Refusal::JUMP, 4), 'c');
    EXPECT_EQ(step(Refusal::JUMP, 4, true), 'd');
    EXPECT_EQ(step(Refusal::JUMP, 4), 'd');
    // also on the way back
    drop.start();
    climb(Refusal::JUMP, 4);
    EXPECT_EQ(step(Refusal::JUMP, 4), 'r');
    EXPECT_EQ(step(Refusal::JUMP, 3.9, true), 'd');
    // the end of the cut-off does not start the way back again
    EXPECT_EQ(step(Refusal::JUMP, 3.9), 'd');
}

TEST_F(PayloadDrop, PilotSelectsThePlace)
{
    EXPECT_EQ(step(Refusal::JUMP, 4), 'c');
    EXPECT_EQ(step(Refusal::JUMP, 4, false, true), 'd');
    EXPECT_EQ(step(Refusal::JUMP, 4), 'd');
    drop.start();
    climb(Refusal::JUMP, 4);
    EXPECT_EQ(step(Refusal::JUMP, 4), 'r');
    EXPECT_EQ(step(Refusal::JUMP, 4, false, true), 'd');
    EXPECT_EQ(step(Refusal::JUMP, 4), 'd');
    // the stick before the refusal
    drop.start();
    EXPECT_EQ(step(Refusal::NONE, 4, false, true), 'd');
    EXPECT_EQ(step(Refusal::JUMP, 4, false, true), 'd');
}

TEST_F(PayloadDrop, NoReleaseAfter20Seconds)
{
    climb(Refusal::LOST, 3);
    EXPECT_EQ(step(Refusal::LOST, 3), 'r');
    for (uint16_t i = 0; i < 1999; i++) {
        ASSERT_EQ(step(Refusal::LOST, 3), 'r') << i;
    }
    EXPECT_EQ(step(Refusal::LOST, 3), 'n');
    // it stays: also at the point, and with the cut-off
    EXPECT_EQ(step(Refusal::LOST, 0), 'n');
    EXPECT_EQ(step(Refusal::LOST, 3, true), 'n');
    // the item starts again
    drop.start();
    EXPECT_EQ(step(Refusal::NONE, 3), 'd');
}

// the vehicle does not come to the height: never an endless climb
TEST_F(PayloadDrop, NoReleaseAfterALongClimb)
{
    // 6 m at 2.5 m/s: the shortest time, 20 s
    EXPECT_EQ(step(Refusal::LOST, 3), 'c');
    for (uint16_t i = 0; i < 1999; i++) {
        ASSERT_EQ(step(Refusal::LOST, 3), 'c') << i;
    }
    EXPECT_EQ(step(Refusal::LOST, 3), 'n');
    way.climb_m = 0;
    EXPECT_EQ(step(Refusal::LOST, 3), 'n');

    // 50 m at 2 m/s: 42.5 s. The time stays the time of the start of the climb
    drop.start();
    way.climb_m = 50;
    way.climb_speed_ms = 2;
    EXPECT_EQ(step(Refusal::LOST, 3), 'c');
    way.climb_m = 5;
    for (uint16_t i = 0; i < 4245; i++) {
        ASSERT_EQ(step(Refusal::LOST, 3), 'c') << i;
    }
    for (uint8_t i = 0; i < 10; i++) {
        step(Refusal::LOST, 3);
    }
    EXPECT_EQ(step(Refusal::LOST, 3), 'n');
}

// the way back has its full time after a climb of 15 s
TEST_F(PayloadDrop, TimeOfTheWayBackStartsAfterTheClimb)
{
    for (uint16_t i = 0; i < 1500; i++) {
        ASSERT_EQ(step(Refusal::LOST, 3), 'c') << i;
    }
    way.climb_m = 0.4;
    for (uint16_t i = 0; i < 2000; i++) {
        ASSERT_EQ(step(Refusal::LOST, 3), 'r') << i;
    }
    EXPECT_EQ(step(Refusal::LOST, 3), 'n');
}

// a very small speed does not give a longer time: 60 s for the way back, and
// 5 minutes for the climb
TEST_F(PayloadDrop, LargestTimes)
{
    way.speed_ms = 0.05;
    climb(Refusal::LOST, 10);
    for (uint16_t i = 0; i < 6000; i++) {
        ASSERT_EQ(step(Refusal::LOST, 10), 'r') << i;
    }
    EXPECT_EQ(step(Refusal::LOST, 10), 'n');

    drop.start();
    way.climb_m = 1000;
    way.climb_speed_ms = 1;
    for (uint16_t i = 0; i < 30000; i++) {
        ASSERT_EQ(step(Refusal::LOST, 10), 'c') << i;
    }
    EXPECT_EQ(step(Refusal::LOST, 10), 'n');
}

TEST_F(PayloadDrop, TimeStartsAtTheRefusalAndWraps)
{
    now_ms = UINT32_MAX - 60000;
    for (uint16_t i = 0; i < 5000; i++) {
        ASSERT_EQ(step(Refusal::NONE, 3), 'd');
    }
    way.climb_m = 0;
    for (uint16_t i = 0; i < 2000; i++) {
        ASSERT_EQ(step(Refusal::LOST, 3), 'r') << i;
    }
    EXPECT_EQ(step(Refusal::LOST, 3), 'n');
}

// a model with the largest distance and the lowest speed of PLND_LIM_*: 10 m at
// 0.3 m/s take 33 s
TEST_F(PayloadDrop, LongWayBackHasMoreTime)
{
    way.speed_ms = 0.3;
    climb(Refusal::LOST, 10);
    EXPECT_EQ(step(Refusal::LOST, 10), 'r');
    // the time stays the time of the start of the way, also when the vehicle comes nearer
    way.speed_ms = 2;
    for (uint16_t i = 0; i < 5490; i++) {
        ASSERT_EQ(step(Refusal::LOST, 1), 'r') << i;
    }
    for (uint8_t i = 0; i < 20; i++) {
        step(Refusal::LOST, 1);
    }
    EXPECT_EQ(step(Refusal::LOST, 1), 'n');
}

TEST(PayloadDropTime, FollowsFromTheDistanceAndTheSpeed)
{
    // never less than 20 s
    EXPECT_EQ(Drop::way_time_ms(0, 1, 60000), 20000U);
    EXPECT_EQ(Drop::way_time_ms(5, 1, 60000), 20000U);
    EXPECT_EQ(Drop::way_time_ms(10, 1, 60000), 20000U);
    EXPECT_EQ(Drop::way_time_ms(-5, 1, 60000), 20000U);
    // 1.5 times the flight time plus 5 s
    EXPECT_NEAR(Drop::way_time_ms(5, 0.3, 60000), 30000, 2);
    EXPECT_NEAR(Drop::way_time_ms(10, 0.5, 60000), 35000, 2);
    EXPECT_NEAR(Drop::way_time_ms(10, 0.3, 60000), 55000, 2);
    // never more than 60 s
    EXPECT_EQ(Drop::way_time_ms(10, 0.2, 60000), 60000U);
    EXPECT_EQ(Drop::way_time_ms(10, 0, 60000), 60000U);
    EXPECT_EQ(Drop::way_time_ms(10, -1, 60000), 60000U);
    // each way in the ranges of the parameters has 1.5 times its flight time
    for (uint8_t distance = 1; distance <= 10; distance++) {
        for (const float speed : { 0.3f, 0.5f, 1.0f, 2.0f }) {
            EXPECT_GT(Drop::way_time_ms(distance, speed, 60000), 1500 * distance / speed) << int(distance) << " m, " << speed << " m/s";
        }
    }
    // the climb: no more than 5 minutes
    EXPECT_EQ(Drop::way_time_ms(6, 2.5, 300000), 20000U);
    EXPECT_NEAR(Drop::way_time_ms(50, 2, 300000), 42500, 2);
    EXPECT_NEAR(Drop::way_time_ms(120, 1, 300000), 185000, 20);
    EXPECT_EQ(Drop::way_time_ms(1000, 1, 300000), 300000U);
    for (const float bad : { NAN, INFINITY, -INFINITY }) {
        feclearexcept(FE_ALL_EXCEPT);
        // volatile: the compiler must not move the calculation behind the next call
        volatile uint32_t time_ms = Drop::way_time_ms(bad, 1, 60000);
        volatile uint32_t time2_ms = Drop::way_time_ms(5, bad, 60000);
        EXPECT_EQ(fetestexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW), 0) << bad;
        EXPECT_EQ(uint32_t(time_ms), 20000U);
        EXPECT_EQ(uint32_t(time2_ms), 20000U);
    }
}

TEST_F(PayloadDrop, UnknownDistanceIsNotThePoint)
{
    for (const float bad : { NAN, INFINITY }) {
        drop.start();
        climb(Refusal::JUMP, bad);
        EXPECT_EQ(step(Refusal::JUMP, bad), 'r');
        EXPECT_EQ(step(Refusal::JUMP, bad), 'r');
        // an unknown height is not the height of the start
        drop.start();
        way.climb_m = bad;
        EXPECT_EQ(step(Refusal::JUMP, 3), 'c');
        EXPECT_EQ(step(Refusal::JUMP, 3), 'c');
    }
}

// a climb of 5 minutes is the longest one
TEST_F(PayloadDrop, LongestClimb)
{
    way.climb_m = 1000;
    way.climb_speed_ms = 0.5;
    for (uint16_t i = 0; i < 30000; i++) {
        ASSERT_EQ(step(Refusal::LOST, 3), 'c') << i;
    }
    EXPECT_EQ(step(Refusal::LOST, 3), 'n');
}

AP_GTEST_MAIN()
