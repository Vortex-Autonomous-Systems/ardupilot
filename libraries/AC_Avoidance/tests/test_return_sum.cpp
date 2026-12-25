/*
  Vortex: the total limit of the ways of the companion in the Return with no
  outer limit of the fence (owner ruling of 2026-12-25).
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_Avoidance/AC_Avoid_ReturnSum.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_Avoid_ReturnSum Sum;

static const float WAY = 200;       // RTL_OBS_WAY

// an accepted way that the vehicle flies
static bool fly(Sum &sum, float length_m, bool outer_limit)
{
    sum.accepted(length_m);
    EXPECT_TRUE(sum.permitted(WAY, outer_limit)) << length_m;
    return sum.flies(outer_limit);
}

TEST(ReturnSum, AllWaysTogetherWithNoFence)
{
    Sum sum;
    EXPECT_FLOAT_EQ(200, sum.limit_m(WAY, false));
    fly(sum, 80, false);
    EXPECT_FLOAT_EQ(120, sum.limit_m(WAY, false));
    fly(sum, 80, false);
    EXPECT_FLOAT_EQ(40, sum.limit_m(WAY, false));
    // a way of 41 m is over the rest, and one of 40 m is not
    sum.accepted(41);
    EXPECT_FALSE(sum.permitted(WAY, false));
    sum.accepted(40);
    EXPECT_TRUE(sum.permitted(WAY, false));
    sum.flies(false);
    EXPECT_FLOAT_EQ(0, sum.limit_m(WAY, false));
    // the station makes RTL_OBS_WAY smaller or larger in flight
    EXPECT_FLOAT_EQ(0, sum.limit_m(100, false));
    EXPECT_FLOAT_EQ(50, sum.limit_m(250, false));
}

TEST(ReturnSum, OuterLimitChangesNothing)
{
    Sum sum;
    for (uint8_t i = 0; i < 20; i++) {
        EXPECT_FALSE(fly(sum, 150, true));
        EXPECT_FLOAT_EQ(200, sum.limit_m(WAY, true));
        EXPECT_FALSE(sum.refused(150, WAY, true));
    }
    sum.accepted(150);
    EXPECT_TRUE(sum.permitted(WAY, true));
}

// the ways count in each case, and the limit applies only with no outer limit
TEST(ReturnSum, FenceChangesInFlight)
{
    Sum sum;
    fly(sum, 150, true);
    EXPECT_FLOAT_EQ(50, sum.limit_m(WAY, false));
    // the fence goes off between the checks and the flight
    sum.accepted(100);
    EXPECT_TRUE(sum.permitted(WAY, true));
    EXPECT_FALSE(sum.permitted(WAY, false));
    // it goes off in the flight: the way continues to its end
    sum.flies(true);
    EXPECT_TRUE(sum.permitted(WAY, false));
    EXPECT_FLOAT_EQ(0, sum.limit_m(WAY, false));
    // on again
    EXPECT_FLOAT_EQ(200, sum.limit_m(WAY, true));
}

// a way counts one time, with its full length, and only when the vehicle flies it
TEST(ReturnSum, WhatCounts)
{
    Sum sum;
    // no way
    EXPECT_FALSE(sum.flies(false));
    EXPECT_FLOAT_EQ(200, sum.limit_m(WAY, false));
    // accepted and never flown
    sum.accepted(70);
    sum.accepted(90);
    EXPECT_FLOAT_EQ(200, sum.limit_m(WAY, false));
    // the first leg, the same leg after a look, and the next legs
    sum.flies(false);
    sum.flies(false);
    sum.flies(false);
    EXPECT_FLOAT_EQ(110, sum.limit_m(WAY, false));
}

TEST(ReturnSum, OnlyStartResets)
{
    Sum sum;
    fly(sum, 200, false);
    sum.refused(10, WAY, false);
    EXPECT_FLOAT_EQ(0, sum.limit_m(WAY, false));
    sum.start();
    EXPECT_FLOAT_EQ(200, sum.limit_m(WAY, false));
    // the texts come again too
    EXPECT_TRUE(fly(sum, 200, false));
    EXPECT_TRUE(sum.refused(10, WAY, false));
}

TEST(ReturnSum, ValuesThatAreNotGood)
{
    for (const bool outer_limit : { false, true }) {
        Sum sum;
        for (const float way_max_m : { 0.0f, -1.0f, float(NAN), float(INFINITY), -float(INFINITY) }) {
            EXPECT_FLOAT_EQ(0, sum.limit_m(way_max_m, outer_limit)) << way_max_m << outer_limit;
            // the limit of one way refuses it, and not the sum: no text
            EXPECT_FALSE(sum.refused(10, way_max_m, outer_limit)) << way_max_m << outer_limit;
        }
    }
    // a length that is not finite uses the sum
    for (const float length_m : { float(NAN), float(INFINITY) }) {
        Sum sum;
        sum.accepted(length_m);
        EXPECT_FALSE(sum.permitted(WAY, false)) << length_m;
        sum.flies(true);
        EXPECT_FLOAT_EQ(0, sum.limit_m(WAY, false)) << length_m;
        EXPECT_FALSE(sum.refused(length_m, WAY, false)) << length_m;
        // two of them, and the sum stays used
        sum.accepted(length_m);
        sum.flies(true);
        EXPECT_FLOAT_EQ(0, sum.limit_m(WAY, false)) << length_m;
    }
}

TEST(ReturnSum, EachTextOneTime)
{
    Sum sum;
    // the first way has a fence. The text comes at the first way with no fence
    EXPECT_FALSE(fly(sum, 50, true));
    EXPECT_TRUE(fly(sum, 50, false));
    EXPECT_FALSE(fly(sum, 50, false));

    // a way above RTL_OBS_WAY is refused also with no sum
    EXPECT_FALSE(sum.refused(201, WAY, false));
    EXPECT_TRUE(sum.refused(200, WAY, false));
    EXPECT_FALSE(sum.refused(200, WAY, false));
}

AP_GTEST_MAIN()
