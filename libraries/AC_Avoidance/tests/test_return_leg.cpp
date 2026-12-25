/*
  Vortex: the start and the heights of the return leg with the obstacle
  function: the late start, the ceiling of the climbs and the height of the
  flight home. test_return.cpp has the decisions.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AC_Avoidance/AC_Avoid_ReturnLeg.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_Avoid_ReturnStart Start;
typedef AC_Avoid_ReturnHeight Height;
typedef Height::Ceiling Ceiling;
typedef Height::Target Target;

TEST(ReturnStart, OpenUntilAPositionIsThere)
{
    // the second start is 500 ms before the time starts again
    for (const uint32_t start_ms : { uint32_t(5000), uint32_t(UINT32_MAX - 500U) }) {
        SCOPED_TRACE(start_ms);
        Start s;
        EXPECT_FALSE(s.is_open());
        EXPECT_FALSE(s.late(start_ms + 100000U));
        s.open(start_ms);
        EXPECT_TRUE(s.is_open());
        // each try with no position calls it again. The time does not start again
        for (uint32_t t = 0; t < 1000; t += 100) {
            s.open(start_ms + t);
            EXPECT_FALSE(s.late(start_ms + t)) << t;
        }
        s.open(start_ms + 1000U);
        EXPECT_TRUE(s.late(start_ms + 1000U));
        // one text only, and the tries go on
        s.open(start_ms + 1100U);
        EXPECT_FALSE(s.late(start_ms + 60000U));
        EXPECT_TRUE(s.is_open());
        s.close();
        EXPECT_FALSE(s.is_open());
        EXPECT_FALSE(s.late(start_ms + 60000U));
        // the next return has its own time and its own text
        s.open(start_ms + 70000U);
        EXPECT_FALSE(s.late(start_ms + 70900U));
        EXPECT_TRUE(s.late(start_ms + 71000U));
    }
}

TEST(ReturnStart, AShortLossHasNoText)
{
    Start s;
    s.open(5000);
    s.close();
    EXPECT_FALSE(s.is_open());
    EXPECT_FALSE(s.late(100000));
}

// a vehicle 25 m above the origin. The return leg started at 20 m, and RTL_OBS_CLIMB is 30 m
static Ceiling ceiling()
{
    Ceiling c {};
    c.up_m = 25;
    c.start_up_m = 20;
    c.climb_m = 30;
    c.margin_m = 2;
    return c;
}

TEST(ReturnCeiling, ClimbOfTheParameter)
{
    Ceiling c = ceiling();
    EXPECT_FLOAT_EQ(25, Height::room_m(c));
    c.climb_m = 0;
    EXPECT_FLOAT_EQ(-5, Height::room_m(c));
    // a negative value is 0
    c.climb_m = -20;
    EXPECT_FLOAT_EQ(-5, Height::room_m(c));
}

TEST(ReturnCeiling, AltitudeFence)
{
    // the fence is 38 m above home less its margin, and the vehicle is 31 m above home
    Ceiling c = ceiling();
    c.fence_alt_good = true;
    c.fence_m = 38;
    c.fence_alt_m = 31;
    EXPECT_FLOAT_EQ(25, Height::room_m(c));     // the fence is off
    c.has_fence = true;
    EXPECT_FLOAT_EQ(7, Height::room_m(c));
    // the vehicle is above it
    c.fence_alt_m = 40;
    EXPECT_FLOAT_EQ(-2, Height::room_m(c));
    // a fence that is higher than the parameter
    c.fence_m = 1000;
    EXPECT_FLOAT_EQ(25, Height::room_m(c));
    // the height in the frame of the fence is not known: no climb
    c.fence_alt_good = false;
    EXPECT_FLOAT_EQ(0, Height::room_m(c));
}

TEST(ReturnCeiling, LimitOfTheEstimator)
{
    Ceiling c = ceiling();
    c.limit_up_m = 28;
    EXPECT_FLOAT_EQ(25, Height::room_m(c));
    c.has_limit = true;
    EXPECT_FLOAT_EQ(3, Height::room_m(c));
    c.limit_up_m = 100;
    EXPECT_FLOAT_EQ(25, Height::room_m(c));
}

TEST(ReturnCeiling, SensorThatLooksUp)
{
    Ceiling c = ceiling();
    c.above_m = 6;
    EXPECT_FLOAT_EQ(25, Height::room_m(c));
    c.has_above = true;
    EXPECT_FLOAT_EQ(4, Height::room_m(c));
    // nearer than AVOID_MARGIN: less than no height
    c.above_m = 0.5f;
    EXPECT_FLOAT_EQ(-1.5f, Height::room_m(c));
    // no correct distance
    c.above_m = 0;
    EXPECT_FLOAT_EQ(25, Height::room_m(c));
}

// each combination: the lowest limit applies
TEST(ReturnCeiling, TheLowestLimit)
{
    static const float rooms[] = { -3, 0, 4, 9, 50 };
    unsigned count = 0;
    for (const float by_parameter : rooms) {
        for (const float by_limit : rooms) {
            for (const float by_fence : rooms) {
                for (const float by_sensor : rooms) {
                    Ceiling c = ceiling();
                    // a parameter that is not negative cannot give less than the start height
                    c.start_up_m = c.up_m + by_parameter;
                    c.climb_m = 0;
                    c.has_limit = c.has_fence = c.has_above = c.fence_alt_good = true;
                    c.limit_up_m = c.up_m + by_limit;
                    c.fence_alt_m = 100;
                    c.fence_m = 100 + by_fence;
                    // a distance of 0 or less is not correct: the margin is larger than the lowest limit
                    c.margin_m = 5;
                    c.above_m = 5 + by_sensor;
                    const float lowest = MIN(MIN(by_parameter, by_limit), MIN(by_fence, by_sensor));
                    EXPECT_NEAR(lowest, Height::room_m(c), 0.001f);
                    count++;
                }
            }
        }
    }
    EXPECT_EQ(625U, count);
}

TEST(ReturnFlightHome, NotLowerThanNow)
{
    // the vehicle climbed 10 m at an obstacle. The planned height is 20 m above the terrain
    Target t = Height::flight_home(20, true, 30, 55, 0);
    EXPECT_FLOAT_EQ(30, t.alt_m);
    EXPECT_FALSE(t.from_origin);
    // it never goes lower than planned
    t = Height::flight_home(20, true, 15, 55, 0);
    EXPECT_FLOAT_EQ(20, t.alt_m);
    EXPECT_FALSE(t.from_origin);
    // the position controller adds its offset
    t = Height::flight_home(20, true, 30, 55, 4);
    EXPECT_FLOAT_EQ(26, t.alt_m);
}

TEST(ReturnFlightHome, HeightNotKnown)
{
    // no terrain data, or the rangefinder does not see the ground: the present height, and not the planned one
    Target t = Height::flight_home(20, false, 0, 55, 0);
    EXPECT_FLOAT_EQ(55, t.alt_m);
    EXPECT_TRUE(t.from_origin);
    t = Height::flight_home(200, false, 1000, 55, 4);
    EXPECT_FLOAT_EQ(51, t.alt_m);
    EXPECT_TRUE(t.from_origin);
}

AP_GTEST_MAIN()
