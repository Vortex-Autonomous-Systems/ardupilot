/*
  Tests for the rule "the companion has control only while a fence limits the
  distance" (owner ruling of 2026-12-24). test_authority.cpp has the tests of
  the control itself.
 */
#include <AP_gtest.h>

#include <math.h>
#include <string.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_ExternalControl/AP_ExternalControl_FenceRule.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using FenceRule = AP_ExternalControl_FenceRule;

// each combination of the fence bits. Only a circle with a radius, or a
// loaded inclusion zone of a polygon fence, is a limit
TEST(FenceRuleTest, CompleteTable)
{
    uint32_t limits = 0;
    for (uint8_t bits = 0; bits < 32; bits++) {
        for (const float radius : { -1.0f, 0.0f, 30.0f, 10000.0f }) {
            FenceRule::Fence fence {};
            fence.action_acts = (bits & 1) != 0;
            fence.circle_on = (bits & 2) != 0;
            fence.circle_radius_m = radius;
            fence.polygon_on = (bits & 4) != 0;
            fence.polygon_loaded = (bits & 8) != 0;
            fence.inclusion_zones = (bits & 16) != 0 ? 1 : 0;
            const bool circle = (bits & 2) != 0 && radius > 1.0f;
            const bool zone = (bits & 28) == 28;
            const bool want = (bits & 1) != 0 && (circle || zone);
            EXPECT_EQ(FenceRule::limits_distance(fence), want) << "bits " << unsigned(bits) << ", radius " << radius;
            limits += want ? 1 : 0;
        }
    }
    // 16 cases with the action: the circle with 2 of 4 radii in 8 cases, and
    // the zone in 2 cases with each radius, less the 2 cases with the two
    EXPECT_EQ(limits, 22U);
}

TEST(FenceRuleTest, RadiusThatIsNoLimit)
{
    FenceRule::Fence fence { true, true, 1.0e6f, false, false, 0 };
    EXPECT_TRUE(FenceRule::limits_distance(fence));
    for (const float radius : { 1.1e6f, float(INFINITY), float(NAN) }) {
        fence.circle_radius_m = radius;
        EXPECT_FALSE(FenceRule::limits_distance(fence)) << radius;
    }
}

// FENCE_ACTION. The strings have one character for each value from 0
TEST(FenceRuleTest, ActionOfEachVehicle)
{
    const struct {
        FenceRule::Vehicle vehicle;
        const char *acts;
    } rows[] = {
        { FenceRule::Vehicle::COPTER, "-YYYYYYYYYY" },
        { FenceRule::Vehicle::PLANE,  "-Y----YYY--" },
        { FenceRule::Vehicle::ROVER,  "-YYYYYY----" },
    };
    for (const auto &row : rows) {
        for (uint8_t action = 0; action < strlen(row.acts); action++) {
            EXPECT_EQ(FenceRule::action_acts(row.vehicle, action), row.acts[action] == 'Y')
                << "vehicle " << unsigned(row.vehicle) << ", action " << unsigned(action);
        }
    }
    EXPECT_FALSE(FenceRule::action_acts(FenceRule::Vehicle::PLANE, -1));
    EXPECT_FALSE(FenceRule::action_acts(FenceRule::Vehicle::ROVER, -1));
}

TEST(FenceRuleTest, EndOfASegmentWithNoTimeLimit)
{
    EXPECT_TRUE(FenceRule::segment_must_end(true, false, 5001, 5000));
    EXPECT_FALSE(FenceRule::segment_must_end(true, false, 5000, 5000));
    // GUIDED, a segment with a time limit, and a watchdog that is off
    EXPECT_FALSE(FenceRule::segment_must_end(false, false, 5001, 5000));
    EXPECT_FALSE(FenceRule::segment_must_end(true, true, 5001, 5000));
    EXPECT_FALSE(FenceRule::segment_must_end(true, false, UINT32_MAX, 0));
}

AP_GTEST_MAIN()
