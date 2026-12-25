/*
  A QuadPlane that waits in GUIDED on the ground does not fly (F-19).
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_ExternalControl/AP_ExternalControl_VtolGround.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using VtolGround = AP_ExternalControl_VtolGround;

// the station armed the aircraft. It waits for the take-off command, and
// the time has no effect
TEST(VtolGround, IdleMotorsInGuidedDoNotFly)
{
    EXPECT_TRUE(VtolGround::idle_in_guided(true, false, true, 0.0f));
    EXPECT_TRUE(VtolGround::idle_in_guided(true, false, true, 0.01f));
}

// each other state keeps the upstream checks. The companion must not disarm
// an aircraft that flies
TEST(VtolGround, EachOtherStateKeepsTheUpstreamChecks)
{
    // a different mode
    EXPECT_FALSE(VtolGround::idle_in_guided(false, false, true, 0.0f));
    // the take-off started
    EXPECT_FALSE(VtolGround::idle_in_guided(true, true, true, 0.0f));
    // the motors have power
    EXPECT_FALSE(VtolGround::idle_in_guided(true, false, false, 0.0f));
    // the motors have a throttle demand
    EXPECT_FALSE(VtolGround::idle_in_guided(true, false, true, 0.011f));
    EXPECT_FALSE(VtolGround::idle_in_guided(true, false, true, 0.5f));
}

// in a mission: the motors must carry the vehicle, and they do not
TEST(VtolGround, MissionOnTheGround)
{
    EXPECT_TRUE(VtolGround::waits_in_mission(true, true, false));
    EXPECT_TRUE(VtolGround::waits_in_mission(true, false, true));
    // the motors have power
    EXPECT_FALSE(VtolGround::waits_in_mission(true, false, false));
    // the wing carries the vehicle
    EXPECT_FALSE(VtolGround::waits_in_mission(false, true, false));
    EXPECT_FALSE(VtolGround::waits_in_mission(false, false, true));
    EXPECT_FALSE(VtolGround::waits_in_mission(false, false, false));
}

// after a companion segment on the ground
TEST(VtolGround, SegmentEndThatCanLift)
{
    // no lift motors, the throttle stays suppressed, and no take-off comes
    EXPECT_FALSE(VtolGround::segment_end_can_lift(false, true, false));
    EXPECT_TRUE(VtolGround::segment_end_can_lift(true, true, false));
    EXPECT_TRUE(VtolGround::segment_end_can_lift(false, false, false));
    EXPECT_TRUE(VtolGround::segment_end_can_lift(false, true, true));
}

AP_GTEST_MAIN()
