/*
  The companion disarms a Rover only while it stands (F-19, S-125).
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_ExternalControl/AP_ExternalControl_RoverStop.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using RoverStop = AP_ExternalControl_RoverStop;

// ATC_STOP_SPEED has the default 0.1 m/s and a range to 0.5 m/s
TEST(RoverStop, TheSpeedDecides)
{
    for (const bool motors : { false, true }) {
        EXPECT_TRUE(RoverStop::stands(true, 0.0f, 0.1f, motors));
        EXPECT_TRUE(RoverStop::stands(true, 0.1f, 0.1f, motors));
        EXPECT_FALSE(RoverStop::stands(true, 0.11f, 0.1f, motors));
        EXPECT_FALSE(RoverStop::stands(true, 2.0f, 0.1f, motors));
        EXPECT_FALSE(RoverStop::stands(true, 20.0f, 0.1f, motors));
    }
}

// the parameter makes the limit larger, but not smaller than the noise
TEST(RoverStop, TheStopSpeedOfTheVehicle)
{
    EXPECT_TRUE(RoverStop::stands(true, 0.5f, 0.5f, false));
    EXPECT_FALSE(RoverStop::stands(true, 0.51f, 0.5f, false));
    for (const float parameter : { 0.0f, -1.0f }) {
        EXPECT_TRUE(RoverStop::stands(true, 0.09f, parameter, false));
        EXPECT_FALSE(RoverStop::stands(true, 0.11f, parameter, false));
    }
}

// with no velocity estimate the speed has no meaning
TEST(RoverStop, NoSpeedEstimate)
{
    for (const float speed : { 0.0f, 2.0f }) {
        EXPECT_TRUE(RoverStop::stands(false, speed, 0.1f, false));
        EXPECT_FALSE(RoverStop::stands(false, speed, 0.1f, true));
    }
}

AP_GTEST_MAIN()
