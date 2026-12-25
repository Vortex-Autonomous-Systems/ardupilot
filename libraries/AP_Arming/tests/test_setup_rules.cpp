/*
  Tests for the values that only the setup of a model knows
  (AP_Arming_SetupRules). A value that is not set refuses the arm, but only
  if a function uses it.
 */
#include <AP_gtest.h>

#include <math.h>
#include <string.h>

#include <AP_Arming/AP_Arming_SetupRules.h>
#include <AP_HAL/AP_HAL.h>
#include <AC_Fence/AC_Fence_BrakeWait.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using Rules = AP_Arming_SetupRules;

// the text starts with the name of the parameter, and with "PreArm: " it goes into one STATUSTEXT
static void expect_refused(const char *text, const char *name)
{
    ASSERT_NE(text, nullptr) << name;
    EXPECT_EQ(strncmp(text, name, strlen(name)), 0) << text;
    EXPECT_LE(strlen("PreArm: ") + strlen(text), 50U) << text;
}

TEST(SetupRules, FenceWait)
{
    for (const int16_t wait_s : { -1, -2, INT16_MIN }) {
        expect_refused(Rules::fence_wait(true, wait_s), "FENCE_BRK_WAIT");
        EXPECT_EQ(Rules::fence_wait(false, wait_s), nullptr) << wait_s;
    }
    // 0 is a choice: the vehicle stays in BRAKE
    for (const int16_t wait_s : { 0, 1, 10, 300, 900, INT16_MAX }) {
        EXPECT_EQ(Rules::fence_wait(true, wait_s), nullptr) << wait_s;
    }
    // the default of the parameter is refused
    expect_refused(Rules::fence_wait(true, AC_Fence_BrakeWait::PARAMETER_DEFAULT), "FENCE_BRK_WAIT");
}

TEST(SetupRules, PayloadId)
{
    // 281 has the same low 8 bits as 25
    for (const int16_t compid : { 0, 1, 24, 100, 154, 191, 281, -1, INT16_MIN, INT16_MAX }) {
        expect_refused(Rules::payload_id(true, compid), "GRIP_MAV_COMPID");
        EXPECT_EQ(Rules::payload_id(false, compid), nullptr) << compid;
    }
    for (int16_t compid = 25; compid <= 99; compid++) {
        EXPECT_EQ(Rules::payload_id(true, compid), nullptr) << compid;
    }
}

TEST(SetupRules, ObstacleDelay)
{
    for (const float delay_s : { 0.0f, -0.1f, -5.0f, float(NAN) }) {
        expect_refused(Rules::obstacle_delay(true, delay_s), "AVOID_OBS_DELAY");
        EXPECT_EQ(Rules::obstacle_delay(false, delay_s), nullptr) << delay_s;
    }
    for (const float delay_s : { 0.1f, 0.3f, 1.0f, 5.0f }) {
        EXPECT_EQ(Rules::obstacle_delay(true, delay_s), nullptr) << delay_s;
    }
}

AP_GTEST_MAIN()
