/*
  The time limit of the "passed" state of an auxiliary authoriser.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Arming/AP_Arming.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_ARMING_AUX_AUTH_ENABLED

TEST(AuxAuthTimeout, NoLimitNeverExpires)
{
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(0, 0, 0));
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(0, 0, 1));
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(0, 1000, UINT32_MAX));
}

TEST(AuxAuthTimeout, Limit)
{
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(2000, 5000, 5000));
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(2000, 5000, 6999));
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(2000, 5000, 7000));
    EXPECT_TRUE(AP_Arming::aux_auth_pass_expired(2000, 5000, 7001));
    EXPECT_TRUE(AP_Arming::aux_auth_pass_expired(2000, 5000, 100000));
}

TEST(AuxAuthTimeout, MillisOverflow)
{
    const uint32_t pass_ms = UINT32_MAX - 999;     // 1000 ms before the overflow
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(2000, pass_ms, UINT32_MAX));
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(2000, pass_ms, 0));
    EXPECT_FALSE(AP_Arming::aux_auth_pass_expired(2000, pass_ms, 1000));
    EXPECT_TRUE(AP_Arming::aux_auth_pass_expired(2000, pass_ms, 1001));
}

#endif  // AP_ARMING_AUX_AUTH_ENABLED

AP_GTEST_MAIN()
