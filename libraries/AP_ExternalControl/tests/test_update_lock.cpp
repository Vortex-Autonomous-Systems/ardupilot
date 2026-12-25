/*
  The values of the update lock DDS_UPD_LOCK and the writes of it (S-150).
 */
#include <AP_gtest.h>

#include <fenv.h>
#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_ExternalControl/AP_ExternalControl_UpdateLock.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using UpdateLock = AP_ExternalControl_UpdateLock;

// the numbers of the contract
static const int16_t HOLD = 30000;
static const int16_t MAX_S = 1800;

TEST(UpdateLockValue, TheNumbersOfTheContract)
{
    EXPECT_EQ(HOLD, int16_t(UpdateLock::HOLD));
    EXPECT_EQ(MAX_S, int16_t(UpdateLock::MAX_S));
}

// only the one value 30000 has no limit
TEST(UpdateLockValue, EachValueOfTheParameter)
{
    for (int32_t value = INT16_MIN; value <= INT16_MAX; value++) {
        int16_t expected = MAX_S;
        if (value <= 0) {
            expected = 0;
        } else if (value < MAX_S) {
            expected = value;
        } else if (value == HOLD) {
            expected = HOLD;
        }
        ASSERT_EQ(expected, UpdateLock::used(value, false)) << value;
        ASSERT_EQ(0, UpdateLock::used(value, true)) << value;
    }
}

TEST(UpdateLockValue, TheValuesAtTheLimits)
{
    EXPECT_EQ(1, UpdateLock::used(1, false));
    EXPECT_EQ(1799, UpdateLock::used(1799, false));
    EXPECT_EQ(1800, UpdateLock::used(1800, false));
    EXPECT_EQ(1800, UpdateLock::used(1801, false));
    EXPECT_EQ(1800, UpdateLock::used(29999, false));
    EXPECT_EQ(30000, UpdateLock::used(30000, false));
    EXPECT_EQ(1800, UpdateLock::used(30001, false));
    EXPECT_EQ(1800, UpdateLock::used(32767, false));
    EXPECT_EQ(0, UpdateLock::used(-30000, false));
}

// a person or a script
TEST(UpdateLockWrite, WhileArmedOnlyZero)
{
    for (const float value : { 0.4f, 1.0f, 600.0f, 1800.0f, 30000.0f, -1.0f, NAN, INFINITY }) {
        EXPECT_TRUE(UpdateLock::write_permitted(value, false)) << value;
        EXPECT_FALSE(UpdateLock::write_permitted(value, true)) << value;
    }
    EXPECT_TRUE(UpdateLock::write_permitted(0.0f, false));
    EXPECT_TRUE(UpdateLock::write_permitted(0.0f, true));
}

TEST(UpdateLockWrite, TheCompanionDoesNotReplaceHoldByATime)
{
    for (const float value : { 0.4f, 1.0f, 600.0f, 1800.0f, 1801.0f, 29999.0f, 30001.0f, 32767.0f, -1.0f, NAN, INFINITY }) {
        EXPECT_FALSE(UpdateLock::companion_write_permitted(value, false, HOLD)) << value;
        EXPECT_FALSE(UpdateLock::companion_write_permitted(value, true, HOLD)) << value;
        // with no lock or with a lease each value is permitted on the ground
        for (const float present : { 0.0f, 1.0f, 600.0f, 1800.0f }) {
            EXPECT_TRUE(UpdateLock::companion_write_permitted(value, false, present)) << value;
            EXPECT_FALSE(UpdateLock::companion_write_permitted(value, true, present)) << value;
        }
    }
}

TEST(UpdateLockWrite, TheCompanionStartsAndEndsHold)
{
    for (const float present : { 0.0f, 600.0f, 1800.0f, 30000.0f }) {
        EXPECT_TRUE(UpdateLock::companion_write_permitted(30000.0f, false, present)) << present;
        EXPECT_FALSE(UpdateLock::companion_write_permitted(30000.0f, true, present)) << present;
        EXPECT_TRUE(UpdateLock::companion_write_permitted(0.0f, false, present)) << present;
        EXPECT_TRUE(UpdateLock::companion_write_permitted(0.0f, true, present)) << present;
    }
}

// SITL stops at a floating point exception, so the check of a write must not
// cause one
TEST(UpdateLockWrite, NoFloatingPointException)
{
    // volatile: the compiler must not calculate the result
    volatile float value;
    volatile bool result;
    for (const float bad : { NAN, -NAN, INFINITY, -INFINITY }) {
        value = bad;
        for (const bool armed : { false, true }) {
            feclearexcept(FE_INVALID);
            result = UpdateLock::write_permitted(value, armed);
            EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad;
            EXPECT_EQ(result, !armed) << bad;
            for (const float present : { 0.0f, 600.0f, 30000.0f }) {
                feclearexcept(FE_INVALID);
                result = UpdateLock::companion_write_permitted(value, armed, present);
                EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad << " " << present;
                EXPECT_EQ(result, !armed && present < 30000.0f) << bad << " " << present;
            }
        }
    }
    feclearexcept(FE_INVALID);
}

AP_GTEST_MAIN()
