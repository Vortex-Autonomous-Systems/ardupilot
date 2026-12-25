/*
  A parameter of a command that is a number of a list: the action of the
  gripper, its number, a switch function and its position.
 */
#include <AP_gtest.h>

#include <fenv.h>
#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS_ExactParam.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static constexpr uint16_t UNCHANGED = 777;

static void expect_number(float value, uint16_t highest, uint16_t want)
{
    uint16_t number = UNCHANGED;
    EXPECT_TRUE(GCS_ExactParam::whole(value, highest, number)) << value;
    EXPECT_EQ(number, want) << value;
}

static void expect_refusal(float value, uint16_t highest)
{
    uint16_t number = UNCHANGED;
    EXPECT_FALSE(GCS_ExactParam::whole(value, highest, number)) << value;
    EXPECT_EQ(number, UNCHANGED) << value;
}

TEST(ExactParam, TheActionOfTheGripper)
{
    const uint16_t highest = GCS_ExactParam::GRIPPER_ACTION_HIGHEST;
    expect_number(0.0f, highest, 0);
    expect_number(1.0f, highest, 1);
    for (const float value : { 0.5f, -0.5f, 1.5f, 2.0f, 256.0f, 257.0f, -1.0f, 1.0e10f, -1.0e10f, NAN, INFINITY, -INFINITY }) {
        expect_refusal(value, highest);
    }
    // the values nearest to the two numbers
    expect_refusal(nextafterf(0.0f, 1.0f), highest);
    expect_refusal(nextafterf(0.0f, -1.0f), highest);
    expect_refusal(nextafterf(1.0f, 0.0f), highest);
    expect_refusal(nextafterf(1.0f, 2.0f), highest);
}

TEST(ExactParam, TheNumberOfTheGripper)
{
    const uint16_t highest = GCS_ExactParam::GRIPPER_HIGHEST;
    expect_number(0.0f, highest, 0);
    expect_number(1.0f, highest, 1);
    for (const float value : { 0.5f, 2.0f, 256.0f, -1.0f, NAN }) {
        expect_refusal(value, highest);
    }
}

TEST(ExactParam, ASwitchFunction)
{
    expect_number(19.0f, GCS_ExactParam::AUX_FUNCTION_HIGHEST, 19);
    expect_number(300.0f, GCS_ExactParam::AUX_FUNCTION_HIGHEST, 300);
    expect_number(65535.0f, GCS_ExactParam::AUX_FUNCTION_HIGHEST, 65535);
    for (const float value : { 19.5f, 18.9f, 65536.0f, 65555.0f, -19.0f, NAN }) {
        expect_refusal(value, GCS_ExactParam::AUX_FUNCTION_HIGHEST);
    }
    for (const uint16_t position : { 0, 1, 2 }) {
        expect_number(position, GCS_ExactParam::AUX_POSITION_HIGHEST, position);
    }
    for (const float value : { 0.5f, -0.5f, 1.5f, 2.5f, 3.0f, 256.0f, NAN }) {
        expect_refusal(value, GCS_ExactParam::AUX_POSITION_HIGHEST);
    }
}

// SITL stops at a floating point exception, so a refusal must not cause one
TEST(ExactParam, NoFloatingPointException)
{
    // volatile: the compiler must not calculate the result
    volatile float value = NAN;
    volatile bool result;

    // positive control: a comparison with a value that is no number
    feclearexcept(FE_INVALID);
    result = value >= 0.0f;
    EXPECT_FALSE(result);
    EXPECT_NE(fetestexcept(FE_INVALID), 0);

    for (const float bad : { NAN, -NAN, INFINITY, -INFINITY, 1.0e10f, 0.5f }) {
        value = bad;
        uint16_t number = UNCHANGED;
        feclearexcept(FE_INVALID);
        result = GCS_ExactParam::whole(value, GCS_ExactParam::GRIPPER_ACTION_HIGHEST, number);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad;
        EXPECT_FALSE(result) << bad;
    }
    feclearexcept(FE_INVALID);
}

AP_GTEST_MAIN()
