/*
  The limits of the position controller on the down axis: the speed and the
  distance of a correction to a height above the vehicle and below it.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_AttitudeControl/AC_VerticalLimits.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// AP_Param sends texts to the ground station
GCS_Dummy _gcs;

// the gain of the controller (1/s)
static constexpr float KP = 1.0f;
static constexpr float TOLERANCE = 1.0e-3f;

struct Speeds {
    float descent_ms;
    float climb_ms;
    float accel_mss;
    // the largest errors (m). With v as the speed, a as the acceleration and the gain 1/s: v if v is less than a, else
    // a/2 + v*v/(2*a)
    float below_m;
    float above_m;
};

static const Speeds setups[] {
    { 1.5f, 2.5f, 1.0f, 1.625f, 3.625f },
    { 1.5f, 2.5f, 2.5f, 1.5f, 2.5f },
    { 1.5f, 4.0f, 2.0f, 1.5f, 5.0f },
    { 2.0f, 3.0f, 1.0f, 2.5f, 5.0f },
    { 3.0f, 1.0f, 1.0f, 5.0f, 1.0f },
};

class VerticalLimits : public ::testing::Test
{
protected:
    AC_P_1D controller{KP};

    // the speed for a target. Down is positive, and the vehicle is at height_m. The controller moves the target to its
    // largest error
    float speed_ms(float height_m, float target_height_m, float &new_target_height_m)
    {
        postype_t target = -target_height_m;
        const float down_ms = controller.update_all(target, -height_m);
        new_target_height_m = -target;
        return down_ms;
    }
};

TEST_F(VerticalLimits, ACorrectionUpHasTheClimbSpeed)
{
    for (const Speeds &setup : setups) {
        controller.set_kP(KP);
        AC_VerticalLimits::set(controller, setup.descent_ms, setup.climb_ms, setup.accel_mss);
        float target_m;
        EXPECT_NEAR(speed_ms(20, 50, target_m), -setup.climb_ms, TOLERANCE);
        EXPECT_NEAR(target_m, 20 + setup.above_m, TOLERANCE);
    }
}

TEST_F(VerticalLimits, ACorrectionDownHasTheDescentSpeed)
{
    for (const Speeds &setup : setups) {
        controller.set_kP(KP);
        AC_VerticalLimits::set(controller, setup.descent_ms, setup.climb_ms, setup.accel_mss);
        float target_m;
        EXPECT_NEAR(speed_ms(50, 20, target_m), setup.descent_ms, TOLERANCE);
        EXPECT_NEAR(target_m, 50 - setup.below_m, TOLERANCE);
    }
}

TEST_F(VerticalLimits, ASmallErrorHasNoLimit)
{
    controller.set_kP(KP);
    AC_VerticalLimits::set(controller, 1.5f, 2.5f, 1.0f);
    float target_m;
    EXPECT_NEAR(speed_ms(20, 20.5f, target_m), -0.5f, TOLERANCE);
    EXPECT_NEAR(target_m, 20.5f, TOLERANCE);
    EXPECT_NEAR(speed_ms(20, 19.5f, target_m), 0.5f, TOLERANCE);
    EXPECT_NEAR(target_m, 19.5f, TOLERANCE);
}

TEST_F(VerticalLimits, TheSignOfAnArgumentHasNoEffect)
{
    for (const Speeds &setup : setups) {
        for (const float descent_sign : { 1.0f, -1.0f }) {
            for (const float climb_sign : { 1.0f, -1.0f }) {
                for (const float accel_sign : { 1.0f, -1.0f }) {
                    controller.set_kP(KP);
                    AC_VerticalLimits::set(controller, descent_sign * setup.descent_ms, climb_sign * setup.climb_ms,
                                           accel_sign * setup.accel_mss);
                    EXPECT_NEAR(controller.get_error_min(), -setup.above_m, TOLERANCE);
                    EXPECT_NEAR(controller.get_error_max(), setup.below_m, TOLERANCE);
                }
            }
        }
    }
}

AP_GTEST_MAIN()
