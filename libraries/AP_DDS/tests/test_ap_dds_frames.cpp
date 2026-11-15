/*
  Tests for the conversions between ROS axes (earth frame east-north-up,
  body frame forward-left-up) and ArduPilot axes (earth frame
  north-east-down, body frame forward-right-down) used for setpoints.
 */
#include <AP_gtest.h>

#include <AP_DDS/AP_DDS_ExternalControl.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// the conversion AP_DDS uses when it publishes the vehicle attitude, so
// that a published attitude sent straight back is the same attitude
static Quaternion ned_frd_to_enu_flu(const Quaternion &q)
{
    const Quaternion aux(q[0], q[2], q[1], -q[3]);
    const Quaternion transformation(sqrtF(2) * 0.5, 0, 0, sqrtF(2) * 0.5);
    return aux * transformation;
}

// quaternions q and -q are the same rotation
static void expect_same_rotation(const Quaternion &a, const Quaternion &b)
{
    const float dot = a.q1 * b.q1 + a.q2 * b.q2 + a.q3 * b.q3 + a.q4 * b.q4;
    EXPECT_NEAR(fabsf(dot), 1.0, 1e-5);
}

TEST(AP_DDS_FRAMES, yaw_enu_to_ned)
{
    // facing east
    EXPECT_NEAR(AP_DDS_External_Control::yaw_enu_to_ned(0), M_PI_2, 1e-6);
    // facing north
    EXPECT_NEAR(AP_DDS_External_Control::yaw_enu_to_ned(M_PI_2), 0, 1e-6);
    // facing west
    EXPECT_NEAR(fabsf(AP_DDS_External_Control::yaw_enu_to_ned(M_PI)), M_PI_2, 1e-6);
    EXPECT_LT(AP_DDS_External_Control::yaw_enu_to_ned(M_PI), 0);
    // facing south
    EXPECT_NEAR(fabsf(AP_DDS_External_Control::yaw_enu_to_ned(-M_PI_2)), M_PI, 1e-5);
    // results stay within one turn
    for (float yaw = -20; yaw < 20; yaw += 0.37) {
        const float ned = AP_DDS_External_Control::yaw_enu_to_ned(yaw);
        EXPECT_LE(ned, M_PI + 1e-5);
        EXPECT_GE(ned, -M_PI - 1e-5);
    }
}

TEST(AP_DDS_FRAMES, attitude_level_facing_east)
{
    // the ROS identity attitude is level with the nose pointing east
    const Quaternion ros_identity(1, 0, 0, 0);
    const Quaternion ned = AP_DDS_External_Control::attitude_enu_flu_to_ned_frd(ros_identity);
    float roll, pitch, yaw;
    ned.to_euler(roll, pitch, yaw);
    EXPECT_NEAR(roll, 0, 1e-5);
    EXPECT_NEAR(pitch, 0, 1e-5);
    EXPECT_NEAR(yaw, M_PI_2, 1e-5);
}

TEST(AP_DDS_FRAMES, attitude_level_facing_north)
{
    // rotated a quarter turn counter-clockwise about up: nose pointing north
    Quaternion ros;
    ros.from_euler(0, 0, M_PI_2);
    const Quaternion ned = AP_DDS_External_Control::attitude_enu_flu_to_ned_frd(ros);
    float roll, pitch, yaw;
    ned.to_euler(roll, pitch, yaw);
    EXPECT_NEAR(roll, 0, 1e-5);
    EXPECT_NEAR(pitch, 0, 1e-5);
    EXPECT_NEAR(yaw, 0, 1e-5);
}

TEST(AP_DDS_FRAMES, attitude_roll_keeps_its_sign)
{
    // roll is about the forward axis in both conventions: right wing down is positive
    Quaternion ros;
    ros.from_euler(radians(20), 0, M_PI_2);
    const Quaternion ned = AP_DDS_External_Control::attitude_enu_flu_to_ned_frd(ros);
    float roll, pitch, yaw;
    ned.to_euler(roll, pitch, yaw);
    EXPECT_NEAR(roll, radians(20), 1e-5);
    EXPECT_NEAR(pitch, 0, 1e-5);
    EXPECT_NEAR(yaw, 0, 1e-5);
}

TEST(AP_DDS_FRAMES, attitude_pitch_changes_sign)
{
    // in ROS a positive rotation about the left axis is nose down,
    // in ArduPilot a positive rotation about the right axis is nose up
    Quaternion ros;
    ros.from_euler(0, radians(15), M_PI_2);
    const Quaternion ned = AP_DDS_External_Control::attitude_enu_flu_to_ned_frd(ros);
    float roll, pitch, yaw;
    ned.to_euler(roll, pitch, yaw);
    EXPECT_NEAR(roll, 0, 1e-5);
    EXPECT_NEAR(pitch, -radians(15), 1e-5);
    EXPECT_NEAR(yaw, 0, 1e-5);
}

TEST(AP_DDS_FRAMES, attitude_round_trip_with_published_attitude)
{
    // whatever attitude AP_DDS publishes must come back unchanged
    const float angles_deg[] { -170, -90, -45, -10, 0, 10, 45, 90, 170 };
    for (const float roll_deg : angles_deg) {
        for (const float pitch_deg : { -80.0f, -30.0f, 0.0f, 30.0f, 80.0f }) {
            for (const float yaw_deg : angles_deg) {
                Quaternion ned;
                ned.from_euler(radians(roll_deg), radians(pitch_deg), radians(yaw_deg));
                const Quaternion ros = ned_frd_to_enu_flu(ned);
                const Quaternion back = AP_DDS_External_Control::attitude_enu_flu_to_ned_frd(ros);
                expect_same_rotation(ned, back);
            }
        }
    }
}

TEST(AP_DDS_FRAMES, attitude_conversion_keeps_unit_length)
{
    Quaternion ros;
    ros.from_euler(radians(33), radians(-21), radians(140));
    const Quaternion ned = AP_DDS_External_Control::attitude_enu_flu_to_ned_frd(ros);
    EXPECT_NEAR(ned.length(), 1.0, 1e-5);
}

AP_GTEST_MAIN()
