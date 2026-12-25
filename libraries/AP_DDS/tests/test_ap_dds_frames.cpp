/*
  Tests for the conversions between ROS axes (earth frame east-north-up,
  body frame forward-left-up) and ArduPilot axes (earth frame
  north-east-down, body frame forward-right-down) used for the published
  attitude and for setpoints. They do not need DDS, so this test runs on
  every board.
 */
#include <AP_gtest.h>

#include <stdlib.h>

#include <AP_DDS/AP_DDS_Frames.h>
#include <AP_DDS/AP_DDS_Message_Values.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// quaternions q and -q are the same rotation
static void expect_same_rotation(const Quaternion &a, const Quaternion &b)
{
    const float dot = a.q1 * b.q1 + a.q2 * b.q2 + a.q3 * b.q3 + a.q4 * b.q4;
    EXPECT_NEAR(fabsf(dot), 1.0, 1e-5);
}

// the same members as geometry_msgs/Quaternion, which is not in each build
struct QuaternionMessage {
    double x;
    double y;
    double z;
    double w;
};

// each value has its place in the message
TEST(AP_DDS_FRAMES, copy_quaternion_to_a_message)
{
    QuaternionMessage msg {};
    AP_DDS_Frames::copy_quaternion(Quaternion(0.5, -0.25, 0.75, -0.125), msg);
    EXPECT_FLOAT_EQ(msg.w, 0.5);
    EXPECT_FLOAT_EQ(msg.x, -0.25);
    EXPECT_FLOAT_EQ(msg.y, 0.75);
    EXPECT_FLOAT_EQ(msg.z, -0.125);

    // a vehicle that is level and points north has no rotation: only w is 1
    Quaternion level;
    level.from_euler(0, 0, 0);
    AP_DDS_Frames::copy_quaternion(level, msg);
    EXPECT_FLOAT_EQ(msg.w, 1);
    EXPECT_FLOAT_EQ(msg.x, 0);
    EXPECT_FLOAT_EQ(msg.y, 0);
    EXPECT_FLOAT_EQ(msg.z, 0);
}

// the same members as the messages of DDS, which are not in each build
struct ImuMessage {
    QuaternionMessage orientation;
    double orientation_covariance[9];
};

// one message object for two batteries: the second battery has no value of the first one
TEST(AP_DDS_MESSAGE_VALUES, cell_voltages)
{
    const uint16_t cells_mv[] { 4200, 4100, 3700, 65535 };
    float volts[6];
    for (auto &value : volts) {
        value = 9;
    }
    AP_DDS_Message_Values::copy_cell_voltages(cells_mv, 4, volts);
    const float wanted[] { 4.2f, 4.1f, 3.7f, 65.535f, 0, 0 };
    for (uint8_t i = 0; i < 6; i++) {
        EXPECT_FLOAT_EQ(volts[i], wanted[i]) << int(i);
    }
    // the message has less cells than the battery: nothing is written after its end
    struct {
        float cells[2];
        float after;
    } small { { 9, 9 }, 9 };
    AP_DDS_Message_Values::copy_cell_voltages(cells_mv, 4, small.cells);
    EXPECT_FLOAT_EQ(small.cells[0], 4.2f);
    EXPECT_FLOAT_EQ(small.cells[1], 4.1f);
    EXPECT_FLOAT_EQ(small.after, 9);
    // a battery with no cell voltages
    AP_DDS_Message_Values::copy_cell_voltages(cells_mv, 0, volts);
    for (uint8_t i = 0; i < 6; i++) {
        EXPECT_FLOAT_EQ(volts[i], 0) << int(i);
    }
}

// no attitude: the covariance has -1 and the orientation is no rotation. A good attitude ends this sign
TEST(AP_DDS_MESSAGE_VALUES, orientation_of_the_imu)
{
    const Quaternion attitude(0.5, -0.5, 0.5, -0.5);
    ImuMessage msg {};
    for (uint8_t i = 0; i < 2; i++) {
        AP_DDS_Message_Values::copy_orientation(false, attitude, msg);
        EXPECT_FLOAT_EQ(msg.orientation_covariance[0], -1);
        EXPECT_FLOAT_EQ(msg.orientation.w, 1);
        EXPECT_FLOAT_EQ(msg.orientation.x, 0);
        EXPECT_FLOAT_EQ(msg.orientation.y, 0);
        EXPECT_FLOAT_EQ(msg.orientation.z, 0);
        AP_DDS_Message_Values::copy_orientation(true, attitude, msg);
        EXPECT_FLOAT_EQ(msg.orientation_covariance[0], 0);
        EXPECT_FLOAT_EQ(msg.orientation.w, 0.5);
        EXPECT_FLOAT_EQ(msg.orientation.x, -0.5);
    }
}

// the default of RC_FS_TIMEOUT is 1 s
TEST(AP_DDS_MESSAGE_VALUES, the_receiver_is_connected)
{
    // also through the wrap of the milliseconds
    for (const uint32_t last_ms : { 5000U, UINT32_MAX - 500U }) {
        EXPECT_TRUE(AP_DDS_Message_Values::rc_connected(false, last_ms, last_ms, 1000));
        EXPECT_TRUE(AP_DDS_Message_Values::rc_connected(false, last_ms + 999U, last_ms, 1000));
        EXPECT_FALSE(AP_DDS_Message_Values::rc_connected(false, last_ms + 1000U, last_ms, 1000));
        EXPECT_FALSE(AP_DDS_Message_Values::rc_connected(false, last_ms + 600000U, last_ms, 1000));
        EXPECT_FALSE(AP_DDS_Message_Values::rc_connected(true, last_ms, last_ms, 1000));
    }
}

// The text gives the correct value with 64 bits. A constant in the code would
// have 32 bits only
TEST(AP_DDS_FRAMES, degrees_from_1e7_is_exact)
{
    const struct {
        int32_t degrees_1e7;
        const char *degrees;
    } places[] {
        { 0, "0" },
        { 1, "0.0000001" },
        { -1, "-0.0000001" },
        { -353629396, "-35.3629396" },
        { -353629395, "-35.3629395" },
        { 1491650839, "149.1650839" },
        { 286000001, "28.6000001" },
        { 772000003, "77.2000003" },
        { 1799999999, "179.9999999" },
        { -1800000000, "-180" },
    };
    for (const auto &place : places) {
        EXPECT_EQ(strtod(place.degrees, nullptr), AP_DDS_Frames::degrees_from_1e7(place.degrees_1e7)) << place.degrees;
    }
}

TEST(AP_DDS_FRAMES, yaw_enu_to_ned)
{
    // facing east
    EXPECT_NEAR(AP_DDS_Frames::yaw_enu_to_ned(0), M_PI_2, 1e-6);
    // facing north
    EXPECT_NEAR(AP_DDS_Frames::yaw_enu_to_ned(M_PI_2), 0, 1e-6);
    // facing west
    EXPECT_NEAR(fabsf(AP_DDS_Frames::yaw_enu_to_ned(M_PI)), M_PI_2, 1e-6);
    EXPECT_LT(AP_DDS_Frames::yaw_enu_to_ned(M_PI), 0);
    // facing south
    EXPECT_NEAR(fabsf(AP_DDS_Frames::yaw_enu_to_ned(-M_PI_2)), M_PI, 1e-5);
    // results stay within one turn
    for (float yaw = -20; yaw < 20; yaw += 0.37) {
        const float ned = AP_DDS_Frames::yaw_enu_to_ned(yaw);
        EXPECT_LE(ned, M_PI + 1e-5);
        EXPECT_GE(ned, -M_PI - 1e-5);
    }
}

TEST(AP_DDS_FRAMES, attitude_level_facing_east)
{
    // the ROS identity attitude is level with the nose pointing east
    const Quaternion ros_identity(1, 0, 0, 0);
    const Quaternion ned = AP_DDS_Frames::attitude_enu_flu_to_ned_frd(ros_identity);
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
    const Quaternion ned = AP_DDS_Frames::attitude_enu_flu_to_ned_frd(ros);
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
    const Quaternion ned = AP_DDS_Frames::attitude_enu_flu_to_ned_frd(ros);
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
    const Quaternion ned = AP_DDS_Frames::attitude_enu_flu_to_ned_frd(ros);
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
                const Quaternion ros = AP_DDS_Frames::attitude_ned_frd_to_enu_flu(ned);
                const Quaternion back = AP_DDS_Frames::attitude_enu_flu_to_ned_frd(ros);
                expect_same_rotation(ned, back);
            }
        }
    }
}

TEST(AP_DDS_FRAMES, attitude_conversion_keeps_unit_length)
{
    Quaternion ros;
    ros.from_euler(radians(33), radians(-21), radians(140));
    const Quaternion ned = AP_DDS_Frames::attitude_enu_flu_to_ned_frd(ros);
    EXPECT_NEAR(ned.length(), 1.0, 1e-5);
}

AP_GTEST_MAIN()
