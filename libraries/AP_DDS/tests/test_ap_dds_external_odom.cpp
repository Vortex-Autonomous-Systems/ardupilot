#include <AP_gtest.h>

#include <fenv.h>
#include <string.h>

#include <AP_DDS/AP_DDS_config.h>

#include <AP_DDS/AP_DDS_External_Odom.h>
#include "geometry_msgs/msg/TransformStamped.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

#if AP_DDS_VISUALODOM_ENABLED

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

TEST(AP_DDS_EXTERNAL_ODOM, test_is_odometry_success)
{
    geometry_msgs_msg_TransformStamped msg {};

    strncpy(msg.header.frame_id, "odom", strlen("odom") + 1);
    strncpy(msg.child_frame_id, "base_link", strlen("base_link") + 1);
    ASSERT_TRUE(AP_DDS_External_Odom::is_odometry_frame(msg));

    strncpy(msg.header.frame_id, "invalid", strlen("invalid") + 1);
    strncpy(msg.child_frame_id, "base_link", strlen("base_link") + 1);
    ASSERT_FALSE(AP_DDS_External_Odom::is_odometry_frame(msg));

    strncpy(msg.header.frame_id, "odom", strlen("odom") + 1);
    strncpy(msg.child_frame_id, "invalid", strlen("invalid") + 1);
    ASSERT_FALSE(AP_DDS_External_Odom::is_odometry_frame(msg));

    strncpy(msg.header.frame_id, "odom_with_invalid_extra", strlen("odom_with_invalid_extra") + 1);
    strncpy(msg.child_frame_id, "base_link", strlen("base_link") + 1);
    ASSERT_FALSE(AP_DDS_External_Odom::is_odometry_frame(msg));

    strncpy(msg.header.frame_id, "odom", strlen("odom") + 1);
    strncpy(msg.child_frame_id, "base_link_with_invalid_extra", strlen("base_link_with_invalid_extra") + 1);
    ASSERT_FALSE(AP_DDS_External_Odom::is_odometry_frame(msg));

    strncpy(msg.header.frame_id, "x", strlen("x") + 1);
    strncpy(msg.child_frame_id, "base_link", strlen("base_link") + 1);
    ASSERT_FALSE(AP_DDS_External_Odom::is_odometry_frame(msg));
}

static geometry_msgs_msg_Transform good_transform()
{
    geometry_msgs_msg_Transform transform {};
    transform.translation.x = 1;
    transform.translation.y = -2;
    transform.translation.z = 3;
    transform.rotation.w = 0.5;
    transform.rotation.x = -0.5;
    transform.rotation.y = 0.5;
    transform.rotation.z = -0.5;
    return transform;
}

// each value must be a number, and the values must be a position and a rotation
TEST(AP_DDS_EXTERNAL_ODOM, test_is_usable)
{
    EXPECT_TRUE(AP_DDS_External_Odom::is_usable(good_transform()));

    const double bad[] { double(NAN), double(INFINITY), -double(INFINITY), 2.0e6, -2.0e6 };
    for (uint8_t axis = 0; axis < 7; axis++) {
        for (const double value : bad) {
            auto transform = good_transform();
            double *values[] {
                &transform.translation.x, &transform.translation.y, &transform.translation.z,
                &transform.rotation.w, &transform.rotation.x, &transform.rotation.y, &transform.rotation.z,
            };
            *values[axis] = value;
            // SITL stops at a floating point exception, so a refusal must not cause one
            feclearexcept(FE_INVALID);
            // volatile: the compiler must not move the calculation behind the next call
            volatile bool usable = AP_DDS_External_Odom::is_usable(transform);
            EXPECT_EQ(fetestexcept(FE_INVALID), 0) << int(axis) << " " << value;
            EXPECT_FALSE(usable) << int(axis) << " " << value;
        }
    }

    // a far position is a position
    auto transform = good_transform();
    transform.translation.x = 9.0e5;
    transform.translation.y = -9.0e5;
    transform.translation.z = 9.0e5;
    EXPECT_TRUE(AP_DDS_External_Odom::is_usable(transform));
}

// a rotation has the length 1. A small error is permitted, and the zeros of an empty message are not
TEST(AP_DDS_EXTERNAL_ODOM, test_length_of_the_rotation)
{
    const struct {
        double length;
        bool usable;
    } rows[] { { 0, false }, { 0.5, false }, { 0.85, false }, { 0.95, true }, { 1.0, true }, { 1.05, true }, { 1.15, false }, { 2, false } };
    for (const auto &row : rows) {
        auto transform = good_transform();
        transform.rotation.w *= row.length;
        transform.rotation.x *= row.length;
        transform.rotation.y *= row.length;
        transform.rotation.z *= row.length;
        EXPECT_EQ(AP_DDS_External_Odom::is_usable(transform), row.usable) << row.length;
    }
}

// The axes of /ap/tf are north, west, up, and the body is forward, left, up. A
// change to east, north, up turns each position by 90 degrees: it needs a new
// contract
TEST(AP_DDS_EXTERNAL_ODOM, test_axes)
{
    geometry_msgs_msg_Transform transform {};
    transform.translation.x = 3;
    transform.translation.y = 4;
    transform.translation.z = 5;
    transform.rotation.w = 1;

    Vector3f position;
    Quaternion rotation;
    AP_DDS_External_Odom::convert_transform(transform, position, rotation);
    EXPECT_FLOAT_EQ(position.x, 3);     // north
    EXPECT_FLOAT_EQ(position.y, -4);    // east
    EXPECT_FLOAT_EQ(position.z, -5);    // down

    // no rotation is the nose to the north
    float roll, pitch, yaw;
    rotation.to_euler(roll, pitch, yaw);
    EXPECT_NEAR(roll, 0, 1e-6);
    EXPECT_NEAR(pitch, 0, 1e-6);
    EXPECT_NEAR(yaw, 0, 1e-6);

    // each ROS axis alone. A positive angle is a roll to the right, a nose that
    // goes down and a turn to the left
    const double half = 0.5 * radians(20);
    const struct {
        double x, y, z;
        float roll_deg, pitch_deg, yaw_deg;
    } rows[] {
        { 1, 0, 0, 20, 0, 0 },
        { 0, 1, 0, 0, -20, 0 },
        { 0, 0, 1, 0, 0, -20 },
    };
    for (const auto &row : rows) {
        transform.rotation.w = cos(half);
        transform.rotation.x = row.x * sin(half);
        transform.rotation.y = row.y * sin(half);
        transform.rotation.z = row.z * sin(half);
        AP_DDS_External_Odom::convert_transform(transform, position, rotation);
        rotation.to_euler(roll, pitch, yaw);
        EXPECT_NEAR(degrees(roll), row.roll_deg, 1e-3);
        EXPECT_NEAR(degrees(pitch), row.pitch_deg, 1e-3);
        EXPECT_NEAR(degrees(yaw), row.yaw_deg, 1e-3);
    }
}

#endif // AP_DDS_VISUALODOM_ENABLED

AP_GTEST_MAIN()
