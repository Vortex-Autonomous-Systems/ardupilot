// Class for handling external localization data.
// For historical reasons, it's called odometry to match AP_VisualOdom.

#pragma once

#include "AP_DDS_config.h"
#if AP_DDS_VISUALODOM_ENABLED

#include "geometry_msgs/msg/TransformStamped.h"
#include "tf2_msgs/msg/TFMessage.h"
#include "AP_Math/vector3.h"
#include "AP_Math/quaternion.h"

class AP_DDS_External_Odom
{
public:

    // The largest distance from the origin in one axis, in m. The accuracy of
    // a value of 32 bits is 0.06 m there. It refuses only a value that is no
    // position
    static constexpr double POSITION_MAX_M = 1.0e6;
    // The limits for the square of the length of the quaternion. The length of
    // a rotation is 1. The code corrects a length of 0.9 to 1.09. A quaternion
    // with a different length, for example of zeros, is not a rotation
    static constexpr double ROTATION_MIN_SQ = 0.8;
    static constexpr double ROTATION_MAX_SQ = 1.2;

    // Vortex: false if a value is not finite, or if the values are no position
    // and no rotation. The EKF must not get such a transform
    static bool is_usable(const geometry_msgs_msg_Transform& ros_transform);

    // Handler for external position localization
    static void handle_external_odom(const tf2_msgs_msg_TFMessage& msg);

    // Checks the child and parent frames match a set needed for external odom.
    // Since multiple different transforms can be sent, this validates the specific transform is
    // for odometry.
    static bool is_odometry_frame(const geometry_msgs_msg_TransformStamped& msg);

    // Helper to convert from ROS transform to AP datatypes
    // ros_transform has the axes north, west, up. It is not in ENU: x to the
    // north is a contract (COMPANION_CONTROL.md). The body is forward, left, up
    // translation is in NED
    static void convert_transform(const geometry_msgs_msg_Transform& ros_transform, Vector3f& translation, Quaternion& rotation);

};

#endif // AP_DDS_VISUALODOM_ENABLED
