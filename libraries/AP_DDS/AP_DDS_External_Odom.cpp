

#include "AP_DDS_External_Odom.h"
#include "AP_DDS_Stamp_Check.h"
#include "AP_DDS_Type_Conversions.h"

#if AP_DDS_VISUALODOM_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_RTC/AP_RTC.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_VisualOdom/AP_VisualOdom.h>
#include <GCS_MAVLink/GCS.h>

void AP_DDS_External_Odom::handle_external_odom(const tf2_msgs_msg_TFMessage& msg)
{
    auto *visual_odom = AP::visualodom();
    if (visual_odom == nullptr) {
        return;
    }

    // Vortex: this is the DDS thread. The main thread uses the buffers of the
    // EKF, as for the same data from MAVLink
    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    for (size_t i = 0; i < msg.transforms_size; i++) {
        const auto& ros_transform_stamped = msg.transforms[i];
        if (!is_odometry_frame(ros_transform_stamped)) {
            continue;
        }
        if (!is_usable(ros_transform_stamped.transform)) {
            continue;
        }

        // Vortex: the EKF needs the time since the boot, in ms. The companion
        // stamps with /ap/time, which is the UTC time or the time since the
        // boot. A stamp that is not fresh gives no time: the data is refused
        const auto &stamp = ros_transform_stamped.header.stamp;
        uint64_t utc_us;
        if (!AP::rtc().get_utc_usec(utc_us)) {
            utc_us = 0;
        }
        uint32_t time_ms = 0;
        if (!AP_DDS_Stamp_Check::boot_time_ms(stamp.sec, stamp.nanosec, AP_HAL::micros64(), utc_us, time_ms)) {
            continue;
        }
        const uint64_t remote_time_us {AP_DDS_Type_Conversions::time_u64_micros(ros_transform_stamped.header.stamp)};

        Vector3f ap_position;
        Quaternion ap_rotation;

        convert_transform(ros_transform_stamped.transform, ap_position, ap_rotation);
        // Although ROS convention states quaternions in ROS messages should be normalized, it's not guaranteed.
        // Before propagating a potentially inaccurate quaternion to the rest of AP, normalize it here.
        ap_rotation.normalize();

        // No error is available in TF, trust the data as-is
        const float posErr {0.0};
        const float angErr {0.0};
        // The odom to base_link transform used is locally consistent per ROS REP-105.
        // https://www.ros.org/reps/rep-0105.html#id16
        // Thus, there will not be any resets.
        const uint8_t reset_counter {0};
        visual_odom->handle_pose_estimate(remote_time_us, time_ms, ap_position.x, ap_position.y, ap_position.z, ap_rotation, posErr, angErr, reset_counter, 0);

    }
}

bool AP_DDS_External_Odom::is_odometry_frame(const geometry_msgs_msg_TransformStamped& msg)
{
    char odom_parent[] = "odom";
    char odom_child[] = "base_link";
    // Assume the frame ID's are null terminated.
    return (strcmp(msg.header.frame_id, odom_parent) == 0) &&
           (strcmp(msg.child_frame_id, odom_child) == 0);
}

bool AP_DDS_External_Odom::is_usable(const geometry_msgs_msg_Transform& ros_transform)
{
    const auto &position = ros_transform.translation;
    const auto &rotation = ros_transform.rotation;
    // first, with no comparison: a comparison with a value that is not a
    // number is a floating point exception, and it stops a simulator
    if (!isfinite(position.x) || !isfinite(position.y) || !isfinite(position.z)) {
        return false;
    }
    if (!isfinite(rotation.w) || !isfinite(rotation.x) || !isfinite(rotation.y) || !isfinite(rotation.z)) {
        return false;
    }
    if (!(fabs(position.x) <= POSITION_MAX_M &&
          fabs(position.y) <= POSITION_MAX_M &&
          fabs(position.z) <= POSITION_MAX_M)) {
        return false;
    }
    const double length_sq = rotation.w * rotation.w + rotation.x * rotation.x +
                             rotation.y * rotation.y + rotation.z * rotation.z;
    return length_sq >= ROTATION_MIN_SQ && length_sq <= ROTATION_MAX_SQ;
}

void AP_DDS_External_Odom::convert_transform(const geometry_msgs_msg_Transform& ros_transform, Vector3f& translation, Quaternion& rotation)
{
    // convert from x-forward, y-left, z-up to NED. No rotation comes after this,
    // so the x axis of the frame "odom" must be the north
    // https://github.com/mavlink/mavros/issues/49#issuecomment-51614130
    translation = {
        static_cast<float>(ros_transform.translation.x),
        static_cast<float>(-ros_transform.translation.y),
        static_cast<float>(-ros_transform.translation.z)
    };

    // In AP, q1 is the quaternion's scalar component.
    // In ROS, w is the quaternion's scalar component.
    // https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Quaternion-Fundamentals.html#components-of-a-quaternion
    rotation.q1 = ros_transform.rotation.w;
    rotation.q2 = ros_transform.rotation.x;
    rotation.q3 = -ros_transform.rotation.y;
    rotation.q4 = -ros_transform.rotation.z;
}

#endif // AP_DDS_VISUALODOM_ENABLED
