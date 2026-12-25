#pragma once

#include <AP_Math/AP_Math.h>

static constexpr char WGS_84_FRAME_ID[] = "WGS-84";
// https://www.ros.org/reps/rep-0105.html#base-link
static constexpr char BASE_LINK_FRAME_ID[] = "base_link";
static constexpr char BASE_LINK_NED_FRAME_ID[] = "base_link_ned";
// https://www.ros.org/reps/rep-0105.html#map
static constexpr char MAP_FRAME[] = "map";

// Conversions between ROS axes (REP 103: earth frame east-north-up, body
// frame forward-left-up) and ArduPilot axes (earth frame north-east-down,
// body frame forward-right-down). They do not depend on DDS, so their unit
// tests build and run on every board.
// https://www.ros.org/reps/rep-0103.html#axis-orientation
namespace AP_DDS_Frames
{

// Convert an attitude from ArduPilot axes to ROS axes, as published.
// Switch X and Y and invert Z (NED to ENU), then rotate 90 degrees about Z
// so that X points forward.
inline Quaternion attitude_ned_frd_to_enu_flu(const Quaternion& attitude_ned_frd)
{
    const Quaternion aux(attitude_ned_frd[0], attitude_ned_frd[2], attitude_ned_frd[1], -attitude_ned_frd[3]);
    const Quaternion transformation(sqrtF(2) * 0.5, 0, 0, sqrtF(2) * 0.5);
    return aux * transformation;
}

// Convert an attitude from ROS axes to ArduPilot axes.
// v_ned = T * v_enu where T swaps x and y and negates z, which is a
// rotation of 180 degrees about the (1,1,0) axis.
// v_flu = S * v_frd where S negates y and z, which is a rotation of
// 180 degrees about the x axis.
// So R_ned_frd = T * R_enu_flu * S.
inline Quaternion attitude_enu_flu_to_ned_frd(const Quaternion& attitude_enu_flu)
{
    const Quaternion enu_to_ned { 0, M_SQRT1_2, M_SQRT1_2, 0 };
    const Quaternion frd_to_flu { 0, 1, 0, 0 };
    return enu_to_ned * attitude_enu_flu * frd_to_flu;
}

// Vortex: copy a quaternion to a message. The first value of a Quaternion is
// w. A ROS message has x first, so the names are necessary
template <typename T>
inline void copy_quaternion(const Quaternion& from, T& to)
{
    to.w = from.q1;
    to.x = from.q2;
    to.y = from.q3;
    to.z = from.q4;
}

// Convert a heading measured counter-clockwise from east to one measured
// clockwise from north
inline float yaw_enu_to_ned(float yaw_enu_rad)
{
    return wrap_PI(M_PI_2 - yaw_enu_rad);
}

// Vortex: convert a latitude or a longitude from 1e-7 degrees to degrees for a
// message with 64 bits. The build makes each constant a float of 32 bits. The
// product of an integer and such a constant has steps of up to 1.7 m, and
// 1e-7 is not exact in 32 bits. So this divides by a number that is exact.
inline double degrees_from_1e7(const int32_t degrees_1e7)
{
    return double(degrees_1e7) / double(10000000);
}

} // namespace AP_DDS_Frames
