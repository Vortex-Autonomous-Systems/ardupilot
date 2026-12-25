/*
  Vortex: the parts of the DDS messages that tell when a value is not known.
  The functions use only their arguments. They do not depend on DDS, so that a
  unit test on each board can prove them.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "AP_DDS_Frames.h"

namespace AP_DDS_Message_Values
{

// The cell voltages of one battery, in V. The message is the same object for
// each battery. So each cell that this battery does not have gets 0, and not
// the value of the battery before it. No battery cells: count is 0
template <typename T, size_t N>
inline void copy_cell_voltages(const uint16_t *cells_mv, const size_t count, T (&to)[N])
{
    for (size_t i = 0; i < N; i++) {
        to[i] = i < count ? cells_mv[i] * 0.001f : 0.0f;
    }
}

// The orientation of an IMU message. In the definition of sensor_msgs/Imu the
// value -1 in the first covariance says that there is no orientation
template <typename T>
inline void copy_orientation(const bool known, const Quaternion &orientation, T &msg)
{
    AP_DDS_Frames::copy_quaternion(known ? orientation : Quaternion(), msg.orientation);
    msg.orientation_covariance[0] = known ? 0 : -1;
}

// Is the RC receiver connected? With the radio failsafe off no failsafe comes
// when the receiver stops. So the time of the last frame counts also
inline bool rc_connected(const bool failsafe, const uint32_t now_ms, const uint32_t last_input_ms, const uint32_t timeout_ms)
{
    return !failsafe && now_ms - last_input_ms < timeout_ms;
}

} // namespace AP_DDS_Message_Values
