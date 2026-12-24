#pragma once

#include <math.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

/*
  Vortex: are the values of a LANDING_TARGET message a position or a
  direction? The message gate of the companion (GCS_Companion.cpp) and the
  MAVLink backend use the same rule, so it applies to each source.

  A value that is not finite must not come into the estimator: it stays there.
  The limits also prevent an overflow in the calculations.
 */
class AC_PrecLand_Message
{
public:
    // PLND_ALT_MAX is 50 m at most. A pad that is farther away is not real
    static constexpr float VALUE_MAX_M = 100.0f;
    // the smallest distance that the backend can divide by
    static constexpr float DISTANCE_MIN_M = 0.01f;
    // 80 degrees. At 90 degrees the tangent changes its sign
    static constexpr float ANGLE_MAX_RAD = 1.396f;

    static bool values_valid(const mavlink_landing_target_t &packet)
    {
        if (!within(packet.distance, VALUE_MAX_M) || packet.distance < 0) {
            return false;
        }
        if (packet.position_valid == 0) {
            // the distance 0 means that it is not known
            return within(packet.angle_x, ANGLE_MAX_RAD) && within(packet.angle_y, ANGLE_MAX_RAD);
        }
        return packet.position_valid == 1 &&
               packet.distance >= DISTANCE_MIN_M &&
               within(packet.x, VALUE_MAX_M) && within(packet.y, VALUE_MAX_M) && within(packet.z, VALUE_MAX_M);
    }

private:
    // Examine first if the value is finite: a comparison of a value that is
    // not a number is a floating point exception, and it stops SITL
    static bool within(float value, float limit)
    {
        return isfinite(value) && fabsf(value) <= limit;
    }
};
