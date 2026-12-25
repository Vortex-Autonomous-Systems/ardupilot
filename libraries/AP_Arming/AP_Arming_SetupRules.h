/*
  Vortex: values that only the setup of a model can know. Their default says
  "not set". A vehicle that uses the function must not arm with it: an absent
  setup is then visible on the ground, and not in the flight.

  Each function gives the text of the refusal, or nullptr if the value is good
  or not in use. The text with "PreArm: " goes into one STATUSTEXT. The class
  uses only its arguments, so that a unit test can prove it.
 */
#pragma once

#include <stdint.h>

class AP_Arming_SetupRules
{
public:
    // the component ids of a payload board: MAV_COMP_ID_USER1 to
    // MAV_COMP_ID_USER75, as in GCS_MAVLINK::payload_source_valid()
    static constexpr int16_t PAYLOAD_ID_MIN = 25;
    static constexpr int16_t PAYLOAD_ID_MAX = 99;

    // FENCE_BRK_WAIT. brake: FENCE_ACTION is 4. The value 0 is a choice: the
    // vehicle stays in BRAKE
    static const char *fence_wait(const bool brake, const int16_t wait_s)
    {
        return brake && wait_s < 0 ? "FENCE_BRK_WAIT is not set" : nullptr;
    }

    // GRIP_MAV_COMPID. mavlink_gripper: the gripper is on, and GRIP_TYPE is 3
    static const char *payload_id(const bool mavlink_gripper, const int16_t compid)
    {
        const bool good = compid >= PAYLOAD_ID_MIN && compid <= PAYLOAD_ID_MAX;
        return mavlink_gripper && !good ? "GRIP_MAV_COMPID is not 25 to 99" : nullptr;
    }

    // AVOID_OBS_DELAY. obstacles: AVOID_OBS_STOP or RTL_OBS_ENABLE is on. A
    // value that is not a number is also wrong
    static const char *obstacle_delay(const bool obstacles, const float delay_s)
    {
        return obstacles && !(delay_s > 0.0f) ? "AVOID_OBS_DELAY is not set" : nullptr;
    }
};
