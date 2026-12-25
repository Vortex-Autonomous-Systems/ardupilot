#pragma once

#include <cmath>
#include <stdint.h>

/*
  Vortex: a parameter of a command that is a number of a list, for example an
  action or the number of a device.

  MAVLink sends it as a float. Only a value that is exactly a number of the
  list has a meaning. All other values are refused: a fraction, a negative
  value, a value that is too large, and a value that is no number.

  Two commands use the rules: DO_GRIPPER and DO_AUX_FUNCTION, because a switch
  function can also move the gripper. The commands COMMAND_LONG and COMMAND_INT
  (GCS_Common.cpp) and the mission item (AP_Mission.cpp) have the same rule.

  The class uses only its arguments, so that a unit test can prove it.
 */
class GCS_ExactParam
{
public:
    static constexpr uint16_t GRIPPER_HIGHEST = 1;      // the vehicle has one gripper. Its number is 0 or 1
    static constexpr uint16_t GRIPPER_ACTION_HIGHEST = 1;   // GRIPPER_ACTIONS: 0 is release and 1 is grab
    static constexpr uint16_t AUX_FUNCTION_HIGHEST = UINT16_MAX;
    static constexpr uint16_t AUX_POSITION_HIGHEST = 2; // RC_Channel::AuxSwitchPos: 0 is low, 1 is middle, 2 is high

    // Returns true and sets number if value is exactly a whole number from 0 to highest. number does not change with a
    // refusal
    static bool whole(float value, uint16_t highest, uint16_t &number)
    {
        // first, with no comparison: a comparison with a value that is no
        // number is a floating point exception, and it stops a simulator
        if (isnan(value)) {
            return false;
        }
        if (!(value >= 0.0f && value <= float(highest))) {
            return false;
        }
        const uint16_t candidate = uint16_t(value);
        if (float(candidate) < value) {
            // a fraction
            return false;
        }
        number = candidate;
        return true;
    }
};
