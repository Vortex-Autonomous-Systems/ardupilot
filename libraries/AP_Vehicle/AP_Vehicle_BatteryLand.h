#pragma once

#include <stdint.h>
#include "ModeReason.h"

/*
  Vortex: the landing that the failsafe of a critical battery selected (Copter).

  The battery can be almost empty. So a lost link, a fence breach or a second
  battery must not change this landing into a return, a climb or a hold. This
  rule does not use BATT_FS_CRT_ACT: the Return at an obstacle also selects
  LAND when the parameter has a different action.

  A person ends the landing with each other mode. A LAND that a person selected
  before the battery got critical does not have this rule.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AP_Vehicle_BatteryLand
{
public:
    // Call it after each selection of a mode. lands: the mode is LAND. same_mode: the mode was the same before. Then only
    // its reason changes, for example to the one of a lost link, and the landing continues
    void mode_selected(bool lands, bool same_mode, ModeReason reason, bool battery_critical)
    {
        active = lands && ((reason == ModeReason::BATTERY_FAILSAFE && battery_critical) || (same_mode && active));
    }

    // true: the vehicle does this landing now
    bool is_active() const { return active; }

    // A second battery has an action. True if LAND replaces it. The termination of the flight is a choice of the model
    bool replaces_battery_action(bool has_action, bool terminates) const { return active && has_action && !terminates; }

    // FENCE_OPTIONS bit 0 refuses each mode in a breach. The LAND of the battery failsafe must pass: the failsafe asks for
    // it only one time
    static bool passes_fence_lock(bool lands, ModeReason reason)
    {
        return lands && reason == ModeReason::BATTERY_FAILSAFE;
    }

private:
    bool active = false;
};
