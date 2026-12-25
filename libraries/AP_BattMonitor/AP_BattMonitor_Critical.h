#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex: the rule for a critical level that can come and that has an action.

  Two functions wait for a critical battery, because it is their end: the
  Return around obstacles, and the landing on a target that moves. With no
  such level a time limit ends the wait.

  AP_BattMonitor_Backend::update_failsafes() compares the voltage only with
  BATTn_LOW_TIMER above 0, and the used capacity only with a current sensor.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AP_BattMonitor_Critical
{
public:
    struct Setup {
        int action;             // BATTn_FS_CRT_ACT
        float voltage;          // BATTn_CRT_VOLT
        int voltage_timer_s;    // BATTn_LOW_TIMER
        float capacity_mah;     // BATTn_CRT_MAH
        bool has_current;       // the monitor has a current sensor
    };

    static bool ready(const Setup &setup)
    {
        const bool voltage_level = is_positive(setup.voltage) && setup.voltage_timer_s > 0;
        const bool capacity_level = is_positive(setup.capacity_mah) && setup.has_current;
        return setup.action > 0 && (voltage_level || capacity_level);
    }
};
