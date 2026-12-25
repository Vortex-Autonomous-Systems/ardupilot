#include "Copter.h"

// Vortex: tell the operator that the wind is too strong for the lean limit, and that the vehicle drifts from its
// place. This function does not change the flight. AC_WindDrift has the rule.
//      called at 10hz
void Copter::wind_drift_check()
{
    AC_WindDrift::Input in {};
    in.now_ms = AP_HAL::millis();
    // on the ground the vehicle cannot follow a demand, and with no good position estimate the error has no value
    in.active = motors->armed() && !ap.land_complete && !ap.land_complete_maybe && !ground_contact_maybe &&
                !standby_active && pos_control->NE_is_active() && position_ok();
    in.limited = pos_control->NE_is_lean_limited();
    in.lean_accel_ne_mss = pos_control->get_accel_target_NED_mss().xy();
    in.vel_ne_ms = pos_control->get_vel_estimate_NED_ms().xy();
    in.pos_ne_m = pos_control->get_pos_estimate_NED_m().xy();
    in.pos_error_m = pos_control->get_pos_error_NE_m();
    in.radius_m = wp_nav->get_wp_radius_m();

    switch (wind_drift.update(in)) {
    case AC_WindDrift::Text::NONE:
        break;
    case AC_WindDrift::Text::DRIFT:
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Wind too strong, drifting at the lean limit");
        break;
    case AC_WindDrift::Text::ENDED:
        gcs().send_text(MAV_SEVERITY_NOTICE, "Drift ended, lean below its limit");
        break;
    }
}
