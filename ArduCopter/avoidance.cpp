#include "Copter.h"

// check if proximity type Simple Avoidance should be enabled based on alt
void Copter::low_alt_avoidance()
{
#if AP_AVOIDANCE_ENABLED
    float alt_m;
    if (!get_rangefinder_height_interpolated_m(alt_m)) {
        // enable avoidance if we don't have a valid rangefinder reading
        avoid.proximity_alt_avoidance_enable(true);
        return;
    }

    bool enable_avoidance = true;
    if (alt_m < avoid.get_min_alt()) {
        enable_avoidance = false;
    }
    avoid.proximity_alt_avoidance_enable(enable_avoidance);
#endif
}

#if AP_AVOIDANCE_ENABLED && HAL_PROXIMITY_ENABLED
// Vortex: true if the station switched an obstacle function on (AVOID_OBS_STOP or RTL_OBS_ENABLE)
bool Copter::obstacle_functions_enabled() const
{
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    if (mode_rtl.obstacles_enabled()) {
        return true;
    }
#endif
    return avoid.obstacle_stop_enabled();
}
#endif

// Vortex: one text at the arm with no obstacle data, one when the data stops, and one when it comes back
void Copter::obstacle_data_check()
{
#if AP_AVOIDANCE_ENABLED && HAL_PROXIMITY_ENABLED
    // with AVOID_OBS_STOP 0 a proximity sensor has the effect of ArduPilot. The Return has its own data and texts
    g2.proximity.set_near_is_obstacle(avoid.obstacle_stop_enabled());
    const bool in_use = g2.proximity.num_sensors() > 0 && avoid.proximity_avoidance_enabled() && motors->armed();
    const bool used = in_use && avoid.obstacle_stop_enabled();
    const bool good = g2.proximity.get_status() == AP_Proximity::Status::Good;
    const auto event = obstacle_data_watch.update(AP_HAL::millis(), used, good);
    float range_m = 0.0f;
    const bool is_short = g2.proximity.get_range_m(range_m) && avoid.range_is_short(range_m, wp_nav->get_wp_acceleration_mss());
    if (obstacle_short_range.update(in_use && obstacle_functions_enabled(), is_short)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Obstacle range %.1f m: slow", (double)range_m);
    }
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    if (mode_rtl.obstacles_active()) {
        // the Return tells what it does with no data
        return;
    }
#endif
    switch (event) {
    case AC_Avoid_DataWatch::Event::NONE:
        break;
    case AC_Avoid_DataWatch::Event::ABSENT:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No obstacle data: no stop at obstacles");
        break;
    case AC_Avoid_DataWatch::Event::STOPPED:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Obstacle data stopped: no stop at obstacles");
        break;
    case AC_Avoid_DataWatch::Event::BACK:
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Obstacle data is back");
        break;
    }
#endif
}

#if AP_AVOIDANCE_ENABLED
// Vortex: the auxiliary function 40 (AC_Avoid_ReturnSwitch). False for the switch of the pilot: the function of ArduPilot
// comes next. True for a command: accepted is then the answer
bool Copter::obstacle_switch_command(const RC_Channel::AuxFuncTrigger &trigger, bool &accepted)
{
    accepted = false;
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    const bool in_return = mode_rtl.obstacles_active();
#else
    const bool in_return = false;
#endif
    bool straight = false;
    switch (AC_Avoid_ReturnSwitch::answer(trigger.source, uint8_t(trigger.pos), in_return, avoid.proximity_avoidance_enabled())) {
    case AC_Avoid_ReturnSwitch::Answer::SWITCH:
        if (trigger.pos != RC_Channel::AuxSwitchPos::HIGH) {
            return false;
        }
        // the pilot selects the obstacle functions: this ends "straight home" of the station too
        break;
    case AC_Avoid_ReturnSwitch::Answer::STRAIGHT:
        straight = true;
        accepted = true;
        break;
    case AC_Avoid_ReturnSwitch::Answer::AROUND:
        accepted = true;
        break;
    case AC_Avoid_ReturnSwitch::Answer::REFUSED:
        return true;
    case AC_Avoid_ReturnSwitch::Answer::REFUSED_NO_RETURN:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Straight home: only in a Return");
        return true;
    }
#if AP_COPTER_RETURN_OBSTACLES_ENABLED
    mode_rtl.obstacles_straight_home(straight);
#else
    (void)straight;
#endif
    return accepted;
}
#endif
