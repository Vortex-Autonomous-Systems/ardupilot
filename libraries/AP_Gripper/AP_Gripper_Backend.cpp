#include "AP_Gripper_Backend.h"

#if AP_GRIPPER_ENABLED

#include <AP_Math/AP_Math.h>
#if AP_GRIPPER_MAVLINK_ENABLED
#include <GCS_MAVLink/GCS_MAVLink.h>
#endif

#if AP_GRIPPER_MAVLINK_ENABLED
// Vortex F-9: the behaviour before F-9 for every type except MAVLink
uint8_t AP_Gripper_Backend::command_from(uint8_t action, uint8_t channel, uint8_t sysid, uint8_t compid, uint8_t &result_param2)
{
    (void)channel;
    (void)sysid;
    (void)compid;
    result_param2 = 0;
    if (action == GRIPPER_ACTION_RELEASE) {
        release();
    } else {
        grab();
    }
    return MAV_RESULT_ACCEPTED;
}
#endif

AP_Gripper_Mission::Start AP_Gripper_Backend::mission_command(bool do_release)
{
    if (do_release) {
        release();
    } else {
        grab();
    }
    return AP_Gripper_Mission::Start::COMMANDED;
}

void AP_Gripper_Backend::init()
{
    init_gripper();
}

// update - should be called at at least 10hz
void AP_Gripper_Backend::update()
{
    update_gripper();

    // close the gripper again if autoclose_time > 0.0
    // (Vortex F-21, GR-5: not for a backend that never acts by itself)
    if (autoclose_allowed() && config.state == AP_Gripper::STATE_RELEASED && (_last_grab_or_release > 0) &&
        (is_positive(config.autoclose_time)) &&
        (AP_HAL::millis() - _last_grab_or_release > (config.autoclose_time * 1000.0))) {
        grab();
    }
}

#endif  // AP_GRIPPER_ENABLED
