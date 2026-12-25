#include "AP_Gripper.h"

#if AP_GRIPPER_ENABLED

#include "AP_Gripper_Servo.h"
#include "AP_Gripper_EPM.h"
#include "AP_Gripper_MAVLink.h"
#if AP_GRIPPER_MAVLINK_ENABLED
#include <GCS_MAVLink/GCS_MAVLink.h>
#endif

extern const AP_HAL::HAL& hal;

#define GRIPPER_GRAB_PWM_DEFAULT        1900
#define GRIPPER_RELEASE_PWM_DEFAULT     1100
// EPM PWM definitions
#define GRIPPER_NEUTRAL_PWM_DEFAULT     1500
#define GRIPPER_REGRAB_DEFAULT          0           // default EPM re-grab interval (in seconds) to ensure cargo is securely held
#define GRIPPER_AUTOCLOSE_DEFAULT       0.0         // default automatic close time (in seconds)

const AP_Param::GroupInfo AP_Gripper::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Gripper Enable/Disable
    // @Description: Gripper enable/disable
    // @User: Standard
    // @Values: 0:Disabled, 1:Enabled
    AP_GROUPINFO_FLAGS("ENABLE", 0, AP_Gripper, _enabled, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: TYPE
    // @DisplayName: Gripper Type
    // @Description: Gripper enable/disable
    // @User: Standard
    // @Values: 0:None,1:Servo,2:EPM,3:MAVLink
    AP_GROUPINFO("TYPE", 1, AP_Gripper, config.type, 0),

    // @Param: GRAB
    // @DisplayName: Gripper Grab PWM
    // @Description: PWM value in microseconds sent to Gripper to initiate grabbing the cargo
    // @User: Advanced
    // @Range: 1000 2000
    // @Units: PWM
    AP_GROUPINFO("GRAB",    2, AP_Gripper, config.grab_pwm, GRIPPER_GRAB_PWM_DEFAULT),

    // @Param: RELEASE
    // @DisplayName: Gripper Release PWM
    // @Description: PWM value in microseconds sent to Gripper to release the cargo
    // @User: Advanced
    // @Range: 1000 2000
    // @Units: PWM
    AP_GROUPINFO("RELEASE", 3, AP_Gripper, config.release_pwm, GRIPPER_RELEASE_PWM_DEFAULT),

    // @Param: NEUTRAL
    // @DisplayName: Neutral PWM
    // @Description: PWM value in microseconds sent to grabber when not grabbing or releasing
    // @User: Advanced
    // @Range: 1000 2000
    // @Units: PWM
    AP_GROUPINFO("NEUTRAL", 4, AP_Gripper, config.neutral_pwm, GRIPPER_NEUTRAL_PWM_DEFAULT),

    // @Param: REGRAB
    // @DisplayName: EPM Gripper Regrab interval
    // @Description: Time in seconds that EPM gripper will regrab the cargo to ensure grip has not weakened; 0 to disable
    // @User: Advanced
    // @Range: 0 255
    // @Units: s
    AP_GROUPINFO("REGRAB",  5, AP_Gripper, config.regrab_interval, GRIPPER_REGRAB_DEFAULT),

    // @Param: CAN_ID
    // @DisplayName: EPM UAVCAN Hardpoint ID
    // @Description: Refer to https://docs.zubax.com/opengrab_epm_v3#UAVCAN_interface
    // @User: Standard
    // @Range: 0 255
    AP_GROUPINFO("CAN_ID", 6, AP_Gripper, config.uavcan_hardpoint_id, 0),

    // @Param: AUTOCLOSE
    // @DisplayName: Gripper Autoclose time
    // @Description: Time in seconds that gripper close the gripper after opening; 0 to disable. It has no effect with GRIP_TYPE 3 (MAVLink). This type never acts by itself.
    // @User: Advanced
    // @Range: 0.25 255
    // @Units: s
    AP_GROUPINFO("AUTOCLOSE",  7, AP_Gripper, config.autoclose_time, GRIPPER_AUTOCLOSE_DEFAULT),

#if AP_GRIPPER_MAVLINK_ENABLED
    // @Param: MAV_COMPID
    // @DisplayName: MAVLink gripper component id
    // @Description: With GRIP_TYPE MAVLink, the component id of the payload board that releases and grabs. The vehicle sends MAV_CMD_DO_GRIPPER to this component of its own system id, once for each grab or release command, on the link where it last received a frame from that component; it sends nothing at boot and never repeats a command. Declare the board's port in MAV_PAY_PORTS. The default 0 says that the id is not set. The setup of the model must set it: with GRIP_TYPE 3 and an id that is not 25 to 99 the vehicle does not arm.
    // @Range: 25 99
    // @User: Advanced
    AP_GROUPINFO("MAV_COMPID", 8, AP_Gripper, config.mav_compid, 0),
#endif

    AP_GROUPEND
};

AP_Gripper::AP_Gripper()
{
    if (_singleton) {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        AP_HAL::panic("Too many grippers");
#endif
        return;
    }
    _singleton = this;

    AP_Param::setup_object_defaults(this, var_info);
}

/*
 * Get the AP_Gripper singleton
 */
AP_Gripper *AP_Gripper::_singleton = nullptr;
AP_Gripper *AP_Gripper::get_singleton()
{
    return _singleton;
}

void AP_Gripper::init()
{
    // return immediately if not enabled
    if (!_enabled.get()) {
        return;
    }

    switch(config.type.get()) {
    case 0:
        break;
#if AP_GRIPPER_SERVO_ENABLED
    case 1:
        backend = NEW_NOTHROW AP_Gripper_Servo(config);
        break;
#endif
#if AP_GRIPPER_EPM_ENABLED
    case 2:
        backend = NEW_NOTHROW AP_Gripper_EPM(config);
        break;
#endif
#if AP_GRIPPER_MAVLINK_ENABLED
    case 3:
        backend = NEW_NOTHROW AP_Gripper_MAVLink(config);
        break;
#endif
    default:
        break;
    }
    if (backend != nullptr) {
        backend->init();
    }
}

#if AP_GRIPPER_RECORD_ENABLED
// Vortex: the state as VX_GRIP has it
static AP_Gripper_Record::State record_state(AP_Gripper::gripper_state state)
{
    switch (state) {
    case AP_Gripper::STATE_GRABBING:
        return AP_Gripper_Record::State::GRABBING;
    case AP_Gripper::STATE_GRABBED:
        return AP_Gripper_Record::State::GRABBED;
    case AP_Gripper::STATE_RELEASING:
        return AP_Gripper_Record::State::RELEASING;
    case AP_Gripper::STATE_RELEASED:
        return AP_Gripper_Record::State::RELEASED;
    case AP_Gripper::STATE_NEUTRAL:
        break;
    }
    return AP_Gripper_Record::State::NOT_KNOWN;
}

void AP_Gripper::note_command(gripper_state before, Source source)
{
    if (config.state != before) {
        record.change(AP_HAL::millis(), record_state(config.state), source);
    }
}

void AP_Gripper::note_progress(gripper_state before)
{
    if (config.state != before) {
        record.follow(AP_HAL::millis(), record_state(config.state));
    }
}
#endif  // AP_GRIPPER_RECORD_ENABLED

void AP_Gripper::grab(Source source)
{
    if (!enabled() || backend == nullptr) {
        return;
    }
    const gripper_state before = config.state;
    backend->grab();
    note_command(before, source);
}

void AP_Gripper::release(Source source)
{
    if (!enabled() || backend == nullptr) {
        return;
    }
    const gripper_state before = config.state;
    backend->release();
    note_command(before, source);
}

// update - should be called at at least 10hz
void AP_Gripper::update()
{
    if (!enabled() || backend == nullptr) {
        return;
    }
    const gripper_state before = config.state;
    backend->update();
    if (config.state == STATE_GRABBING) {
        // the backend itself grabs again after a time (GRIP_AUTOCLOSE, GRIP_REGRAB)
        note_command(before, Source::AUTOPILOT);
    } else {
        note_progress(before);
    }
}

#define PASS_TO_BACKEND(function_name)        \
    bool AP_Gripper::function_name() const    \
    {                                         \
        if (!enabled()) {                     \
            return false;                     \
        }                                     \
        if (backend != nullptr) {             \
            return backend->function_name();  \
        }                                     \
        return false;                         \
    }

PASS_TO_BACKEND(valid)
PASS_TO_BACKEND(released)
PASS_TO_BACKEND(grabbed)

#undef PASS_TO_BACKEND

bool AP_Gripper::release_needs_confirmation() const
{
    if (!enabled() || backend == nullptr) {
        return false;
    }
    return backend->release_needs_confirmation();
}

AP_Gripper_Mission::Start AP_Gripper::mission_command(bool do_release)
{
    // a board with no link gives its own text in mission_command()
    if (!enabled() || backend == nullptr || (!backend->valid() && !backend->release_needs_confirmation())) {
        return AP_Gripper_Mission::Start::NOT_SENT;
    }
    const gripper_state before = config.state;
    const AP_Gripper_Mission::Start start = backend->mission_command(do_release);
    note_command(before, Source::MISSION);
    return start;
}

#if AP_GRIPPER_MAVLINK_ENABLED
void AP_Gripper::handle_command_ack(uint16_t command, uint8_t result, uint8_t sysid, uint8_t compid, uint8_t channel)
{
    if (!enabled() || backend == nullptr) {
        return;
    }
    const gripper_state before = config.state;
    backend->handle_command_ack(command, result, sysid, compid, channel);
    note_progress(before);
}

uint8_t AP_Gripper::command_from(uint8_t action, uint8_t channel, uint8_t sysid, uint8_t compid, uint8_t &result_param2, Source source)
{
    result_param2 = 0;
    if (!enabled() || backend == nullptr) {
        return MAV_RESULT_FAILED;
    }
    const gripper_state before = config.state;
    const uint8_t result = backend->command_from(action, channel, sysid, compid, result_param2);
    note_command(before, source);
    return result;
}
#endif

namespace AP {

AP_Gripper &gripper()
{
    return *AP_Gripper::get_singleton();
}

};

#endif  // AP_GRIPPER_ENABLED
