/*
  Vortex F-9 (D-135): a payload board that releases on MAV_CMD_DO_GRIPPER.

  The STATUSTEXT strings in this file are the gripper report of the
  interface payload-mcu-mavlink (vortex-contracts, SPEC 8.1). The station
  and the companion read a release result only from them. They are
  stable: a change to one is a breaking change of that interface.
 */
#include "AP_Gripper_MAVLink.h"

#if AP_GRIPPER_MAVLINK_ENABLED

#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>

extern const AP_HAL::HAL& hal;

// how long the board has to answer a command (ms). With no answer the
// state becomes unknown (neutral); the command is not sent again.
#define GRIPPER_MAVLINK_ANSWER_TIMEOUT_MS 3000

bool AP_Gripper_MAVLink::send_command(uint8_t action)
{
    const uint8_t compid = uint8_t(config.mav_compid.get());
    mavlink_channel_t chan;
    if (!GCS_MAVLINK::find_payload_component(compid, chan)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: no link to payload board %u", unsigned(compid));
        return false;
    }
    GCS_MAVLINK *link = gcs().chan(chan);
    if (link == nullptr || !link->check_payload_size(MAVLINK_MSG_ID_COMMAND_LONG_LEN)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: payload board %u link busy", unsigned(compid));
        return false;
    }

    mavlink_command_long_t pkt {};
    pkt.target_system = mavlink_system.sysid;
    pkt.target_component = compid;
    pkt.command = MAV_CMD_DO_GRIPPER;
    pkt.param1 = 1;         // gripper instance
    pkt.param2 = action;    // GRIPPER_ACTION_RELEASE or GRIPPER_ACTION_GRAB
    link->send_message(MAVLINK_MSG_ID_COMMAND_LONG, (const char*)&pkt);

    pending_action = action;
    command_channel = uint8_t(chan);
    waiting_for_answer = true;
    _last_grab_or_release = AP_HAL::millis();
    return true;
}

void AP_Gripper_MAVLink::grab()
{
    if (config.state == AP_Gripper::STATE_GRABBING) {
        return;
    }
    if (config.state == AP_Gripper::STATE_GRABBED) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load grabbed");
        return;
    }
    if (!send_command(GRIPPER_ACTION_GRAB)) {
        return;
    }
    config.state = AP_Gripper::STATE_GRABBING;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load grabbing");
    LOGGER_WRITE_EVENT(LogEvent::GRIPPER_GRAB);
}

void AP_Gripper_MAVLink::release()
{
    if (config.state == AP_Gripper::STATE_RELEASING) {
        return;
    }
    if (config.state == AP_Gripper::STATE_RELEASED) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load released");
        return;
    }
    if (!send_command(GRIPPER_ACTION_RELEASE)) {
        return;
    }
    config.state = AP_Gripper::STATE_RELEASING;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load releasing");
    LOGGER_WRITE_EVENT(LogEvent::GRIPPER_RELEASE);
}

void AP_Gripper_MAVLink::handle_command_ack(uint16_t command, uint8_t result, uint8_t sysid, uint8_t compid, uint8_t channel)
{
    if (command != MAV_CMD_DO_GRIPPER ||
        sysid != mavlink_system.sysid ||
        compid != uint8_t(config.mav_compid.get()) ||
        channel != command_channel ||
        !waiting_for_answer) {
        return;
    }
    if (result == MAV_RESULT_IN_PROGRESS) {
        return;
    }
    waiting_for_answer = false;
    if (result != MAV_RESULT_ACCEPTED) {
        config.state = AP_Gripper::STATE_NEUTRAL;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: payload board refused (%u)", unsigned(result));
        return;
    }
    if (pending_action == GRIPPER_ACTION_RELEASE) {
        config.state = AP_Gripper::STATE_RELEASED;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load released");
    } else {
        config.state = AP_Gripper::STATE_GRABBED;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load grabbed");
    }
}

void AP_Gripper_MAVLink::update_gripper()
{
    if (waiting_for_answer &&
        AP_HAL::millis() - _last_grab_or_release > GRIPPER_MAVLINK_ANSWER_TIMEOUT_MS) {
        // the state is unknown; the command is not sent again
        waiting_for_answer = false;
        config.state = AP_Gripper::STATE_NEUTRAL;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: no answer from payload board %u", unsigned(config.mav_compid.get()));
    }
}

bool AP_Gripper_MAVLink::grabbed() const
{
    return config.state == AP_Gripper::STATE_GRABBED;
}

bool AP_Gripper_MAVLink::released() const
{
    return config.state == AP_Gripper::STATE_RELEASED;
}

bool AP_Gripper_MAVLink::valid() const
{
    mavlink_channel_t chan;
    return GCS_MAVLINK::find_payload_component(uint8_t(config.mav_compid.get()), chan);
}

#endif  // AP_GRIPPER_MAVLINK_ENABLED
