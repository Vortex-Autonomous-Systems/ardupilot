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

/*
  send MAV_CMD_DO_GRIPPER to the board one time. Returns
  MAV_RESULT_ACCEPTED when it is sent, MAV_RESULT_FAILED when there is no
  link to the board and MAV_RESULT_TEMPORARILY_REJECTED when the link has
  no space; nothing is sent in the last two cases
 */
uint8_t AP_Gripper_MAVLink::send_command(uint8_t action)
{
    const uint8_t compid = uint8_t(config.mav_compid.get());
    mavlink_channel_t chan;
    if (!GCS_MAVLINK::find_payload_component(compid, chan)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: no link to payload board %u", unsigned(compid));
        return MAV_RESULT_FAILED;
    }
    GCS_MAVLINK *link = gcs().chan(chan);
    if (link == nullptr || !link->check_payload_size(MAVLINK_MSG_ID_COMMAND_LONG_LEN)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: payload board %u link busy", unsigned(compid));
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }

    // a new command replaces one that still waits for its answer: its
    // MAVLink requester gets its final answer now. The MAVLink pin of the
    // fleet (288b907c) has no MAV_RESULT_CANCELLED, so it is FAILED with
    // result_param2 2 ("replaced"): the result is not known
    finish(MAV_RESULT_FAILED, 2);
    end_mission_item(AP_Gripper_Mission::End::UNKNOWN);

    mavlink_command_long_t pkt {};
    pkt.target_system = mavlink_system.sysid;
    pkt.target_component = compid;
    pkt.command = MAV_CMD_DO_GRIPPER;
    pkt.param1 = 1;         // gripper instance
    pkt.param2 = action;    // GRIPPER_ACTION_RELEASE or GRIPPER_ACTION_GRAB
    link->send_message(MAVLINK_MSG_ID_COMMAND_LONG, (const char*)&pkt);

    const uint32_t now_ms = AP_HAL::millis();
    confirm.sent(action == GRIPPER_ACTION_RELEASE ? AP_Gripper_Confirm::Action::RELEASE : AP_Gripper_Confirm::Action::GRAB, now_ms);
    command_channel = uint8_t(chan);
    _last_grab_or_release = now_ms;
    return MAV_RESULT_ACCEPTED;
}

/*
  a grab or release from any source. Returns the MAV_RESULT of a MAVLink
  requester's first COMMAND_ACK:
  - MAV_RESULT_IN_PROGRESS: the command is sent to the board
  - MAV_RESULT_TEMPORARILY_REJECTED: the same action still waits for its
    answer, or the board's link is busy; nothing is sent
  - MAV_RESULT_FAILED: no link to the board; nothing is sent
  Vortex F-21 (GR-2): the command goes to the board also when the state is
  already the asked one. The state is only what the vehicle believes. The
  board can have restarted (it is then not ready), or a person can have
  latched the pin again. The board decides: it accepts a second release
  of an open pin (the pin does not move again), and it refuses a release
  when it is not ready. A second grab is always accepted.
  The STATUSTEXT texts are the gripper report of payload-mcu-mavlink
  (SPEC 8.1, registry gripper_reports) and do not change.
 */
uint8_t AP_Gripper_MAVLink::request(uint8_t action)
{
    const bool release = action == GRIPPER_ACTION_RELEASE;
    if (config.state == (release ? AP_Gripper::STATE_RELEASING : AP_Gripper::STATE_GRABBING)) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    const uint8_t sent = send_command(action);
    if (sent != MAV_RESULT_ACCEPTED) {
        return sent;
    }
    if (release) {
        config.state = AP_Gripper::STATE_RELEASING;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load releasing");
        LOGGER_WRITE_EVENT(LogEvent::GRIPPER_RELEASE);
    } else {
        config.state = AP_Gripper::STATE_GRABBING;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load grabbing");
        LOGGER_WRITE_EVENT(LogEvent::GRIPPER_GRAB);
    }
    return MAV_RESULT_IN_PROGRESS;
}

void AP_Gripper_MAVLink::grab()
{
    request(GRIPPER_ACTION_GRAB);
}

void AP_Gripper_MAVLink::release()
{
    request(GRIPPER_ACTION_RELEASE);
}

/*
  the mission item DO_GRIPPER. If the same action still waits for its answer, that answer is also the result of the item
 */
AP_Gripper_Mission::Start AP_Gripper_MAVLink::mission_command(bool do_release)
{
    request(do_release ? GRIPPER_ACTION_RELEASE : GRIPPER_ACTION_GRAB);
    if (config.state != (do_release ? AP_Gripper::STATE_RELEASING : AP_Gripper::STATE_GRABBING)) {
        // no link, or a busy link: request() gave the reason
        return AP_Gripper_Mission::Start::NOT_SENT;
    }
    mission_item.sent(do_release);
    return AP_Gripper_Mission::Start::SENT;
}

// the last command has its result. This is not a gripper report of payload-mcu-mavlink: it is about the mission
void AP_Gripper_MAVLink::end_mission_item(AP_Gripper_Mission::End end)
{
    const char *text = mission_item.end_text(end);
    if (text != nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s", text);
    }
}

/*
  Vortex F-9 (payload-mcu-mavlink SPEC 8.1): a long-running command from
  a MAVLink requester. While a command waits for the board's answer, a
  new request is refused (one request at a time). When the command is
  sent, the requester gets MAV_RESULT_IN_PROGRESS now and one final
  COMMAND_ACK later (finish()). The STATUSTEXT report is sent as for any
  other source.
 */
uint8_t AP_Gripper_MAVLink::command_from(uint8_t action, uint8_t channel, uint8_t sysid, uint8_t compid, uint8_t &result_param2)
{
    result_param2 = 0;
    if (confirm.waiting()) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    const uint8_t result = request(action);
    if (result == MAV_RESULT_IN_PROGRESS) {
        has_requester = true;
        requester_channel = channel;
        requester_sysid = sysid;
        requester_compid = compid;
    }
    return result;
}

/*
  send the final COMMAND_ACK to the MAVLink requester of the command, if
  there is one, one time. progress and result_param2 are 0
 */
void AP_Gripper_MAVLink::finish(uint8_t result, int32_t result_param2)
{
    if (!has_requester) {
        return;
    }
    has_requester = false;
    GCS_MAVLINK *link = gcs().chan(requester_channel);
    if (link == nullptr || !link->check_payload_size(MAVLINK_MSG_ID_COMMAND_ACK_LEN)) {
        // the STATUSTEXT report is the second source
        return;
    }
    mavlink_msg_command_ack_send(link->get_chan(), MAV_CMD_DO_GRIPPER, result, 0, result_param2,
                                 requester_sysid, requester_compid);
}

void AP_Gripper_MAVLink::handle_command_ack(uint16_t command, uint8_t result, uint8_t sysid, uint8_t compid, uint8_t channel)
{
    if (command != MAV_CMD_DO_GRIPPER ||
        sysid != mavlink_system.sysid ||
        compid != uint8_t(config.mav_compid.get()) ||
        channel != command_channel) {
        return;
    }
    if (result == MAV_RESULT_IN_PROGRESS) {
        return;
    }
    // F-21: the pairing of the answer with its command is in
    // AP_Gripper_Confirm.h
    switch (confirm.answer(result == MAV_RESULT_ACCEPTED, AP_HAL::millis())) {
    case AP_Gripper_Confirm::Outcome::NONE:
        // not the answer of the waiting command: it changes no state and
        // sends no text
        return;
    case AP_Gripper_Confirm::Outcome::REFUSED:
        config.state = AP_Gripper::STATE_NEUTRAL;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: payload board refused (%u)", unsigned(result));
        finish(result);
        end_mission_item(AP_Gripper_Mission::End::REFUSED);
        return;
    case AP_Gripper_Confirm::Outcome::RELEASED:
        config.state = AP_Gripper::STATE_RELEASED;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load released");
        break;
    case AP_Gripper_Confirm::Outcome::GRABBED:
        config.state = AP_Gripper::STATE_GRABBED;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load grabbed");
        break;
    }
    finish(MAV_RESULT_ACCEPTED);
    end_mission_item(AP_Gripper_Mission::End::CONFIRMED);
}

void AP_Gripper_MAVLink::update_gripper()
{
    if (confirm.timed_out(AP_HAL::millis())) {
        // the state is unknown; the command is not sent again
        config.state = AP_Gripper::STATE_NEUTRAL;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: no answer from payload board %u", unsigned(config.mav_compid.get()));
        finish(MAV_RESULT_FAILED);
        end_mission_item(AP_Gripper_Mission::End::UNKNOWN);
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
