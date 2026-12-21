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

// how long a sent command can still be paired with an answer (ms). The
// board answers at once, so an answer later than this is out of contract.
// The expiry stops one lost answer from shifting all later pairings
#define GRIPPER_MAVLINK_STALE_MS 5000

void AP_Gripper_MAVLink::expire_sent(uint32_t now_ms)
{
    uint8_t n = 0;
    while (n < sent_count && now_ms - sent_commands[n].sent_ms > GRIPPER_MAVLINK_STALE_MS) {
        n++;
    }
    if (skipped_answers > 0 && now_ms - skipped_ms > GRIPPER_MAVLINK_STALE_MS) {
        // the same expiry for the dropped entries
        skipped_answers = 0;
    }
    if (n == 0) {
        return;
    }
    for (uint8_t i = n; i < sent_count; i++) {
        sent_commands[i - n] = sent_commands[i];
    }
    sent_count -= n;
}

void AP_Gripper_MAVLink::push_sent(uint32_t seq, uint8_t action, uint32_t now_ms)
{
    if (sent_count == SENT_MAX) {
        // F-21 (GR-4): the board still answers the dropped command, in
        // order. Count it, so that its answer is used up and the later
        // answers keep their own commands
        if (skipped_answers < 255) {
            skipped_answers++;
        }
        skipped_ms = sent_commands[0].sent_ms;
        for (uint8_t i = 1; i < sent_count; i++) {
            sent_commands[i - 1] = sent_commands[i];
        }
        sent_count--;
    }
    sent_commands[sent_count].seq = seq;
    sent_commands[sent_count].sent_ms = now_ms;
    sent_commands[sent_count].action = action;
    sent_count++;
}

bool AP_Gripper_MAVLink::all_sent_are(uint8_t action) const
{
    for (uint8_t i = 0; i < sent_count; i++) {
        if (sent_commands[i].action != action) {
            return false;
        }
    }
    return true;
}

bool AP_Gripper_MAVLink::pop_sent(SentCommand &entry)
{
    if (sent_count == 0) {
        return false;
    }
    entry = sent_commands[0];
    for (uint8_t i = 1; i < sent_count; i++) {
        sent_commands[i - 1] = sent_commands[i];
    }
    sent_count--;
    return true;
}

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

    mavlink_command_long_t pkt {};
    pkt.target_system = mavlink_system.sysid;
    pkt.target_component = compid;
    pkt.command = MAV_CMD_DO_GRIPPER;
    pkt.param1 = 1;         // gripper instance
    pkt.param2 = action;    // GRIPPER_ACTION_RELEASE or GRIPPER_ACTION_GRAB
    link->send_message(MAVLINK_MSG_ID_COMMAND_LONG, (const char*)&pkt);

    const uint32_t now_ms = AP_HAL::millis();
    expire_sent(now_ms);
    command_seq++;
    push_sent(command_seq, action, now_ms);
    current_seq = command_seq;

    pending_action = action;
    command_channel = uint8_t(chan);
    waiting_for_answer = true;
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
    if (waiting_for_answer) {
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
    // pair the answer with the oldest command that has no answer yet,
    // also when no answer is expected now: a late answer must use up its
    // own entry, so that it cannot be taken as the answer to a newer command
    expire_sent(AP_HAL::millis());
    if (skipped_answers > 0) {
        // the answer to a command that was dropped from a full list
        skipped_answers--;
        return;
    }
    SentCommand entry {};
    if (!pop_sent(entry)) {
        // an answer to no command that the vehicle sent
        return;
    }
    if (!waiting_for_answer) {
        // the answer to a replaced or timed-out command: it changes no
        // state and sends no text
        return;
    }
    if (entry.seq != current_seq) {
        // The answer pairs with an older entry. The board answers at
        // once, so the older answer was lost (or the board never got that
        // command), and this answer can be the one of the waiting command.
        // It is a true answer for the waiting command only if the older
        // entry and each entry up to the waiting command asked the same
        // action: the board then did, or refused, that action, whichever
        // command this answer belongs to. A different action in between
        // (for example a release that lost its answer, then a grab) makes
        // the answer unclear. The waiting command then times out ("no
        // answer", the state is not known): never a false success.
        // F-21 (GR-3). A wire change that echoes the action in the ACK
        // would remove this limit.
        if (entry.action != pending_action || !all_sent_are(pending_action)) {
            return;
        }
        // the same action: the rest of the list is the same action and
        // ends at the waiting command, so use all of it up
        sent_count = 0;
    }
    waiting_for_answer = false;
    if (result != MAV_RESULT_ACCEPTED) {
        config.state = AP_Gripper::STATE_NEUTRAL;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: payload board refused (%u)", unsigned(result));
        finish(result);
        return;
    }
    if (pending_action == GRIPPER_ACTION_RELEASE) {
        config.state = AP_Gripper::STATE_RELEASED;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load released");
    } else {
        config.state = AP_Gripper::STATE_GRABBED;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load grabbed");
    }
    finish(MAV_RESULT_ACCEPTED);
}

void AP_Gripper_MAVLink::update_gripper()
{
    if (waiting_for_answer &&
        AP_HAL::millis() - _last_grab_or_release > GRIPPER_MAVLINK_ANSWER_TIMEOUT_MS) {
        // the state is unknown; the command is not sent again
        waiting_for_answer = false;
        config.state = AP_Gripper::STATE_NEUTRAL;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Gripper: no answer from payload board %u", unsigned(config.mav_compid.get()));
        finish(MAV_RESULT_FAILED);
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
