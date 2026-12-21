/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
  Vortex F-9 (owner decisions D-134, D-135, D-142): a gripper that is a
  payload board on a MAVLink link (MAV_PAY_PORTS), for example the drop
  release of Ranger. The vehicle sends MAV_CMD_DO_GRIPPER to the board
  once for each grab or release command, from any source (a mission item,
  the station, the companion, the pilot's RC switch).

  The backend never acts by itself: it sends nothing at boot, nothing when
  the board's link starts, stops or starts again, and it never repeats a
  command. The board's COMMAND_ACK sets the grabbed or released state.
 */

#pragma once

#include "AP_Gripper_config.h"

#if AP_GRIPPER_MAVLINK_ENABLED

#include "AP_Gripper_Backend.h"

class AP_Gripper_MAVLink : public AP_Gripper_Backend {
public:

    AP_Gripper_MAVLink(struct AP_Gripper::Backend_Config &_config) :
        AP_Gripper_Backend(_config) { }

    // grab - send a grab command to the board
    void grab() override;

    // release - send a release command to the board
    void release() override;

    // grabbed - returns true if the board accepted the last grab
    bool grabbed() const override;

    // released - returns true if the board accepted the last release
    bool released() const override;

    // valid - returns true if the vehicle has a link to the board
    bool valid() const override;

    // a COMMAND_ACK that this vehicle received on a MAVLink channel. Only
    // the board's answer on the channel of the command counts: the same
    // ids on another link (the unsigned companion link) do not
    void handle_command_ack(uint16_t command, uint8_t result, uint8_t sysid, uint8_t compid, uint8_t channel) override;

    // a grab or release from a MAVLink requester: the first COMMAND_ACK
    // result now, and one final COMMAND_ACK when the board answers or
    // after the answer timeout (payload-mcu-mavlink SPEC 8.1)
    uint8_t command_from(uint8_t action, uint8_t channel, uint8_t sysid, uint8_t compid, uint8_t &result_param2) override;

protected:

    // type-specific initialisations: none, nothing is sent at boot
    void init_gripper() override { }

    // type-specific periodic updates: the answer timeout
    void update_gripper() override;

    // GRIP_AUTOCLOSE has no effect: this type never acts by itself, and
    // an automatic grab would latch the board with no request (F-21, GR-5)
    bool autoclose_allowed() const override { return false; }

    // the payload board's COMMAND_ACK confirms a release (F-21, GR-1)
    bool release_needs_confirmation() const override { return true; }

private:

    // send MAV_CMD_DO_GRIPPER with this action (GRIPPER_ACTIONS) to the
    // board one time; a MAV_RESULT (ACCEPTED when sent)
    uint8_t send_command(uint8_t action);

    // a grab or release from any source; the MAV_RESULT for a requester.
    // The command goes to the board also when the state is already the
    // asked one (F-21, GR-2)
    uint8_t request(uint8_t action);

    // the final COMMAND_ACK to the MAVLink requester, if there is one
    // result_param2: 0, or 2 when a request with no MAVLink requester
    // replaced the waiting one (payload-mcu-mavlink SPEC 8.1)
    void finish(uint8_t result, int32_t result_param2 = 0);

    // the action sent last, and whether its answer is still expected
    uint8_t pending_action = 0;  // GRIPPER_ACTION_RELEASE
    bool waiting_for_answer = false;

    // The commands sent to the board, oldest first, to pair each answer
    // with its command. The board answers each addressed DO_GRIPPER at
    // once with one COMMAND_ACK, in the order received, and the ACK does
    // not echo the action. So the order is the only pairing: an answer
    // to a replaced or timed-out command must not set the state of the
    // newer command (payload-mcu-mavlink SPEC 8.1)
    struct SentCommand {
        uint32_t seq;       // the command's number (command_seq when sent)
        uint32_t sent_ms;   // when it was sent
        uint8_t action;     // GRIPPER_ACTIONS: what the command asked
    };
    static constexpr uint8_t SENT_MAX = 4;
    SentCommand sent_commands[SENT_MAX] {};
    uint8_t sent_count = 0;
    // a number for each command sent; current_seq is the number of the
    // command whose answer is expected (valid while waiting_for_answer)
    uint32_t command_seq = 0;
    uint32_t current_seq = 0;
    // F-21 (GR-4): the entries that push_sent() dropped when the list was
    // full. Their answers can still come, and each one must be used up
    // first, so that it cannot pair with a newer command. skipped_ms is
    // the send time of the newest one
    uint8_t skipped_answers = 0;
    uint32_t skipped_ms = 0;

    // remove the entries older than GRIPPER_MAVLINK_STALE_MS from the front
    void expire_sent(uint32_t now_ms);
    // add an entry at the back; when the list is full, drop the oldest
    void push_sent(uint32_t seq, uint8_t action, uint32_t now_ms);
    // remove the front entry; false if the list is empty
    bool pop_sent(SentCommand &entry);
    // true if each entry in the list asked this action
    bool all_sent_are(uint8_t action) const;
    // the MAVLink channel of the board when the command was sent
    uint8_t command_channel = 0;
    // the MAVLink requester of the command that waits for its answer
    bool has_requester = false;
    uint8_t requester_channel = 0;
    uint8_t requester_sysid = 0;
    uint8_t requester_compid = 0;
};

#endif  // AP_GRIPPER_MAVLINK_ENABLED
