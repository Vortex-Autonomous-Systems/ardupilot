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

protected:

    // type-specific initialisations: none, nothing is sent at boot
    void init_gripper() override { }

    // type-specific periodic updates: the answer timeout
    void update_gripper() override;

private:

    // send MAV_CMD_DO_GRIPPER with this action (GRIPPER_ACTIONS) to the
    // board one time; false if there is no link to the board or no space
    bool send_command(uint8_t action);

    // the action sent last, and whether its answer is still expected
    uint8_t pending_action = 0;  // GRIPPER_ACTION_RELEASE
    bool waiting_for_answer = false;
    // the MAVLink channel of the board when the command was sent
    uint8_t command_channel = 0;
};

#endif  // AP_GRIPPER_MAVLINK_ENABLED
