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
  Vortex F-9 (owner decision D-135): the link of a payload board.

  A payload board (the lights controller of SENTINEL, the drop release of
  Ranger) is a small microcontroller on a serial port. It cannot sign
  MAVLink, so its port is exempt from signing (MAV_PAY_PORTS). An
  unsigned link can carry any system id, so the vehicle trusts the port,
  not the ids in the frames, and restricts the port more than the
  companion's link:

  - a frame must come from this vehicle's system id and a component id
    from MAV_COMP_ID_USER1 (25) to MAV_COMP_ID_USER75 (99); every other
    frame is dropped before the vehicle learns a route from it
  - the vehicle processes only HEARTBEAT, COMMAND_ACK and STATUSTEXT from
    the board; every other message is only forwarded (to the station and
    the companion), so the board cannot arm, fly, change a mode, a
    mission, the fence or a parameter, write a file, reboot the vehicle
    or give RC input
  - to the board the vehicle forwards only heartbeats and frames
    addressed to a component on its link (MAVLink_routing.cpp)

  The frames of the station that the vehicle forwards to the board keep
  their signature, but the board cannot check it: the vehicle checks the
  station's signature, and the companion boundary (GCS_Companion.cpp)
  limits what the companion can send.
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "GCS.h"

#include <AP_SerialManager/AP_SerialManager.h>

bool GCS_MAVLINK::is_payload_link() const
{
    if (chan == MAVLINK_COMM_0 || uartstate == nullptr) {
        // channel 0 (USB on a flight controller) is the recovery path
        return false;
    }
    const uint8_t port = uartstate->idx;
    if (port == 0 || port > 31) {
        return false;
    }
    return (gcs().payload_ports() & (1UL << port)) != 0;
}

bool GCS_MAVLINK::payload_source_valid(const mavlink_message_t &msg)
{
    return msg.sysid == mavlink_system.sysid &&
           msg.compid >= MAV_COMP_ID_USER1 &&
           msg.compid <= MAV_COMP_ID_USER75;
}

bool GCS_MAVLINK::payload_message_processed_locally(uint32_t msgid)
{
    switch (msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
    case MAVLINK_MSG_ID_COMMAND_ACK:
    case MAVLINK_MSG_ID_STATUSTEXT:
        return true;
    default:
        return false;
    }
}

#endif  // HAL_GCS_ENABLED
