/*
  Implementation details for transfering waypoint information using
  the MISSION_ITEM protocol to and from a GCS.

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

#include "GCS_config.h"
#include <AP_Mission/AP_Mission_config.h>

#if HAL_GCS_ENABLED && AP_MISSION_ENABLED

#include "MissionItemProtocol_Waypoints.h"

#include <AP_Logger/AP_Logger.h>
#include <AP_Mission/AP_Mission.h>

#include "GCS.h"

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::append_item(const mavlink_mission_item_int_t &mission_item_int)
{
    return replace_item(mission_item_int);
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::allocate_receive_resources(const uint16_t count)
{
    partial = false;
    return allocate_items(0, count, count);
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::allocate_update_resources(const uint16_t first, const uint16_t last)
{
    // the item after the last stored item makes the mission longer
    const uint16_t total = MAX(mission.num_commands(), uint16_t(last + 1));
    if (total > max_items()) {
        return MAV_MISSION_NO_SPACE;
    }
    partial = true;
    partial_change_time_ms = mission.last_change_time_ms();
    return allocate_items(first, last - first + 1, total);
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::allocate_items(uint16_t first, uint16_t count, uint16_t total)
{
    // there is no direct write as a fallback, also not on the ground: the
    // list needs at most the size of the mission storage
    if (!items.begin(first, count, total)) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No memory for upload, mission not changed");
        return MAV_MISSION_NO_SPACE;
    }
    return MAV_MISSION_ACCEPTED;
}

void MissionItemProtocol_Waypoints::free_upload_resources()
{
    items.clear();
}

bool MissionItemProtocol_Waypoints::clear_all_items()
{
    return mission.clear();
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::complete(const GCS_MAVLINK &_link)
{
    if (partial && mission.last_change_time_ms() != partial_change_time_ms) {
        // a script or an RC switch changed the mission in the meantime.
        // The indexes of the partial list can be wrong now
        _link.send_text(MAV_SEVERITY_WARNING, "Mission changed during update, update refused");
        return MAV_MISSION_ERROR;
    }
    if (!mission.replace_items(items)) {
        _link.send_text(MAV_SEVERITY_WARNING, "Mission upload failed, mission not changed");
        return MAV_MISSION_ERROR;
    }

    _link.send_text(MAV_SEVERITY_INFO, "Flight plan received");
#if HAL_LOGGING_ENABLED
    AP::logger().Write_EntireMission();
#endif
    return MAV_MISSION_ACCEPTED;
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet)
{
    if (seq != 0 && // always allow HOME to be read
        seq >= mission.num_commands()) {
        return MAV_MISSION_INVALID_SEQUENCE;
    }

    AP_Mission::Mission_Command cmd;

    // retrieve mission from eeprom
    if (!mission.read_cmd_from_storage(seq, cmd)) {
        return MAV_MISSION_ERROR;
    }

    if (!AP_Mission::mission_cmd_to_mavlink_int(cmd, ret_packet)) {
        return MAV_MISSION_ERROR;
    }
    ret_packet.mission_type = MAV_MISSION_TYPE_MISSION;

    // set packet's current field to 1 if this is the command being executed
    if (cmd.id == (uint16_t)mission.get_current_nav_cmd().index) {
        ret_packet.current = 1;
    }

    return MAV_MISSION_ACCEPTED;
}

uint16_t MissionItemProtocol_Waypoints::item_count() const {
    if (receiving) {
        return items.total();
    }
    return mission.num_commands();
}

uint16_t MissionItemProtocol_Waypoints::max_items() const {
    return mission.num_commands_max();
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::replace_item(const mavlink_mission_item_int_t &mission_item_int)
{
    AP_Mission::Mission_Command cmd {};

    const MAV_MISSION_RESULT res = AP_Mission::mavlink_int_to_mission_cmd(mission_item_int, cmd);
    if (res != MAV_MISSION_ACCEPTED) {
        return res;
    }

    return items.append(cmd);
}

void MissionItemProtocol_Waypoints::timeout()
{
    link->send_text(MAV_SEVERITY_WARNING, "Mission upload timeout, mission not changed");
}

void MissionItemProtocol_Waypoints::refused(const GCS_MAVLINK &_link, uint16_t seq)
{
    _link.send_text(MAV_SEVERITY_WARNING, "Mission item %u refused, mission not changed", (unsigned)seq);
}

#endif  // HAL_GCS_ENABLED && AP_MISSION_ENABLED
