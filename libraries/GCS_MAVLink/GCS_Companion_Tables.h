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
  Vortex F-18 (R1): the tables of permitted items of each restricted
  source. The rules that use them are in GCS_Companion.cpp. An item with
  no row is refused.

  The format is the same for each table. One row is one line, with its
  reason or its ruling. The lines between VORTEX-TABLE-BEGIN and
  VORTEX-TABLE-END are only rows. Scripts read the tables (the SITL tests
  and the mutation check): do not put a different line there.

  Each change here needs the same change in tests/test_access_model.cpp.
  Only GCS_Companion.cpp and that test include this file.
 */
#pragma once

#include "GCS_MAVLink.h"

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Scripting/lua_common_defs.h>  // SCRIPTING_DIRECTORY

// what a row of a message table permits. An id with no row is refused
enum class MessageRule : uint8_t {
    PROCESS,            // the upstream handler processes the message
    FORWARD,            // no local process: the forward rules decide (MAVLink_routing.cpp)
    NEGATIVE_ANSWER,    // refused, with the negative answer of the protocol
    MODE,               // process a mode that the mode rule permits (R2)
    MISSION_WRITE,      // process for the mission and the rally points: not with the cut-off on, and no mission while a failsafe flies it (R3)
    MISSION_ITEM,       // the same, and only an item of the mission item table
    MISSION_SELECT,     // process, not with the cut-off on, and not while a failsafe flies the mission (R3)
    MISSION_READ,       // process for the mission and the fence
    INTERVAL_REQUEST,   // drop a stream request with no refusal, refuse each other command
};

struct MessageRow {
    uint32_t msgid;
    MessageRule rule;
};

// Vortex F-18 (R1): the messages that the vehicle takes from a companion
static const MessageRow companion_messages[] = {
    // VORTEX-TABLE-BEGIN companion-messages
    { MAVLINK_MSG_ID_HEARTBEAT, MessageRule::PROCESS }, // the link state and the route
    { MAVLINK_MSG_ID_COMMAND_LONG, MessageRule::PROCESS }, // the command table applies
    { MAVLINK_MSG_ID_COMMAND_INT, MessageRule::PROCESS }, // the command table applies
    { MAVLINK_MSG_ID_COMMAND_ACK, MessageRule::PROCESS }, // the answer to a command of the vehicle
    { MAVLINK_MSG_ID_TIMESYNC, MessageRule::PROCESS }, // the time offset for the logs
    { MAVLINK_MSG_ID_STATUSTEXT, MessageRule::PROCESS }, // the texts of the companion, for the log
    { MAVLINK_MSG_ID_NAMED_VALUE_FLOAT, MessageRule::PROCESS }, // a value for the log
    { MAVLINK_MSG_ID_PARAM_REQUEST_READ, MessageRule::PROCESS }, // reads stay open
    { MAVLINK_MSG_ID_PARAM_REQUEST_LIST, MessageRule::PROCESS }, // reads stay open
    { MAVLINK_MSG_ID_PARAM_SET, MessageRule::PROCESS }, // the parameter table applies
    { MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL, MessageRule::PROCESS }, // the file tables apply
    { MAVLINK_MSG_ID_AUTOPILOT_VERSION_REQUEST, MessageRule::PROCESS }, // the version of the vehicle
    { MAVLINK_MSG_ID_REQUEST_DATA_STREAM, MessageRule::PROCESS }, // the stream rates of its link
    { MAVLINK_MSG_ID_SET_MODE, MessageRule::MODE }, // R2
    { MAVLINK_MSG_ID_LOG_REQUEST_LIST, MessageRule::PROCESS }, // the log download
    { MAVLINK_MSG_ID_LOG_REQUEST_DATA, MessageRule::PROCESS }, // the log download
    { MAVLINK_MSG_ID_LOG_REQUEST_END, MessageRule::PROCESS }, // the log download
    { MAVLINK_MSG_ID_REMOTE_LOG_BLOCK_STATUS, MessageRule::PROCESS }, // the log stream
    { MAVLINK_MSG_ID_MISSION_REQUEST_LIST, MessageRule::PROCESS }, // mission, rally and fence download
    { MAVLINK_MSG_ID_MISSION_REQUEST_INT, MessageRule::PROCESS }, // mission, rally and fence download
    { MAVLINK_MSG_ID_MISSION_REQUEST, MessageRule::PROCESS }, // mission, rally and fence download
    { MAVLINK_MSG_ID_MISSION_ACK, MessageRule::PROCESS }, // the end of a download
    { MAVLINK_MSG_ID_MISSION_COUNT, MessageRule::MISSION_WRITE }, // R3
    { MAVLINK_MSG_ID_MISSION_CLEAR_ALL, MessageRule::MISSION_WRITE }, // R3
    { MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST, MessageRule::MISSION_WRITE }, // R3
    { MAVLINK_MSG_ID_MISSION_ITEM, MessageRule::MISSION_ITEM }, // R3, the mission item table applies
    { MAVLINK_MSG_ID_MISSION_ITEM_INT, MessageRule::MISSION_ITEM }, // R3, the mission item table applies
    { MAVLINK_MSG_ID_MISSION_SET_CURRENT, MessageRule::MISSION_SELECT }, // R3
    { MAVLINK_MSG_ID_CAMERA_INFORMATION, MessageRule::PROCESS }, // the companion is the camera
    { MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION, MessageRule::PROCESS }, // the companion is the gimbal
    { MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS, MessageRule::PROCESS }, // the companion is the gimbal
    { MAVLINK_MSG_ID_GIMBAL_MANAGER_SET_ATTITUDE, MessageRule::PROCESS }, // the mount only, not the vehicle
    { MAVLINK_MSG_ID_GIMBAL_MANAGER_SET_PITCHYAW, MessageRule::PROCESS }, // the mount only, not the vehicle
    { MAVLINK_MSG_ID_GIMBAL_MANAGER_INFORMATION, MessageRule::FORWARD }, // for the station
    { MAVLINK_MSG_ID_GIMBAL_MANAGER_STATUS, MessageRule::FORWARD }, // for the station
    { MAVLINK_MSG_ID_TUNNEL, MessageRule::FORWARD }, // the payload messages for the station
    // VORTEX-TABLE-END companion-messages
};

// Vortex F-9, F-18: the messages that the vehicle takes from a payload board
static const MessageRow payload_messages[] = {
    // VORTEX-TABLE-BEGIN payload-messages
    { MAVLINK_MSG_ID_HEARTBEAT, MessageRule::PROCESS }, // the link state and the route
    { MAVLINK_MSG_ID_COMMAND_ACK, MessageRule::PROCESS }, // the answer of the board to the vehicle
    { MAVLINK_MSG_ID_STATUSTEXT, MessageRule::PROCESS }, // the texts of the board, for the log
    { MAVLINK_MSG_ID_NAMED_VALUE_INT, MessageRule::FORWARD }, // for the station and the companion
    { MAVLINK_MSG_ID_PARAM_VALUE, MessageRule::FORWARD }, // for the station and the companion
    { MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL, MessageRule::FORWARD }, // the update of the board
    { MAVLINK_MSG_ID_AUTOPILOT_VERSION, MessageRule::FORWARD }, // the version of the board
    { MAVLINK_MSG_ID_COMMAND_LONG, MessageRule::INTERVAL_REQUEST }, // see restricted_message_gate()
    // VORTEX-TABLE-END payload-messages
};

// Vortex F-18: the messages that the vehicle takes from the ADS-B receiver
static const MessageRow adsb_messages[] = {
    // VORTEX-TABLE-BEGIN adsb-messages
    { MAVLINK_MSG_ID_HEARTBEAT, MessageRule::PROCESS }, // the link state and the route
    { MAVLINK_MSG_ID_ADSB_VEHICLE, MessageRule::PROCESS }, // the traffic
    { MAVLINK_MSG_ID_UAVIONIX_ADSB_TRANSCEIVER_HEALTH_REPORT, MessageRule::PROCESS }, // the state of the receiver
    // VORTEX-TABLE-END adsb-messages
};

// Vortex F-18: the messages that the vehicle takes from an unsigned link
static const MessageRow unsigned_messages[] = {
    // VORTEX-TABLE-BEGIN unsigned-messages
    { MAVLINK_MSG_ID_HEARTBEAT, MessageRule::PROCESS }, // the link state and the route
    { MAVLINK_MSG_ID_PARAM_REQUEST_READ, MessageRule::PROCESS }, // read only
    { MAVLINK_MSG_ID_PARAM_REQUEST_LIST, MessageRule::PROCESS }, // read only
    { MAVLINK_MSG_ID_MISSION_ACK, MessageRule::PROCESS }, // the end of a download
    { MAVLINK_MSG_ID_COMMAND_LONG, MessageRule::PROCESS }, // the command table applies
    { MAVLINK_MSG_ID_COMMAND_INT, MessageRule::PROCESS }, // the command table applies
    { MAVLINK_MSG_ID_RADIO, MessageRule::PROCESS }, // the flow control of a telemetry radio
    { MAVLINK_MSG_ID_RADIO_STATUS, MessageRule::PROCESS }, // the flow control of a telemetry radio
    { MAVLINK_MSG_ID_MISSION_REQUEST_LIST, MessageRule::MISSION_READ }, // download only
    { MAVLINK_MSG_ID_MISSION_REQUEST_INT, MessageRule::MISSION_READ }, // download only
    { MAVLINK_MSG_ID_PARAM_SET, MessageRule::NEGATIVE_ANSWER }, // the sender must not wait
    { MAVLINK_MSG_ID_MISSION_COUNT, MessageRule::NEGATIVE_ANSWER }, // the sender must not wait
    { MAVLINK_MSG_ID_MISSION_CLEAR_ALL, MessageRule::NEGATIVE_ANSWER }, // the sender must not wait
    { MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST, MessageRule::NEGATIVE_ANSWER }, // the sender must not wait
    // VORTEX-TABLE-END unsigned-messages
};

/*
  Vortex F-18 (R3): the commands of the mission items that a companion can
  write. Each other item is refused, for example a switch function, the
  parachute, the fence, home, a servo, a relay, an engine and a script.
 */
struct MissionItemRow {
    uint16_t command;
};

static const MissionItemRow companion_mission_items[] = {
    // VORTEX-TABLE-BEGIN companion-mission-items
    { MAV_CMD_NAV_WAYPOINT }, // the path
    { MAV_CMD_NAV_SPLINE_WAYPOINT }, // the path
    { MAV_CMD_NAV_ARC_WAYPOINT }, // the path
    { MAV_CMD_NAV_LOITER_UNLIM }, // the path
    { MAV_CMD_NAV_LOITER_TURNS }, // the path
    { MAV_CMD_NAV_LOITER_TIME }, // the path
    { MAV_CMD_NAV_LOITER_TO_ALT }, // the path
    { MAV_CMD_NAV_TAKEOFF }, // only the pilot or the station arms (S-125)
    { MAV_CMD_NAV_LAND }, // the end of a mission
    { MAV_CMD_NAV_VTOL_TAKEOFF }, // only the pilot or the station arms (S-125)
    { MAV_CMD_NAV_VTOL_LAND }, // the end of a mission
    { MAV_CMD_NAV_RETURN_TO_LAUNCH }, // the end of a mission
    { MAV_CMD_NAV_DELAY }, // a wait
    { MAV_CMD_NAV_GUIDED_ENABLE }, // the segment of the companion (S-116)
    { MAV_CMD_DO_GUIDED_LIMITS }, // the limits of that segment: they only end it earlier
    { MAV_CMD_NAV_PAYLOAD_PLACE }, // R6
    { MAV_CMD_CONDITION_DELAY }, // the order of the items
    { MAV_CMD_CONDITION_DISTANCE }, // the order of the items
    { MAV_CMD_CONDITION_YAW }, // the heading
    { MAV_CMD_DO_JUMP }, // the order of the items
    { MAV_CMD_JUMP_TAG }, // the order of the items
    { MAV_CMD_DO_JUMP_TAG }, // the order of the items
    { MAV_CMD_DO_CHANGE_SPEED }, // the speed
    { MAV_CMD_DO_LAND_START }, // the start of the landing sequence
    { MAV_CMD_DO_RETURN_PATH_START }, // the start of the return path
    { MAV_CMD_DO_VTOL_TRANSITION }, // the flight type of a quadplane
    { MAV_CMD_DO_GRIPPER }, // the payload
    { MAV_CMD_DO_SET_ROI }, // the camera
    { MAV_CMD_DO_SET_ROI_LOCATION }, // the camera
    { MAV_CMD_DO_SET_ROI_NONE }, // the camera
    { MAV_CMD_DO_DIGICAM_CONFIGURE }, // the camera
    { MAV_CMD_DO_DIGICAM_CONTROL }, // the camera
    { MAV_CMD_DO_SET_CAM_TRIGG_DIST }, // the camera
    { MAV_CMD_IMAGE_START_CAPTURE }, // the camera
    { MAV_CMD_IMAGE_STOP_CAPTURE }, // the camera
    { MAV_CMD_VIDEO_START_CAPTURE }, // the camera
    { MAV_CMD_VIDEO_STOP_CAPTURE }, // the camera
    { MAV_CMD_SET_CAMERA_ZOOM }, // the camera
    { MAV_CMD_SET_CAMERA_FOCUS }, // the camera
    { MAV_CMD_SET_CAMERA_SOURCE }, // the camera
    { MAV_CMD_DO_MOUNT_CONTROL }, // the mount
    { MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW }, // the mount
    // VORTEX-TABLE-END companion-mission-items
};

/*
  Vortex F-18, F-19 (R1): the parameters that a companion can write, over
  MAVLink and over DDS. It writes them only while the vehicle is disarmed.
  While the vehicle is armed it can only end the update lease (the value
  0): no install runs in flight, and a lease that is saved in flight would
  be active after a restart in flight. The companion reads each parameter.
 */
enum class ParameterMatch : uint8_t {
    NAME,       // the complete name
    PREFIX,     // the start of a name
};

enum class ParameterTime : uint8_t {
    DISARMED,           // only while the vehicle is disarmed
    ZERO_WHILE_ARMED,   // the same, and the value 0 also while it is armed
};

struct ParameterRow {
    const char *name;   // in capital letters
    ParameterMatch match;
    ParameterTime time;
};

static const ParameterRow companion_parameters[] = {
    // VORTEX-TABLE-BEGIN companion-parameters
    { "ATC_ANG_RLL_P", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_ANG_PIT_P", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_ANG_YAW_P", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_ACC_R_MAX", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_ACC_P_MAX", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_ACC_Y_MAX", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_INPUT_TC", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_THR_MIX_MIN", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_THR_MIX_MAX", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_THR_MIX_MAN", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: attitude
    { "ATC_RAT_RLL_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: rate
    { "ATC_RAT_PIT_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: rate
    { "ATC_RAT_YAW_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: rate
    { "PSC_NE_POS_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: position
    { "PSC_NE_VEL_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: position
    { "PSC_D_POS_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: altitude
    { "PSC_D_VEL_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: altitude
    { "PSC_D_ACC_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: altitude
    { "INS_GYRO_FILTER", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: filters
    { "INS_ACCEL_FILTER", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: filters
    { "INS_HNTCH_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: filters
    { "INS_HNTC2_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: filters
    { "INS_LOG_BAT_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: the vibration log
    { "FFT_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: filters
    { "AUTOTUNE_", ParameterMatch::PREFIX, ParameterTime::DISARMED }, // tune: the settings of the autotune
    { "MOT_THST_HOVER", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: thrust
    { "MOT_THST_EXPO", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: thrust
    { "MOT_HOVER_LEARN", ParameterMatch::NAME, ParameterTime::DISARMED }, // tune: thrust
    { "DDS_UPD_LOCK", ParameterMatch::NAME, ParameterTime::ZERO_WHILE_ARMED }, // the update lease (S-150): it only stops an arm
    // VORTEX-TABLE-END companion-parameters
};

/*
  Vortex F-18 (R1, R5): the files that a companion can use, over MAVLink
  FTP. One table gives the rule of each request (opcode), and one table
  gives the paths.
 */
enum class FileRule : uint8_t {
    SESSION,        // no path: it acts on the open file of this source
    SESSION_WRITE,  // no path: a write into the open file, only while disarmed
    LIST,           // each folder
    READ,           // a path of the path table
    WRITE,          // inside a folder with READ_WRITE, only while disarmed
    RENAME,         // the same, for the two paths
};

struct FileRequestRow {
    uint8_t opcode;
    FileRule rule;
};

static const FileRequestRow companion_file_requests[] = {
    // VORTEX-TABLE-BEGIN companion-file-requests
    { MAV_FTP_OPCODE_NONE, FileRule::SESSION }, // no action
    { MAV_FTP_OPCODE_TERMINATESESSION, FileRule::SESSION }, // it closes the file of this source
    { MAV_FTP_OPCODE_RESETSESSION, FileRule::SESSION }, // it closes the files of this source
    { MAV_FTP_OPCODE_LISTDIRECTORY, FileRule::LIST }, // names and sizes
    { MAV_FTP_OPCODE_OPENFILERO, FileRule::READ }, // the path is checked here
    { MAV_FTP_OPCODE_READFILE, FileRule::SESSION }, // the open request had the check of the path
    { MAV_FTP_OPCODE_BURSTREADFILE, FileRule::SESSION }, // the open request had the check of the path
    { MAV_FTP_OPCODE_CALCFILECRC, FileRule::READ }, // a CRC tells the content
    { MAV_FTP_OPCODE_OPENFILEWO, FileRule::WRITE }, // R5
    { MAV_FTP_OPCODE_CREATEFILE, FileRule::WRITE }, // R5
    { MAV_FTP_OPCODE_WRITEFILE, FileRule::SESSION_WRITE }, // R5: not after an arm
    { MAV_FTP_OPCODE_TRUNCATEFILE, FileRule::WRITE }, // R5
    { MAV_FTP_OPCODE_REMOVEFILE, FileRule::WRITE }, // R5
    { MAV_FTP_OPCODE_CREATEDIRECTORY, FileRule::WRITE }, // R5
    { MAV_FTP_OPCODE_REMOVEDIRECTORY, FileRule::WRITE }, // R5
    { MAV_FTP_OPCODE_RENAME, FileRule::RENAME }, // R5
    { MAV_FTP_OPCODE_ACK, FileRule::SESSION }, // no action
    { MAV_FTP_OPCODE_NAK, FileRule::SESSION }, // no action
    // VORTEX-TABLE-END companion-file-requests
};

enum class PathRule : uint8_t {
    FILE_READ,          // this file
    FOLDER_READ,        // each path inside this folder
    FOLDER_READ_WRITE,  // each path inside this folder
};

struct FilePathRow {
    const char *path;
    PathRule rule;
};

#ifndef HAL_BOARD_LOG_DIRECTORY
#define HAL_BOARD_LOG_DIRECTORY "logs"
#endif

static const FilePathRow companion_file_paths[] = {
    // VORTEX-TABLE-BEGIN companion-file-paths
    { HAL_BOARD_LOG_DIRECTORY, PathRule::FOLDER_READ }, // the logs
    { SCRIPTING_DIRECTORY, PathRule::FOLDER_READ_WRITE }, // R5: the station approves the scripts
    { "@PARAM", PathRule::FOLDER_READ }, // reads stay open
    { "@MISSION", PathRule::FOLDER_READ }, // mission, rally points and fence: read only
    { "@ROMFS", PathRule::FOLDER_READ }, // public files of the firmware
    { "@SYS/build.json", PathRule::FILE_READ }, // the identity of the firmware, for an update
    { "@SYS/threads.txt", PathRule::FILE_READ }, // a report for a diagnosis
    { "@SYS/tasks.txt", PathRule::FILE_READ }, // a report for a diagnosis
    { "@SYS/dma.txt", PathRule::FILE_READ }, // a report for a diagnosis
    { "@SYS/memory.txt", PathRule::FILE_READ }, // a report for a diagnosis
    { "@SYS/uarts.txt", PathRule::FILE_READ }, // a report for a diagnosis
    { "@SYS/timers.txt", PathRule::FILE_READ }, // a report for a diagnosis
    { "@SYS/can0_stats.txt", PathRule::FILE_READ }, // a report for a diagnosis
    { "@SYS/can1_stats.txt", PathRule::FILE_READ }, // a report for a diagnosis
    // VORTEX-TABLE-END companion-file-paths
};

/*
  Vortex F-18 (R1): the commands that a companion can send in COMMAND_LONG
  and COMMAND_INT. Each other command is refused with DENIED.
 */
enum class CommandRule : uint8_t {
    ALWAYS,         // no condition
    NOT_CUT_OFF,    // not with the RC cut-off on
    MISSION_SELECT, // the same, and not while a failsafe flies the mission (R3)
    GRIPPER,        // not with the RC cut-off on: TEMPORARILY_REJECTED (S-101)
    DISARM,         // only a disarm, never a forced one, and not with the cut-off on (S-125)
    MODE,           // the mode rule for the number of a mode (R2)
    SAFETY_MODE,    // the mode rule for a safety mode (R2)
    REBOOT,         // only while disarmed, and no other value than the reboot
};

struct CommandRow {
    uint16_t command;
    CommandRule rule;
};

static const CommandRow companion_commands[] = {
    // VORTEX-TABLE-BEGIN companion-commands
    { MAV_CMD_SET_MESSAGE_INTERVAL, CommandRule::ALWAYS }, // the streams of its link
    { MAV_CMD_GET_MESSAGE_INTERVAL, CommandRule::ALWAYS }, // read only
    { MAV_CMD_REQUEST_MESSAGE, CommandRule::ALWAYS }, // read only
    { MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES, CommandRule::ALWAYS }, // read only
    { MAV_CMD_GET_HOME_POSITION, CommandRule::ALWAYS }, // read only
    { MAV_CMD_RUN_PREARM_CHECKS, CommandRule::ALWAYS }, // a report, it does not arm
    { MAV_CMD_DO_SEND_BANNER, CommandRule::ALWAYS }, // read only
    { MAV_CMD_DO_GRIPPER, CommandRule::GRIPPER }, // S-101
    { MAV_CMD_DO_SET_MODE, CommandRule::MODE }, // R2
    { MAV_CMD_NAV_RETURN_TO_LAUNCH, CommandRule::SAFETY_MODE }, // R2
    { MAV_CMD_NAV_LAND, CommandRule::SAFETY_MODE }, // R2
    { MAV_CMD_NAV_VTOL_LAND, CommandRule::SAFETY_MODE }, // R2
    { MAV_CMD_COMPONENT_ARM_DISARM, CommandRule::DISARM }, // S-125
    { MAV_CMD_DO_SET_MISSION_CURRENT, CommandRule::MISSION_SELECT }, // R3
    { MAV_CMD_DO_JUMP_TAG, CommandRule::MISSION_SELECT }, // R3
    { MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, CommandRule::REBOOT }, // the firmware update
    { MAV_CMD_DO_DIGICAM_CONFIGURE, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_DO_DIGICAM_CONTROL, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_DO_SET_CAM_TRIGG_DIST, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_SET_CAMERA_ZOOM, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_SET_CAMERA_FOCUS, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_SET_CAMERA_SOURCE, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_IMAGE_START_CAPTURE, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_IMAGE_STOP_CAPTURE, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_CAMERA_TRACK_POINT, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_CAMERA_TRACK_RECTANGLE, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_CAMERA_STOP_TRACKING, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_VIDEO_START_CAPTURE, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_VIDEO_STOP_CAPTURE, CommandRule::ALWAYS }, // the camera
    { MAV_CMD_DO_MOUNT_CONFIGURE, CommandRule::ALWAYS }, // the mount
    { MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, CommandRule::ALWAYS }, // the mount
    { MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE, CommandRule::ALWAYS }, // the mount
    { MAV_CMD_DO_MOUNT_CONTROL, CommandRule::NOT_CUT_OFF }, // a Copter with no pan axis turns its heading
    { MAV_CMD_DO_SET_ROI, CommandRule::NOT_CUT_OFF }, // a Copter turns its heading to the target
    { MAV_CMD_DO_SET_ROI_LOCATION, CommandRule::NOT_CUT_OFF }, // a Copter turns its heading to the target
    { MAV_CMD_DO_SET_ROI_NONE, CommandRule::NOT_CUT_OFF }, // a Copter turns its heading to the path
    { MAV_CMD_DO_SET_ROI_SYSID, CommandRule::ALWAYS }, // the mount
    // VORTEX-TABLE-END companion-commands
};

// Vortex F-18: the commands of a source on an unsigned link
static const CommandRow unsigned_commands[] = {
    // VORTEX-TABLE-BEGIN unsigned-commands
    { MAV_CMD_SET_MESSAGE_INTERVAL, CommandRule::ALWAYS }, // the streams of its link
    { MAV_CMD_REQUEST_MESSAGE, CommandRule::ALWAYS }, // read only
    // VORTEX-TABLE-END unsigned-commands
};
