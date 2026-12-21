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
  Vortex F-18 (owner rulings S-79, S-88, S-89, S-100, S-101, S-104): the
  boundary for restricted sources over MAVLink. It is an allow list.

  A source is restricted if its link is restricted, or if it has an
  onboard-computer component id (191 to 194) on an unrestricted link.
  The link parameters, with their values at boot, give the class of a
  link. The first test that is true gives the class:

  - PAYLOAD: the port is in MAV_PAY_PORTS (GCS_Payload.cpp)
  - ADSB: the port is MAV_ADSB_PORT
  - COMPANION: the port is MAV_CC_PORT, or MAVn_OPTIONS has bit 14
  - UNSIGNED: the link checks no signature: MAVn_OPTIONS has bit 0, or
    a key is stored but not loaded on this channel (a MAVLink1 port)
  - UNRESTRICTED: each other link

  S-114: a changed value of these parameters acts at the next boot. Until then
  a pre-arm check fails ("MAVn: port settings changed, reboot").

  Each class has a list of the messages and a list of the commands that
  the vehicle accepts from it. The vehicle refuses each message and each
  command that is not on the list. Thus a restricted source writes no
  parameter, starts no file transfer, uploads no mission and no fence,
  and sends no flight command and no setpoint. The companion flies
  through DDS only (S-104).

  The forward rules for a restricted source are in MAVLink_routing.cpp.

  The signed station can open a maintenance window (S-100). While the
  window is open and the vehicle is disarmed, the companion's link is
  handled as an unrestricted link, but not for a flight command, a
  setpoint, a motor test or RC input.

  Channel 0 (USB) is the recovery path for each component id that is
  not an onboard computer. The port parameters cannot make it a
  restricted link. Only bit 14 of its MAVn_OPTIONS (at boot) can.
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "GCS.h"

#include <ctype.h>
#include <string.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_Logger/AP_Logger.h>
#include <RC_Channel/RC_Channel_config.h>
#include <AP_RCProtocol/AP_RCProtocol_config.h>
#include <AC_Fence/AC_Fence_config.h>
#if AP_FENCE_ENABLED
#include <AC_Fence/AC_Fence.h>
#endif
#include <AP_Scripting/AP_Scripting_config.h>
#if AP_SCRIPTING_ENABLED
#include <AP_Scripting/AP_Scripting.h>
#endif
#include <AP_ExternalControl/AP_ExternalControl_config.h>

// the same test as in GCS_Common.cpp
#ifndef GCS_EXTERNAL_CONTROL_OVERRIDE_ENABLED
#define GCS_EXTERNAL_CONTROL_OVERRIDE_ENABLED (AP_EXTERNAL_CONTROL_ENABLED && !defined(HAL_BUILD_AP_PERIPH))
#endif
#if GCS_EXTERNAL_CONTROL_OVERRIDE_ENABLED
#include <AP_ExternalControl/AP_ExternalControl.h>
#endif

extern const AP_HAL::HAL& hal;

// Vortex F-18 (S-100): the command that opens and closes the maintenance
// window. No other code of this firmware uses this command id.
#define VORTEX_MAV_CMD_MAINTENANCE_WINDOW MAV_CMD_USER_5
// the limits of the time limit of the window, and the default (seconds)
#define VORTEX_MAINTENANCE_LIMIT_MIN_S 60U
#define VORTEX_MAINTENANCE_LIMIT_MAX_S 1800U
#define VORTEX_MAINTENANCE_LIMIT_DEFAULT_S 600U
// the time between two status texts while the window is open
#define VORTEX_MAINTENANCE_TEXT_MS 30000U
// the minimum time between two refusal texts of one link
#define VORTEX_REFUSAL_TEXT_MS 5000U

// true for an onboard-computer component id (191 to 194)
static bool onboard_computer_component(uint8_t compid)
{
    return compid >= MAV_COMP_ID_ONBOARD_COMPUTER && compid <= MAV_COMP_ID_ONBOARD_COMPUTER + 3;
}

int8_t GCS::companion_port_live() const
{
#if AP_MAVLINK_SIGNING_ENABLED
    return mav_cc_port.get();
#else
    return -1;
#endif
}

int8_t GCS::adsb_port_live() const
{
#if AP_MAVLINK_SIGNING_ENABLED
    return mav_adsb_port.get();
#else
    return -1;
#endif
}

/*
  Vortex (F-13): true if this channel is the companion's link: its
  MAVn_OPTIONS had bit 14 at boot, or its port was MAV_CC_PORT at boot.
  A payload board's link is never the companion's link.
 */
bool GCS_MAVLINK::is_companion_link() const
{
    if (is_payload_link()) {
        return false;
    }
    if (boot_option(Option::COMPANION_LINK)) {
        return true;
    }
    const int8_t port = gcs().companion_port();
    return port >= 0 && uartstate != nullptr && int16_t(uartstate->idx) == port;
}

bool GCS_MAVLINK::is_adsb_link() const
{
    if (is_payload_link()) {
        return false;
    }
    const int8_t port = gcs().adsb_port();
    return port >= 0 && uartstate != nullptr && int16_t(uartstate->idx) == port;
}

/*
  Vortex F-18 (S-114): the class of this link. A link on the companion's port is
  restricted with or without bit 14. A link that checks no signature is
  an unsigned link (unsigned_seen).

  The inputs are the parameter values at boot (MAVn_OPTIONS in
  boot_options, the ports in GCS::boot_ports), not the values now. The
  signature check of a link is also set at boot (load_signing_key()), so
  the class and the check agree. A parameter write does not change the
  class of a link that operates. A changed value gives a pre-arm failure
  until the next boot (port_settings_prearm_check()).
 */
GCS_MAVLINK::SourceClass GCS_MAVLINK::link_class() const
{
    if (chan == MAVLINK_COMM_0) {
        // channel 0 (USB on a flight controller) is the recovery path.
        // A wrong port number must not take it away. Only the mark of
        // the operator (bit 14) makes it the companion's link
        return boot_option(Option::COMPANION_LINK) ? SourceClass::COMPANION : SourceClass::UNRESTRICTED;
    }
    if (is_payload_link()) {
        return SourceClass::PAYLOAD;
    }
    if (is_adsb_link()) {
        return SourceClass::ADSB;
    }
    if (is_companion_link()) {
        return SourceClass::COMPANION;
    }
    if (unsigned_seen) {
        return SourceClass::UNSIGNED;
    }
    return SourceClass::UNRESTRICTED;
}

/*
  Vortex F-18: the inputs of link_class() for the values opts (MAVn_
  OPTIONS), cc_port, adsb_port and pay_ports, as bits. Only bit 14 acts
  on channel 0.
 */
uint8_t GCS_MAVLINK::class_inputs(uint16_t opts, int8_t cc_port, int8_t adsb_port, uint32_t pay_ports) const
{
    uint8_t ret = 0;
    if ((opts & static_cast<uint16_t>(Option::COMPANION_LINK)) != 0) {
        ret |= 1U << 0;
    }
    if (chan == MAVLINK_COMM_0) {
        return ret;
    }
    if ((opts & static_cast<uint16_t>(Option::MAVLINK2_SIGNING_DISABLED)) != 0) {
        ret |= 1U << 1;
    }
    if (uartstate == nullptr) {
        return ret;
    }
    const int16_t port = int16_t(uartstate->idx);
    if (cc_port >= 0 && port == cc_port) {
        ret |= 1U << 2;
    }
    if (adsb_port >= 0 && port == adsb_port) {
        ret |= 1U << 3;
    }
    if (port > 0 && port <= 31 && (pay_ports & (1UL << port)) != 0) {
        ret |= 1U << 4;
    }
    return ret;
}

bool GCS_MAVLINK::port_settings_changed() const
{
    const GCS &g = gcs();
    return class_inputs(boot_options, g.companion_port(), g.adsb_port(), g.payload_ports()) !=
           class_inputs(uint16_t(options.get()), g.companion_port_live(), g.adsb_port_live(), g.payload_ports_live());
}

bool GCS::port_settings_prearm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    for (uint8_t i=0; i<_num_gcs; i++) {
        const GCS_MAVLINK *c = _chan[i];
        if (c != nullptr && c->port_settings_changed()) {
            hal.util->snprintf(failure_msg, failure_msg_len, "MAV%u: port settings changed, reboot", unsigned(i+1));
            return false;
        }
    }
    return true;
}

/*
  Vortex F-18: the class of the source of msg. On a payload board's link,
  on the ADS-B receiver's link and on an unsigned link, the link gives
  the class, for each component id. On the companion's link also, but
  not while the maintenance window is open (S-100). Only on an
  unrestricted link, channel 0 included, an onboard-computer component
  id makes the source a companion source.
 */
GCS_MAVLINK::SourceClass GCS_MAVLINK::source_class(const mavlink_message_t &msg) const
{
    const SourceClass link = link_class();
    switch (link) {
    case SourceClass::PAYLOAD:
    case SourceClass::ADSB:
    case SourceClass::UNSIGNED:
        // F-18: the class of the link, for each component id
        return link;
    case SourceClass::COMPANION:
        return gcs().maintenance_window_active() ? SourceClass::UNRESTRICTED : SourceClass::COMPANION;
    case SourceClass::UNRESTRICTED:
        break;
    }
    if (onboard_computer_component(msg.compid)) {
        return SourceClass::COMPANION;
    }
    return link;
}

bool GCS_MAVLINK::companion_identity_valid(const mavlink_message_t &msg)
{
    if (msg.sysid != mavlink_system.sysid) {
        return false;
    }
    return onboard_computer_component(msg.compid) ||
           msg.compid == MAV_COMP_ID_CAMERA ||
           msg.compid == MAV_COMP_ID_GIMBAL;
}

/*
  Vortex: the companion computer controls the vehicle only through
  setpoints and guided commands on DDS (owner decisions S-64, S-104). It
  must never become RC input: that would hide the RC-loss failsafe and
  replace the pilot's sticks. A message is refused as RC input if it comes
  from an onboard-computer component id (191 to 194) on any link, or if
  it arrives on a restricted link, with any system id. The class of the
  link is used, not the class of the source: a maintenance window does
  not make a restricted link RC input.
 */
bool GCS_MAVLINK::is_companion_rc_input(const mavlink_message_t &msg) const
{
    if (link_class() != SourceClass::UNRESTRICTED) {
        return true;
    }
    return onboard_computer_component(msg.compid);
}

// the mission type of a mission protocol message is MISSION or FENCE
static bool mission_or_fence_type(uint8_t mission_type)
{
    return mission_type == MAV_MISSION_TYPE_MISSION || mission_type == MAV_MISSION_TYPE_FENCE;
}

/*
  Vortex F-18 (S-79, S-89): the allow list of messages for each class.
  Each message id that is not in the list of its class is refused. The
  commands in COMMAND_LONG and COMMAND_INT have their own list
  (restricted_command_gate). No class has a setpoint message, a mode
  message, a mission upload message or a file transfer to the vehicle.
 */
GCS_MAVLINK::GateResult GCS_MAVLINK::restricted_message_gate(SourceClass source, const mavlink_message_t &msg)
{
    if (source == SourceClass::UNRESTRICTED) {
        return GateResult::ALLOW;
    }

    if (source == SourceClass::PAYLOAD) {
        switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT:
        case MAVLINK_MSG_ID_COMMAND_ACK:
        case MAVLINK_MSG_ID_STATUSTEXT:
            return GateResult::ALLOW;
        case MAVLINK_MSG_ID_NAMED_VALUE_INT:
        case MAVLINK_MSG_ID_PARAM_VALUE:
        case MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL:
        case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
            // what a payload board sends to the station and the companion
            return GateResult::FORWARD_ONLY;
        case MAVLINK_MSG_ID_COMMAND_LONG:
            // A payload board can ask for its streams with
            // MAV_CMD_SET_MESSAGE_INTERVAL at an interval (the fitted
            // lights board does). The vehicle does not obey the request:
            // the stream rates of a payload port come from the MAVn_
            // parameters. The request is not a fault of the board, so it
            // is dropped with no refusal count and no refusal text. The
            // forward rules do not forward a command of a payload board
            if (mavlink_msg_command_long_get_command(&msg) == MAV_CMD_SET_MESSAGE_INTERVAL) {
                return GateResult::FORWARD_ONLY;
            }
            break;
        default:
            break;
        }
        return GateResult::REFUSE_SILENT;
    }

    if (source == SourceClass::ADSB) {
        switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT:
        case MAVLINK_MSG_ID_ADSB_VEHICLE:
        case MAVLINK_MSG_ID_UAVIONIX_ADSB_TRANSCEIVER_HEALTH_REPORT:
            return GateResult::ALLOW;
        default:
            break;
        }
        return GateResult::REFUSE_SILENT;
    }

    if (source != SourceClass::COMPANION && source != SourceClass::UNSIGNED) {
        // a class with no list
        return GateResult::REFUSE_SILENT;
    }

    // the part that a companion source and an unsigned link share
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
    case MAVLINK_MSG_ID_MISSION_ACK:
    case MAVLINK_MSG_ID_COMMAND_LONG:
    case MAVLINK_MSG_ID_COMMAND_INT:
        return GateResult::ALLOW;

    case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: {
        // download only, and only the mission and the fence
        mavlink_mission_request_list_t packet;
        mavlink_msg_mission_request_list_decode(&msg, &packet);
        return mission_or_fence_type(packet.mission_type) ? GateResult::ALLOW : GateResult::REFUSE_SILENT;
    }
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT: {
        mavlink_mission_request_int_t packet;
        mavlink_msg_mission_request_int_decode(&msg, &packet);
        return mission_or_fence_type(packet.mission_type) ? GateResult::ALLOW : GateResult::REFUSE_SILENT;
    }

    case MAVLINK_MSG_ID_PARAM_SET:
    case MAVLINK_MSG_ID_MISSION_COUNT:
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
    case MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST:
        // the sender gets the negative answer of the protocol
        return GateResult::REFUSE_ANSWER;

    default:
        break;
    }

    if (source == SourceClass::UNSIGNED) {
        switch (msg.msgid) {
        case MAVLINK_MSG_ID_RADIO:
        case MAVLINK_MSG_ID_RADIO_STATUS:
            // the flow control of a telemetry radio
            return GateResult::ALLOW;
        default:
            break;
        }
        return GateResult::REFUSE_SILENT;
    }

    // a companion source only
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_COMMAND_ACK:
    case MAVLINK_MSG_ID_STATUSTEXT:
    case MAVLINK_MSG_ID_CAMERA_INFORMATION:
    case MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION:
    case MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS:
        return GateResult::ALLOW;
    case MAVLINK_MSG_ID_GIMBAL_MANAGER_INFORMATION:
    case MAVLINK_MSG_ID_GIMBAL_MANAGER_STATUS:
#ifdef MAVLINK_MSG_ID_TUNNEL
    case MAVLINK_MSG_ID_TUNNEL:
#endif
        // not for the vehicle: the forward rules send them to the station
        return GateResult::FORWARD_ONLY;
    default:
        break;
    }
    return GateResult::REFUSE_SILENT;
}

/*
  Vortex F-18: the messages that the vehicle refuses from the companion's
  link also while the maintenance window is open (S-100, S-104): each
  setpoint, a mode change, RC input, a guided target in a mission item,
  and a change of the current mission item. S-111: also the raw access
  to a serial port and to a sensor bus, the log erase, and the OSD
  parameter setup (it writes parameters).
 */
bool GCS_MAVLINK::maintenance_refused_message(const mavlink_message_t &msg)
{
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_SERIAL_CONTROL:
    case MAVLINK_MSG_ID_DEVICE_OP_WRITE:
    case MAVLINK_MSG_ID_LOG_ERASE:
    case MAVLINK_MSG_ID_OSD_PARAM_CONFIG:
    case MAVLINK_MSG_ID_MISSION_SET_CURRENT:
    case MAVLINK_MSG_ID_SET_MODE:
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT:
    case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
    case MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE:
    case MAVLINK_MSG_ID_MANUAL_CONTROL:
#if AP_RC_CHANNEL_ENABLED && AP_RCPROTOCOL_MAVLINK_RADIO_ENABLED
    case MAVLINK_MSG_ID_RADIO_RC_CHANNELS:
#endif
        return true;
    case MAVLINK_MSG_ID_MISSION_ITEM: {
        // a "fly to" or "change altitude" request, not a mission upload
        const uint8_t current = mavlink_msg_mission_item_get_current(&msg);
        return current == 2 || current == 3;
    }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        const uint8_t current = mavlink_msg_mission_item_int_get_current(&msg);
        return current == 2 || current == 3;
    }
    default:
        return false;
    }
}

/*
  Vortex F-18: the commands that the vehicle refuses from the companion's
  link also while the maintenance window is open (S-100, S-104, S-111): arm
  and disarm, a mode change, each flight command, a motor or engine
  start, each switch function (a switch function can arm), the Copter
  motor compass calibration (it arms the motors), the reset of all
  parameters and the format of the storage. S-111: also each actuator
  command (servo, relay, actuator, winch, sprayer), the fence enable, the
  safety switch, the RC receiver bind, the script control, a message to
  the scripts and the bootloader flash. The gripper keeps the S-101
  rule. The window gives the companion no way to change the boundary or
  an actuator.
 */
bool GCS_MAVLINK::maintenance_refused_command(const mavlink_command_int_t &packet)
{
    switch (packet.command) {
    case MAV_CMD_PREFLIGHT_CALIBRATION:
        // param6 (y) 1 is the Copter motor compass calibration
        // (compassmot.cpp). The other calibrations stay open
        return packet.y == 1;
    case MAV_CMD_PREFLIGHT_STORAGE:
    case MAV_CMD_STORAGE_FORMAT:
    case MAV_CMD_DO_SET_SERVO:
    case MAV_CMD_DO_REPEAT_SERVO:
    case MAV_CMD_DO_SET_RELAY:
    case MAV_CMD_DO_REPEAT_RELAY:
    case MAV_CMD_DO_SET_ACTUATOR:
    case MAV_CMD_DO_WINCH:
    case MAV_CMD_DO_SPRAYER:
    case MAV_CMD_DO_FENCE_ENABLE:
    case MAV_CMD_DO_SET_SAFETY_SWITCH_STATE:
    case MAV_CMD_START_RX_PAIR:
    case MAV_CMD_SCRIPTING:
    case MAV_CMD_DO_SEND_SCRIPT_MESSAGE:
    case MAV_CMD_FLASH_BOOTLOADER:
    case MAV_CMD_COMPONENT_ARM_DISARM:
    case MAV_CMD_DO_SET_MODE:
    case MAV_CMD_NAV_TAKEOFF:
    case MAV_CMD_NAV_VTOL_TAKEOFF:
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
    case MAV_CMD_NAV_LOITER_UNLIM:
    case MAV_CMD_NAV_SET_YAW_SPEED:
    case MAV_CMD_DO_REPOSITION:
    case MAV_CMD_DO_PAUSE_CONTINUE:
    case MAV_CMD_CONDITION_YAW:
    case MAV_CMD_DO_CHANGE_SPEED:
    case MAV_CMD_DO_CHANGE_ALTITUDE:
    case MAV_CMD_GUIDED_CHANGE_SPEED:
    case MAV_CMD_GUIDED_CHANGE_ALTITUDE:
    case MAV_CMD_GUIDED_CHANGE_HEADING:
    case MAV_CMD_DO_SET_REVERSE:
    case MAV_CMD_DO_GO_AROUND:
    case MAV_CMD_DO_VTOL_TRANSITION:
    case MAV_CMD_DO_LAND_START:
    case MAV_CMD_DO_RETURN_PATH_START:
    case MAV_CMD_MISSION_START:
    case MAV_CMD_DO_SET_MISSION_CURRENT:
    case MAV_CMD_DO_JUMP_TAG:
    case MAV_CMD_DO_FOLLOW:
    case MAV_CMD_DO_ENGINE_CONTROL:
    case MAV_CMD_DO_MOTOR_TEST:
    case MAV_CMD_DO_AUX_FUNCTION:
    case MAV_CMD_DO_FLIGHTTERMINATION:
    case MAV_CMD_DO_PARACHUTE:
    case MAV_CMD_SOLO_BTN_FLY_CLICK:
    case MAV_CMD_SOLO_BTN_FLY_HOLD:
    case MAV_CMD_SOLO_BTN_PAUSE_CLICK:
        return true;
    default:
        return false;
    }
}

/*
  Vortex F-18 (owner ruling S-111): the boundary parameters. The
  companion's link never writes one, also while the maintenance window
  is open. They set the links, the signing, the scripts, the arming
  checks, the failsafes, the fence, the companion control, the flight
  mode switch and the log. Maintenance does not need them: the station
  and USB write them.

  This is the one table of these names. Each entry is the start of a
  name. An entry that is a full name (FORMAT_VERSION, for example) gives
  only that name, because no other name starts with it. Three rules that
  a start of a name cannot give are in maintenance_boundary_parameter():
  the battery names, RCn_OPTION and SERVOn_FUNCTION.
 */
static const char *const maintenance_boundary_prefixes[] = {
    "MAV",              // the MAVLink links, the ports, the system ids
    "SERIAL",           // the serial port protocols and options
    "NET_",             // the network ports
    "SCR_",             // the scripts
    "ARMING_",          // the arming checks
    "BRD_",             // the board, the safety switch
    "FS_",              // the failsafes
    "FENCE_",           // the fence
    "DDS_",             // the companion control over DDS
    "SYSID_",           // the system ids
    "LOG_",             // the log of each flight
    "FLTMODE",          // the flight mode switch (Copter, Plane)
    "MODE",             // the flight mode switch (Rover: MODE_CH, MODE1 to MODE6)
    "ESC_CALIBRATION",  // the ESC calibration at the next boot
    "FORMAT_VERSION",   // a change erases all parameters at the next boot
    "RC_OPTIONS",       // the RC options
    "RCMAP_",           // the RC input channels of roll, pitch, throttle and yaw
    "THR_FAILSAFE",     // the throttle failsafe (Plane)
    "THR_FS_VALUE",     // the throttle failsafe value (Plane)
    "Q_TRANS_FAIL",     // the transition failure time and action (QuadPlane)
    "Q_TKOFF_FAIL",     // the takeoff failure detection (QuadPlane)
};

bool GCS_MAVLINK::maintenance_boundary_parameter(const char *name)
{
    for (const char *prefix : maintenance_boundary_prefixes) {
        if (strncmp(name, prefix, strlen(prefix)) == 0) {
            return true;
        }
    }
    // BATT, BATT2 to BATT9, BATTA to BATTG: only the failsafe names
    // (BATT*_FS_*), the arming names (BATT*_ARM_*) and the failsafe
    // limits (BATT*_LOW_*, BATT*_CRT_*)
    if (strncmp(name, "BATT", 4) == 0) {
        const char *rest = &name[4];
        if (*rest != '_' && *rest != '\0') {
            // the instance character
            rest++;
        }
        if (strncmp(rest, "_FS_", 4) == 0 || strncmp(rest, "_ARM_", 5) == 0 ||
            strncmp(rest, "_LOW_", 5) == 0 || strncmp(rest, "_CRT_", 5) == 0) {
            return true;
        }
    }
    // SERVOn_FUNCTION: a function can make an output a motor
    if (strncmp(name, "SERVO", 5) == 0 && isdigit((unsigned char)name[5])) {
        const char *rest = &name[5];
        while (isdigit((unsigned char)*rest)) {
            rest++;
        }
        if (strcmp(rest, "_FUNCTION") == 0) {
            return true;
        }
    }
    // RCn_OPTION: an auxiliary function can arm the vehicle
    if (name[0] == 'R' && name[1] == 'C' && isdigit((unsigned char)name[2])) {
        const char *rest = &name[2];
        while (isdigit((unsigned char)*rest)) {
            rest++;
        }
        if (strcmp(rest, "_OPTION") == 0) {
            return true;
        }
    }
    return false;
}

/*
  Vortex F-18 (owner ruling S-111): true if an FTP request with opcode
  changes no file. On the companion's link, while the maintenance window
  is open, the vehicle accepts only these: list, open for read, read,
  burst read, terminate a session and reset the sessions. Each other
  opcode (write, create, remove, rename, truncate, make a directory, CRC)
  gets a NAK with "file protected".
 */
bool GCS_MAVLINK::ftp_read_only_opcode(uint8_t opcode)
{
    switch (opcode) {
    case MAV_FTP_OPCODE_TERMINATESESSION:
    case MAV_FTP_OPCODE_RESETSESSION:
    case MAV_FTP_OPCODE_LISTDIRECTORY:
    case MAV_FTP_OPCODE_OPENFILERO:
    case MAV_FTP_OPCODE_READFILE:
    case MAV_FTP_OPCODE_BURSTREADFILE:
        return true;
    default:
        return false;
    }
}

/*
  Vortex F-18 (S-88, S-101, S-104): the allow list of commands, for
  COMMAND_LONG and COMMAND_INT. Returns true if the gate gave the result:
  the command is refused, or it is the maintenance window command.
  Returns false if the upstream handler must run.

  A companion source can set a message interval, request a message and
  command the gripper. A source on an unsigned link can set a message
  interval and request a message. No flight command is on a list.
 */
bool GCS_MAVLINK::restricted_command_gate(const mavlink_command_int_t &packet, const mavlink_message_t &msg, MAV_RESULT &result)
{
    if (packet.command == VORTEX_MAV_CMD_MAINTENANCE_WINDOW) {
        result = handle_command_maintenance_window(packet, msg);
        return true;
    }

    const SourceClass source = source_class(msg);
    // true for the companion's link, also while the maintenance window
    // is open
    const bool companion_link = link_class() == SourceClass::COMPANION;

    bool allowed = false;
    switch (source) {
    case SourceClass::UNRESTRICTED:
        allowed = !(companion_link && maintenance_refused_command(packet));
        break;
    case SourceClass::COMPANION:
        allowed = packet.command == MAV_CMD_SET_MESSAGE_INTERVAL ||
                  packet.command == MAV_CMD_REQUEST_MESSAGE ||
                  packet.command == MAV_CMD_DO_GRIPPER;
        break;
    case SourceClass::UNSIGNED:
        allowed = packet.command == MAV_CMD_SET_MESSAGE_INTERVAL ||
                  packet.command == MAV_CMD_REQUEST_MESSAGE;
        break;
    case SourceClass::PAYLOAD:
    case SourceClass::ADSB:
        break;
    }
    if (!allowed) {
        restricted_refusal(msg, false);
        result = MAV_RESULT_DENIED;
        return true;
    }

#if GCS_EXTERNAL_CONTROL_OVERRIDE_ENABLED
    // S-101: the companion does not command the gripper while it is
    // locked out (the RC cut-off is on, or a latch is set). The pilot's
    // RC switch and the station can always release
    if (packet.command == MAV_CMD_DO_GRIPPER && (companion_link || source == SourceClass::COMPANION)) {
        const AP_ExternalControl *external_control = AP::externalcontrol();
        if (external_control != nullptr && external_control->companion_locked_out()) {
            restricted_refusal(msg, false);
            result = MAV_RESULT_TEMPORARILY_REJECTED;
            return true;
        }
    }
#endif

    return false;
}

/*
  Vortex F-18 (S-100): the command of the maintenance window.
  param1: 1 opens the window, 0 closes it.
  param2: the time limit in seconds, from 60 to 1800. 0 gives 600.

  Only an unrestricted source on an unrestricted link can open or close
  the window, and only if that link checks signatures or is channel 0
  (USB). A message that the companion's link sends while the window is
  open is thus not sufficient: the companion cannot make the window
  longer.
 */
MAV_RESULT GCS_MAVLINK::handle_command_maintenance_window(const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    bool permitted = link_class() == SourceClass::UNRESTRICTED &&
                     source_class(msg) == SourceClass::UNRESTRICTED;
    if (permitted && chan != MAVLINK_COMM_0) {
#if AP_MAVLINK_SIGNING_ENABLED
        // on a link where signing is on, the parser dropped each
        // unsigned command before this point
        permitted = signing_enabled();
#else
        permitted = false;
#endif
    }
    if (!permitted) {
        restricted_refusal(msg, false);
        return MAV_RESULT_DENIED;
    }
    if (isnan(packet.param1) || isnan(packet.param2)) {
        return MAV_RESULT_DENIED;
    }
    if (is_zero(packet.param1)) {
        gcs().maintenance_window_close(GCS::MaintenanceClose::COMMAND);
        return MAV_RESULT_ACCEPTED;
    }
    if (!is_equal(packet.param1, 1.0f)) {
        return MAV_RESULT_DENIED;
    }
    if (hal.util->get_soft_armed()) {
        return MAV_RESULT_TEMPORARILY_REJECTED;
    }
    uint16_t limit_s = VORTEX_MAINTENANCE_LIMIT_DEFAULT_S;
    if (!is_zero(packet.param2)) {
        limit_s = uint16_t(constrain_float(packet.param2, VORTEX_MAINTENANCE_LIMIT_MIN_S, VORTEX_MAINTENANCE_LIMIT_MAX_S));
    }
    gcs().maintenance_window_open(limit_s);
    return MAV_RESULT_ACCEPTED;
}

bool GCS::maintenance_window_active() const
{
    // F-18: an arm since the open command ends the window, also if the
    // vehicle is disarmed again before maintenance_window_update() runs
    if (!maintenance_window.open || maintenance_window.armed_seen || hal.util->get_soft_armed()) {
        return false;
    }
    return AP_HAL::millis() - maintenance_window.start_ms < maintenance_window.limit_ms;
}

void GCS::maintenance_window_open(uint16_t limit_s)
{
    const uint32_t now_ms = AP_HAL::millis();
    maintenance_window.armed_seen = false;
    maintenance_window.open = true;
    maintenance_window.start_ms = now_ms;
    maintenance_window.limit_ms = uint32_t(limit_s) * 1000U;
    maintenance_window.text_ms = now_ms;
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Maintenance window open, %u s", unsigned(limit_s));
    maintenance_window_log(true, limit_s, 0);
}

void GCS::maintenance_window_close(MaintenanceClose reason)
{
    if (!maintenance_window.open) {
        return;
    }
    maintenance_window.open = false;
    const char *text = "command";
    switch (reason) {
    case MaintenanceClose::COMMAND:
        break;
    case MaintenanceClose::TIME_LIMIT:
        text = "time limit";
        break;
    case MaintenanceClose::ARMED:
        text = "armed";
        break;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Maintenance window closed: %s", text);
    maintenance_window_log(false, 0, uint8_t(reason));
}

/*
  close the window at an arm (from each arm method: AP_Arming::arm()
  sets armed_seen) and at the time limit. Repeat the status text while
  the window is open.
 */
void GCS::maintenance_window_update()
{
    if (!maintenance_window.open) {
        return;
    }
    if (maintenance_window.armed_seen || hal.util->get_soft_armed()) {
        maintenance_window_close(MaintenanceClose::ARMED);
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    const uint32_t open_ms = now_ms - maintenance_window.start_ms;
    if (open_ms >= maintenance_window.limit_ms) {
        maintenance_window_close(MaintenanceClose::TIME_LIMIT);
        return;
    }
    if (now_ms - maintenance_window.text_ms >= VORTEX_MAINTENANCE_TEXT_MS) {
        maintenance_window.text_ms = now_ms;
        const uint32_t left_s = (maintenance_window.limit_ms - open_ms + 999U) / 1000U;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Maintenance window open, %u s left", unsigned(left_s));
    }
}

void GCS::maintenance_window_log(bool open, uint16_t limit_s, uint8_t reason) const
{
#if HAL_LOGGING_ENABLED
    if (AP_Logger::get_singleton() == nullptr) {
        return;
    }
// @LoggerMessage: VXMW
// @Description: Vortex maintenance window of the companion link
// @Field: TimeUS: Time since system startup
// @Field: Open: 1 when the window opens, 0 when it closes
// @Field: Lim: Time limit of the window
// @Field: Why: Cause of the close: 1 the close command, 2 the time limit, 3 an arm
    AP::logger().Write(
        "VXMW",
        "TimeUS,Open,Lim,Why",
        "s-s-",
        "F-0-",
        "QBHB",
        AP_HAL::micros64(),
        uint8_t(open),
        limit_s,
        reason
        );
#else
    (void)open;
    (void)limit_s;
    (void)reason;
#endif
}

/*
  Vortex F-18: a message from a restricted source that passed the forward
  rules. Run the gate, then do its result. A script gets the message only
  if the gate allows it, and never a command.
 */
void GCS_MAVLINK::handle_restricted(SourceClass source, const mavlink_status_t &status, const mavlink_message_t &msg)
{
    switch (restricted_message_gate(source, msg)) {
    case GateResult::ALLOW:
        break;
    case GateResult::FORWARD_ONLY:
        return;
    case GateResult::REFUSE_SILENT:
        restricted_refusal(msg, false);
        return;
    case GateResult::REFUSE_ANSWER:
        restricted_refusal(msg, true);
        return;
    }

#if AP_SCRIPTING_ENABLED
    if (msg.msgid != MAVLINK_MSG_ID_COMMAND_LONG && msg.msgid != MAVLINK_MSG_ID_COMMAND_INT) {
        AP_Scripting *scripting = AP_Scripting::get_singleton();
        if (scripting != nullptr) {
            scripting->handle_message(msg, chan);
        }
    }
#endif

    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        // the route and the link state are already done. The heartbeat
        // of a restricted source is never the heartbeat of the station:
        // it gives no credit to the station failsafe
        return;
    }
    if (!accept_packet(status, msg)) {
        return;
    }
    handle_message(msg);
}

/*
  Vortex F-18: count a refusal for the refusal text. If answer is true,
  send the negative answer of the protocol, so that the sender does not
  wait: PARAM_SET gets the permission error and the value that did not
  change, and a mission upload or clear gets MISSION_ACK with the result
  "denied".
 */
void GCS_MAVLINK::restricted_refusal(const mavlink_message_t &msg, bool answer)
{
    if (restricted_refused_count < UINT16_MAX) {
        restricted_refused_count++;
    }
    if (!answer) {
        return;
    }
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_PARAM_SET:
        // handle_param_set() refuses each write of a restricted source
        handle_param_set(msg);
        break;
    case MAVLINK_MSG_ID_MISSION_COUNT: {
        mavlink_mission_count_t packet;
        mavlink_msg_mission_count_decode(&msg, &packet);
        send_mission_ack(msg, (MAV_MISSION_TYPE)packet.mission_type, MAV_MISSION_DENIED);
        break;
    }
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL: {
        mavlink_mission_clear_all_t packet;
        mavlink_msg_mission_clear_all_decode(&msg, &packet);
        send_mission_ack(msg, (MAV_MISSION_TYPE)packet.mission_type, MAV_MISSION_DENIED);
        break;
    }
    case MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST: {
        mavlink_mission_write_partial_list_t packet;
        mavlink_msg_mission_write_partial_list_decode(&msg, &packet);
        send_mission_ack(msg, (MAV_MISSION_TYPE)packet.mission_type, MAV_MISSION_DENIED);
        break;
    }
    default:
        break;
    }
}

/*
  Vortex F-18: tell the operator about the refusals, with one text for
  each link at most each 5 s. The text gives the number of refusals since
  the last text. It does not name the messages.
 */
void GCS_MAVLINK::restricted_refusal_text()
{
    if (restricted_refused_count == 0) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (restricted_refused_text_ms != 0 && now_ms - restricted_refused_text_ms < VORTEX_REFUSAL_TEXT_MS) {
        return;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "MAV%u: restricted source, %u refused",
                  unsigned(chan) + 1, unsigned(restricted_refused_count));
    restricted_refused_count = 0;
    // 0 is the value for "no text sent"
    restricted_refused_text_ms = (now_ms == 0) ? 1 : now_ms;
}

#if AP_MAVLINK_SIGNING_ENABLED
/*
  The signing key may be set up or changed over USB (channel 0), or by a
  message the parser has checked against the key: on a channel where
  signing is on, an unsigned SETUP_SIGNING never reaches its handler. The
  first key may come over any link that is not restricted. A restricted
  link or source cannot change the key, also while the maintenance
  window is open: such a link does not check signatures, so a message
  marked signed proves nothing there.
 */
bool GCS_MAVLINK::signing_setup_allowed(const mavlink_message_t &msg) const
{
    if (link_class() != SourceClass::UNRESTRICTED || source_class(msg) != SourceClass::UNRESTRICTED) {
        return false;
    }
    if (chan == MAVLINK_COMM_0) {
        return true;
    }
    return signing_enabled() || !signing_key_provisioned();
}
#endif  // AP_MAVLINK_SIGNING_ENABLED

/*
  Vortex (F-13): companion events. The companion's link (and only that
  link) gets two NAMED_VALUE_INT messages, so the companion knows the
  fence state and a crash without parsing STATUSTEXT:

  - VX_FENCE: bits 0-7 are the enabled fences (AC_Fence::get_enabled_fences),
    bits 8-15 the fences present (AC_Fence::present), in the AC_FENCE_TYPE_*
    bits; 0 when the vehicle has no fence. Sent at 1 Hz always, and at
    once when the value changes, with at least 100 ms between two sends.
  - VX_CRASH: (cause << 24) | count, see GCS::VortexCrashCause. The count
    is 0 at boot and goes up by one at each event, so the first event has
    count 1. time_boot_ms is the time of the event. Each event is sent
    three times at 1 Hz, then again every 10 s until the next boot, each
    time with the same value and time_boot_ms. A newer event replaces an
    older one.

  Names are NUL-filled to the 10 bytes of the field.
 */
void GCS::vortex_crash_event(VortexCrashCause cause)
{
    WITH_SEMAPHORE(vortex_crash_sem);
    vortex_crash_count++;
    vortex_crash_ms = AP_HAL::millis();
    vortex_crash_cause = uint8_t(cause);
}

bool GCS::vortex_crash_last(uint32_t &count, uint8_t &cause, uint32_t &time_boot_ms)
{
    WITH_SEMAPHORE(vortex_crash_sem);
    if (vortex_crash_count == 0) {
        return false;
    }
    count = vortex_crash_count;
    cause = vortex_crash_cause;
    time_boot_ms = vortex_crash_ms;
    return true;
}

void GCS_MAVLINK::send_vortex_named_int(const char *name, uint32_t time_boot_ms, int32_t value)
{
    char nul_filled_name[MAVLINK_MSG_NAMED_VALUE_INT_FIELD_NAME_LEN+1] {};
    strncpy(nul_filled_name, name, MAVLINK_MSG_NAMED_VALUE_INT_FIELD_NAME_LEN);
    mavlink_msg_named_value_int_send(chan, time_boot_ms, nul_filled_name, value);
}

void GCS_MAVLINK::send_vortex_companion_events()
{
    if (!is_companion_link()) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();

    int32_t fence_value = 0;
#if AP_FENCE_ENABLED
    const AC_Fence *fence = AP::fence();
    if (fence != nullptr) {
        fence_value = int32_t(fence->get_enabled_fences()) | (int32_t(fence->present()) << 8);
    }
#endif
    // 1 Hz always, and at once on a change, but not more often than once
    // in 100 ms, so that a burst of fence changes (an upload) cannot flood
    // the link (R-3). A change inside the 100 ms is sent when it ends
    const uint32_t fence_since_ms = now_ms - vortex_events.fence_last_ms;
    const bool fence_changed = fence_value != vortex_events.fence_last_value;
    if (((fence_changed && fence_since_ms >= 100) || fence_since_ms >= 1000) &&
        HAVE_PAYLOAD_SPACE(chan, NAMED_VALUE_INT)) {
        send_vortex_named_int("VX_FENCE", now_ms, fence_value);
        vortex_events.fence_last_value = fence_value;
        vortex_events.fence_last_ms = now_ms;
    }

    uint32_t count = 0;
    uint8_t cause = 0;
    uint32_t event_ms = 0;
    if (!gcs().vortex_crash_last(count, cause, event_ms)) {
        return;
    }
    if (count != vortex_events.crash_count) {
        // a new event: send it now, then twice more at 1 Hz
        vortex_events.crash_count = count;
        vortex_events.crash_sends_left = 3;
        vortex_events.crash_last_ms = now_ms - 1000;
    }
    // after the three 1 Hz sends, the last event is sent again every 10 s
    // until the next boot (owner ruling R-5): a companion that was down or
    // restarted during the first sends still learns of the crash. Each send
    // has the same value and the same time_boot_ms
    const uint32_t crash_interval_ms = vortex_events.crash_sends_left > 0 ? 1000 : 10000;
    if (now_ms - vortex_events.crash_last_ms >= crash_interval_ms &&
        HAVE_PAYLOAD_SPACE(chan, NAMED_VALUE_INT)) {
        const int32_t value = int32_t((uint32_t(cause & 0x7F) << 24) | (count & 0xFFFFFF));
        send_vortex_named_int("VX_CRASH", event_ms, value);
        if (vortex_events.crash_sends_left > 0) {
            vortex_events.crash_sends_left--;
        }
        vortex_events.crash_last_ms = now_ms;
    }
}

#endif  // HAL_GCS_ENABLED
