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
  Vortex F-18 (owner rulings S-79, S-101, S-104, S-121 to S-129): the
  rules for the MAVLink sources that are not the station.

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

  The companion is trusted like a station (S-121), with a short list of
  refusals: the operator-only parameters and the fence, the link and
  signing setup, RC input, the flight setpoints and flight commands (the
  companion flies through DDS only, S-104), the arm and a forced disarm
  (S-125), and the modes that the mode rule refuses (S-124). Each other
  message and command is processed as from the station.

  The payload, ADS-B and unsigned classes each have an allow list. The
  vehicle refuses each message and each command that is not on it.

  The forward rules for a restricted source are in MAVLink_routing.cpp.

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

// the companion control over DDS: the RC cut-off and the mode rule
#ifndef GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
#define GCS_COMPANION_EXTERNAL_CONTROL_ENABLED (AP_EXTERNAL_CONTROL_ENABLED && !defined(HAL_BUILD_AP_PERIPH))
#endif
#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
#include <AP_ExternalControl/AP_ExternalControl.h>
#endif

extern const AP_HAL::HAL& hal;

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
  the class, for each component id. On the companion's link also. Only on
  an unrestricted link, channel 0 included, an onboard-computer component
  id makes the source a companion source.
 */
GCS_MAVLINK::SourceClass GCS_MAVLINK::source_class(const mavlink_message_t &msg) const
{
    const SourceClass link = link_class();
    switch (link) {
    case SourceClass::PAYLOAD:
    case SourceClass::ADSB:
    case SourceClass::UNSIGNED:
    case SourceClass::COMPANION:
        // F-18: the class of the link, for each component id
        return link;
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
  it arrives on a restricted link, with any system id. The companion is
  trusted for other things (S-121), but it is never RC input.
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
  Vortex F-18 (S-124): the mode rule of the companion, for the two links.
  safety_mode is true for a safety mode of the vehicle (land, return,
  hold). The rule is AP_ExternalControl::companion_mode_class_allowed():
  the RC cut-off refuses each mode, on the ground each mode is permitted,
  in flight only a safety mode. A vehicle with no companion control over
  DDS has no cut-off and no list of safety modes: each mode on the ground,
  no mode in flight.
 */
static bool companion_mode_class_permitted(bool safety_mode)
{
#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
    const AP_ExternalControl *external_control = AP::externalcontrol();
    if (external_control != nullptr) {
        return external_control->companion_mode_class_allowed(safety_mode);
    }
#endif
    return !hal.util->get_soft_armed();
}

// the same rule for a mode number of the vehicle
static bool companion_mode_permitted(uint32_t mode)
{
#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
    const AP_ExternalControl *external_control = AP::externalcontrol();
    if (external_control != nullptr) {
        return mode <= UINT8_MAX && external_control->companion_mode_allowed(uint8_t(mode));
    }
#endif
    return !hal.util->get_soft_armed();
}

/*
  Vortex F-18 (S-121, S-124): the messages that a companion source sends.
  The companion is trusted like a station. These stay refused:
  - RC input (S-64, S-104)
  - a flight setpoint and a guided target: the companion flies through
    DDS only (S-104)
  - the fence: an upload, a clear and an old fence point (D-97)
  - the signing key
  - a mode that the mode rule refuses (S-124)
 */
GCS_MAVLINK::GateResult GCS_MAVLINK::companion_message_gate(const mavlink_message_t &msg)
{
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE:
    case MAVLINK_MSG_ID_MANUAL_CONTROL:
#if AP_RC_CHANNEL_ENABLED && AP_RCPROTOCOL_MAVLINK_RADIO_ENABLED
    case MAVLINK_MSG_ID_RADIO_RC_CHANNELS:
#endif
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
    case MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT:
    case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
    case MAVLINK_MSG_ID_FENCE_POINT:
    case MAVLINK_MSG_ID_SETUP_SIGNING:
        return GateResult::REFUSE_SILENT;

    case MAVLINK_MSG_ID_MISSION_ITEM: {
        // "current" 2 and 3 are guided targets, not mission items
        mavlink_mission_item_t packet;
        mavlink_msg_mission_item_decode(&msg, &packet);
        if (packet.current == 2 || packet.current == 3 || packet.mission_type == MAV_MISSION_TYPE_FENCE) {
            return GateResult::REFUSE_SILENT;
        }
        return GateResult::ALLOW;
    }
    case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
        mavlink_mission_item_int_t packet;
        mavlink_msg_mission_item_int_decode(&msg, &packet);
        if (packet.current == 2 || packet.current == 3 || packet.mission_type == MAV_MISSION_TYPE_FENCE) {
            return GateResult::REFUSE_SILENT;
        }
        return GateResult::ALLOW;
    }

    case MAVLINK_MSG_ID_MISSION_COUNT: {
        // the mission and the rally points: like a station (S-127)
        mavlink_mission_count_t packet;
        mavlink_msg_mission_count_decode(&msg, &packet);
        return packet.mission_type == MAV_MISSION_TYPE_FENCE ? GateResult::REFUSE_ANSWER : GateResult::ALLOW;
    }
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL: {
        mavlink_mission_clear_all_t packet;
        mavlink_msg_mission_clear_all_decode(&msg, &packet);
        return packet.mission_type == MAV_MISSION_TYPE_FENCE ? GateResult::REFUSE_ANSWER : GateResult::ALLOW;
    }
    case MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST: {
        mavlink_mission_write_partial_list_t packet;
        mavlink_msg_mission_write_partial_list_decode(&msg, &packet);
        return packet.mission_type == MAV_MISSION_TYPE_FENCE ? GateResult::REFUSE_ANSWER : GateResult::ALLOW;
    }

    case MAVLINK_MSG_ID_SET_MODE: {
        mavlink_set_mode_t packet;
        mavlink_msg_set_mode_decode(&msg, &packet);
        // only a mode of the vehicle. The safety switch flag is not a mode
        if ((packet.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) == 0 ||
            !companion_mode_permitted(packet.custom_mode)) {
            return GateResult::REFUSE_SILENT;
        }
        return GateResult::ALLOW;
    }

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
    return GateResult::ALLOW;
}

/*
  Vortex F-18 (S-79): the allow list of messages of each restricted
  class but the companion. Each message id that is not in the list of its
  class is refused. The commands in COMMAND_LONG and COMMAND_INT have
  their own list (restricted_command_gate).
 */
GCS_MAVLINK::GateResult GCS_MAVLINK::restricted_message_gate(SourceClass source, const mavlink_message_t &msg)
{
    switch (source) {
    case SourceClass::UNRESTRICTED:
        return GateResult::ALLOW;
    case SourceClass::COMPANION:
        return companion_message_gate(msg);
    case SourceClass::PAYLOAD:
    case SourceClass::ADSB:
    case SourceClass::UNSIGNED:
        break;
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

    // an unsigned link
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
    case MAVLINK_MSG_ID_MISSION_ACK:
    case MAVLINK_MSG_ID_COMMAND_LONG:
    case MAVLINK_MSG_ID_COMMAND_INT:
    case MAVLINK_MSG_ID_RADIO:
    case MAVLINK_MSG_ID_RADIO_STATUS:
        // RADIO and RADIO_STATUS: the flow control of a telemetry radio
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
    return GateResult::REFUSE_SILENT;
}

/*
  Vortex F-18, F-19 (owner rulings S-121, S-128, U-19): the operator-only
  parameters. The companion writes each other parameter, over MAVLink
  and over DDS. Only the station and USB write these. This is the one
  table of these names. Each entry is the start of a name. The rules
  that a start of a name cannot give are in companion_protected_parameter():
  MAVn_, SERIALn_ and BATT*_FS_.
 */
static const char *const companion_protected_prefixes[] = {
    "FENCE_",           // the fence (D-97)
    "FS_",              // the failsafes
    "THR_FS",           // the throttle failsafe value (Plane: THR_FS_VALUE)
    "THR_FAILSAFE",     // the throttle failsafe (Plane)
    "ARMING_",          // the arming checks
    "MAV_CC_PORT",      // the port of the companion's link
    "MAV_PAY_PORTS",    // the ports of the payload boards
    "MAV_ADSB_PORT",    // the port of the ADS-B receiver
    // Vortex F-19 (owner ruling U-19): the controls of the companion
    // control over DDS. These are full names
    "DDS_RC_CUT_CH",    // the RC cut-off channel of the pilot
    "DDS_HB_TIMEOUT",   // the heartbeat watchdog
    "DDS_SP_TIMEOUT",   // the setpoint watchdog
    "DDS_LOSS_ACT",     // the action when the companion is lost
    "DDS_ENABLE",       // DDS and the companion control over DDS
    "DDS_OPTIONS",      // an airframe with no RC by design, the odometry
    "DDS_ALT_MIN",      // the altitude floor of a position target
    "DDS_SERVO_MASK",   // the outputs that the companion can drive
    // Vortex F-19 (owner ruling S-121, the link setup): the DDS link and
    // the network (PPP) of the companion. A wrong value cuts the link
    // that an install and its rollback need
    "DDS_UDP_PORT",     // the DDS UDP port
    "DDS_IP",           // the DDS agent address (DDS_IP0 to DDS_IP3)
    "DDS_DOMAIN_ID",    // the DDS domain
    "DDS_TIMEOUT_MS",   // the DDS ping time limit
    "DDS_MAX_RETRY",    // the DDS ping retries
    "NET_",             // the network: addresses, PPP and the ports
    // owner ruling 2026-12-22 (CR-0003): the cloud arming lock
    "VDCA_",            // vortex_cloud_arm_auth.lua
};

// true if name starts with prefix, then one or more digits, then "_"
static bool prefix_digits_underscore(const char *name, const char *prefix)
{
    const size_t len = strlen(prefix);
    if (strncmp(name, prefix, len) != 0 || !isdigit((unsigned char)name[len])) {
        return false;
    }
    const char *rest = &name[len];
    while (isdigit((unsigned char)*rest)) {
        rest++;
    }
    return *rest == '_';
}

bool GCS_MAVLINK::companion_protected_parameter(const char *name_in)
{
    // AP_Param::find() ignores the case of the letters. This test also
    // does: it uses the name in capital letters
    char name[AP_MAX_NAME_SIZE+1] {};
    for (uint8_t i = 0; i < AP_MAX_NAME_SIZE && name_in[i] != '\0'; i++) {
        name[i] = toupper((unsigned char)name_in[i]);
    }
    for (const char *prefix : companion_protected_prefixes) {
        if (strncmp(name, prefix, strlen(prefix)) == 0) {
            return true;
        }
    }
    // MAVn_: the options, the signing exemption and the stream rates of
    // each MAVLink link (MAV1_ to MAV9_)
    if (prefix_digits_underscore(name, "MAV")) {
        return true;
    }
    // SERIALn_: the protocol, the speed and the options of each serial port
    if (prefix_digits_underscore(name, "SERIAL")) {
        return true;
    }
    // BATT_FS_, and BATT2_FS_ to BATT9_FS_, BATTA_FS_ to BATTG_FS_: the
    // battery failsafe of each battery monitor
    if (strncmp(name, "BATT", 4) == 0) {
        const char *rest = &name[4];
        if (*rest != '_' && *rest != '\0') {
            // the instance character
            rest++;
        }
        if (strncmp(rest, "_FS_", 4) == 0) {
            return true;
        }
    }
    return false;
}

/*
  Vortex F-18 (S-121, S-128): true for an FTP request that writes an
  operator-only item through a file: the parameters (the "@PARAM" files)
  or the fence ("@MISSION/fence.dat"). The companion's other file
  requests are accepted, the scripts included (S-129). data is the data
  of the request: one path, or two paths for a rename.
 */
static bool companion_protected_path(const char *path)
{
    if (path[0] == '/') {
        // the file system ignores one leading slash
        path++;
    }
    if (strncmp(path, "@PARAM", 6) == 0) {
        return true;
    }
    if (strncmp(path, "@MISSION", 8) == 0) {
        const char *rest = &path[8];
        if (*rest == '/') {
            rest++;
        }
        return strncmp(rest, "fence", 5) == 0;
    }
    return false;
}

bool GCS_MAVLINK::companion_protected_ftp(uint8_t opcode, const uint8_t *data, uint8_t size)
{
    switch (opcode) {
    case MAV_FTP_OPCODE_OPENFILEWO:
    case MAV_FTP_OPCODE_CREATEFILE:
    case MAV_FTP_OPCODE_TRUNCATEFILE:
    case MAV_FTP_OPCODE_REMOVEFILE:
    case MAV_FTP_OPCODE_RENAME:
    case MAV_FTP_OPCODE_CREATEDIRECTORY:
    case MAV_FTP_OPCODE_REMOVEDIRECTORY:
        break;
    default:
        // a read, a list, a write into an open file (its open was checked)
        return false;
    }
    // the data of an FTP request is at most 239 bytes
    char names[240] {};
    memcpy(names, data, MIN(size, sizeof(names) - 1));
    if (companion_protected_path(names)) {
        return true;
    }
    // the second path of a rename follows the first one and its zero
    const size_t first_len = strlen(names);
    if (opcode == MAV_FTP_OPCODE_RENAME && first_len + 1 < sizeof(names)) {
        return companion_protected_path(&names[first_len + 1]);
    }
    return false;
}

/*
  Vortex F-18 (S-104, S-121, S-123, S-124, S-125, S-128): the commands
  that a companion source cannot send. Returns true and sets result for
  a refused command. Each other command goes to the upstream handler, as
  from a station.
 */
bool GCS_MAVLINK::companion_command_refused(const mavlink_command_int_t &packet, MAV_RESULT &result)
{
    result = MAV_RESULT_DENIED;
    switch (packet.command) {
    case MAV_CMD_DO_FENCE_ENABLE:
        // the fence is operator-only (S-121, D-97)
        return true;

    case MAV_CMD_COMPONENT_ARM_DISARM:
        // S-125: only the pilot or the station arms. A disarm has the
        // upstream checks, and it is never a forced disarm
        if (is_zero(packet.param1)) {
            return is_equal(packet.param2, magic_force_arm_disarm_value);
        }
        return true;

    case MAV_CMD_DO_SET_MODE:
        // S-124: the mode rule. The safety switch flag is not a mode
        if (!isfinite(packet.param1) || !isfinite(packet.param2) ||
            packet.param1 < 0 || packet.param1 > UINT8_MAX ||
            packet.param2 < 0 || packet.param2 > UINT8_MAX) {
            return true;
        }
        if ((uint8_t(packet.param1) & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) == 0) {
            return true;
        }
        return !companion_mode_permitted(uint32_t(packet.param2));

    case MAV_CMD_MISSION_START:
    case MAV_CMD_DO_LAND_START:
    case MAV_CMD_DO_RETURN_PATH_START:
        // S-123: these select AUTO, which is not a safety mode
        return !companion_mode_class_permitted(false);

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
    case MAV_CMD_NAV_LAND:
    case MAV_CMD_NAV_VTOL_LAND:
        // these select a safety mode (S-124)
        return !companion_mode_class_permitted(true);

    case MAV_CMD_PREFLIGHT_CALIBRATION:
        // param6 (y) 1 is the Copter motor compass calibration
        // (compassmot.cpp): it runs the motors (S-125). The other
        // calibrations stay open
        return packet.y == 1;

    case MAV_CMD_PREFLIGHT_STORAGE:
        // S-128: a reset of the parameters writes the operator-only
        // parameters
        return true;

    case MAV_CMD_SCRIPTING:
        // owner ruling 2026-12-22 (CR-0003): a stop or a restart of the
        // scripts clears the cloud arming lock. A script that the companion
        // installs starts at the next boot
        return true;

    // S-104: flight commands and targets. The companion flies through DDS only
    case MAV_CMD_NAV_TAKEOFF:
    case MAV_CMD_NAV_VTOL_TAKEOFF:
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
    case MAV_CMD_DO_FOLLOW:
    case MAV_CMD_SOLO_BTN_FLY_CLICK:
    case MAV_CMD_SOLO_BTN_FLY_HOLD:
    case MAV_CMD_SOLO_BTN_PAUSE_CLICK:
    // S-125: a motor start, a switch function (it can arm), the safety
    // switch, and a forced stop of the motors
    case MAV_CMD_DO_MOTOR_TEST:
    case MAV_CMD_DO_ENGINE_CONTROL:
    case MAV_CMD_DO_AUX_FUNCTION:
    case MAV_CMD_DO_SET_SAFETY_SWITCH_STATE:
    case MAV_CMD_DO_FLIGHTTERMINATION:
    case MAV_CMD_DO_PARACHUTE:
        return true;

    default:
        break;
    }
    return false;
}

/*
  Vortex F-18 (S-88, S-101, S-121): the command gate, for COMMAND_LONG
  and COMMAND_INT. Returns true if the gate gave the result (the command
  is refused). Returns false if the upstream handler must run.

  A companion source has the short refusal list of
  companion_command_refused(). A source on an unsigned link can set a
  message interval and request a message.
 */
bool GCS_MAVLINK::restricted_command_gate(const mavlink_command_int_t &packet, const mavlink_message_t &msg, MAV_RESULT &result)
{
    const SourceClass source = source_class(msg);

    switch (source) {
    case SourceClass::UNRESTRICTED:
        return false;
    case SourceClass::COMPANION:
        if (companion_command_refused(packet, result)) {
            restricted_refusal(msg, false);
            return true;
        }
        break;
    case SourceClass::UNSIGNED:
        if (packet.command != MAV_CMD_SET_MESSAGE_INTERVAL && packet.command != MAV_CMD_REQUEST_MESSAGE) {
            restricted_refusal(msg, false);
            result = MAV_RESULT_DENIED;
            return true;
        }
        return false;
    case SourceClass::PAYLOAD:
    case SourceClass::ADSB:
        restricted_refusal(msg, false);
        result = MAV_RESULT_DENIED;
        return true;
    }

#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
    // S-101: the companion does not command the gripper while the RC
    // cut-off is on. The pilot's RC switch and the station can always
    // release
    if (packet.command == MAV_CMD_DO_GRIPPER) {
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
        // handle_param_set() refuses each write of an unsigned link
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
  link or source cannot change the key (S-121: the signing key is
  operator-only): such a link does not check signatures, so a message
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
