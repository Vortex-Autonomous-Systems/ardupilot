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
  Vortex F-18 (owner rulings S-79, S-101, S-104, S-122 to S-129, and R1
  to R5 of 2026-12-23): the rules for the MAVLink sources that are not
  the station.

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

  Each restricted class has tables of PERMITTED items. The vehicle refuses
  each item that has no row (R1; for the companion this replaces S-121).
  A new message, command, parameter or file of a new ArduPilot version is
  thus refused until somebody adds a row. The tables are in
  GCS_Companion_Tables.h. libraries/GCS_MAVLink/tests has their test.

  The companion has tables of messages, commands, mission items,
  parameters and files. It never arms (S-125), it is never RC input, and
  it flies through DDS only (S-104).

  The forward rules for a restricted source are in MAVLink_routing.cpp.

  Channel 0 (USB) is the recovery path for each component id that is
  not an onboard computer. The port parameters cannot make it a
  restricted link. Only bit 14 of its MAVn_OPTIONS (at boot) can.
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "GCS.h"
#include "GCS_Message_Time.h"
#include "GCS_Companion_Tables.h"
#include "MissionItemProtocol.h"

#include <string.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_RTC/AP_RTC.h>
#include <AP_DDS/AP_DDS_Stamp_Check.h>  // does not depend on DDS
#include <AC_PrecLand/AC_PrecLand_config.h>
#include <AC_PrecLand/AC_PrecLand_Message.h>
#include <AP_Proximity/AP_Proximity_config.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AC_Fence/AC_Fence_config.h>
#if AP_FENCE_ENABLED
#include <AC_Fence/AC_Fence.h>
#endif
#include <AP_Scripting/AP_Scripting_config.h>
#if AP_SCRIPTING_ENABLED
#include <AP_Scripting/AP_Scripting.h>
#endif
#include <AP_ExternalControl/AP_ExternalControl_config.h>
#include <AP_ExternalControl/AP_ExternalControl_UpdateLock.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <AP_Gripper/AP_Gripper.h>

// the companion control over DDS: the RC cut-off and the mode rule
#ifndef GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
#define GCS_COMPANION_EXTERNAL_CONTROL_ENABLED (AP_EXTERNAL_CONTROL_ENABLED && !defined(HAL_BUILD_AP_PERIPH))
#endif
#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
#include <AP_ExternalControl/AP_ExternalControl.h>
#include <AP_DDS/AP_DDS_config.h>
#endif

// the update lock (S-150): AP_DDS has its parameter DDS_UPD_LOCK
#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED && AP_DDS_ENABLED && AP_DDS_COMPANION_CONTROL_ENABLED
#define GCS_COMPANION_UPDATE_LOCK_ENABLED 1
#else
#define GCS_COMPANION_UPDATE_LOCK_ENABLED 0
#endif

// Vortex: a build that has no user of these messages refuses them, as a message
// with no row. Only Copter limits the use of the landing target
#define GCS_COMPANION_OBSTACLES_ENABLED (HAL_PROXIMITY_ENABLED)
#define GCS_COMPANION_LANDING_TARGET_ENABLED (AC_PRECLAND_ENABLED && ((HAL_PROGRAM_SIZE_LIMIT_KB > 1024) || APM_BUILD_COPTER_OR_HELI))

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

/*
  Vortex CR-0022: true if this channel is a signed link of the station. The
  link checks and makes signatures now, so the station knows that a value
  comes from this vehicle. Channel 0 (USB) accepts unsigned messages: it is
  not a link for the flight. A high latency link has no space for a value
  each second.
 */
bool GCS_MAVLINK::is_signed_station_link() const
{
#if HAL_HIGH_LATENCY2_ENABLED
    if (is_high_latency_link) {
        return false;
    }
#endif
#if AP_MAVLINK_SIGNING_ENABLED
    return chan != MAVLINK_COMM_0 &&
           link_class() == SourceClass::UNRESTRICTED &&
           signing_enabled();
#else
    return false;
#endif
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
    const GCS &g = gcs();
    return class_from_inputs(chan == MAVLINK_COMM_0,
                             class_inputs(chan == MAVLINK_COMM_0, port_index(), boot_options,
                                          g.companion_port(), g.adsb_port(), g.payload_ports()),
                             unsigned_seen);
}

// the inputs of the class of a link, as bits
#define VORTEX_LINK_MARK     (1U << 0)  // MAVn_OPTIONS has bit 14
#define VORTEX_LINK_UNSIGNED (1U << 1)  // MAVn_OPTIONS has bit 0
#define VORTEX_LINK_CC       (1U << 2)  // the port is MAV_CC_PORT
#define VORTEX_LINK_ADSB     (1U << 3)  // the port is MAV_ADSB_PORT
#define VORTEX_LINK_PAYLOAD  (1U << 4)  // the port is in MAV_PAY_PORTS

/*
  Vortex F-18: the class of a link from its inputs. The first test that is
  true gives the class. no_signature is true if the link checks no
  signature.
 */
GCS_MAVLINK::SourceClass GCS_MAVLINK::class_from_inputs(bool channel_0, uint8_t inputs, bool no_signature)
{
    if (channel_0) {
        // channel 0 (USB on a flight controller) is the recovery path.
        // A wrong port number must not take it away. Only the mark of
        // the operator (bit 14) makes it the companion's link
        return (inputs & VORTEX_LINK_MARK) != 0 ? SourceClass::COMPANION : SourceClass::UNRESTRICTED;
    }
    if ((inputs & VORTEX_LINK_PAYLOAD) != 0) {
        return SourceClass::PAYLOAD;
    }
    if ((inputs & VORTEX_LINK_ADSB) != 0) {
        return SourceClass::ADSB;
    }
    if ((inputs & (VORTEX_LINK_MARK | VORTEX_LINK_CC)) != 0) {
        return SourceClass::COMPANION;
    }
    if (no_signature || (inputs & VORTEX_LINK_UNSIGNED) != 0) {
        return SourceClass::UNSIGNED;
    }
    return SourceClass::UNRESTRICTED;
}

/*
  Vortex F-18: the inputs of the class of a link, as bits, for the port of
  the link (-1 for none) and the values opts (MAVn_OPTIONS), cc_port,
  adsb_port and pay_ports. Only bit 14 acts on channel 0.
 */
uint8_t GCS_MAVLINK::class_inputs(bool channel_0, int16_t port, uint16_t opts, int8_t cc_port, int8_t adsb_port, uint32_t pay_ports)
{
    uint8_t ret = 0;
    if ((opts & static_cast<uint16_t>(Option::COMPANION_LINK)) != 0) {
        ret |= VORTEX_LINK_MARK;
    }
    if (channel_0) {
        return ret;
    }
    if ((opts & static_cast<uint16_t>(Option::MAVLINK2_SIGNING_DISABLED)) != 0) {
        ret |= VORTEX_LINK_UNSIGNED;
    }
    if (cc_port >= 0 && port == cc_port) {
        ret |= VORTEX_LINK_CC;
    }
    if (adsb_port >= 0 && port == adsb_port) {
        ret |= VORTEX_LINK_ADSB;
    }
    if (port > 0 && port <= 31 && (pay_ports & (1UL << port)) != 0) {
        ret |= VORTEX_LINK_PAYLOAD;
    }
    return ret;
}

int16_t GCS_MAVLINK::port_index() const
{
    return uartstate != nullptr ? int16_t(uartstate->idx) : -1;
}

/*
  Vortex F-18: true if a link checks no signature: it accepts unsigned
  messages (bit 0 of MAVn_OPTIONS), or a key is stored and this link did
  not load it (a MAVLink1 port).
 */
bool GCS_MAVLINK::link_checks_no_signature(bool option_unsigned, bool key_stored, bool key_loaded)
{
    return option_unsigned || (key_stored && !key_loaded);
}

bool GCS_MAVLINK::port_settings_changed() const
{
    const GCS &g = gcs();
    const bool channel_0 = chan == MAVLINK_COMM_0;
    return class_inputs(channel_0, port_index(), boot_options,
                        g.companion_port(), g.adsb_port(), g.payload_ports()) !=
           class_inputs(channel_0, port_index(), uint16_t(options.get()),
                        g.companion_port_live(), g.adsb_port_live(), g.payload_ports_live());
}

bool GCS::have_companion_link() const
{
    for (uint8_t i=0; i<_num_gcs; i++) {
        const GCS_MAVLINK *c = _chan[i];
        if (c != nullptr && c->link_class() == GCS_MAVLINK::SourceClass::COMPANION) {
            return true;
        }
    }
    return false;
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
    return class_of_source(link_class(), msg.compid);
}

GCS_MAVLINK::SourceClass GCS_MAVLINK::class_of_source(SourceClass link, uint8_t compid)
{
    if (link == SourceClass::UNRESTRICTED && onboard_computer_component(compid)) {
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
  it arrives on a restricted link, with any system id.
 */
bool GCS_MAVLINK::is_companion_rc_input(const mavlink_message_t &msg) const
{
    if (link_class() != SourceClass::UNRESTRICTED) {
        return true;
    }
    return onboard_computer_component(msg.compid);
}

#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
// the mode rule of the companion (R2), for the number of a mode
static bool companion_mode_permitted(uint32_t mode)
{
    const AP_ExternalControl *external_control = AP::externalcontrol();
    return external_control != nullptr &&
           mode <= UINT8_MAX &&
           external_control->companion_mode_allowed(uint8_t(mode));
}
#endif

void GCS_MAVLINK::note_mission_jump(const mavlink_message_t &msg) const
{
#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
    AP_ExternalControl *external_control = AP::externalcontrol();
    if (external_control != nullptr && source_class(msg) == SourceClass::UNRESTRICTED) {
        external_control->note_person();
    }
#endif
}

/*
  Vortex F-18 (R1): the state that the rules of the companion use. The
  rules are pure functions of this state, so that a test can give each
  state.
 */
GCS_MAVLINK::CompanionState GCS_MAVLINK::companion_state()
{
    CompanionState state {};
    state.armed = hal.util->get_soft_armed();
    state.landing_target_limited = gcs().landing_target_limited();
    // a vehicle with no companion control has only the upstream checks
    state.disarm_permitted = true;
    state.boot_us = AP_HAL::micros64();
#if AP_RTC_ENABLED
    const AP_RTC *rtc = AP_RTC::get_singleton();
    if (rtc == nullptr || !rtc->get_utc_usec(state.utc_us)) {
        state.utc_us = 0;
    }
#endif
#if GCS_COMPANION_UPDATE_LOCK_ENABLED
    state.bootloader_permitted = false;
#else
    // this build has no update lock
    state.bootloader_permitted = true;
#endif
#if GCS_COMPANION_EXTERNAL_CONTROL_ENABLED
    const AP_ExternalControl *external_control = AP::externalcontrol();
    if (external_control != nullptr) {
        state.cut_off = external_control->companion_cut_off();
        state.gripper_locked = external_control->companion_locked_out();
        state.safety_mode_permitted = external_control->companion_mode_class_allowed(true);
        state.mission_permitted = external_control->companion_mission_change_allowed();
        state.disarm_permitted = external_control->companion_disarm_allowed();
        state.mode_permitted = companion_mode_permitted;
#if GCS_COMPANION_UPDATE_LOCK_ENABLED
        state.bootloader_permitted = external_control->update_lock_active();
#endif
    }
#endif
    // a vehicle with no companion control has no list of safety modes and
    // no mission rule: the companion selects no mode and changes no mission
    return state;
}

bool GCS_MAVLINK::companion_mission_item_permitted(uint16_t command)
{
    for (const auto &row : companion_mission_items) {
        if (row.command == command) {
            return true;
        }
    }
    return false;
}

// the mission type of a message of the mission protocol
static uint8_t message_mission_type(const mavlink_message_t &msg)
{
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_MISSION_COUNT:
        return mavlink_msg_mission_count_get_mission_type(&msg);
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
        return mavlink_msg_mission_clear_all_get_mission_type(&msg);
    case MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST:
        return mavlink_msg_mission_write_partial_list_get_mission_type(&msg);
    case MAVLINK_MSG_ID_MISSION_REQUEST_LIST:
        return mavlink_msg_mission_request_list_get_mission_type(&msg);
    case MAVLINK_MSG_ID_MISSION_REQUEST_INT:
        return mavlink_msg_mission_request_int_get_mission_type(&msg);
    case MAVLINK_MSG_ID_MISSION_ITEM:
        return mavlink_msg_mission_item_get_mission_type(&msg);
    case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        return mavlink_msg_mission_item_int_get_mission_type(&msg);
    default:
        break;
    }
    // no protocol has this type
    return UINT8_MAX;
}

#if GCS_COMPANION_OBSTACLES_ENABLED || GCS_COMPANION_LANDING_TARGET_ENABLED
/*
  Vortex CR-0023: true if time_usec of a message is the time of the vehicle, at
  most 0.5 s old and at most 0.5 s ahead. A link can keep messages while it is
  interrupted. A time of 0 is refused too, because then the age is not known.
 */
static bool time_usec_fresh(uint64_t time_usec, uint64_t boot_us, uint64_t utc_us)
{
    const uint64_t seconds = time_usec / 1000000ULL;
    if (seconds > UINT32_MAX) {
        return false;
    }
    return AP_DDS_Stamp_Check::check(int32_t(uint32_t(seconds)), uint32_t(time_usec % 1000000ULL) * 1000U,
                                     boot_us, utc_us) == AP_DDS_Stamp_Check::Verdict::FRESH;
}
#endif

#if GCS_COMPANION_OBSTACLES_ENABLED
/*
  Vortex: the time of a way for the Return: at most 1 s old and at most 0.5 s
  ahead. The companion calculates a way for some time, so it can be older than
  the obstacle distances. The second check has clocks that are 0.5 s earlier.
 */
static bool way_time_correct(uint64_t time_usec, uint64_t boot_us, uint64_t utc_us)
{
    const uint64_t half_s = 500000ULL;
    return time_usec_fresh(time_usec, boot_us, utc_us) ||
           (boot_us > half_s && time_usec_fresh(time_usec, boot_us - half_s, utc_us > half_s ? utc_us - half_s : 0));
}

/*
  Vortex: true if the obstacle distances of a companion are correct (owner
  ruling of 2026-12-24). The handler (AP_Proximity_MAV) makes few checks: it
  ignores the frame. min_distance 0 is refused: it is the value of a field
  that nobody filled, and the distance 0 of an obstacle that touches the sensor
  would then be "no data". A distance from 0 to min_distance is correct: it is an
  obstacle at min_distance. The refusal of such a message would leave the
  vehicle with no data near an obstacle. A refused message leaves the
  distances of the message before it, for at most 1.75 s.
 */
static bool obstacle_distance_correct(const mavlink_message_t &msg)
{
    mavlink_obstacle_distance_t packet;
    mavlink_msg_obstacle_distance_decode(&msg, &packet);

    // angles from the nose of the vehicle. The default of the message (0) is
    // north, and the handler would turn such data with the vehicle
    if (packet.frame != MAV_FRAME_BODY_FRD) {
        return false;
    }
    if (!isfinite(packet.increment_f) || !isfinite(packet.angle_offset) ||
        fabsf(packet.angle_offset) > 360.0f) {
        return false;
    }
    // more than 45 degrees would leave a sector of AP_Proximity with no data
    const float width_deg = is_zero(packet.increment_f) ? float(packet.increment) : packet.increment_f;
    if (width_deg < 1.0f || width_deg > 45.0f) {
        return false;
    }
    // The range is a property of the sensor. A short range makes the vehicle
    // slow, and it sends a text at the arm
    if (packet.min_distance == 0 || packet.min_distance >= packet.max_distance) {
        return false;
    }
    // the handler reads this number of distances
    const uint8_t num = MIN((360.0f / width_deg) + 0.5f, MAVLINK_MSG_OBSTACLE_DISTANCE_FIELD_DISTANCES_LEN);
    bool known = false;
    for (uint8_t i = 0; i < num; i++) {
        if (packet.distances[i] != UINT16_MAX) {
            known = true;
        }
    }
    // a message that knows no direction must not look like good data
    return known;
}
#endif  // GCS_COMPANION_OBSTACLES_ENABLED

#if GCS_COMPANION_LANDING_TARGET_ENABLED
/*
  Vortex O4, CR-0023: can the vehicle use this position of the landing pad?
  The cut-off of the pilot stops it. The values must be a position or a
  direction, in a frame that the backend knows.

  time_usec must be the time of the vehicle, as the stamp of a setpoint. A
  message that is older than 0.5 s is refused: a link can keep messages while
  it is interrupted. A time of 0 is refused too, because then the age is not
  known. The time correction of MAVLink (JitterCorrection) cannot find an old
  message: it takes the message with the smallest delay as the reference, and
  it limits each delay to 0.5 s.
 */
static bool landing_target_permitted(const mavlink_message_t &msg, bool cut_off, uint64_t boot_us, uint64_t utc_us)
{
    if (cut_off) {
        return false;
    }
    mavlink_landing_target_t packet;
    mavlink_msg_landing_target_decode(&msg, &packet);
    if (packet.frame != MAV_FRAME_BODY_FRD && packet.frame != MAV_FRAME_LOCAL_FRD) {
        return false;
    }
    if (!AC_PrecLand_Message::values_valid(packet)) {
        return false;
    }
    return time_usec_fresh(packet.time_usec, boot_us, utc_us);
}
#endif

/*
  Vortex F-18 (R1, S-79): the message gate of a restricted source. Each
  message id that has no row in the table of its class is refused. The
  commands in COMMAND_LONG and COMMAND_INT have their own tables
  (restricted_command_gate).
 */
GCS_MAVLINK::GateResult GCS_MAVLINK::restricted_message_gate(SourceClass source, const mavlink_message_t &msg, const CompanionState &state)
{
    const MessageRow *rows = nullptr;
    uint8_t num_rows = 0;
    switch (source) {
    case SourceClass::UNRESTRICTED:
        return GateResult::ALLOW;
    case SourceClass::COMPANION:
        rows = companion_messages;
        num_rows = ARRAY_SIZE(companion_messages);
        break;
    case SourceClass::PAYLOAD:
        rows = payload_messages;
        num_rows = ARRAY_SIZE(payload_messages);
        break;
    case SourceClass::ADSB:
        rows = adsb_messages;
        num_rows = ARRAY_SIZE(adsb_messages);
        break;
    case SourceClass::UNSIGNED:
        rows = unsigned_messages;
        num_rows = ARRAY_SIZE(unsigned_messages);
        break;
    }

    const uint32_t msgid = msg.msgid;
    const MessageRow *row = nullptr;
    for (uint8_t i = 0; i < num_rows; i++) {
        if (rows[i].msgid == msgid) {
            row = &rows[i];
            break;
        }
    }
    if (row == nullptr) {
        return GateResult::REFUSE_SILENT;
    }

    const uint8_t mission_type = message_mission_type(msg);
    // the fence is operator-only (D-97)
    const bool mission_or_rally = mission_type == MAV_MISSION_TYPE_MISSION || mission_type == MAV_MISSION_TYPE_RALLY;
    // R3: the pilot's cut-off stops each write. While a failsafe flies the
    // mission, a new mission would change its path (R2)
    const bool write_permitted = !state.cut_off && (mission_type == MAV_MISSION_TYPE_RALLY || state.mission_permitted);

    switch (row->rule) {
    case MessageRule::PROCESS:
        return GateResult::ALLOW;

    case MessageRule::FORWARD:
        return GateResult::FORWARD_ONLY;

    case MessageRule::NEGATIVE_ANSWER:
        return GateResult::REFUSE_ANSWER;

    case MessageRule::MODE: {
        mavlink_set_mode_t packet;
        mavlink_msg_set_mode_decode(&msg, &packet);
        // only a mode of the vehicle. The safety switch flag is not a mode
        if ((packet.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) == 0 ||
            state.mode_permitted == nullptr ||
            !state.mode_permitted(packet.custom_mode)) {
            return GateResult::REFUSE_SILENT;
        }
        return GateResult::ALLOW;
    }

    case MessageRule::MISSION_WRITE:
        return mission_or_rally && write_permitted ? GateResult::ALLOW : GateResult::REFUSE_ANSWER;

    case MessageRule::MISSION_ITEM: {
        const bool is_int = msg.msgid == MAVLINK_MSG_ID_MISSION_ITEM_INT;
        const uint8_t current = is_int ? mavlink_msg_mission_item_int_get_current(&msg) : mavlink_msg_mission_item_get_current(&msg);
        const uint16_t command = is_int ? mavlink_msg_mission_item_int_get_command(&msg) : mavlink_msg_mission_item_get_command(&msg);
        // "current" 2 and 3 are guided targets, not mission items: the
        // companion flies through DDS only (S-104)
        if (current == 2 || current == 3 || !mission_or_rally) {
            return GateResult::REFUSE_SILENT;
        }
        // the rally protocol accepts only a rally point
        if (!write_permitted ||
            (mission_type == MAV_MISSION_TYPE_MISSION && !companion_mission_item_permitted(command))) {
            return GateResult::REFUSE_ANSWER;
        }
        return GateResult::ALLOW;
    }

    case MessageRule::MISSION_SELECT:
        return state.cut_off || !state.mission_permitted ? GateResult::REFUSE_SILENT : GateResult::ALLOW;

    case MessageRule::MISSION_READ:
        return mission_type == MAV_MISSION_TYPE_MISSION || mission_type == MAV_MISSION_TYPE_FENCE ?
               GateResult::ALLOW : GateResult::REFUSE_SILENT;

    case MessageRule::INTERVAL_REQUEST:
        // A payload board can ask for its streams with
        // MAV_CMD_SET_MESSAGE_INTERVAL at an interval (the fitted
        // lights board does). The vehicle does not obey the request:
        // the stream rates of a payload port come from the MAVn_
        // parameters. The request is not a fault of the board, so it
        // is dropped with no refusal count and no refusal text. The
        // forward rules do not forward a command of a payload board
        return mavlink_msg_command_long_get_command(&msg) == MAV_CMD_SET_MESSAGE_INTERVAL ?
               GateResult::FORWARD_ONLY : GateResult::REFUSE_SILENT;

#if GCS_COMPANION_OBSTACLES_ENABLED
    case MessageRule::OBSTACLES:
        if (!obstacle_distance_correct(msg)) {
            return GateResult::REFUSE_SILENT;
        }
        // an old "no obstacle" is dangerous
        if (!time_usec_fresh(mavlink_message_time_usec(msg), state.boot_us, state.utc_us)) {
            return GateResult::REFUSE_SILENT;
        }
        // The cut-off of the pilot also stops the obstacle data: one switch
        // ends each effect of a wrong companion. The companion makes no
        // fault, so the message is dropped with no refusal count and no
        // refusal text. The forward rules do not forward it
        return state.cut_off ? GateResult::FORWARD_ONLY : GateResult::ALLOW;

    case MessageRule::RETURN_WAY:
        if (!way_time_correct(mavlink_message_time_usec(msg), state.boot_us, state.utc_us)) {
            return GateResult::REFUSE_SILENT;
        }
        // only a proposal: RTL examines each point. VX_RETURN has the result,
        // also for a wrong number. The cut-off acts as for the distances
        return state.cut_off ? GateResult::FORWARD_ONLY : GateResult::ALLOW;
#else
    case MessageRule::OBSTACLES:
    case MessageRule::RETURN_WAY:
        break;
#endif

    case MessageRule::LANDING_TARGET:
#if GCS_COMPANION_LANDING_TARGET_ENABLED
        // Rover and Plane also have users of the target, but no limits
        if (!state.landing_target_limited) {
            return GateResult::REFUSE_SILENT;
        }
        return landing_target_permitted(msg, state.cut_off, state.boot_us, state.utc_us) ? GateResult::ALLOW : GateResult::REFUSE_SILENT;
#else
        break;
#endif
    }
    return GateResult::REFUSE_SILENT;
}

/*
  Vortex: true if the fields that the command can use are numbers. The check is
  before each comparison and each conversion of a value: a value that is no
  number has no order and no integer, and it stops a simulator there. numbers
  comes from the row of the command (CommandNumbers).
 */
static bool command_values_usable(const mavlink_command_int_t &packet, uint8_t numbers)
{
    // the sequence of the bits in CommandNumbers
    const float values[] { packet.z, packet.param1, packet.param2, packet.param3, packet.param4 };
    // the first field where NaN is "not set", 0 for none
    const uint8_t nan_from = numbers / NAN_FROM_1;

    for (size_t i = 0; i < ARRAY_SIZE(values); i++) {
        if ((numbers & (1U << i)) == 0 || isfinite(values[i])) {
            continue;
        }
        if (!isnan(values[i]) || nan_from == 0 || i < nan_from) {
            return false;
        }
    }
    return true;
}

bool GCS_MAVLINK::companion_parameter_permitted(const char *name, float value, bool armed, float present)
{
    for (const auto &row : companion_parameters) {
        // AP_Param::find() ignores the case of the letters, so this test
        // also does. A name of 16 characters can have no zero at its end
        if (strncasecmp(name, row.name, AP_MAX_NAME_SIZE) == 0) {
            return AP_ExternalControl_UpdateLock::companion_write_permitted(value, armed, present);
        }
    }
    return false;
}

bool GCS_MAVLINK::update_lock_write_refused(const char *name, float value, bool armed)
{
    return strncasecmp(name, "DDS_UPD_LOCK", AP_MAX_NAME_SIZE) == 0 &&
           !AP_ExternalControl_UpdateLock::write_permitted(value, armed);
}

/*
  Check the form of a path, and remove one slash at its start (the file
  system ignores it) and one slash at its end. len is then the length of
  the path from start. Each part of the path must have one meaning only:
  - no empty part, no ".", no ".." and no part that ends with a dot or a
    space (FAT removes them)
  - no "~" (a short name of FAT), no backslash (FAT uses it as a slash),
    no colon (a drive of FAT), and only ASCII characters
 */
static bool companion_path_form(const char *path, const char *&start, size_t &len)
{
    if (path[0] == '/') {
        path++;
    }
    start = path;
    len = strlen(path);
    if (len == 0) {
        // the root folder
        return true;
    }
    if (len > 1 && path[len-1] == '/') {
        len--;
    }
    size_t part_len = 0;
    for (size_t i = 0; i <= len; i++) {
        if (i == len || path[i] == '/') {
            if (part_len == 0 || path[i-1] == '.' || path[i-1] == ' ') {
                return false;
            }
            part_len = 0;
            continue;
        }
        const uint8_t c = uint8_t(path[i]);
        if (c < ' ' || c >= '~' || c == '\\' || c == ':') {
            return false;
        }
        part_len++;
    }
    return true;
}

// true if a companion can read the path, or write it if write is true
static bool companion_path_permitted(const char *path, bool write)
{
    const char *start;
    size_t len;
    if (!companion_path_form(path, start, len)) {
        return false;
    }
    for (const auto &row : companion_file_paths) {
        if (write && row.rule != PathRule::FOLDER_READ_WRITE) {
            continue;
        }
        // a folder of the table can start with "/" or "./"
        const char *root = row.path;
        if (root[0] == '.' && root[1] == '/') {
            root++;
        }
        if (root[0] == '/') {
            root++;
        }
        const size_t root_len = strlen(root);
        // FAT ignores the case of the letters
        if (len < root_len || strncasecmp(start, root, root_len) != 0) {
            continue;
        }
        if (row.rule == PathRule::FILE_READ ? len == root_len : (len > root_len + 1 && start[root_len] == '/')) {
            return true;
        }
    }
    return false;
}

bool GCS_MAVLINK::companion_file_permitted(uint8_t opcode, const uint8_t *data, uint8_t data_len, bool armed)
{
    // the path as GCS_FTP reads it: up to the first zero of the complete
    // data field, and the last byte of the field is always a zero
    char paths[FTP_DATA_LEN + 1] {};
    memcpy(paths, data, MIN(data_len, uint8_t(FTP_DATA_LEN)));
    paths[FTP_DATA_LEN - 1] = '\0';

    for (const auto &row : companion_file_requests) {
        if (row.opcode != opcode) {
            continue;
        }
        switch (row.rule) {
        case FileRule::SESSION:
            return true;
        case FileRule::SESSION_WRITE:
            return !armed;
        case FileRule::LIST: {
            const char *start;
            size_t len;
            return companion_path_form(paths, start, len);
        }
        case FileRule::READ:
            return companion_path_permitted(paths, false);
        case FileRule::WRITE:
            return !armed && companion_path_permitted(paths, true);
        case FileRule::RENAME: {
            // the second path follows the first one and its zero
            const size_t first_len = strnlen(paths, FTP_DATA_LEN - 2);
            return !armed && paths[first_len] == '\0' &&
                   companion_path_permitted(paths, true) &&
                   companion_path_permitted(&paths[first_len + 1], true);
        }
        }
        return false;
    }
    return false;
}

/*
  Vortex F-18 (R1): returns true, with the result, if a restricted source
  cannot send the command. Returns false if the upstream handler must run.
 */
bool GCS_MAVLINK::restricted_command_refused(SourceClass source, const mavlink_command_int_t &packet, const CompanionState &state, MAV_RESULT &result)
{
    result = MAV_RESULT_DENIED;

    const CommandRow *rows = nullptr;
    uint8_t num_rows = 0;
    switch (source) {
    case SourceClass::UNRESTRICTED:
        return false;
    case SourceClass::COMPANION:
        rows = companion_commands;
        num_rows = ARRAY_SIZE(companion_commands);
        break;
    case SourceClass::UNSIGNED:
        rows = unsigned_commands;
        num_rows = ARRAY_SIZE(unsigned_commands);
        break;
    case SourceClass::PAYLOAD:
    case SourceClass::ADSB:
        // no command
        return true;
    }

    const CommandRow *row = nullptr;
    for (uint8_t i = 0; i < num_rows; i++) {
        if (rows[i].command == packet.command) {
            row = &rows[i];
            break;
        }
    }
    if (row == nullptr) {
        return true;
    }
    if (!command_values_usable(packet, row->numbers)) {
        return true;
    }

    switch (row->rule) {
    case CommandRule::ALWAYS:
        return false;

    case CommandRule::NOT_CUT_OFF:
        return state.cut_off;

    case CommandRule::MISSION_SELECT:
        return state.cut_off || !state.mission_permitted;

    case CommandRule::GRIPPER:
        // S-101: the pilot's RC switch and the station can always release.
        // With no DDS client the cut-off does not stop the gripper
        if (state.gripper_locked) {
            result = MAV_RESULT_TEMPORARILY_REJECTED;
        }
        return state.gripper_locked;

    case CommandRule::DISARM:
        // param2 is the force value. The cut-off and a vehicle that flies or
        // moves refuse the disarm, as on DDS. Then come the upstream checks
        return state.cut_off || !state.disarm_permitted || !is_number(packet.param1, 0) || !is_number(packet.param2, 0);

    case CommandRule::MODE:
        if (packet.param1 < 0 || packet.param1 > UINT8_MAX ||
            packet.param2 < 0 || packet.param2 > UINT8_MAX) {
            return true;
        }
        // only a mode of the vehicle. The safety switch flag is not a mode
        if ((uint8_t(packet.param1) & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) == 0) {
            return true;
        }
        return state.mode_permitted == nullptr || !state.mode_permitted(uint32_t(packet.param2));

    case CommandRule::SAFETY_MODE:
        return !state.safety_mode_permitted;

    case CommandRule::REBOOT: {
        // each other field has a second meaning: a reboot while armed
        // (param6), the DFU mode, or a test fault
        const bool to_bootloader = is_number(packet.param1, 3);
        if (state.armed ||
            !(is_number(packet.param1, 1) || to_bootloader) ||
            !is_number(packet.param2, 0) || !is_number(packet.param3, 0) || !is_number(packet.param4, 0) ||
            packet.x != 0 || packet.y != 0 || !is_number(packet.z, 0)) {
            return true;
        }
        // the lease stops each arm during the install (S-150)
        return to_bootloader && !state.bootloader_permitted;
    }
    }
    return true;
}

/*
  Vortex F-18 (S-88, S-101, R1): the command gate, for COMMAND_LONG and
  COMMAND_INT. Returns true if the gate gave the result (the command is
  refused). Returns false if the upstream handler must run.
 */
bool GCS_MAVLINK::restricted_command_gate(const mavlink_command_int_t &packet, const mavlink_message_t &msg, MAV_RESULT &result)
{
    const SourceClass source = source_class(msg);
    if (source == SourceClass::UNRESTRICTED ||
        !restricted_command_refused(source, packet, companion_state(), result)) {
        return false;
    }
    restricted_refusal(msg, false);
    return true;
}

/*
  Vortex F-18: a message from a restricted source that passed the forward
  rules. Run the gate, then do its result. A script gets the message only
  if the gate allows it, and never a command.
 */
void GCS_MAVLINK::handle_restricted(SourceClass source, const mavlink_status_t &status, const mavlink_message_t &msg)
{
    const CompanionState state = source == SourceClass::COMPANION ? companion_state() : CompanionState {};
    switch (restricted_message_gate(source, msg, state)) {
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
  change, and a mission upload, item or clear gets MISSION_ACK with the
  result "denied".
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
    case MAVLINK_MSG_ID_MISSION_COUNT:
    case MAVLINK_MSG_ID_MISSION_CLEAR_ALL:
    case MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST:
        send_mission_ack(msg, (MAV_MISSION_TYPE)message_mission_type(msg), MAV_MISSION_DENIED);
        break;
    case MAVLINK_MSG_ID_MISSION_ITEM:
        refuse_mission_item(msg, message_mission_type(msg));
        break;
    case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        refuse_mission_item(msg, message_mission_type(msg));
        break;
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
  Vortex (F-13, CR-0022): the state of the vehicle as NAMED_VALUE_INT
  messages, so that a program does not parse STATUSTEXT. The companion's
  link gets all of them. A signed link of the station gets all of them but
  VX_CRASH. No other link gets one:

  - VX_FENCE: bits 0-7 are the enabled fences (AC_Fence::get_enabled_fences),
    bits 8-15 the fences present (AC_Fence::present), in the AC_FENCE_TYPE_*
    bits; 0 when the vehicle has no fence. Sent at 1 Hz always, and at
    once when the value changes, with at least 100 ms between two sends.
  - VX_MODE: why the vehicle is in its mode. Bits 0-7 are the class of the
    reason, bits 8-15 the mode before, bits 16-23 the mode now, bits 24-30
    the last ModeReason. time_boot_ms is the start of the reason.
  - VX_FSAFE: one bit for each active failsafe. AP_Vehicle_ModeStatus.h has
    the classes, the bits and the priority. The rate of the two is the rate
    of VX_FENCE. A vehicle with no such status sends none of them.
  - VX_FWAIT: the seconds to the return after a fence stop (Copter), only
    while the vehicle waits, then the value 0 one time.
  - VX_RETURN: the state of the Return around obstacles (Copter), only in
    that part of the return, then the value 0 one time. AC_Avoid_Return.h has
    the numbers and the bits. time_boot_ms is the start of the state.
  - VX_POS: does the vehicle know its position? Bit 0: the position is only an
    estimate, because the active estimator uses no measurement of it. Bit 1:
    the estimator moved the position by 10 m or more in the last 10 s, while
    the vehicle was armed. Bit 2: a different estimator than EKF3 is active.
    AP_Vehicle_PositionWatch.h has the rules. The rate is the one of VX_FENCE.
  - VX_FSUM: the checksum of the active fence (AC_Fence_Sum.h). 0 with no fence
    type on, while an upload of a fence runs, and until the vehicle loads a new
    fence. 1 Hz. A change has no send of its own.
  - VX_GRIP: the last change of the gripper. Bits 0-3 are the state, bits 4-7
    the source of the command, bits 8-15 the gripper, bits 16-30 the number of
    the change, see AP_Gripper_Record.h. time_boot_ms is the time of the change.
    Nothing is sent before the first change. A change is sent at once, 3 times
    at 1 Hz, then each 10 s.
  - VX_CRASH: (cause << 24) | count, see GCS::VortexCrashCause. The count
    is 0 at boot and goes up by one at each event, so the first event has
    count 1. time_boot_ms is the time of the event. Each event is sent
    three times at 1 Hz, then again every 10 s until the next boot, each
    time with the same value and time_boot_ms. A newer event replaces an
    older one.

  A build for a small flash sends none of them (AP_MAVLINK_VORTEX_EVENTS_ENABLED).
  All but VX_FENCE and VX_CRASH also have a build option of their own:
  AP_VEHICLE_MODE_STATUS_ENABLED, AP_VEHICLE_POSITION_WATCH_ENABLED,
  AP_FENCE_SUM_ENABLED and AP_GRIPPER_RECORD_ENABLED.

  Names are NUL-filled to the 10 bytes of the field.
 */
#if AP_MAVLINK_VORTEX_EVENTS_ENABLED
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
#endif  // AP_MAVLINK_VORTEX_EVENTS_ENABLED

bool GCS::fence_upload_runs() const
{
    const MissionItemProtocol *protocol = get_prot_for_mission_type(MAV_MISSION_TYPE_FENCE);
    return protocol != nullptr && protocol->receiving;
}

#if AP_MAVLINK_VORTEX_EVENTS_ENABLED
void GCS_MAVLINK::send_vortex_named_int(const char *name, uint32_t time_boot_ms, int32_t value)
{
    char nul_filled_name[MAVLINK_MSG_NAMED_VALUE_INT_FIELD_NAME_LEN+1] {};
    strncpy(nul_filled_name, name, MAVLINK_MSG_NAMED_VALUE_INT_FIELD_NAME_LEN);
    mavlink_msg_named_value_int_send(chan, time_boot_ms, nul_filled_name, value);
}

// Send a value at 1 Hz always, and at once at a change, but not more often
// than one time in 100 ms, so that a burst of changes (for example a fence
// upload) cannot flood the link (R-3). A change inside the 100 ms goes out
// when they end. stamp_ms is a part of the value for the test of a change
void GCS_MAVLINK::send_vortex_state(AP_Vehicle_ModeStatus::Repeat &repeat, const char *name, uint32_t now_ms,
                                    uint32_t time_boot_ms, int32_t value, uint32_t stamp_ms)
{
    if (repeat.due(now_ms, value, stamp_ms) && HAVE_PAYLOAD_SPACE(chan, NAMED_VALUE_INT)) {
        send_vortex_named_int(name, time_boot_ms, value);
        repeat.sent(now_ms, value, stamp_ms);
    }
}

void GCS_MAVLINK::send_vortex_events()
{
    const bool companion = is_companion_link();
    if (!companion && (!is_signed_station_link() || telemetry_delayed())) {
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
    send_vortex_state(vortex_events.fence, "VX_FENCE", now_ms, now_ms, fence_value, 0);

#if AP_FENCE_SUM_ENABLED
    if (now_ms - vortex_events.fence_sum_ms >= 1000 && HAVE_PAYLOAD_SPACE(chan, NAMED_VALUE_INT)) {
        int32_t fence_sum = 0;
        if (fence != nullptr && !gcs().fence_upload_runs()) {
            fence_sum = fence->get_content_sum();
        }
        send_vortex_named_int("VX_FSUM", now_ms, fence_sum);
        vortex_events.fence_sum_ms = now_ms;
    }
#endif

#if AP_VEHICLE_MODE_STATUS_ENABLED
    const AP_Vehicle *vehicle = AP::vehicle();
    if (vehicle != nullptr && vehicle->get_mode_status().valid()) {
        const AP_Vehicle_ModeStatus &status = vehicle->get_mode_status();
        const uint32_t start_ms = status.mode_start_ms();
        send_vortex_state(vortex_events.mode, "VX_MODE", now_ms, start_ms, status.mode_value(), start_ms);
        send_vortex_state(vortex_events.failsafes, "VX_FSAFE", now_ms, now_ms, status.failsafe_value(), 0);
        const int32_t wait_s = status.fence_wait_value();
        if (wait_s != 0 || vortex_events.fence_wait.sent_nonzero()) {
            send_vortex_state(vortex_events.fence_wait, "VX_FWAIT", now_ms, now_ms, wait_s, 0);
        }
        const int32_t return_value = status.return_value();
        if (return_value != 0 || vortex_events.return_state.sent_nonzero()) {
            send_vortex_state(vortex_events.return_state, "VX_RETURN", now_ms, status.return_start_ms(), return_value, status.return_start_ms());
        }
#if AP_VEHICLE_POSITION_WATCH_ENABLED
        send_vortex_state(vortex_events.position, "VX_POS", now_ms, now_ms, vehicle->get_position_watch().value(), 0);
#endif
    }
#endif

#if AP_GRIPPER_RECORD_ENABLED
    const AP_Gripper *gripper = AP_Gripper::get_singleton();
    if (gripper != nullptr) {
        const AP_Gripper_Record &record = gripper->get_record();
        if (vortex_events.gripper.due(now_ms, record.change_number()) && HAVE_PAYLOAD_SPACE(chan, NAMED_VALUE_INT)) {
            send_vortex_named_int("VX_GRIP", record.change_time_ms(), record.value());
            vortex_events.gripper.sent(now_ms, record.change_number());
        }
    }
#endif

    if (!companion) {
        // the station reads the text of a crash
        return;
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
#endif  // AP_MAVLINK_VORTEX_EVENTS_ENABLED

#endif  // HAL_GCS_ENABLED
