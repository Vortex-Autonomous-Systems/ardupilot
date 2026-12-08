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
  Vortex (F-7): the companion boundary over MAVLink.

  The companion flies the vehicle over DDS, or over MAVLink on a link
  exempt from signing (MAV_CC_PORT). Being unsigned, that link, and any
  other declared exemption such as a MAVLink 1 ADS-B receiver
  (MAV_ADSB_PORT), must not be able to undo what signing and the
  companion rules protect. A restricted message may still command the
  vehicle as the companion does over DDS, but it may not:

  - set up or change the signing key (signing_setup_allowed)
  - change a protected parameter, by PARAM_SET or by writing @PARAM files,
    except that on the ground it may tighten the fence (owner decision D-49:
    the companion mirrors its envelope into the Cube's fence)
  - write, create, rename or remove files over MAVLink FTP (scripts
    included)
  - upload or clear the geofence while armed (D-49 allows it on the
    ground), or upload mission items carrying a refused command
  - send the commands in command_refused_from_companion

  Channel 0 (USB) stays the recovery path for every other component id.
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "GCS.h"

#include <ctype.h>
#include <string.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>
#include <RC_Channel/RC_Channel.h>
#include <AC_Fence/AC_Fence_config.h>
#if AP_FENCE_ENABLED
#include <AC_Fence/AC_Fence.h>
#endif

extern const AP_HAL::HAL& hal;

/*
  Vortex: the companion computer controls the vehicle only through setpoints
  and guided commands (owner decision S-64). It must never become RC input:
  that would mask the RC-loss failsafe and stand in for the pilot's sticks.
  A message is the companion's if it comes from an onboard-computer
  component id (191 to 194), or arrives on a link marked as the companion's
  (MAVn_OPTIONS bit 14), whatever system id it carries.
 */
bool GCS_MAVLINK::is_companion_rc_input(const mavlink_message_t &msg) const
{
    if (option_enabled(Option::COMPANION_LINK)) {
        return true;
    }
    if (is_payload_link()) {
        // Vortex F-9: a payload board is never RC input either
        return true;
    }
    return msg.compid >= MAV_COMP_ID_ONBOARD_COMPUTER && msg.compid <= MAV_COMP_ID_ONBOARD_COMPUTER + 3;
}

bool GCS_MAVLINK::companion_restricted(const mavlink_message_t &msg) const
{
    if (is_companion_rc_input(msg)) {
        // an onboard-computer component id, a link marked as the
        // companion's (MAVn_OPTIONS bit 14), or a payload board's link
        // (Vortex F-9, MAV_PAY_PORTS)
        return true;
    }
    // a link other than USB that accepts unsigned messages
    return chan != MAVLINK_COMM_0 && option_enabled(Option::MAVLINK2_SIGNING_DISABLED);
}

/*
  return true if the companion may never change this parameter, over DDS
  or MAVLink. Protected are the parameters that limit the companion (DDS_)
  or decide which links are trusted (MAV, SERIAL, NET_), the pilot's
  controls (RC, flight mode switch), the failsafes, the fence, arming,
  battery thresholds, motor outputs, the scripts (and their checksum
  pins), the cloud arming lock, the attitude and position estimate, board
  options, the auto-disarm delay and the gripper's setup (Vortex F-9: the
  companion may command a release, but not change which board releases). Parameter names are not case
  sensitive, so neither is this.
 */
bool GCS_MAVLINK::parameter_protected_from_companion(const char *name)
{
    static const char *const prefixes[] {
        "DDS_", "RC", "FLTMODE", "MODE_CH", "FS_", "FENCE_", "ARMING_", "BRD_", "SERIAL", "NET_", "MAV",
        "BATT", "SERVO", "SCR_", "VDCA_", "AHRS_", "EK2_", "EK3_", "DISARM_",
        "GRIP_",
    };
    for (const char *prefix : prefixes) {
        if (strncasecmp(name, prefix, strlen(prefix)) == 0) {
            return true;
        }
    }
    // failsafe settings of other subsystems, such as BATT_FS_LOW_ACT and THR_FAILSAFE
    static const char *const fragments[] { "_FS_", "FAILSAFE" };
    char upper[AP_MAX_NAME_SIZE + 1] {};
    for (uint8_t i = 0; i < AP_MAX_NAME_SIZE && name[i] != 0; i++) {
        upper[i] = toupper(name[i]);
    }
    for (const char *fragment : fragments) {
        if (strstr(upper, fragment) != nullptr) {
            return true;
        }
    }
    return false;
}

/*
  Owner decision D-49: on the ground, the companion mirrors its envelope
  into the Cube's fence (polygon, keep-outs and ceiling, action Brake) and
  enables it; it can enable a fence, never disable one. So, while disarmed
  only, the companion may set:
  - FENCE_ENABLE to 1
  - FENCE_ACTION to Brake (AC_Fence::Action::BRAKE, 4)
  - FENCE_TYPE to a value that keeps every fence type already configured
  - FENCE_ALT_MAX and FENCE_MARGIN to any value (the envelope's ceiling;
    the device verifies the fence by read-back and the station shows it
    before arming)
  Every other change to a protected parameter stays refused, and so does
  any change while armed.
 */
bool GCS_MAVLINK::companion_fence_change_allowed(const char *name, float old_value, float new_value)
{
    if (hal.util->get_soft_armed()) {
        return false;
    }
    if (strcasecmp(name, "FENCE_ENABLE") == 0) {
        return is_equal(new_value, 1.0f);
    }
    if (strcasecmp(name, "FENCE_ACTION") == 0) {
        return is_equal(new_value, 4.0f);
    }
    if (strcasecmp(name, "FENCE_TYPE") == 0) {
        const int32_t old_types = int32_t(old_value);
        const int32_t new_types = int32_t(new_value);
        return new_types >= 0 && is_equal(new_value, float(new_types)) && (new_types & old_types) == old_types;
    }
    return strcasecmp(name, "FENCE_ALT_MAX") == 0 || strcasecmp(name, "FENCE_MARGIN") == 0;
}

/*
  return true if a restricted message may not carry this command, sent
  directly or as a mission item. These are the commands that would undo
  the protected parameters, skip the arming checks, end a flight outright,
  stop the cloud arming lock or are only meant for development.
 */
bool GCS_MAVLINK::command_refused_from_companion(const mavlink_command_int_t &packet)
{
    switch (packet.command) {
    case MAV_CMD_PREFLIGHT_STORAGE:
        // reset or wipe the parameters
    case MAV_CMD_FLASH_BOOTLOADER:
    case MAV_CMD_DO_SET_SAFETY_SWITCH_STATE:
    case MAV_CMD_SCRIPTING:
        // stopping the scripts would stop the cloud arming lock
        return true;

    case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
        // only a plain reboot while disarmed: not the developer failure
        // creation or DFU sequences, not the bootloader, not in flight
        return !is_equal(packet.param1, 1.0f) || hal.util->get_soft_armed();

    case MAV_CMD_COMPONENT_ARM_DISARM:
        // forcing skips the arming checks, or disarms in flight
        return is_equal(packet.param2, magic_force_arm_value) ||
               is_equal(packet.param2, magic_force_arm_disarm_value);

    case MAV_CMD_DO_FLIGHTTERMINATION:
        return packet.param1 > 0.5f;

    case MAV_CMD_DO_FENCE_ENABLE:
        // the fence is the operator's limit: the companion may enable it,
        // as over DDS, but not disable it, wholly or the floor only
        return !is_equal(packet.param1, 1.0f);

#if AP_RC_CHANNEL_ENABLED && AP_FENCE_ENABLED
    case MAV_CMD_DO_AUX_FUNCTION:
        // nor switch it off through the fence auxiliary function
        return uint16_t(packet.param1) == uint16_t(RC_Channel::AUX_FUNC::FENCE) &&
               uint8_t(packet.param2) != uint8_t(RC_Channel::AuxSwitchPos::HIGH);
#endif

    default:
        return false;
    }
}

#if AP_MAVLINK_SIGNING_ENABLED
/*
  The signing key may be set up or changed over USB (channel 0), or by a
  message the parser has checked against the key: on a channel where
  signing is on, an unsigned SETUP_SIGNING never reaches its handler. The
  first key may come over any link that is neither restricted nor
  declared unsigned. A link that accepts unsigned messages cannot change
  the key: it does not check signatures, so even a message marked signed
  proves nothing there.
 */
bool GCS_MAVLINK::signing_setup_allowed(const mavlink_message_t &msg) const
{
    if (companion_restricted(msg)) {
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
int8_t GCS::companion_port() const
{
#if AP_MAVLINK_SIGNING_ENABLED
    return mav_cc_port.get();
#else
    return -1;
#endif
}

bool GCS_MAVLINK::is_companion_link() const
{
    if (is_payload_link()) {
        return false;
    }
    if (option_enabled(Option::COMPANION_LINK)) {
        return true;
    }
    const int8_t port = gcs().companion_port();
    return port >= 0 && uartstate != nullptr && int16_t(uartstate->idx) == port;
}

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
