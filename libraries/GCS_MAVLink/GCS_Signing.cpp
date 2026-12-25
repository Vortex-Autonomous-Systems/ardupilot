/*
  Code for handling MAVLink2 signing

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

#if HAL_GCS_ENABLED

#include "GCS.h"

#if AP_MAVLINK_SIGNING_ENABLED

extern const AP_HAL::HAL& hal;

// storage object
StorageAccess GCS_MAVLINK::_signing_storage(StorageManager::StorageKeys);

// magic for versioning of the structure
#define SIGNING_KEY_MAGIC 0x3852fcd1

// structure stored in FRAM
struct SigningKey {
    uint32_t magic;
    uint64_t timestamp;
    uint8_t secret_key[32];
};

// shared signing_streams structure
mavlink_signing_streams_t GCS_MAVLINK::signing_streams;

// last time we saved the timestamp
uint32_t GCS_MAVLINK::last_signing_save_ms;

bool GCS_MAVLINK::signing_key_save(const struct SigningKey &key)
{
    if (_signing_storage.size() < sizeof(key)) {
        return false;
    }
    return _signing_storage.write_block(0, &key, sizeof(key));
}

bool GCS_MAVLINK::signing_key_load(struct SigningKey &key)
{
    if (_signing_storage.size() < sizeof(key)) {
        return false;
    }
    if (!_signing_storage.read_block(&key, 0, sizeof(key))) {
        return false;
    }
    if (key.magic != SIGNING_KEY_MAGIC) {
        return false;
    }
    return true;
}

/*
  handle a setup_signing message
 */
void GCS_MAVLINK::handle_setup_signing(const mavlink_message_t &msg) const
{
    // setting up signing key when armed generally not useful /
    // possibly not a good idea
    if (hal.util->get_soft_armed()) {
        send_text(MAV_SEVERITY_WARNING, "ERROR: Won't setup signing when armed");
        return;
    }

    // Vortex (F-7): only over USB or a link that checks signatures
    if (!signing_setup_allowed(msg)) {
        // told on every link, so the operator sees the attempt
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Signing setup refused on MAV%u", unsigned(chan) + 1);
        return;
    }

    // decode
    mavlink_setup_signing_t packet;
    mavlink_msg_setup_signing_decode(&msg, &packet);

    struct SigningKey key {};
    key.magic = SIGNING_KEY_MAGIC;
    key.timestamp = packet.initial_timestamp;
    memcpy(key.secret_key, packet.secret_key, 32);

    if (!signing_key_save(key)) {
        send_text(MAV_SEVERITY_WARNING, "ERROR: Failed to save signing key");
        return;
    }

    // activate it immediately on all links:
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        GCS_MAVLINK *backend = gcs().chan(i);
        if (backend == nullptr) {
            return;
        }
        backend->load_signing_key();
    }
}


/*
  Vortex: is a signing key stored? Mirrors load_signing_key: a key and
  timestamp that are all zero mean signing is off.
 */
bool GCS_MAVLINK::signing_key_provisioned()
{
    struct SigningKey key;
    if (!signing_key_load(key)) {
        return false;
    }
    if (key.timestamp != 0) {
        return true;
    }
    for (const uint8_t b : key.secret_key) {
        if (b != 0) {
            return true;
        }
    }
    return false;
}

/*
  Vortex (F-5): with signing provisioned, only the declared ports may
  carry a MAVLink channel that accepts unsigned messages: the companion
  computer's (MAV_CC_PORT), a MAVLink 1 ADS-B receiver's
  (MAV_ADSB_PORT) and the payload boards' (MAV_PAY_PORTS, Vortex F-9,
  restricted in GCS_Payload.cpp). A channel is exempt if MAVn_OPTIONS bit 0 is set now
  (it takes effect at the next boot) or if no key is loaded for it now
  (bit 0 was set at boot). The port, not the channel number, is compared:
  enabling MAVLink on another serial or network port renumbers the
  channels, which would move an exemption onto the wrong link.
 */
bool GCS::signing_exemption_prearm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    if (!GCS_MAVLINK::signing_key_provisioned()) {
        // no signing, so nothing is exempt from it
        return true;
    }
    // channel 0 (USB on a flight controller) always accepts unsigned messages
    for (uint8_t i=1; i<_num_gcs; i++) {
        const GCS_MAVLINK *c = _chan[i];
        if (c == nullptr) {
            continue;
        }
        const bool exempt = c->option_enabled(GCS_MAVLINK::Option::MAVLINK2_SIGNING_DISABLED) || !c->signing_enabled();
        if (!exempt) {
            continue;
        }
        const int16_t port = (c->uartstate != nullptr) ? int16_t(c->uartstate->idx) : -1;
        if (port >= 0 && (port == mav_cc_port.get() || port == mav_adsb_port.get())) {
            continue;
        }
        if (port > 0 && port <= 31 && (payload_ports_live() & (1UL << port)) != 0) {
            // Vortex F-9. F-18: the value now, as for the other two
            // ports: this check tells the state at the next boot
            continue;
        }
        if (port >= 20) {
            hal.util->snprintf(failure_msg, failure_msg_len, "MAV%u unsigned, NET_P%d not exempt port", unsigned(i+1), int(port - 20));
        } else {
            hal.util->snprintf(failure_msg, failure_msg_len, "MAV%u unsigned, SERIAL%d not exempt port", unsigned(i+1), int(port));
        }
        return false;
    }
    return true;
}

/*
  Vortex F-18: with no signing key, each radio that knows the system id
  can command the vehicle. A vehicle with a companion port is a fleet
  vehicle and must have a key.
 */
bool GCS_MAVLINK::signing_key_warning_due(int8_t cc_port, bool station_seen, bool key_stored)
{
    return cc_port >= 0 && station_seen && !key_stored;
}

/*
  The check runs one time after boot, when the first station is there: a
  text before that reaches nobody. The text does not depend on the pre-arm
  checks and does not stop an arm.
 */
void GCS::signing_key_warning()
{
    if (signing_key_checked || companion_port() < 0 || sysid_mygcs_last_seen_time_ms() == 0) {
        return;
    }
    signing_key_checked = true;
    if (GCS_MAVLINK::signing_key_warning_due(companion_port(), true, GCS_MAVLINK::signing_key_provisioned())) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "No MAVLink signing key: links are not protected");
    }
}

/*
  the messages that a link with a signing key accepts with no signature: the
  link state of a telemetry radio
 */
static const uint32_t accept_list[] = {
    MAVLINK_MSG_ID_RADIO_STATUS,
    MAVLINK_MSG_ID_RADIO
};

bool GCS_MAVLINK::accepts_unsigned(uint32_t msgid)
{
    for (const uint32_t accepted : accept_list) {
        if (accepted == msgid) {
            return true;
        }
    }
    return false;
}

/*
  Vortex: true if the header that the reader has now is not the header of a
  message that a link with signatures can use.

  A byte in a message can look like the start of a message. This function
  examines the length and the id of each header at once:

  - MAVLink 1 has no signature. The link accepts only the messages of
    accept_list, and they have one length;
  - a known MAVLink 2 message must have the flag of a signature, or be in
    accept_list;
  - an id that is not known stays if it has 16 bits or less: a script or
    the forward option can use it. A wrong header has a random id
    of 24 bits.
 */
static bool false_start(const mavlink_message_t &rxmsg, const mavlink_status_t &rxstatus)
{
    const bool mavlink1 = (rxstatus.flags & MAVLINK_STATUS_FLAG_IN_MAVLINK1) != 0;
    switch (rxstatus.parse_state) {
    case MAVLINK_PARSE_STATE_GOT_COMPAT_FLAGS:
        // for MAVLink 1 the last byte was the length
        return mavlink1 && rxmsg.len != MAVLINK_MSG_ID_RADIO_STATUS_LEN && rxmsg.len != MAVLINK_MSG_ID_RADIO_LEN;
    case MAVLINK_PARSE_STATE_GOT_MSGID3:
    case MAVLINK_PARSE_STATE_GOT_PAYLOAD:
        if (rxstatus.packet_idx != 0) {
            // an earlier byte completed the header
            return false;
        }
        break;
    default:
        return false;
    }
    if (GCS_MAVLINK::accepts_unsigned(rxmsg.msgid)) {
        return false;
    }
    if (mavlink1) {
        return true;
    }
    if (mavlink_get_msg_entry(rxmsg.msgid) == nullptr) {
        return rxmsg.msgid > UINT16_MAX;
    }
    return (rxmsg.incompat_flags & MAVLINK_IFLAG_SIGNED) == 0;
}

uint8_t GCS_MAVLINK::frame_char(mavlink_message_t &rxmsg, mavlink_status_t &rxstatus, bool needs_signature,
                                uint8_t c, mavlink_message_t &msg, mavlink_status_t &status)
{
    const uint8_t framing = mavlink_frame_char_buffer(&rxmsg, &rxstatus, c, &msg, &status);
    if (!needs_signature || !false_start(rxmsg, rxstatus)) {
        return framing;
    }
    // the reader looks for a start sign again. This byte can be one
    rxstatus.parse_state = MAVLINK_PARSE_STATE_IDLE;
    return mavlink_frame_char_buffer(&rxmsg, &rxstatus, c, &msg, &status);
}

/*
  Vortex: channel 0 (USB on a flight controller) accepts each message with no
  signature, and a link with no loaded key checks nothing. The two inputs
  are the same as in the check of the MAVLink library
  (accept_unsigned_callback and the signing pointer).
 */
bool GCS_MAVLINK::link_needs_signature(bool channel_0, bool key_loaded)
{
    return key_loaded && !channel_0;
}

/*
  callback to accept unsigned (or incorrectly signed) packets
 */
extern "C" {

static bool accept_unsigned_callback(const mavlink_status_t *status, uint32_t msgId)
{
    if (status == mavlink_get_channel_status(MAVLINK_COMM_0)) {
        // always accept channel 0, assumed to be secure channel. This
        // is USB on ChibiOS boards
        return true;
    }
    return GCS_MAVLINK::accepts_unsigned(msgId);
}
}

/*
  load signing key
 */
void GCS_MAVLINK::load_signing_key(void)
{
    struct SigningKey key;
    if (option_enabled(Option::MAVLINK2_SIGNING_DISABLED)) {
        // Vortex F-18: this link does not check signatures. It is an
        // unsigned link until the next boot (GCS_Companion.cpp). The
        // class and the signature check agree: both change only here
        // and at boot
        unsigned_seen = true;
        return;
    }
    if (!signing_key_load(key)) {
        return;
    }
    memcpy(signing.secret_key, key.secret_key, 32);
    signing.link_id = (uint8_t)chan;
    // use a timestamp 1 minute past the last recorded
    // timestamp. Combined with saving the key once every 30s this
    // prevents a window for replay attacks
    signing.timestamp = key.timestamp + 60UL * 100UL * 1000UL;
    signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    signing.accept_unsigned_callback = accept_unsigned_callback;

    // if timestamp and key are all zero then we disable signing
    bool all_zero = (key.timestamp == 0);
    for (uint8_t i=0; i<sizeof(key.secret_key); i++) {
        if (signing.secret_key[i] != 0) {
            all_zero = false;
            break;
        }
    }
    if (all_zero) {
        // disable signing
        _channel_status.signing = nullptr;
        _channel_status.signing_streams = nullptr;
    } else {
        _channel_status.signing = &signing;
        _channel_status.signing_streams = &signing_streams;
    }
}

/*
  update signing timestamp. This is called when we get GPS lock
  timestamp_usec is since 1/1/1970 (the epoch)
 */
void GCS_MAVLINK::update_signing_timestamp(uint64_t timestamp_usec)
{
    uint64_t signing_timestamp = (timestamp_usec / (1000*1000ULL));
    // this is the offset from 1/1/1970 to 1/1/2015
    const uint64_t epoch_offset = 1420070400;
    if (signing_timestamp > epoch_offset) {
        signing_timestamp -= epoch_offset;
    }

    // convert to 10usec units
    signing_timestamp *= 100 * 1000ULL;

    // increase signing timestamp on any links that have signing
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
        mavlink_status_t *status = mavlink_get_channel_status(chan);
        if (status && status->signing && status->signing->timestamp < signing_timestamp) {
            status->signing->timestamp = signing_timestamp;
        }
    }

    // save to stable storage
    save_signing_timestamp(true);
}


/*
  save the signing timestamp periodically
 */
void GCS_MAVLINK::save_signing_timestamp(bool force_save_now)
{
    uint32_t now = AP_HAL::millis();
    // we save the timestamp every 30s, unless forced by a GPS update
    if (!force_save_now &&  now - last_signing_save_ms < 30*1000UL) {
        return;
    }

    last_signing_save_ms = now;

    struct SigningKey key;
    if (!signing_key_load(key)) {
        return;
    }
    bool need_save = false;

    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        mavlink_channel_t chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
        const mavlink_status_t *status = mavlink_get_channel_status(chan);
        if (status && status->signing && status->signing->timestamp > key.timestamp) {
            key.timestamp = status->signing->timestamp;
            need_save = true;
        }
    }
    if (need_save) {
        // save updated key
        signing_key_save(key);
    }
}

/*
  return true if signing is enabled on this channel
 */
bool GCS_MAVLINK::signing_enabled(void) const
{
    const mavlink_status_t *status = mavlink_get_channel_status(chan);
    if ((status != nullptr) && status->signing && (status->signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING)) {
        return true;
    }
    return false;
}
#endif  // AP_MAVLINK_SIGNING_ENABLED

/*
  return packet overhead in bytes for a channel
 */
uint8_t GCS_MAVLINK::packet_overhead_chan(mavlink_channel_t chan)
{
    /*
      reserve 100 bytes for parameters when a GCS fails to fetch a
      parameter due to lack of buffer space. The reservation lasts 2
      seconds
     */
    uint8_t reserved_space = 0;
    if (reserve_param_space_start_ms != 0 &&
        AP_HAL::millis() - reserve_param_space_start_ms < 2000) {
        reserved_space = 100;
    } else {
        reserve_param_space_start_ms = 0;
    }
    
    const mavlink_status_t *status = mavlink_get_channel_status(chan);
    if ((status != nullptr) && status->signing && (status->signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING)) {
        return MAVLINK_NUM_NON_PAYLOAD_BYTES + MAVLINK_SIGNATURE_BLOCK_LEN + reserved_space;
    }
    return MAVLINK_NUM_NON_PAYLOAD_BYTES + reserved_space;
}

#if !AP_MAVLINK_SIGNING_ENABLED

void GCS_MAVLINK::handle_setup_signing(const mavlink_message_t &msg) const
{
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Signing is not enabled in this firmware");
}

bool GCS_MAVLINK::link_needs_signature(bool channel_0, bool key_loaded)
{
    return false;
}

uint8_t GCS_MAVLINK::frame_char(mavlink_message_t &rxmsg, mavlink_status_t &rxstatus, bool needs_signature,
                                uint8_t c, mavlink_message_t &msg, mavlink_status_t &status)
{
    return mavlink_frame_char_buffer(&rxmsg, &rxstatus, c, &msg, &status);
}

#endif  // !AP_MAVLINK_SIGNING_ENABLED

#endif  // HAL_GCS_ENABLED
