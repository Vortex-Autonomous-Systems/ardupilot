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

/// @file	MAVLink_routing.h
/// @brief	handle routing of MAVLink packets by sysid/componentid

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include <stdio.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include "GCS.h"
#include "MAVLink_routing.h"

#include <AP_ADSB/AP_ADSB.h>

extern const AP_HAL::HAL& hal;

#define ROUTING_DEBUG 0

// constructor
MAVLink_routing::MAVLink_routing(void) : num_routes(0) {}

/*
  Vortex F-18 (S-79): the forward rules. Returns true if the vehicle can
  forward msg, from a source of class source, to a link of class
  out_class.

  The signing key is never forwarded: each vehicle gets its key on its own
  link. Nothing is forwarded to the ADS-B receiver's link. A frame from an
  unrestricted source has no other rule here. For a restricted source,
  the message id, the identity of the sender, the target system and the
  class of the out link must all be on the list of its class. Each other
  frame stays on its link.

  target_system is the target system of msg, 0 for a broadcast, -1 if
  the message has no target system. to_station is true if that system is
  the station.

  The lines between VORTEX-TABLE-BEGIN and VORTEX-TABLE-END have one
  message or command on each line. Scripts read them.
 */
bool GCS_MAVLINK::forward_allowed(SourceClass source,
                                  const mavlink_message_t &msg,
                                  int16_t target_system,
                                  bool to_station,
                                  SourceClass out_class)
{
    if (msg.msgid == MAVLINK_MSG_ID_SETUP_SIGNING) {
        return false;
    }
    if (out_class == SourceClass::ADSB) {
        return false;
    }
    const bool to_all = target_system <= 0;

    switch (source) {
    case SourceClass::UNRESTRICTED:
        return true;

    case SourceClass::COMPANION:
        // only a frame with the identity of the companion goes to a
        // different link. Thus a board or a station always sees the
        // true class of the sender
        if (!companion_identity_valid(msg)) {
            return false;
        }
        switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT:
            // also to a payload board, which must know that the
            // companion operates
            return true;
        // VORTEX-TABLE-BEGIN forward-companion-station
        case MAVLINK_MSG_ID_STATUSTEXT:
        case MAVLINK_MSG_ID_CAMERA_INFORMATION:
        case MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION:
        case MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS:
        case MAVLINK_MSG_ID_GIMBAL_MANAGER_INFORMATION:
        case MAVLINK_MSG_ID_GIMBAL_MANAGER_STATUS:
        // VORTEX-TABLE-END forward-companion-station
            return out_class == SourceClass::UNRESTRICTED;
        // VORTEX-TABLE-BEGIN forward-companion-station-target
        case MAVLINK_MSG_ID_COMMAND_ACK:
        case MAVLINK_MSG_ID_TUNNEL:
        // VORTEX-TABLE-END forward-companion-station-target
            return out_class == SourceClass::UNRESTRICTED && (to_all || to_station);
        case MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL:
        case MAVLINK_MSG_ID_COMMAND_LONG:
            // to a payload board only, and only from an onboard-computer
            // component id: the commands of the board and the messages
            // of its update (CR-0007). The board checks the signature of
            // its new image
            if (out_class != SourceClass::PAYLOAD ||
                msg.compid < MAV_COMP_ID_ONBOARD_COMPUTER ||
                msg.compid > MAV_COMP_ID_ONBOARD_COMPUTER + 3) {
                return false;
            }
            if (msg.msgid == MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL) {
                return true;
            }
            switch (mavlink_msg_command_long_get_command(&msg)) {
            // VORTEX-TABLE-BEGIN forward-companion-payload-commands
            case MAV_CMD_USER_1:            // the lights request
            case MAV_CMD_USER_2:            // the status of the board
            case MAV_CMD_USER_4:            // the install of the new image
            case MAV_CMD_REQUEST_MESSAGE:   // AUTOPILOT_VERSION: the image and its key
            // VORTEX-TABLE-END forward-companion-payload-commands
                return true;
            default:
                return false;
            }
        default:
            break;
        }
        return false;

    case SourceClass::PAYLOAD:
        // the source of a payload board's frame is already checked
        // (GCS_Payload.cpp). Its frames go to the station and the
        // companion only, and never to a different system. So the vehicle
        // signs again only these messages, and never for a second vehicle
        if (out_class != SourceClass::UNRESTRICTED && out_class != SourceClass::COMPANION) {
            return false;
        }
        if (!to_all && !to_station && target_system != mavlink_system.sysid) {
            return false;
        }
        switch (msg.msgid) {
        // VORTEX-TABLE-BEGIN forward-payload
        case MAVLINK_MSG_ID_HEARTBEAT:
        case MAVLINK_MSG_ID_STATUSTEXT:
        case MAVLINK_MSG_ID_COMMAND_ACK:
        case MAVLINK_MSG_ID_NAMED_VALUE_INT:
        case MAVLINK_MSG_ID_PARAM_VALUE:
        case MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL:
        case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
        // VORTEX-TABLE-END forward-payload
            return true;
        default:
            break;
        }
        return false;

    case SourceClass::ADSB:
        // the vehicle sends the traffic with its own stream
        return false;

    case SourceClass::UNSIGNED:
        return msg.msgid == MAVLINK_MSG_ID_HEARTBEAT && out_class != SourceClass::PAYLOAD;
    }
    return false;
}

/*
  forward a MAVLink message to the right port. This also
  automatically learns the route for the sender if it is not
  already known.
  
  This returns true if the message should be processed locally

  Theory of MAVLink routing:

  When a flight controller receives a message it should process it
  locally if any of these conditions hold:

    1a) the message has no target_system field

    1b) the message has a target_system of zero

    1c) the message has the flight controllers target system and has no
       target_component field

    1d) the message has the flight controllers target system and has
       the flight controllers target_component 

    1e) the message has the flight controllers target system and the
        flight controller has not seen any messages on any of its links
        from a system that has the messages
        target_system/target_component combination

  When a flight controller receives a message it should forward it
  onto another different link if any of these conditions hold for that
  link: 

    2a) the message has no target_system field

    2b) the message has a target_system of zero

    2c) the message does not have the flight controllers target_system
        and the flight controller has seen a message from the messages
        target_system on the link

    2d) the message has the flight controllers target_system and has a
        target_component field and the flight controllers has seen a
        message from the target_system/target_component combination on
        the link

Note: This proposal assumes that ground stations will not send command
packets to a non-broadcast destination (sysid/compid combination)
until they have received at least one package from that destination
over the link. This is essential to prevent a flight controller from
acting on a message that is not meant for it. For example, a PARAM_SET
cannot be sent to a specific sysid/compid combination until the GCS
has seen a packet from that sysid/compid combination on the link. 

The GCS must also reset what sysid/compid combinations it has seen on
a link when it sees a SYSTEM_TIME message with a decrease in
time_boot_ms from a particular sysid/compid. That is essential to
detect a reset of the flight controller, which implies a reset of its
routing table.

*/
bool MAVLink_routing::check_and_forward(uint8_t framing_status,
                                        GCS_MAVLINK &in_link,
                                        const mavlink_message_t &msg)
{
    // handle the case of loopback of our own messages, due to
    // incorrect serial configuration.
    if (msg.sysid == mavlink_system.sysid &&
        msg.compid == mavlink_system.compid) {
        return false;  // do not process locally
    }

    switch (framing_status) {
    case MAVLINK_FRAMING_OK:
        break;
    case MAVLINK_FRAMING_BAD_CRC:
        // Vortex F-18: never for a restricted source
        if (in_link.source_class(msg) == GCS_MAVLINK::SourceClass::UNRESTRICTED &&
            in_link.option_enabled(GCS_MAVLINK::Option::FORWARD_BAD_CRC) &&
            msg.msgid != MAVLINK_MSG_ID_RADIO &&
            msg.msgid != MAVLINK_MSG_ID_RADIO_STATUS &&
            msg.msgid != MAVLINK_MSG_ID_ADSB_VEHICLE) {
            forward(in_link, msg);
        }
        return false;  // do not process locally
    case MAVLINK_FRAMING_BAD_SIGNATURE:
    default:
        return false;  // do not process locally
    }

#if HAL_SOLO_GIMBAL_ENABLED
    // check if a Gopro is connected. If yes, we allow the routing
    // of mavlink messages to a private channel (Solo Gimbal case)
    if (!gopro_status_check && (msg.msgid == MAVLINK_MSG_ID_GOPRO_HEARTBEAT)) {
       gopro_status_check = true;
       GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "GoPro in Solo gimbal detected");
    }
#endif // HAL_SOLO_GIMBAL_ENABLED

    // learn new routes including private channels
    // so that find_mav_type works for all channels
    learn_route(in_link, msg);

    if (msg.msgid == MAVLINK_MSG_ID_RADIO ||
        msg.msgid == MAVLINK_MSG_ID_RADIO_STATUS) {
        // don't forward RADIO packets
        return true;
    }

    const bool from_private_channel = in_link.is_private();

    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        // heartbeat needs special handling
        if (!from_private_channel) {
            handle_heartbeat(in_link, msg);
        }
        return true;
    }

    /*
     * Note that if you are looking at handling routing especially for
     * certain packets here then you may need to add your message to
     * the list of IDs we will not forward *even if* the option to
     * send bad-CRC packets has been set (this is in a switch
     * statement, above).
     */

#if HAL_ADSB_ENABLED
    if (msg.msgid == MAVLINK_MSG_ID_ADSB_VEHICLE) {
        // if enabled ADSB packets are not forwarded, they have their own stream rate
        const AP_ADSB *adsb = AP::ADSB();
        if ((adsb != nullptr) && (adsb->enabled())) {
            return true;
        }
    }
#endif

    return forward(in_link, msg);
}

bool MAVLink_routing::forward(GCS_MAVLINK &in_link,
                              const mavlink_message_t &msg)
{
    // extract the targets for this packet
    int16_t target_system = -1;
    int16_t target_component = -1;
    get_targets(msg, target_system, target_component);

    bool broadcast_system = (target_system == 0 || target_system == -1);
    bool broadcast_component = (target_component == 0 || target_component == -1);
    bool match_system = broadcast_system || (target_system == mavlink_system.sysid);
    bool match_component = match_system && (broadcast_component || 
                                            (target_component == mavlink_system.compid));
    bool process_locally = match_system && match_component;

    if (msg.msgid == MAVLINK_MSG_ID_SETUP_SIGNING) {
        // Vortex F-18: the signing key is never forwarded, and a key for
        // a different component is not the key of this vehicle
        return process_locally;
    }

    // Vortex F-18: the class of the source selects the forward rules
    const GCS_MAVLINK::SourceClass source = in_link.source_class(msg);
    const bool to_station = target_system > 0 && gcs().sysid_is_gcs(uint8_t(target_system));

    // don't ever forward data from a private channel
    // unless a Gopro camera is connected to a Solo gimbal
    const bool from_private_channel = in_link.is_private();
    bool should_process_locally = from_private_channel;
#if HAL_SOLO_GIMBAL_ENABLED
    if (gopro_status_check) {
        should_process_locally = false;
    }
#endif
    if (should_process_locally) {
        return process_locally;
    }

    if (process_locally && !broadcast_system && !broadcast_component) {
        // nothing more to do - it can only be for us
        return true;
    }

    // forward on any channels matching the targets
    bool forwarded = false;
    bool sent_to_chan[MAVLINK_COMM_NUM_BUFFERS];
    memset(sent_to_chan, 0, sizeof(sent_to_chan));
    for (uint8_t i=0; i<num_routes; i++) {

        // Skip if channel is private and the target system or component IDs do not match
        GCS_MAVLINK *out_link = gcs().chan(routes[i].channel);
        if (out_link == nullptr) {
            // this is bad
            continue;
        }
        // Vortex F-18: the forward rules for a restricted source, and
        // nothing to the ADS-B receiver's link
        if (!GCS_MAVLINK::forward_allowed(source, msg, target_system, to_station, out_link->link_class())) {
            continue;
        }
        if (out_link->is_private() &&
            (target_system != routes[i].sysid ||
             target_component != routes[i].compid)) {
            continue;
        }
        // Vortex F-9: to a payload board's link only frames addressed to a
        // component on it, never a broadcast (GCS_Payload.cpp)
        if (out_link->is_payload_link() &&
            (target_system != routes[i].sysid ||
             target_component != routes[i].compid)) {
            continue;
        }

        if (broadcast_system || (target_system == routes[i].sysid &&
                                 (broadcast_component || 
                                  target_component == routes[i].compid ||
                                  !match_system))) {

            if (&in_link != out_link && !sent_to_chan[routes[i].channel]) {
                if (out_link->check_payload_size(msg.len)) {
#if ROUTING_DEBUG
                    ::printf("fwd msg %u from chan %u on chan %u sysid=%d compid=%d\n",
                             msg.msgid,
                             (unsigned)in_link.get_chan(),
                             (unsigned)routes[i].channel,
                             (int)target_system,
                             (int)target_component);
#endif
                    resend(in_link, routes[i].channel, msg);
                }
                sent_to_chan[routes[i].channel] = true;
                forwarded = true;
            }
        }
    }

    if (source != GCS_MAVLINK::SourceClass::UNRESTRICTED) {
        // Vortex F-18: a frame from a restricted source that has a
        // different target component is never processed here, also when
        // no route to that component exists
        return process_locally;
    }

    if ((!forwarded && match_system) ||
        broadcast_system) {
        process_locally = true;
    }

    return process_locally;
}

/*
  send a MAVLink message to all components with this vehicle's system id

  This is a no-op if no routes to components have been learned
*/
void MAVLink_routing::send_to_components(uint32_t msgid, const char *pkt, uint8_t pkt_len)
{
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msgid);
    if (entry == nullptr) {
        return;
    }
    send_to_components(pkt, entry, pkt_len);
}

void MAVLink_routing::send_to_components(const char *pkt, const mavlink_msg_entry_t *entry, const uint8_t pkt_len)
{
    bool sent_to_chan[MAVLINK_COMM_NUM_BUFFERS] {};

    // check learned routes
    for (uint8_t i=0; i<num_routes; i++) {
        if (routes[i].sysid != mavlink_system.sysid) {
            // our system ID hasn't been seen on this link
            continue;
        }
        if (sent_to_chan[routes[i].channel]) {
            // we've already send it on this link
            continue;
        }
        const GCS_MAVLINK *out_link = gcs().chan(routes[i].channel);
        if (out_link != nullptr && out_link->is_payload_link()) {
            // Vortex F-9: a broadcast to this vehicle's components is not
            // for a payload board (GCS_Payload.cpp)
            continue;
        }
        if (comm_get_txspace(routes[i].channel) <
            ((uint16_t)entry->max_msg_len) + GCS_MAVLINK::packet_overhead_chan(routes[i].channel)) {
            // it doesn't fit on this channel
            continue;
        }
#if ROUTING_DEBUG
        ::printf("send msg %u on chan %u sysid=%u compid=%u\n",
                 entry->msgid,
                 (unsigned)routes[i].channel,
                 (unsigned)routes[i].sysid,
                 (unsigned)routes[i].compid);
#endif
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        if (entry->max_msg_len > pkt_len) {
            AP_HAL::panic("Passed packet message length (%u > %u)",
                          entry->max_msg_len, pkt_len);
        }
#endif
        _mav_finalize_message_chan_send(routes[i].channel,
                                        entry->msgid,
                                        pkt,
                                        entry->min_msg_len,
                                        MIN(entry->max_msg_len, pkt_len),
                                        entry->crc_extra);
        sent_to_chan[routes[i].channel] = true;
    }
}

/*
  search for the first vehicle or component in the routing table with given mav_type and retrieve it's sysid, compid and channel
  returns true if a match is found
 */
bool MAVLink_routing::find_by_mavtype(uint8_t mavtype, uint8_t &sysid, uint8_t &compid, mavlink_channel_t &channel)
{
    // check learned routes
    for (uint8_t i=0; i<num_routes; i++) {
        if (routes[i].mavtype == mavtype) {
            sysid = routes[i].sysid;
            compid = routes[i].compid;
            channel = routes[i].channel;
            return true;
        }
    }

    // if we've reached we have not found the component
    return false;
}

/*
  search for the first vehicle or component in the routing table with given mav_type and component id and retrieve its sysid and channel
  returns true if a match is found
 */
bool MAVLink_routing::find_by_mavtype_and_compid(uint8_t mavtype, uint8_t compid, uint8_t &sysid, mavlink_channel_t &channel) const
{
    for (uint8_t i=0; i<num_routes; i++) {
        if ((routes[i].mavtype == mavtype) && (routes[i].compid == compid)) {
            sysid = routes[i].sysid;
            channel = routes[i].channel;
            return true;
        }
    }
    return false;
}

/*
  Vortex F-9 (payload-mcu-mavlink SPEC 2.1): send a forwarded frame on a
  channel.

  A frame from any link other than a payload board's goes out as
  received, with the same bytes and the signature it came with (or none).

  A payload board cannot sign, so its frames arrive unsigned, and a
  station that requires signing drops them. The vehicle checked their
  source on the payload port (GCS_Payload.cpp: this system id and a
  component id from 25 to 99) before it learned a route or forwarded
  anything. So the vehicle finalizes a copy again for the out channel,
  with the board's sysid and compid, the out channel's sequence and, if
  the out channel signs, the out channel's signature. That signature
  says only "it came from the payload port of this vehicle"; the content
  stays the board's advice.

  A channel that sends MAVLink 1 cannot sign, and a MAVLink 1 finalize
  would change the framing, so on such a channel the frame goes out as
  received. A message that this build does not know (no CRC extra) is
  not forwarded from a payload board's link.
 */
void MAVLink_routing::resend(const GCS_MAVLINK &in_link, mavlink_channel_t out_chan, const mavlink_message_t &msg)
{
    if (!in_link.is_payload_link()) {
        _mavlink_resend_uart(out_chan, &msg);
        return;
    }
    mavlink_status_t *out_status = mavlink_get_channel_status(out_chan);
    if (out_status == nullptr || (out_status->flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) != 0) {
        _mavlink_resend_uart(out_chan, &msg);
        return;
    }
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msg.msgid);
    if (entry == nullptr) {
        return;
    }
    mavlink_message_t copy = msg;
    copy.incompat_flags &= ~MAVLINK_IFLAG_SIGNED;
    // Vortex F-18: the finalize changes the sequence number and the
    // signing timestamp of the out channel. Hold the lock of that channel
    // for the finalize and the send, as each other sender does
    WITH_SEMAPHORE(comm_chan_lock(out_chan));
    mavlink_finalize_message_buffer(&copy, msg.sysid, msg.compid, out_status,
                                    entry->min_msg_len, msg.len, entry->crc_extra);
    _mavlink_resend_uart(out_chan, &copy);
}

/*
  Vortex F-9: search for a component of this vehicle's system id that was
  learned on a payload board's link and retrieve its channel. A component
  with the same ids on another link (the companion's, for example) does
  not count.
 */
bool MAVLink_routing::find_payload_component(uint8_t compid, mavlink_channel_t &channel) const
{
    for (uint8_t i=0; i<num_routes; i++) {
        if (routes[i].sysid != mavlink_system.sysid || routes[i].compid != compid) {
            continue;
        }
        const GCS_MAVLINK *link = gcs().chan(routes[i].channel);
        if (link != nullptr && link->is_payload_link()) {
            channel = routes[i].channel;
            return true;
        }
    }
    return false;
}

/*
  Vortex F-18: true if the vehicle can learn a new route from msg, which
  arrived on in_link. The class of the link gives the limit:

  - the companion's link: only the identity of the companion (6 ids at
    most). The companion cannot pose as the station (S-121)
  - a payload board's link: 4 routes
  - the ADS-B receiver's link: 1 route
  - an unsigned link: 2 routes
 */
bool GCS_MAVLINK::route_allowed(SourceClass link, const mavlink_message_t &msg, uint8_t num_routes)
{
    switch (link) {
    case SourceClass::UNRESTRICTED:
        return true;
    case SourceClass::COMPANION:
        return companion_identity_valid(msg);
    case SourceClass::PAYLOAD:
        return num_routes < 4;
    case SourceClass::ADSB:
        return num_routes < 1;
    case SourceClass::UNSIGNED:
        return num_routes < 2;
    }
    return false;
}

bool MAVLink_routing::restricted_route_allowed(const GCS_MAVLINK &in_link, const mavlink_message_t &msg) const
{
    const mavlink_channel_t in_channel = in_link.get_chan();
    uint8_t count = 0;
    for (uint8_t i=0; i<num_routes; i++) {
        if (routes[i].channel == in_channel) {
            count++;
        }
    }
    return GCS_MAVLINK::route_allowed(in_link.link_class(), msg, count);
}

/*
  see if the message is for a new route and learn it
*/
void MAVLink_routing::learn_route(GCS_MAVLINK &in_link, const mavlink_message_t &msg)
{
    uint8_t i;
    if (msg.sysid == 0) {
        // don't learn routes to the broadcast system
        return;
    }
    if (msg.sysid == mavlink_system.sysid &&
        msg.compid == mavlink_system.compid) {
        // don't learn routes to ourself.  We know where we are.
        return;
    }
    if (msg.sysid == mavlink_system.sysid &&
        msg.compid == MAV_COMP_ID_ALL) {
        // don't learn routes to the broadcast component ID for our
        // own system id.  We should still broadcast these, but we
        // should also process them locally.
        return;
    }
    const mavlink_channel_t in_channel = in_link.get_chan();
    for (i=0; i<num_routes; i++) {
        if (routes[i].sysid == msg.sysid &&
            routes[i].compid == msg.compid &&
            routes[i].channel == in_channel) {
            if (routes[i].mavtype == 0 && msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                routes[i].mavtype = mavlink_msg_heartbeat_get_type(&msg);
            }
            break;
        }
    }
    if (i == num_routes && i<MAVLINK_MAX_ROUTES) {
        // Vortex F-18: a restricted link gets only a small number of
        // routes, so that it cannot fill the table
        if (!restricted_route_allowed(in_link, msg)) {
            return;
        }
        routes[i].sysid = msg.sysid;
        routes[i].compid = msg.compid;
        routes[i].channel = in_channel;
        if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
            routes[i].mavtype = mavlink_msg_heartbeat_get_type(&msg);
        }
        num_routes++;
#if ROUTING_DEBUG
        ::printf("learned route %u %u via %u\n",
                 (unsigned)msg.sysid,
                 (unsigned)msg.compid,
                 (unsigned)in_channel);
#endif
    }
}


/*
  special handling for heartbeat messages. To ensure routing
  propagation heartbeat messages need to be forwarded on all channels
  except channels where the sysid/compid of the heartbeat could come from
*/
void MAVLink_routing::handle_heartbeat(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    uint16_t mask = GCS_MAVLINK::active_channel_mask() & ~GCS_MAVLINK::private_channel_mask();

    // Vortex F-18: the class of the source selects the forward rules
    const GCS_MAVLINK::SourceClass source = link.source_class(msg);

    const mavlink_channel_t in_channel = link.get_chan();

    // don't send on the incoming channel. This should only matter if
    // the routing table is full
    mask &= ~(1U<<(in_channel-MAVLINK_COMM_0));
    
    // mask out channels that do not want the heartbeat to be forwarded
    mask &= ~no_route_mask;
    
    // mask out channels that are known sources for this sysid/compid
    for (uint8_t i=0; i<num_routes; i++) {
        if (routes[i].sysid == msg.sysid && routes[i].compid == msg.compid) {
            mask &= ~(1U<<((unsigned)(routes[i].channel-MAVLINK_COMM_0)));
        }
    }

    if (mask == 0) {
        // nothing to send to
        return;
    }

    // send on the remaining channels
    for (uint8_t i=0; i<MAVLINK_COMM_NUM_BUFFERS; i++) {
        if (mask & (1U<<i)) {
            mavlink_channel_t channel = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
            // Vortex F-18: the forward rules. A heartbeat has no target
            const GCS_MAVLINK *out_link = gcs().chan(channel);
            if (out_link == nullptr ||
                !GCS_MAVLINK::forward_allowed(source, msg, -1, false, out_link->link_class())) {
                continue;
            }
            if (comm_get_txspace(channel) >= ((uint16_t)msg.len) +
                GCS_MAVLINK::packet_overhead_chan(channel)) {
#if ROUTING_DEBUG
                ::printf("fwd HB from chan %u on chan %u from sysid=%u compid=%u\n",
                         (unsigned)in_channel,
                         (unsigned)channel,
                         (unsigned)msg.sysid,
                         (unsigned)msg.compid);
#endif
                resend(link, channel, msg);
            }
        }
    }
}


/*
  extract target sysid and compid from a message. int16_t is used so
  that the caller can set them to -1 and know when a sysid or compid
  target is found in the message
*/
void MAVLink_routing::get_targets(const mavlink_message_t &msg, int16_t &sysid, int16_t &compid)
{
    const mavlink_msg_entry_t *msg_entry = mavlink_get_msg_entry(msg.msgid);
    if (msg_entry == nullptr) {
        return;
    }
    if (msg_entry->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_SYSTEM) {
        sysid = _MAV_RETURN_uint8_t(&msg,  msg_entry->target_system_ofs);
    }
    if (msg_entry->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_COMPONENT) {
        compid = _MAV_RETURN_uint8_t(&msg,  msg_entry->target_component_ofs);
    }
}

#endif  // HAL_GCS_ENABLED
