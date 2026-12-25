/*
  Vortex: the test of the MAVLink reader on a link that needs signatures
  (GCS_MAVLINK::frame_char).

  The tests send regular traffic, remove one piece of the first message, and
  count the messages until the reader accepts messages again. A reader with no
  header check is the positive control.

  The frames come from this file and not from the MAVLink library. The
  bytes of a signature come from a simple generator with a fixed start. So
  each run has the same bytes. Tools/autotest has the test with the real
  signatures (VortexSignedOverRadioBridge).
 */
#include <AP_gtest.h>

#include <string.h>

#include <vector>

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// the code under test uses the gcs() singleton
GCS_Dummy _gcs;

#if HAL_GCS_ENABLED && AP_MAVLINK_SIGNING_ENABLED

// the functions of the reader are protected. This class opens them
class Access : public GCS_MAVLINK_Dummy
{
public:
    using GCS_MAVLINK_Dummy::GCS_MAVLINK_Dummy;
    using GCS_MAVLINK::frame_char;
    using GCS_MAVLINK::link_needs_signature;
};

typedef std::vector<uint8_t> Bytes;

static const uint8_t SYSID = 255;
static const uint8_t COMPID = 190;
static const uint8_t TIME_STAMP_LEN = 6;

// the largest message id of a script or of the forward option
static const uint32_t MAX_ID_16 = 65535;
// an id with 24 bits that no dialect has
static const uint32_t UNKNOWN_24 = 0x5AA55A;

// the bytes of the signatures
class Generator
{
public:
    explicit Generator(uint32_t seed) : x(seed) {}
    uint8_t byte()
    {
        x = x * 1103515245U + 12345U;
        return (x >> 16) & 0xFF;
    }
private:
    uint32_t x;
};

// the CRC of MAVLink, X.25
static uint16_t crc_x25(uint16_t crc, uint8_t byte)
{
    uint8_t t = byte ^ uint8_t(crc & 0xFF);
    t ^= uint8_t(t << 4);
    return uint16_t((crc >> 8) ^ (uint16_t(t) << 8) ^ (uint16_t(t) << 3) ^ (uint16_t(t) >> 4));
}

// With no insert(): GCC gives a warning for the insert of an empty range
static void append(Bytes &to, const Bytes &bytes)
{
    to.reserve(to.size() + bytes.size());
    for (const uint8_t byte : bytes) {
        to.push_back(byte);
    }
}

// add the CRC of the bytes after the start sign
static void add_crc(Bytes &frame, uint32_t msgid)
{
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msgid);
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < frame.size(); i++) {
        crc = crc_x25(crc, frame[i]);
    }
    crc = crc_x25(crc, entry != nullptr ? entry->crc_extra : 0);
    frame.push_back(crc & 0xFF);
    frame.push_back(crc >> 8);
}

static Bytes frame_v1(uint8_t msgid, const Bytes &payload, uint8_t seq)
{
    Bytes frame { 0xFE, uint8_t(payload.size()), seq, SYSID, COMPID, msgid };
    append(frame, payload);
    add_crc(frame, msgid);
    return frame;
}

static Bytes frame_v2(uint32_t msgid, const Bytes &payload, uint8_t seq)
{
    Bytes frame { 0xFD, uint8_t(payload.size()), 0, 0, seq, SYSID, COMPID,
                  uint8_t(msgid & 0xFF), uint8_t((msgid >> 8) & 0xFF), uint8_t(msgid >> 16) };
    append(frame, payload);
    add_crc(frame, msgid);
    return frame;
}

static Bytes frame_signed(uint32_t msgid, const Bytes &payload, uint8_t seq, const uint8_t (&stamp)[TIME_STAMP_LEN],
                          Generator &generator)
{
    Bytes frame { 0xFD, uint8_t(payload.size()), 1, 0, seq, SYSID, COMPID,
                  uint8_t(msgid & 0xFF), uint8_t((msgid >> 8) & 0xFF), uint8_t(msgid >> 16) };
    append(frame, payload);
    add_crc(frame, msgid);
    frame.push_back(0);     // the link id
    frame.insert(frame.end(), stamp, stamp + TIME_STAMP_LEN);
    for (uint8_t i = 0; i < 6; i++) {
        frame.push_back(generator.byte());
    }
    return frame;
}

// one port. With no key the MAVLink library accepts each signature, so the
// bytes of the generator are sufficient
class Link
{
public:
    explicit Link(bool _needs_signature, mavlink_signing_t *signing = nullptr) : needs_signature(_needs_signature)
    {
        rxstatus.signing = signing;
    }

    // the results of the reader that are not "incomplete"
    std::vector<uint8_t> send(const Bytes &data)
    {
        std::vector<uint8_t> results;
        for (const uint8_t c : data) {
            const uint8_t framing = Access::frame_char(rxmsg, rxstatus, needs_signature, c, msg, status);
            if (framing != MAVLINK_FRAMING_INCOMPLETE) {
                results.push_back(framing);
                if (framing == MAVLINK_FRAMING_OK) {
                    last_id = msg.msgid;
                    last_seq = msg.seq;
                }
            }
        }
        return results;
    }

    // true if the reader gave this message, and only this message
    bool gives(const Bytes &data, uint32_t msgid, uint8_t seq)
    {
        const std::vector<uint8_t> results = send(data);
        return results.size() == 1 && results[0] == MAVLINK_FRAMING_OK && last_id == msgid && last_seq == seq;
    }

    bool idle() const
    {
        return rxstatus.parse_state == MAVLINK_PARSE_STATE_IDLE || rxstatus.parse_state == MAVLINK_PARSE_STATE_UNINIT;
    }

    mavlink_message_t rxmsg {};
    mavlink_status_t rxstatus {};
    mavlink_message_t msg {};
    mavlink_status_t status {};
    uint32_t last_id = UINT32_MAX;
    uint8_t last_seq = 0;

private:
    const bool needs_signature;
};

// a read of FENCE_ENABLE for 1/1, and the heartbeat of a station
static const Bytes READ_PAYLOAD { 0xFF, 0xFF, 1, 1, 'F', 'E', 'N', 'C', 'E', '_', 'E', 'N', 'A', 'B', 'L', 'E' };
static const Bytes HEARTBEAT_PAYLOAD { 0, 0, 0, 0, 6, 8, 0, 0, 3 };
static const Bytes RADIO_PAYLOAD { 1, 0, 2, 0, 200, 190, 100, 10, 5 };

struct Item {
    uint32_t msgid;
    const Bytes *payload;
};
typedef std::vector<Item> Traffic;

static const Item PARAM_READ { MAVLINK_MSG_ID_PARAM_REQUEST_READ, &READ_PAYLOAD };
static const Item HEARTBEAT { MAVLINK_MSG_ID_HEARTBEAT, &HEARTBEAT_PAYLOAD };
static const Traffic TRAFFIC[] {
    { PARAM_READ },
    { HEARTBEAT },
    { PARAM_READ, HEARTBEAT },
};

static const uint8_t LOST_SIZES[] { 1, 2, 3, 5, 8, 13, 21, 34 };

// send messages with a constant time stamp. The first one has a gap of
// lost_len bytes at lost_at. Returns the number of the last message after the
// first one that did not arrive, 0 if each one arrived
static int last_not_received(const Traffic &traffic, const uint8_t (&stamp)[TIME_STAMP_LEN], bool needs_signature,
                             uint8_t lost_at, uint8_t lost_len, int messages)
{
    Link port { needs_signature };
    Generator generator { 1U + lost_at * 64U + lost_len };
    int last = 0;
    for (int i = 0; i <= messages; i++) {
        const Item &item = traffic[i % traffic.size()];
        Bytes frame = frame_signed(item.msgid, *item.payload, i, stamp, generator);
        if (i == 0) {
            frame.erase(frame.begin() + lost_at, frame.begin() + lost_at + lost_len);
            port.send(frame);
            continue;
        }
        const std::vector<uint8_t> results = port.send(frame);
        const bool received = !results.empty() && results.back() == MAVLINK_FRAMING_OK && port.last_seq == i;
        if (!received) {
            last = i;
        }
    }
    return last;
}

// the largest result for a lost piece at each place
static int worst_not_received(const Traffic &traffic, const uint8_t (&stamp)[TIME_STAMP_LEN], bool needs_signature,
                              int messages)
{
    Generator generator { 1 };
    const size_t len = frame_signed(traffic[0].msgid, *traffic[0].payload, 0, stamp, generator).size();
    int worst = 0;
    for (uint8_t at = 0; at < len; at++) {
        for (const uint8_t size : LOST_SIZES) {
            if (size_t(at) + size <= len) {
                worst = MAX(worst, last_not_received(traffic, stamp, needs_signature, at, size, messages));
            }
        }
    }
    return worst;
}

// The worst case of the calculation is 4 messages: a piece of the header is
// absent, and the reader takes a wrong length from the same message. That
// length has 8 bits, so it can hide a maximum of 280 bytes (9 messages)
static const int MAX_NOT_RECEIVED = 5;
static const int NUM_MESSAGES = 30;

// 0xFE and 0xFD at each place of the time stamp
TEST(SignedLinkReader, start_sign_at_each_place_of_the_time_stamp)
{
    for (const uint8_t sign : { 0xFE, 0xFD }) {
        for (uint8_t place = 0; place < TIME_STAMP_LEN; place++) {
            uint8_t stamp[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xBA, 0x55, 0x63, 0x22 };
            stamp[place] = sign;
            for (uint8_t i = 0; i < ARRAY_SIZE(TRAFFIC); i++) {
                EXPECT_LE(worst_not_received(TRAFFIC[i], stamp, true, NUM_MESSAGES), MAX_NOT_RECEIVED)
                    << "sign " << int(sign) << ", place " << int(place) << ", traffic " << int(i);
            }
        }
    }
}

// 0xFD in the time stamp, then a length and a correct flag (0 or 1)
TEST(SignedLinkReader, start_sign_with_correct_flags_in_the_time_stamp)
{
    for (const uint8_t flags : { 0, 1 }) {
        for (uint8_t place = 0; place < TIME_STAMP_LEN - 2; place++) {
            uint8_t stamp[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xBA, 0x55, 0x63, 0x22 };
            stamp[place] = 0xFD;
            stamp[place + 2] = flags;
            for (uint8_t i = 0; i < ARRAY_SIZE(TRAFFIC); i++) {
                EXPECT_LE(worst_not_received(TRAFFIC[i], stamp, true, NUM_MESSAGES), MAX_NOT_RECEIVED)
                    << "flags " << int(flags) << ", place " << int(place) << ", traffic " << int(i);
            }
        }
    }
}

// the positive control: with the same bytes, a reader with no header check
// has a different result. Thus the bytes of the tests above are sufficient
TEST(SignedLinkReader, positive_control_with_no_header_check)
{
    const uint8_t mavlink1[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xBA, 0xFE, 0x63, 0x22 };
    EXPECT_EQ(worst_not_received(TRAFFIC[0], mavlink1, false, NUM_MESSAGES), NUM_MESSAGES);
    EXPECT_EQ(worst_not_received(TRAFFIC[2], mavlink1, false, NUM_MESSAGES), NUM_MESSAGES);
    const uint8_t mavlink2_unsigned[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xFD, 0x55, 0x00, 0x22 };
    EXPECT_EQ(worst_not_received(TRAFFIC[0], mavlink2_unsigned, false, NUM_MESSAGES), NUM_MESSAGES);
    const uint8_t mavlink2_signed[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xFD, 0x55, 0x01, 0x22 };
    EXPECT_EQ(worst_not_received(TRAFFIC[0], mavlink2_signed, false, NUM_MESSAGES), NUM_MESSAGES);
}

// the bytes before a message have a start sign. The message arrives
TEST(SignedLinkReader, a_start_sign_directly_before_a_message)
{
    const uint8_t stamp[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xBA, 0x55, 0x63, 0x22 };
    const Bytes before[] {
        { 0xFE },                                               // the start of the message is the wrong length
        { 0xFE, 99 },                                           // not the length of a radio message
        { 0xFE, 9, 1, 2, 3, MAVLINK_MSG_ID_HEARTBEAT },         // the correct length, the wrong id
        { 0xFD, 200, 0, 0, 1, 2, 3, MAVLINK_MSG_ID_HEARTBEAT, 0, 0 },   // a known id with no signature
        { 0xFD, 200, 1, 0, 1, 2, 3, 0x5A, 0xA5, 0x5A },         // an id of 24 bits that is not known
        { 0xFD, 0, 0, 0, 1, 2, 3, MAVLINK_MSG_ID_HEARTBEAT, 0, 0 },     // no payload
        { 0xFD, 200, 1, 0, 1, 2, 3, 0x5A, 0xA5 },               // the start of the message ends the id
    };
    for (uint8_t i = 0; i < ARRAY_SIZE(before); i++) {
        Generator generator { 1 };
        const Bytes frame = frame_signed(MAVLINK_MSG_ID_PARAM_REQUEST_READ, READ_PAYLOAD, 7, stamp, generator);
        Link port { true };
        EXPECT_TRUE(port.send(before[i]).empty()) << "row " << int(i);
        EXPECT_TRUE(port.gives(frame, MAVLINK_MSG_ID_PARAM_REQUEST_READ, 7)) << "row " << int(i);
        // the positive control: a reader with no header check
        Link alone { false };
        alone.send(before[i]);
        EXPECT_FALSE(alone.gives(frame, MAVLINK_MSG_ID_PARAM_REQUEST_READ, 7)) << "row " << int(i);
    }
}

// a telemetry radio puts its link state between the messages, with MAVLink 1
// or MAVLink 2 and with no signature. Each message arrives
TEST(SignedLinkReader, the_link_state_of_a_radio)
{
    const uint8_t stamp[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xBA, 0xFE, 0x63, 0x22 };
    Generator generator { 1 };
    Link port { true };
    uint8_t seq = 0;
    for (const uint32_t msgid : { MAVLINK_MSG_ID_RADIO_STATUS, MAVLINK_MSG_ID_RADIO }) {
        EXPECT_TRUE(port.gives(frame_v1(msgid, RADIO_PAYLOAD, seq), msgid, seq));
        seq++;
        EXPECT_TRUE(port.gives(frame_signed(PARAM_READ.msgid, *PARAM_READ.payload, seq, stamp, generator), PARAM_READ.msgid, seq));
        seq++;
        EXPECT_TRUE(port.gives(frame_v2(msgid, RADIO_PAYLOAD, seq), msgid, seq));
        seq++;
        // MAVLink 2 does not send the zeros at the end of a payload
        EXPECT_TRUE(port.gives(frame_v2(msgid, { 1 }, seq), msgid, seq));
        seq++;
        EXPECT_TRUE(port.gives(frame_signed(PARAM_READ.msgid, *PARAM_READ.payload, seq, stamp, generator), PARAM_READ.msgid, seq));
        seq++;
    }
}

static bool callback(const mavlink_status_t *status, uint32_t msgid)
{
    return GCS_MAVLINK::accepts_unsigned(msgid);
}

// With a key, the MAVLink library itself accepts only the two radio messages
// with no signature. So the header check takes away no message that the link
// accepted
TEST(SignedLinkReader, the_library_accepts_the_same_messages)
{
    mavlink_signing_t signing {};
    signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
    signing.accept_unsigned_callback = callback;
    uint16_t known = 0;
    for (uint32_t msgid = 0; msgid <= MAX_ID_16; msgid++) {
        const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msgid);
        if (entry == nullptr) {
            continue;
        }
        known++;
        const bool radio = msgid == MAVLINK_MSG_ID_RADIO_STATUS || msgid == MAVLINK_MSG_ID_RADIO;
        EXPECT_EQ(GCS_MAVLINK::accepts_unsigned(msgid), radio) << msgid;
        const Bytes payload(entry->max_msg_len, 0x11);
        for (const bool needs_signature : { false, true }) {
            Link port2 { needs_signature, &signing };
            EXPECT_EQ(port2.gives(frame_v2(msgid, payload, 1), msgid, 1), radio) << msgid;
            if (msgid <= UINT8_MAX) {
                Link port1 { needs_signature, &signing };
                EXPECT_EQ(port1.gives(frame_v1(msgid, payload, 1), msgid, 1), radio) << msgid;
            }
        }
    }
    EXPECT_GT(known, 200);
}

// each known message with a signature arrives, with the shortest and the
// longest payload
TEST(SignedLinkReader, each_signed_message_arrives)
{
    const uint8_t stamp[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xBA, 0xFE, 0x63, 0x22 };
    Generator generator { 1 };
    Link port { true };
    uint8_t seq = 0;
    for (uint32_t msgid = 0; msgid <= 4 * MAX_ID_16; msgid++) {
        if (mavlink_get_msg_entry(msgid) == nullptr) {
            continue;
        }
        for (const uint8_t len : { 1, 255 }) {
            seq++;
            ASSERT_TRUE(port.gives(frame_signed(msgid, Bytes(len, 0xFE), seq, stamp, generator), msgid, seq))
                << msgid << ", " << int(len) << " bytes";
        }
    }
}

// an id that is not known goes to the scripts and to the forward option as a
// message with a bad CRC, if it has 16 bits or less
TEST(SignedLinkReader, an_id_that_is_not_known)
{
    uint32_t unknown_16 = MAX_ID_16;
    while (mavlink_get_msg_entry(unknown_16) != nullptr) {
        unknown_16--;
    }
    ASSERT_TRUE(mavlink_get_msg_entry(UNKNOWN_24) == nullptr);
    const std::vector<uint8_t> bad_crc { MAVLINK_FRAMING_BAD_CRC };
    Link port { true };
    EXPECT_EQ(port.send(frame_v2(unknown_16, HEARTBEAT_PAYLOAD, 1)), bad_crc);
    EXPECT_TRUE(port.send(frame_v2(UNKNOWN_24, HEARTBEAT_PAYLOAD, 1)).empty());
    EXPECT_TRUE(port.idle());
    Link alone { false };
    EXPECT_EQ(alone.send(frame_v2(UNKNOWN_24, HEARTBEAT_PAYLOAD, 1)), bad_crc);
}

// USB (channel 0) and a link with no key do not need signatures
TEST(SignedLinkReader, the_links_that_need_signatures)
{
    EXPECT_TRUE(Access::link_needs_signature(false, true));
    EXPECT_FALSE(Access::link_needs_signature(true, true));
    EXPECT_FALSE(Access::link_needs_signature(false, false));
    EXPECT_FALSE(Access::link_needs_signature(true, false));
}

// on a link that needs no signatures, each byte has the same result as in the
// MAVLink library: MAVLink 1, MAVLink 2, and bytes with no meaning
TEST(SignedLinkReader, no_change_on_the_other_links)
{
    const uint8_t stamp[TIME_STAMP_LEN] { 0xDB, 0xE4, 0xBA, 0xFE, 0x63, 0x22 };
    Generator generator { 1 };
    Bytes data;
    uint8_t complete = 0;
    for (uint8_t i = 0; i < 20; i++) {
        for (const Bytes &frame : {
                 frame_v1(MAVLINK_MSG_ID_HEARTBEAT, HEARTBEAT_PAYLOAD, i),
                 frame_v2(MAVLINK_MSG_ID_HEARTBEAT, HEARTBEAT_PAYLOAD, i),
                 frame_signed(PARAM_READ.msgid, *PARAM_READ.payload, i, stamp, generator),
             }) {
            append(data, frame);
        }
        for (uint8_t j = 0; j < i; j++) {
            const uint8_t byte = generator.byte();
            data.push_back(byte < 64 ? 0xFE : byte);
        }
    }
    Link port { false };
    mavlink_message_t rxmsg {}, msg {};
    mavlink_status_t rxstatus {}, status {};
    for (size_t i = 0; i < data.size(); i++) {
        const uint8_t expected = mavlink_frame_char_buffer(&rxmsg, &rxstatus, data[i], &msg, &status);
        const std::vector<uint8_t> results = port.send({ data[i] });
        ASSERT_EQ(results.empty() ? uint8_t(MAVLINK_FRAMING_INCOMPLETE) : results[0], expected) << "byte " << i;
        ASSERT_EQ(port.rxstatus.parse_state, rxstatus.parse_state) << "byte " << i;
        ASSERT_EQ(port.rxstatus.flags, rxstatus.flags) << "byte " << i;
        complete += expected == MAVLINK_FRAMING_OK ? 1 : 0;
    }
    EXPECT_GT(complete, 10);
}

#endif  // HAL_GCS_ENABLED && AP_MAVLINK_SIGNING_ENABLED

AP_GTEST_MAIN()
