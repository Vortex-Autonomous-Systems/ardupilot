/*
  Vortex F-18 (R1 to R5, R7): the test of the access model of the MAVLink
  sources: the companion, a payload board, the ADS-B receiver, an unsigned
  link and the station.

  The table access_model has each item that a restricted source can use,
  with its result in each state. It is a second list, written by hand: it
  does not come from GCS_Companion_Tables.h. The tests run the real gates
  for each message id, each command number and each mission item number,
  and compare the complete sets. One row that somebody adds or removes in
  the firmware thus makes a test fail. When a row changes on purpose,
  change the two lists in the same commit and give the ruling.

  The mode rule itself (R2) has its test in
  libraries/AP_ExternalControl/tests.
 */
#include <AP_gtest.h>

#include <ctype.h>
#include <fenv.h>
#include <float.h>
#include <math.h>
#include <string.h>

#include <algorithm>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include <AP_DDS/AP_DDS_config.h>
#include <AP_ExternalControl/AP_ExternalControl_config.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>
#include <AP_Rally/AP_Rally.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <GCS_MAVLink/GCS_Companion_Tables.h>
#include <GCS_MAVLink/GCS_Message_Time.h>
#include <GCS_MAVLink/MissionItemProtocol_Rally.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// the code under test uses the gcs() singleton
GCS_Dummy _gcs;

#if HAL_GCS_ENABLED

// the gates are protected functions with no state. This class opens them
class Access : public GCS_MAVLINK_Dummy
{
public:
    using GCS_MAVLINK_Dummy::GCS_MAVLINK_Dummy;
    using GCS_MAVLINK::CompanionState;
    using GCS_MAVLINK::GateResult;
    using GCS_MAVLINK::companion_state;
    using GCS_MAVLINK::restricted_message_gate;
    using GCS_MAVLINK::restricted_command_refused;
    using GCS_MAVLINK::upload_gives_way;
    using GCS_MAVLINK::change_text_due;
    using GCS_MAVLINK::command_needs_disarm;
    using GCS_MAVLINK::convert_COMMAND_LONG_loc_param;
#if AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED
    using GCS_MAVLINK::serial_control_waits;
#endif
    using GCS_MAVLINK::companion_mission_item_permitted;
    using GCS_MAVLINK::class_inputs;
    using GCS_MAVLINK::class_from_inputs;
    using GCS_MAVLINK::link_checks_no_signature;
#if AP_MAVLINK_SIGNING_ENABLED
    using GCS_MAVLINK::signing_key_warning_due;
#endif
};

typedef GCS_MAVLINK::SourceClass Source;
typedef Access::CompanionState State;
typedef Access::GateResult Gate;

static const uint8_t OWN_SYSID = 1;
static const uint8_t STATION_SYSID = 255;
static const uint8_t OTHER_SYSID = 2;
static const uint8_t COMPANION_COMPID = MAV_COMP_ID_ONBOARD_COMPUTER;

// ---------------------------------------------------------------------
// the states
// ---------------------------------------------------------------------

// a model of the mode rule (R2), with the mode numbers of Copter:
// 4 GUIDED, 5 LOITER, 6 RTL, 9 LAND, 17 BRAKE
static bool mode_on_ground(uint32_t mode)
{
    return mode == 4 || mode == 5 || mode == 6 || mode == 9 || mode == 17;
}
static bool mode_in_flight(uint32_t mode)
{
    return mode == 5 || mode == 6 || mode == 9 || mode == 17;
}
static bool mode_none(uint32_t mode)
{
    return false;
}
static bool mode_each(uint32_t mode)
{
    return true;
}

static const uint8_t NUM_STATES = 4;
static const char *const state_names[NUM_STATES] = {
    "disarmed", "disarmed, cut-off on", "armed", "armed, cut-off on"
};

// the time of the vehicle in each state: 100 s after the boot
static const uint64_t BOOT_US = 100000000ULL;

static State make_state(uint8_t index)
{
    State state {};
    state.landing_target_limited = true;
    state.boot_us = BOOT_US;
    state.armed = index >= 2;
    state.cut_off = (index % 2) == 1;
    state.gripper_locked = state.cut_off;
    state.bootloader_permitted = true;
    state.safety_mode_permitted = !state.cut_off;
    state.mission_permitted = !state.cut_off;
    state.disarm_permitted = true;
    if (state.cut_off) {
        state.mode_permitted = mode_none;
    } else {
        state.mode_permitted = state.armed ? mode_in_flight : mode_on_ground;
    }
    return state;
}

// ---------------------------------------------------------------------
// the access model: role x item
//
// The companion column has one character for each state: disarmed,
// disarmed with the cut-off on, armed, armed with the cut-off on. The
// other columns have one character: their rules do not use the state.
//
//   Y  permitted
//   F  not processed, the forward rules decide. No refusal counts
//   a  refused, with the negative answer of the protocol
//   t  refused, TEMPORARILY_REJECTED
//   -  refused (a command: DENIED)
//   Z  a parameter: only the value 0 is permitted
//
// The station can use each item: it is in no column. An item that is not
// in the table is "-" for each restricted source.
// ---------------------------------------------------------------------
enum class Kind : uint8_t {
    MESSAGE,
    COMMAND,
    MISSION_ITEM,       // refused with the negative answer if it is not in the table
    PARAMETER,          // the complete name
};

struct AccessRow {
    Kind kind;
    uint32_t number;
    const char *name;
    const char *companion;
    char payload;
    char adsb;
    char unsigned_link;
};

#define MSG(name, companion, payload, adsb, unsigned_link) \
    { Kind::MESSAGE, MAVLINK_MSG_ID_ ## name, #name, companion, payload, adsb, unsigned_link }
#define CMD(name, companion, payload, adsb, unsigned_link) \
    { Kind::COMMAND, MAV_CMD_ ## name, #name, companion, payload, adsb, unsigned_link }
#define ITEM(name) \
    { Kind::MISSION_ITEM, MAV_CMD_ ## name, #name, "YaYa", '-', '-', '-' }
#define PARAM(name, companion) \
    { Kind::PARAMETER, 0, name, companion, '-', '-', '-' }

static const AccessRow access_model[] = {
    //                              companion  payload  ADS-B  unsigned
    MSG(HEARTBEAT,                      "YYYY", 'Y',    'Y',    'Y'),
    MSG(SET_MODE,                       "Y-Y-", '-',    '-',    '-'),
    MSG(PARAM_REQUEST_READ,             "YYYY", '-',    '-',    'Y'),
    MSG(PARAM_REQUEST_LIST,             "YYYY", '-',    '-',    'Y'),
    MSG(PARAM_VALUE,                    "----", 'F',    '-',    '-'),
    MSG(PARAM_SET,                      "YYYY", '-',    '-',    'a'),
    MSG(MISSION_WRITE_PARTIAL_LIST,     "YaYa", '-',    '-',    'a'),
    MSG(MISSION_ITEM,                   "YaYa", '-',    '-',    '-'),
    MSG(MISSION_REQUEST,                "YYYY", '-',    '-',    '-'),
    MSG(MISSION_SET_CURRENT,            "Y-Y-", '-',    '-',    '-'),
    MSG(MISSION_REQUEST_LIST,           "YYYY", '-',    '-',    'Y'),
    MSG(MISSION_COUNT,                  "YaYa", '-',    '-',    'a'),
    MSG(MISSION_CLEAR_ALL,              "YaYa", '-',    '-',    'a'),
    MSG(MISSION_ACK,                    "YYYY", '-',    '-',    'Y'),
    MSG(MISSION_REQUEST_INT,            "YYYY", '-',    '-',    'Y'),
    MSG(REQUEST_DATA_STREAM,            "YYYY", '-',    '-',    '-'),
    MSG(MISSION_ITEM_INT,               "YaYa", '-',    '-',    '-'),
    MSG(COMMAND_INT,                    "YYYY", '-',    '-',    'Y'),
    MSG(COMMAND_LONG,                   "YYYY", 'F',    '-',    'Y'),
    MSG(COMMAND_ACK,                    "YYYY", 'Y',    '-',    '-'),
    MSG(RADIO_STATUS,                   "----", '-',    '-',    'Y'),
    MSG(FILE_TRANSFER_PROTOCOL,         "YYYY", 'F',    '-',    '-'),
    MSG(TIMESYNC,                       "YYYY", '-',    '-',    '-'),
    MSG(LOG_REQUEST_LIST,               "YYYY", '-',    '-',    '-'),
    MSG(LOG_REQUEST_DATA,               "YYYY", '-',    '-',    '-'),
    MSG(LOG_REQUEST_END,                "YYYY", '-',    '-',    '-'),
    MSG(AUTOPILOT_VERSION,              "----", 'F',    '-',    '-'),
    MSG(RADIO,                          "----", '-',    '-',    'Y'),
    MSG(AUTOPILOT_VERSION_REQUEST,      "YYYY", '-',    '-',    '-'),
    MSG(REMOTE_LOG_BLOCK_STATUS,        "YYYY", '-',    '-',    '-'),
    MSG(ADSB_VEHICLE,                   "----", '-',    'Y',    '-'),
    MSG(NAMED_VALUE_FLOAT,              "YYYY", '-',    '-',    '-'),
    MSG(NAMED_VALUE_INT,                "----", 'F',    '-',    '-'),
    MSG(STATUSTEXT,                     "YYYY", 'Y',    '-',    '-'),
    MSG(CAMERA_INFORMATION,             "YYYY", '-',    '-',    '-'),
    MSG(GIMBAL_MANAGER_INFORMATION,     "FFFF", '-',    '-',    '-'),
    MSG(GIMBAL_MANAGER_STATUS,          "FFFF", '-',    '-',    '-'),
    MSG(GIMBAL_MANAGER_SET_ATTITUDE,    "YYYY", '-',    '-',    '-'),
    MSG(GIMBAL_DEVICE_INFORMATION,      "YYYY", '-',    '-',    '-'),
    MSG(GIMBAL_DEVICE_ATTITUDE_STATUS,  "YYYY", '-',    '-',    '-'),
    MSG(GIMBAL_MANAGER_SET_PITCHYAW,    "YYYY", '-',    '-',    '-'),
    MSG(OBSTACLE_DISTANCE,              "YFYF", '-',    '-',    '-'),
    MSG(TRAJECTORY_REPRESENTATION_WAYPOINTS, "YFYF", '-', '-', '-'),
    MSG(TUNNEL,                         "FFFF", '-',    '-',    '-'),
    MSG(UAVIONIX_ADSB_TRANSCEIVER_HEALTH_REPORT, "----", '-', 'Y', '-'),
    MSG(LANDING_TARGET,                 "Y-Y-", '-',    '-',    '-'),

    CMD(SET_MESSAGE_INTERVAL,           "YYYY", '-',    '-',    'Y'),
    CMD(REQUEST_MESSAGE,                "YYYY", '-',    '-',    'Y'),
    CMD(GET_MESSAGE_INTERVAL,           "YYYY", '-',    '-',    '-'),
    CMD(REQUEST_AUTOPILOT_CAPABILITIES, "YYYY", '-',    '-',    '-'),
    CMD(GET_HOME_POSITION,              "YYYY", '-',    '-',    '-'),
    CMD(RUN_PREARM_CHECKS,              "YYYY", '-',    '-',    '-'),
    CMD(DO_SEND_BANNER,                 "YYYY", '-',    '-',    '-'),
    CMD(DO_GRIPPER,                     "YtYt", '-',    '-',    '-'),
    CMD(DO_SET_MODE,                    "Y-Y-", '-',    '-',    '-'),
    CMD(NAV_RETURN_TO_LAUNCH,           "Y-Y-", '-',    '-',    '-'),
    CMD(NAV_LAND,                       "Y-Y-", '-',    '-',    '-'),
    CMD(NAV_VTOL_LAND,                  "Y-Y-", '-',    '-',    '-'),
    CMD(COMPONENT_ARM_DISARM,           "Y-Y-", '-',    '-',    '-'),
    CMD(DO_SET_MISSION_CURRENT,         "Y-Y-", '-',    '-',    '-'),
    CMD(DO_JUMP_TAG,                    "Y-Y-", '-',    '-',    '-'),
    CMD(PREFLIGHT_REBOOT_SHUTDOWN,      "YY--", '-',    '-',    '-'),
    CMD(DO_DIGICAM_CONFIGURE,           "YYYY", '-',    '-',    '-'),
    CMD(DO_DIGICAM_CONTROL,             "YYYY", '-',    '-',    '-'),
    CMD(DO_SET_CAM_TRIGG_DIST,          "YYYY", '-',    '-',    '-'),
    CMD(SET_CAMERA_ZOOM,                "YYYY", '-',    '-',    '-'),
    CMD(SET_CAMERA_FOCUS,               "YYYY", '-',    '-',    '-'),
    CMD(SET_CAMERA_SOURCE,              "YYYY", '-',    '-',    '-'),
    CMD(IMAGE_START_CAPTURE,            "YYYY", '-',    '-',    '-'),
    CMD(IMAGE_STOP_CAPTURE,             "YYYY", '-',    '-',    '-'),
    CMD(CAMERA_TRACK_POINT,             "YYYY", '-',    '-',    '-'),
    CMD(CAMERA_TRACK_RECTANGLE,         "YYYY", '-',    '-',    '-'),
    CMD(CAMERA_STOP_TRACKING,           "YYYY", '-',    '-',    '-'),
    CMD(VIDEO_START_CAPTURE,            "YYYY", '-',    '-',    '-'),
    CMD(VIDEO_STOP_CAPTURE,             "YYYY", '-',    '-',    '-'),
    CMD(DO_MOUNT_CONFIGURE,             "YYYY", '-',    '-',    '-'),
    CMD(DO_GIMBAL_MANAGER_PITCHYAW,     "YYYY", '-',    '-',    '-'),
    CMD(DO_GIMBAL_MANAGER_CONFIGURE,    "YYYY", '-',    '-',    '-'),
    CMD(DO_SET_ROI_SYSID,               "YYYY", '-',    '-',    '-'),
    CMD(DO_MOUNT_CONTROL,               "Y-Y-", '-',    '-',    '-'),
    CMD(DO_SET_ROI,                     "Y-Y-", '-',    '-',    '-'),
    CMD(DO_SET_ROI_LOCATION,            "Y-Y-", '-',    '-',    '-'),
    CMD(DO_SET_ROI_NONE,                "Y-Y-", '-',    '-',    '-'),

    ITEM(NAV_WAYPOINT),
    ITEM(NAV_SPLINE_WAYPOINT),
    ITEM(NAV_ARC_WAYPOINT),
    ITEM(NAV_LOITER_UNLIM),
    ITEM(NAV_LOITER_TURNS),
    ITEM(NAV_LOITER_TIME),
    ITEM(NAV_LOITER_TO_ALT),
    ITEM(NAV_TAKEOFF),
    ITEM(NAV_LAND),
    ITEM(NAV_VTOL_TAKEOFF),
    ITEM(NAV_VTOL_LAND),
    ITEM(NAV_RETURN_TO_LAUNCH),
    ITEM(NAV_DELAY),
    ITEM(NAV_GUIDED_ENABLE),
    ITEM(DO_GUIDED_LIMITS),
    ITEM(NAV_PAYLOAD_PLACE),
    ITEM(CONDITION_DELAY),
    ITEM(CONDITION_DISTANCE),
    ITEM(CONDITION_YAW),
    ITEM(DO_JUMP),
    ITEM(JUMP_TAG),
    ITEM(DO_JUMP_TAG),
    ITEM(DO_CHANGE_SPEED),
    ITEM(DO_LAND_START),
    ITEM(DO_RETURN_PATH_START),
    ITEM(DO_VTOL_TRANSITION),
    ITEM(DO_GRIPPER),
    ITEM(DO_SET_ROI),
    ITEM(DO_SET_ROI_LOCATION),
    ITEM(DO_SET_ROI_NONE),
    ITEM(DO_DIGICAM_CONFIGURE),
    ITEM(DO_DIGICAM_CONTROL),
    ITEM(DO_SET_CAM_TRIGG_DIST),
    ITEM(IMAGE_START_CAPTURE),
    ITEM(IMAGE_STOP_CAPTURE),
    ITEM(VIDEO_START_CAPTURE),
    ITEM(VIDEO_STOP_CAPTURE),
    ITEM(SET_CAMERA_ZOOM),
    ITEM(SET_CAMERA_FOCUS),
    ITEM(SET_CAMERA_SOURCE),
    ITEM(DO_MOUNT_CONTROL),
    ITEM(DO_GIMBAL_MANAGER_PITCHYAW),

    PARAM("DDS_UPD_LOCK",       "YYZZ"),
};

// the row of an item, nullptr if it is not in the table
static const AccessRow *find_row(Kind kind, uint32_t number)
{
    // the sweeps look for each number: use an index
    static std::map<std::pair<uint8_t, uint32_t>, const AccessRow *> index;
    if (index.empty()) {
        for (const AccessRow &row : access_model) {
            index[std::make_pair(uint8_t(row.kind), row.number)] = &row;
        }
    }
    const auto it = index.find(std::make_pair(uint8_t(kind), number));
    return it == index.end() ? nullptr : it->second;
}

static const Source restricted_sources[] = {
    Source::COMPANION, Source::PAYLOAD, Source::ADSB, Source::UNSIGNED
};

static const char *source_name(Source source)
{
    switch (source) {
    case Source::UNRESTRICTED:
        return "STATION";
    case Source::COMPANION:
        return "COMPANION";
    case Source::PAYLOAD:
        return "PAYLOAD";
    case Source::ADSB:
        return "ADSB";
    case Source::UNSIGNED:
        return "UNSIGNED";
    }
    return "?";
}

// the character of the table for a source and a state
static char expected_cell(const AccessRow *row, Source source, uint8_t state)
{
    if (source == Source::UNRESTRICTED) {
        return 'Y';
    }
    if (row == nullptr) {
        return '-';
    }
    switch (source) {
    case Source::COMPANION:
        return row->companion[state];
    case Source::PAYLOAD:
        return row->payload;
    case Source::ADSB:
        return row->adsb;
    case Source::UNSIGNED:
        return row->unsigned_link;
    case Source::UNRESTRICTED:
        break;
    }
    return '?';
}

// ---------------------------------------------------------------------
// messages
// ---------------------------------------------------------------------

// a message with the payload packet. A finalize function needs a link, so
// this function writes the payload directly, as the parser does
static mavlink_message_t make_raw_message(uint32_t msgid, const void *packet, uint8_t len)
{
    mavlink_message_t msg {};
    msg.magic = MAVLINK_STX;
    msg.msgid = msgid;
    msg.sysid = OWN_SYSID;
    msg.compid = COMPANION_COMPID;
    msg.len = len;
    memcpy(_MAV_PAYLOAD_NON_CONST(&msg), packet, len);
    return msg;
}

template <typename T>
static mavlink_message_t make_message(uint32_t msgid, const T &packet)
{
    static_assert(sizeof(T) <= MAVLINK_MAX_PAYLOAD_LEN, "the packet is too long");
    return make_raw_message(msgid, &packet, sizeof(T));
}

static mavlink_message_t mission_item(uint16_t command, uint8_t mission_type = MAV_MISSION_TYPE_MISSION, uint8_t current = 0)
{
    mavlink_mission_item_t packet {};
    packet.command = command;
    packet.mission_type = mission_type;
    packet.current = current;
    return make_message(MAVLINK_MSG_ID_MISSION_ITEM, packet);
}

static mavlink_message_t mission_item_int(uint16_t command, uint8_t mission_type = MAV_MISSION_TYPE_MISSION, uint8_t current = 0)
{
    mavlink_mission_item_int_t packet {};
    packet.command = command;
    packet.mission_type = mission_type;
    packet.current = current;
    return make_message(MAVLINK_MSG_ID_MISSION_ITEM_INT, packet);
}

static mavlink_message_t set_mode(uint8_t base_mode, uint32_t custom_mode)
{
    mavlink_set_mode_t packet {};
    packet.base_mode = base_mode;
    packet.custom_mode = custom_mode;
    return make_message(MAVLINK_MSG_ID_SET_MODE, packet);
}

static mavlink_message_t command_long(uint16_t command)
{
    mavlink_command_long_t packet {};
    packet.command = command;
    return make_message(MAVLINK_MSG_ID_COMMAND_LONG, packet);
}

// the obstacle distances that a correct companion sends: 72 distances of 5
// degrees from the nose, from 0.2 m to 20 m, with no obstacle
static mavlink_obstacle_distance_t obstacle_packet()
{
    mavlink_obstacle_distance_t packet {};
    packet.time_usec = BOOT_US;
    packet.frame = MAV_FRAME_BODY_FRD;
    packet.increment = 5;
    packet.min_distance = 20;
    packet.max_distance = 2000;
    for (uint8_t i = 0; i < 72; i++) {
        packet.distances[i] = 2001;
    }
    return packet;
}

// a way of the companion around an obstacle, with the time of the vehicle
static mavlink_message_t way_message(uint64_t time_usec)
{
    mavlink_trajectory_representation_waypoints_t packet {};
    packet.time_usec = time_usec;
    packet.valid_points = 1;
    return make_message(MAVLINK_MSG_ID_TRAJECTORY_REPRESENTATION_WAYPOINTS, packet);
}

static mavlink_message_t obstacle_message(const mavlink_obstacle_distance_t &packet)
{
    return make_message(MAVLINK_MSG_ID_OBSTACLE_DISTANCE, packet);
}

// a position of the landing pad 2 m to the north, from a vehicle at a height
// of 10 m, with the time of the vehicle
static mavlink_landing_target_t landing_target()
{
    mavlink_landing_target_t packet {};
    packet.time_usec = BOOT_US;
    packet.frame = MAV_FRAME_LOCAL_FRD;
    packet.position_valid = 1;
    packet.x = 2;
    packet.z = 10;
    packet.distance = 10.2f;
    return packet;
}

// a message of this id with correct content. The content of the messages
// of the mission protocol is all zero: the type is "mission"
static mavlink_message_t correct_message(uint32_t msgid)
{
    switch (msgid) {
    case MAVLINK_MSG_ID_SET_MODE:
        return set_mode(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 5);
    case MAVLINK_MSG_ID_MISSION_ITEM:
        return mission_item(MAV_CMD_NAV_WAYPOINT);
    case MAVLINK_MSG_ID_MISSION_ITEM_INT:
        return mission_item_int(MAV_CMD_NAV_WAYPOINT);
    case MAVLINK_MSG_ID_COMMAND_LONG:
        return command_long(MAV_CMD_SET_MESSAGE_INTERVAL);
    case MAVLINK_MSG_ID_OBSTACLE_DISTANCE:
        return obstacle_message(obstacle_packet());
    case MAVLINK_MSG_ID_TRAJECTORY_REPRESENTATION_WAYPOINTS:
        return way_message(BOOT_US);
    case MAVLINK_MSG_ID_LANDING_TARGET:
        return make_message(MAVLINK_MSG_ID_LANDING_TARGET, landing_target());
    default:
        break;
    }
    const uint8_t zero = 0;
    return make_raw_message(msgid, &zero, 1);
}

static char gate_cell(Gate gate)
{
    switch (gate) {
    case Gate::ALLOW:
        return 'Y';
    case Gate::FORWARD_ONLY:
        return 'F';
    case Gate::REFUSE_SILENT:
        return '-';
    case Gate::REFUSE_ANSWER:
        return 'a';
    }
    return '?';
}

static char message_cell(Source source, const mavlink_message_t &msg, const State &state)
{
    return gate_cell(Access::restricted_message_gate(source, msg, state));
}

/*
  Compare the result of real for each number of the range with the table.
  On a difference, print the numbers and the complete set that is not
  refused.
 */
static void compare_sets(Kind kind, uint32_t end, Source source, uint8_t state,
                         const std::function<char(uint32_t)> &real)
{
    std::string differences;
    std::string permitted;
    uint32_t num_differences = 0;
    for (uint32_t number = 0; number < end; number++) {
        const char is = real(number);
        const char expected = expected_cell(find_row(kind, number), source, state);
        if (is != '-') {
            permitted += " " + std::to_string(number) + is;
        }
        if (is != expected) {
            num_differences++;
            if (num_differences <= 50) {
                differences += " " + std::to_string(number) + ": is " + is + ", must be " + expected + ";";
            }
        }
    }
    EXPECT_EQ(num_differences, 0U)
        << source_name(source) << ", " << state_names[state] << ":" << differences
        << "\nthe set that is not refused:" << permitted;
}

// above each message id of the dialect. The high ids have their own test
static const uint32_t MSGID_SWEEP_END = 70000;

TEST(AccessModel, EachRowOfTheTableIsUniqueAndComplete)
{
    std::set<std::tuple<uint8_t, uint32_t, std::string>> seen;
    for (const AccessRow &row : access_model) {
        const bool by_name = row.kind == Kind::PARAMETER;
        EXPECT_TRUE(seen.insert(std::make_tuple(uint8_t(row.kind), row.number, by_name ? row.name : "")).second)
            << "two rows for " << row.name;
        EXPECT_EQ(strlen(row.companion), size_t(NUM_STATES)) << row.name;
    }
}

// the first row of an item applies. A second row would hide a change
template <typename T, size_t N, typename F>
static void expect_no_double_row(const T (&table)[N], const char *name, F item)
{
    std::set<uint32_t> seen;
    for (const T &row : table) {
        EXPECT_TRUE(seen.insert(item(row)).second) << "two rows for " << item(row) << " in " << name;
    }
}

TEST(AccessModel, NoDoubleRowInTheFirmware)
{
    const auto msgid = [](const MessageRow &row) { return row.msgid; };
    expect_no_double_row(companion_messages, "companion_messages", msgid);
    expect_no_double_row(payload_messages, "payload_messages", msgid);
    expect_no_double_row(adsb_messages, "adsb_messages", msgid);
    expect_no_double_row(unsigned_messages, "unsigned_messages", msgid);
    const auto command = [](const CommandRow &row) { return uint32_t(row.command); };
    expect_no_double_row(companion_commands, "companion_commands", command);
    expect_no_double_row(unsigned_commands, "unsigned_commands", command);
    expect_no_double_row(companion_mission_items, "companion_mission_items",
                         [](const MissionItemRow &row) { return uint32_t(row.command); });
    expect_no_double_row(companion_file_requests, "companion_file_requests",
                         [](const FileRequestRow &row) { return uint32_t(row.opcode); });
}

TEST(AccessModel, EachMessageIdForEachSource)
{
    // each message id of this dialect is in the sweep
    uint32_t known = 0;
    for (uint32_t msgid = 0; msgid < MSGID_SWEEP_END; msgid++) {
        if (mavlink_get_msg_entry(msgid) != nullptr) {
            known++;
        }
    }
    EXPECT_GT(known, 200U);
    for (uint32_t msgid = MSGID_SWEEP_END; msgid < (1UL << 24); msgid++) {
        if (mavlink_get_msg_entry(msgid) != nullptr) {
            FAIL() << "make MSGID_SWEEP_END larger than " << msgid;
        }
    }

    for (const Source source : restricted_sources) {
        for (uint8_t i = 0; i < NUM_STATES; i++) {
            const State state = make_state(i);
            compare_sets(Kind::MESSAGE, MSGID_SWEEP_END, source, i, [&](uint32_t msgid) {
                return message_cell(source, correct_message(msgid), state);
            });
        }
    }
}

TEST(AccessModel, StationHasNoMessageGate)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State state = make_state(i);
        for (uint32_t msgid = 0; msgid < MSGID_SWEEP_END; msgid++) {
            ASSERT_EQ(message_cell(Source::UNRESTRICTED, correct_message(msgid), state), 'Y') << msgid;
        }
    }
}

// Remote ID: only the station gives the ID and the operator location. A
// restricted source can also not pose as the module (ARM_STATUS)
TEST(AccessModel, RemoteIdOnlyFromTheStation)
{
    const uint32_t remote_id_messages[] = {
        MAVLINK_MSG_ID_OPEN_DRONE_ID_BASIC_ID,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_LOCATION,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_AUTHENTICATION,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_SELF_ID,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_SYSTEM,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_OPERATOR_ID,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_MESSAGE_PACK,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_ARM_STATUS,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_SYSTEM_UPDATE,
    };
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State state = make_state(i);
        for (const uint32_t msgid : remote_id_messages) {
            for (const Source source : restricted_sources) {
                EXPECT_EQ(message_cell(source, correct_message(msgid), state), '-') << source_name(source) << " " << msgid;
            }
            EXPECT_EQ(message_cell(Source::UNRESTRICTED, correct_message(msgid), state), 'Y') << msgid;
        }
    }
}

// a message id has 24 bits. An id that has the low bits of a permitted id
// is a different message
TEST(AccessModel, HighMessageIdIsNotAnAlias)
{
    const State state = make_state(0);
    for (const AccessRow &row : access_model) {
        if (row.kind != Kind::MESSAGE) {
            continue;
        }
        for (uint32_t high = 1; high < 256; high++) {
            for (const uint8_t shift : {8, 16}) {
                const uint32_t msgid = row.number + (high << shift);
                if (find_row(Kind::MESSAGE, msgid) != nullptr) {
                    continue;
                }
                for (const Source source : restricted_sources) {
                    ASSERT_EQ(message_cell(source, correct_message(msgid), state), '-')
                        << source_name(source) << " " << msgid;
                }
            }
        }
    }
}

TEST(AccessModel, MissionTypesOfTheCompanion)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State state = make_state(i);
        const char write = state.cut_off ? 'a' : 'Y';
        for (uint16_t type = 0; type <= UINT8_MAX; type++) {
            const bool open = type == MAV_MISSION_TYPE_MISSION || type == MAV_MISSION_TYPE_RALLY;
            SCOPED_TRACE(std::string(state_names[i]) + ", mission type " + std::to_string(type));

            mavlink_mission_count_t count {};
            count.count = 3;
            count.mission_type = type;
            EXPECT_EQ(message_cell(Source::COMPANION, make_message(MAVLINK_MSG_ID_MISSION_COUNT, count), state), open ? write : 'a');

            mavlink_mission_clear_all_t clear {};
            clear.mission_type = type;
            EXPECT_EQ(message_cell(Source::COMPANION, make_message(MAVLINK_MSG_ID_MISSION_CLEAR_ALL, clear), state), open ? write : 'a');

            mavlink_mission_write_partial_list_t partial {};
            partial.mission_type = type;
            EXPECT_EQ(message_cell(Source::COMPANION, make_message(MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST, partial), state), open ? write : 'a');

            EXPECT_EQ(message_cell(Source::COMPANION, mission_item(MAV_CMD_NAV_WAYPOINT, type), state), open ? write : '-');
            EXPECT_EQ(message_cell(Source::COMPANION, mission_item_int(MAV_CMD_NAV_WAYPOINT, type), state), open ? write : '-');

            // the companion reads each type, an unsigned link only two
            mavlink_mission_request_list_t list {};
            list.mission_type = type;
            const mavlink_message_t list_msg = make_message(MAVLINK_MSG_ID_MISSION_REQUEST_LIST, list);
            mavlink_mission_request_int_t request {};
            request.mission_type = type;
            const mavlink_message_t request_msg = make_message(MAVLINK_MSG_ID_MISSION_REQUEST_INT, request);
            const char unsigned_read = type == MAV_MISSION_TYPE_MISSION || type == MAV_MISSION_TYPE_FENCE ? 'Y' : '-';
            EXPECT_EQ(message_cell(Source::COMPANION, list_msg, state), 'Y');
            EXPECT_EQ(message_cell(Source::COMPANION, request_msg, state), 'Y');
            EXPECT_EQ(message_cell(Source::UNSIGNED, list_msg, state), unsigned_read);
            EXPECT_EQ(message_cell(Source::UNSIGNED, request_msg, state), unsigned_read);
        }
    }
}

TEST(AccessModel, EachMissionItemOfTheCompanion)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State state = make_state(i);
        std::string permitted;
        uint32_t num_differences = 0;
        for (uint32_t command = 0; command <= UINT16_MAX; command++) {
            const AccessRow *row = find_row(Kind::MISSION_ITEM, command);
            const char expected = row != nullptr ? row->companion[i] : 'a';
            const char is_float = message_cell(Source::COMPANION, mission_item(command), state);
            const char is_int = message_cell(Source::COMPANION, mission_item_int(command), state);
            if (is_int == 'Y') {
                permitted += " " + std::to_string(command);
            }
            if (is_float != expected || is_int != expected) {
                num_differences++;
                ADD_FAILURE() << state_names[i] << ": item " << command << " is " << is_float << is_int << ", must be " << expected;
            }
            if (num_differences > 50) {
                break;
            }
            // "current" 2 and 3 are guided targets: never
            for (const uint8_t current : {2, 3}) {
                ASSERT_EQ(message_cell(Source::COMPANION, mission_item(command, MAV_MISSION_TYPE_MISSION, current), state), '-') << command;
                ASSERT_EQ(message_cell(Source::COMPANION, mission_item_int(command, MAV_MISSION_TYPE_MISSION, current), state), '-') << command;
            }
            // the fence: never
            ASSERT_EQ(message_cell(Source::COMPANION, mission_item_int(command, MAV_MISSION_TYPE_FENCE), state), '-') << command;
            // the rally protocol checks the command itself
            ASSERT_EQ(message_cell(Source::COMPANION, mission_item_int(command, MAV_MISSION_TYPE_RALLY), state), state.cut_off ? 'a' : 'Y') << command;
        }
        EXPECT_EQ(num_differences, 0U) << state_names[i] << ", the permitted items:" << permitted;
    }
}

// ruling of 2026-12-24: the companion sends OBSTACLE_DISTANCE and
// LANDING_TARGET, and no other message with a distance, a position or traffic.
// The sweep of each message id has them too. This list stays when somebody
// changes the two tables
TEST(AccessModel, OnlyOneMessageWithDistances)
{
    const uint32_t refused[] = {
        MAVLINK_MSG_ID_DISTANCE_SENSOR,
        MAVLINK_MSG_ID_OBSTACLE_DISTANCE_3D,
        MAVLINK_MSG_ID_ODOMETRY,
        MAVLINK_MSG_ID_VISION_POSITION_ESTIMATE,
        MAVLINK_MSG_ID_ADSB_VEHICLE,
        MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_BASIC_ID,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_LOCATION,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_AUTHENTICATION,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_SELF_ID,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_SYSTEM,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_OPERATOR_ID,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_MESSAGE_PACK,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_ARM_STATUS,
        MAVLINK_MSG_ID_OPEN_DRONE_ID_SYSTEM_UPDATE,
    };
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        for (const uint32_t msgid : refused) {
            EXPECT_EQ(message_cell(Source::COMPANION, correct_message(msgid), make_state(i)), '-') << msgid << " " << state_names[i];
        }
    }
}

// a message can have each address in the memory. The sanitizer build finds a read that needs an aligned address
TEST(AccessModel, MessageAtEachAddress)
{
    alignas(8) uint8_t memory[sizeof(mavlink_message_t) + 8];
    const mavlink_message_t obstacles = obstacle_message(obstacle_packet());
    const mavlink_message_t way = way_message(BOOT_US);
    const State state = make_state(2);
    for (uint8_t offset = 0; offset < 8; offset++) {
        for (const mavlink_message_t *source : { &obstacles, &way }) {
            memcpy(&memory[offset], source, sizeof(*source));
            const mavlink_message_t &msg = *reinterpret_cast<const mavlink_message_t *>(&memory[offset]);
            EXPECT_EQ(uint64_t(BOOT_US), mavlink_message_time_usec(msg)) << int(offset);
            EXPECT_EQ(message_cell(Source::COMPANION, *source, state), message_cell(Source::COMPANION, msg, state)) << int(offset);
        }
        // the cut-off is off in this state: the message passes
        EXPECT_EQ(message_cell(Source::COMPANION, obstacles, state), 'Y');
    }
}

// one wrong value at a time. Each other value is correct
TEST(AccessModel, ObstacleDistanceValues)
{
    typedef mavlink_obstacle_distance_t Packet;
    struct {
        const char *name;
        bool correct;
        std::function<void(Packet &)> change;
    } cases[] = {
        { "no change", true, [](Packet &p) {} },
        { "frame 0, north", false, [](Packet &p) { p.frame = MAV_FRAME_GLOBAL; } },
        { "frame local", false, [](Packet &p) { p.frame = MAV_FRAME_LOCAL_NED; } },
        { "frame local FRD", false, [](Packet &p) { p.frame = MAV_FRAME_LOCAL_FRD; } },
        { "width 0", false, [](Packet &p) { p.increment = 0; } },
        { "width 1", true, [](Packet &p) { p.increment = 1; } },
        { "width 45", true, [](Packet &p) { p.increment = 45; } },
        { "width 46", false, [](Packet &p) { p.increment = 46; } },
        { "width 7.5 as a float", true, [](Packet &p) { p.increment = 0; p.increment_f = 7.5f; } },
        { "the float applies", false, [](Packet &p) { p.increment_f = 60; } },
        { "width 0.9", false, [](Packet &p) { p.increment_f = 0.9f; } },
        { "a negative width", false, [](Packet &p) { p.increment_f = -5; } },
        { "width NaN", false, [](Packet &p) { p.increment_f = NAN; } },
        { "width infinite", false, [](Packet &p) { p.increment_f = INFINITY; } },
        { "offset 360", true, [](Packet &p) { p.angle_offset = 360; } },
        { "offset -360", true, [](Packet &p) { p.angle_offset = -360; } },
        { "offset 361", false, [](Packet &p) { p.angle_offset = 361; } },
        { "offset -361", false, [](Packet &p) { p.angle_offset = -361; } },
        { "offset NaN", false, [](Packet &p) { p.angle_offset = NAN; } },
        { "minimum 0", false, [](Packet &p) { p.min_distance = 0; } },
        { "minimum 0 and an obstacle that touches", false, [](Packet &p) { p.min_distance = 0; p.distances[4] = 0; } },
        { "minimum 1 and an obstacle that touches", true, [](Packet &p) { p.min_distance = 1; p.distances[4] = 0; } },
        { "minimum 1", true, [](Packet &p) { p.min_distance = 1; } },
        { "no range", false, [](Packet &p) { p.min_distance = 2000; } },
        { "a negative range", false, [](Packet &p) { p.max_distance = 19; } },
        { "a very short range", true, [](Packet &p) { p.max_distance = 21; } },
        { "the shortest range", true, [](Packet &p) { p.min_distance = 1; p.max_distance = 2; } },
        { "maximum 0", false, [](Packet &p) { p.min_distance = 0; p.max_distance = 0; } },
        { "maximum 4 m", true, [](Packet &p) { p.max_distance = 400; } },
        { "maximum 200 m", true, [](Packet &p) { p.max_distance = 20000; } },
        { "the largest maximum", true, [](Packet &p) { p.max_distance = UINT16_MAX; } },
        { "an obstacle at the minimum", true, [](Packet &p) { p.distances[3] = 20; } },
        { "an obstacle below the minimum", true, [](Packet &p) { p.distances[3] = 19; } },
        { "a distance 0", true, [](Packet &p) { p.distances[71] = 0; } },
        { "one direction is not known", true, [](Packet &p) { p.distances[0] = UINT16_MAX; } },
        { "one direction is known", true, [](Packet &p) {
            for (uint8_t i = 1; i < 72; i++) {
                p.distances[i] = UINT16_MAX;
            }
        } },
        { "an obstacle below the minimum in each direction", true, [](Packet &p) {
            for (uint8_t i = 0; i < 72; i++) {
                p.distances[i] = 0;
            }
        } },
        { "no direction is known", false, [](Packet &p) {
            for (uint8_t i = 0; i < 72; i++) {
                p.distances[i] = UINT16_MAX;
            }
        } },
        { "only a direction that is not used is known", false, [](Packet &p) {
            p.increment = 45;
            for (uint8_t i = 0; i < 8; i++) {
                p.distances[i] = UINT16_MAX;
            }
        } },
        { "a distance that is not used is 0", true, [](Packet &p) { p.increment = 45; p.distances[8] = 0; } },
        { "the last distance that is used is 0", true, [](Packet &p) { p.increment = 45; p.distances[7] = 0; } },
    };
    for (const auto &c : cases) {
        Packet packet = obstacle_packet();
        c.change(packet);
        for (uint8_t i = 0; i < NUM_STATES; i++) {
            const State state = make_state(i);
            // the cut-off drops a correct message with no refusal. A wrong message is a refusal in each state
            const char expected = !c.correct ? '-' : state.cut_off ? 'F' : 'Y';
            EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(packet), state), expected) << c.name << ", " << state_names[i];
        }
    }
    // a MAVLink 1 frame ends before the frame field: refused
    mavlink_message_t mavlink1 = obstacle_message(obstacle_packet());
    memset(&_MAV_PAYLOAD_NON_CONST(&mavlink1)[MAVLINK_MSG_ID_OBSTACLE_DISTANCE_MIN_LEN], 0,
           MAVLINK_MSG_ID_OBSTACLE_DISTANCE_LEN - MAVLINK_MSG_ID_OBSTACLE_DISTANCE_MIN_LEN);
    EXPECT_EQ(message_cell(Source::COMPANION, mavlink1, make_state(2)), '-');
}

// CR-0023: an old "no obstacle" is dangerous. The numbers are here as values
TEST(AccessModel, ObstacleDistanceAge)
{
    State state = make_state(2);
    mavlink_obstacle_distance_t packet = obstacle_packet();
    // the offset to the time of the vehicle in ms, and the result
    static const struct {
        int64_t offset_ms;
        char cell;
    } cases[] = {
        { 0, 'Y' },
        { -100, 'Y' },
        { -499, 'Y' },
        { -501, '-' },
        { -2400, '-' },     // from a link that was interrupted
        { -60000, '-' },
        { 499, 'Y' },
        { 501, '-' },
        { 60000, '-' },
    };
    static const uint64_t UTC_US = 1782000000000000ULL;     // 2026
    for (const auto &c : cases) {
        packet.time_usec = BOOT_US + c.offset_ms * 1000;
        state.utc_us = 0;
        EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(packet), state), c.cell) << c.offset_ms;
        // the vehicle knows the UTC time: the two clocks are good
        state.utc_us = UTC_US;
        EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(packet), state), c.cell) << c.offset_ms;
        packet.time_usec = UTC_US + c.offset_ms * 1000;
        EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(packet), state), c.cell) << c.offset_ms;
        state.utc_us = 0;
        EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(packet), state), '-') << c.offset_ms;
    }
    // no time, and times that are not from the vehicle
    state.utc_us = UTC_US;
    for (const uint64_t time_us : { uint64_t(0), uint64_t(1), uint64_t(UINT64_MAX), uint64_t((1ULL << 32) * 1000000ULL + BOOT_US) }) {
        packet.time_usec = time_us;
        EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(packet), state), '-') << time_us;
    }
    // directly after the boot the time 0 is also not a time
    state.boot_us = 1000;
    state.utc_us = 0;
    packet.time_usec = 0;
    EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(packet), state), '-');
    // an old message is a refusal, also with the cut-off on
    state = make_state(3);
    packet.time_usec = BOOT_US - 600000;
    EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(packet), state), '-');
}

// a way of the companion for the Return: 1 s old at most, 0.5 s ahead at most
TEST(AccessModel, ReturnWayAge)
{
    State state = make_state(2);
    static const struct {
        int64_t offset_ms;
        char cell;
    } cases[] = {
        { 0, 'Y' },
        { -499, 'Y' },
        { -501, 'Y' },
        { -999, 'Y' },
        { -1001, '-' },
        { -5000, '-' },
        { -60000, '-' },
        { 499, 'Y' },
        { 501, '-' },
        { 60000, '-' },
    };
    static const uint64_t UTC_US = 1782000000000000ULL;     // 2026
    for (const auto &c : cases) {
        state.utc_us = 0;
        EXPECT_EQ(message_cell(Source::COMPANION, way_message(BOOT_US + c.offset_ms * 1000), state), c.cell) << c.offset_ms;
        EXPECT_EQ(message_cell(Source::COMPANION, way_message(UTC_US + c.offset_ms * 1000), state), '-') << c.offset_ms;
        state.utc_us = UTC_US;
        EXPECT_EQ(message_cell(Source::COMPANION, way_message(BOOT_US + c.offset_ms * 1000), state), c.cell) << c.offset_ms;
        EXPECT_EQ(message_cell(Source::COMPANION, way_message(UTC_US + c.offset_ms * 1000), state), c.cell) << c.offset_ms;
    }
    for (const uint64_t time_us : { uint64_t(0), uint64_t(1), uint64_t(UINT64_MAX) }) {
        EXPECT_EQ(message_cell(Source::COMPANION, way_message(time_us), state), '-') << time_us;
    }
    // directly after the boot: no time, and no wrap of the clock
    state.utc_us = 0;
    state.boot_us = 1000;
    EXPECT_EQ(message_cell(Source::COMPANION, way_message(0), state), '-');
    EXPECT_EQ(message_cell(Source::COMPANION, way_message(1000), state), 'Y');
    EXPECT_EQ(message_cell(Source::COMPANION, way_message(1000000), state), '-');
}

// The second form of the time rule: at most old_us old, and at most 0.5 s ahead. The edge is permitted. It uses whole
// numbers: the build has -fsingle-precision-constant, so 0.001 is 0.00100000005 and 1 s becomes 1000.00005 ms
static bool time_permitted(uint64_t time_us, uint64_t boot_us, uint64_t old_us)
{
    if (time_us == 0) {
        return false;
    }
    return time_us > boot_us ? time_us - boot_us <= 500000ULL : boot_us - time_us <= old_us;
}
static const uint64_t WAY_OLD_US = 1000000ULL;
static const uint64_t DATA_OLD_US = 500000ULL;

// each edge of the time rule, to the microsecond: the way of the Return, and the data of the sensors
TEST(AccessModel, EdgesOfTheTime)
{
    State state = make_state(2);
    static const struct {
        int64_t offset_us;
        char way;
        char data;
    } cases[] = {
        { -1000001, '-', '-' },
        { -1000000, 'Y', '-' },
        { -500001,  'Y', '-' },
        { -500000,  'Y', 'Y' },
        { 500000,   'Y', 'Y' },
        { 500001,   '-', '-' },
    };
    static const uint64_t UTC_US = 1782000000000000ULL;     // 2026
    for (const auto &c : cases) {
        for (const bool utc : { false, true }) {
            state.utc_us = utc ? UTC_US : 0;
            const uint64_t time_us = (utc ? UTC_US : BOOT_US) + c.offset_us;
            mavlink_obstacle_distance_t obstacle = obstacle_packet();
            obstacle.time_usec = time_us;
            mavlink_landing_target_t pad = landing_target();
            pad.time_usec = time_us;
            EXPECT_EQ(message_cell(Source::COMPANION, way_message(time_us), state), c.way) << c.offset_us << " " << utc;
            EXPECT_EQ(message_cell(Source::COMPANION, obstacle_message(obstacle), state), c.data) << c.offset_us << " " << utc;
            EXPECT_EQ(message_cell(Source::COMPANION, make_message(MAVLINK_MSG_ID_LANDING_TARGET, pad), state), c.data)
                    << c.offset_us << " " << utc;
        }
        // the second form of the fuzz has the same edges
        EXPECT_EQ(time_permitted(BOOT_US + c.offset_us, BOOT_US, WAY_OLD_US), c.way == 'Y') << c.offset_us;
        EXPECT_EQ(time_permitted(BOOT_US + c.offset_us, BOOT_US, DATA_OLD_US), c.data == 'Y') << c.offset_us;
    }
}

TEST(AccessModel, SetModeMessage)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State state = make_state(i);
        for (uint32_t mode = 0; mode < 1000; mode++) {
            const char expected = state.mode_permitted(mode) ? 'Y' : '-';
            EXPECT_EQ(message_cell(Source::COMPANION, set_mode(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode), state), expected) << mode;
            EXPECT_EQ(message_cell(Source::COMPANION, set_mode(UINT8_MAX, mode), state), expected) << mode;
            // the safety switch flag and each other base mode
            EXPECT_EQ(message_cell(Source::COMPANION, set_mode(MAV_MODE_FLAG_DECODE_POSITION_SAFETY, mode), state), '-') << mode;
            EXPECT_EQ(message_cell(Source::COMPANION, set_mode(uint8_t(~MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), mode), state), '-') << mode;
        }
        // GUIDED only on the ground
        EXPECT_EQ(message_cell(Source::COMPANION, set_mode(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 4), state), i == 0 ? 'Y' : '-');
        // the complete number goes to the mode rule, not its low byte
        EXPECT_EQ(message_cell(Source::COMPANION, set_mode(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 256 + 5), state), '-');
        EXPECT_EQ(message_cell(Source::COMPANION, set_mode(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0x80000005UL), state), '-');
    }
    // no mode rule: no mode
    const State no_rule {};
    EXPECT_EQ(message_cell(Source::COMPANION, set_mode(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 5), no_rule), '-');
}

// ---------------------------------------------------------------------
// the landing pad (O4)
// ---------------------------------------------------------------------

static char landing_target_cell(const mavlink_landing_target_t &packet, const State &state)
{
    return message_cell(Source::COMPANION, make_message(MAVLINK_MSG_ID_LANDING_TARGET, packet), state);
}

TEST(AccessModel, LandingTargetObeysTheCutOff)
{
    State state = make_state(2);    // armed
    EXPECT_EQ(landing_target_cell(landing_target(), state), 'Y');
    // only the cut-off refuses it here
    state.cut_off = true;
    EXPECT_EQ(landing_target_cell(landing_target(), state), '-');
}

// Rover, Plane and each other vehicle: no limits of the landing target
TEST(AccessModel, LandingTargetNeedsAVehicleWithLimits)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        State state = make_state(i);
        EXPECT_EQ(landing_target_cell(landing_target(), state), i % 2 == 0 ? 'Y' : '-') << state_names[i];
        state.landing_target_limited = false;
        EXPECT_EQ(landing_target_cell(landing_target(), state), '-') << state_names[i];
        // the rule is only for the companion: the station has no message gate
        EXPECT_EQ(message_cell(Source::UNRESTRICTED, make_message(MAVLINK_MSG_ID_LANDING_TARGET, landing_target()), state), 'Y');
    }
    // the live state of a vehicle that says nothing about limits
    EXPECT_FALSE(Access::companion_state().landing_target_limited);
}

TEST(AccessModel, LandingTargetFrames)
{
    const State state = make_state(2);
    for (uint16_t frame = 0; frame <= UINT8_MAX; frame++) {
        mavlink_landing_target_t packet = landing_target();
        packet.frame = frame;
        EXPECT_EQ(landing_target_cell(packet, state), frame == 12 || frame == 20 ? 'Y' : '-') << frame;
    }
}

// libraries/AC_PrecLand/tests has the complete rule of the values
TEST(AccessModel, LandingTargetValues)
{
    const State state = make_state(2);
    for (const float bad : { NAN, INFINITY, -INFINITY, 1000.0f, FLT_MAX }) {
        mavlink_landing_target_t packet = landing_target();
        packet.x = bad;
        EXPECT_EQ(landing_target_cell(packet, state), '-') << bad;
        packet = landing_target();
        packet.distance = bad;
        EXPECT_EQ(landing_target_cell(packet, state), '-') << bad;
        packet = landing_target();
        packet.position_valid = 0;
        EXPECT_EQ(landing_target_cell(packet, state), 'Y');
        packet.angle_x = bad;
        EXPECT_EQ(landing_target_cell(packet, state), '-') << bad;
    }
}

// CR-0023: the age of the data. The numbers are here as values
TEST(AccessModel, LandingTargetAge)
{
    State state = make_state(2);
    mavlink_landing_target_t packet = landing_target();
    // the offset to the time of the vehicle in ms, and the result
    static const struct {
        int64_t offset_ms;
        char cell;
    } cases[] = {
        { 0, 'Y' },
        { -10, 'Y' },
        { -499, 'Y' },
        { -501, '-' },
        { -2400, '-' },     // from a link that was interrupted
        { -60000, '-' },
        { 499, 'Y' },
        { 501, '-' },
        { 60000, '-' },
    };
    static const uint64_t UTC_US = 1782000000000000ULL;     // 2026
    for (const auto &c : cases) {
        packet.time_usec = BOOT_US + c.offset_ms * 1000;
        state.utc_us = 0;
        EXPECT_EQ(landing_target_cell(packet, state), c.cell) << c.offset_ms;
        // the vehicle knows the UTC time: the two clocks are good
        state.utc_us = UTC_US;
        EXPECT_EQ(landing_target_cell(packet, state), c.cell) << c.offset_ms;
        packet.time_usec = UTC_US + c.offset_ms * 1000;
        EXPECT_EQ(landing_target_cell(packet, state), c.cell) << c.offset_ms;
        state.utc_us = 0;
        EXPECT_EQ(landing_target_cell(packet, state), '-') << c.offset_ms;
    }
    // no time, and times that are not from the vehicle
    state.utc_us = UTC_US;
    for (const uint64_t time_us : { uint64_t(0), uint64_t(1), uint64_t(UINT64_MAX), uint64_t((1ULL << 32) * 1000000ULL + BOOT_US) }) {
        packet.time_usec = time_us;
        EXPECT_EQ(landing_target_cell(packet, state), '-') << time_us;
    }
    // directly after the boot the time 0 is also not a time
    state.boot_us = 1000;
    state.utc_us = 0;
    packet.time_usec = 0;
    EXPECT_EQ(landing_target_cell(packet, state), '-');
}

// D2: the other data of a companion that upstream accepts
TEST(AccessModel, OtherSensorDataOfTheCompanionStaysRefused)
{
    for (const uint32_t msgid : { MAVLINK_MSG_ID_DISTANCE_SENSOR, MAVLINK_MSG_ID_OBSTACLE_DISTANCE_3D,
                                  MAVLINK_MSG_ID_ODOMETRY, MAVLINK_MSG_ID_VISION_POSITION_ESTIMATE,
                                  MAVLINK_MSG_ID_ADSB_VEHICLE, MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                                  MAVLINK_MSG_ID_OPEN_DRONE_ID_BASIC_ID, MAVLINK_MSG_ID_OPEN_DRONE_ID_LOCATION,
                                  MAVLINK_MSG_ID_OPEN_DRONE_ID_SYSTEM }) {
        for (uint8_t i = 0; i < NUM_STATES; i++) {
            EXPECT_EQ(message_cell(Source::COMPANION, correct_message(msgid), make_state(i)), '-') << msgid;
        }
    }
}

TEST(AccessModel, PayloadBoardAsksOnlyForItsStreams)
{
    const State state = make_state(0);
    for (uint32_t command = 0; command <= UINT16_MAX; command++) {
        ASSERT_EQ(message_cell(Source::PAYLOAD, command_long(command), state),
                  command == MAV_CMD_SET_MESSAGE_INTERVAL ? 'F' : '-') << command;
    }
}

// ---------------------------------------------------------------------
// commands
// ---------------------------------------------------------------------

static mavlink_command_int_t correct_command(uint16_t command)
{
    mavlink_command_int_t packet {};
    packet.command = command;
    switch (command) {
    case MAV_CMD_DO_SET_MODE:
        packet.param1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        packet.param2 = 5;
        break;
    case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
        packet.param1 = 1;
        break;
    default:
        break;
    }
    return packet;
}

static char command_cell(Source source, const mavlink_command_int_t &packet, const State &state)
{
    MAV_RESULT result = MAV_RESULT_ACCEPTED;
    if (!Access::restricted_command_refused(source, packet, state, result)) {
        return 'Y';
    }
    switch (result) {
    case MAV_RESULT_DENIED:
        return '-';
    case MAV_RESULT_TEMPORARILY_REJECTED:
        return 't';
    default:
        break;
    }
    return '?';
}

// ruling of 2026-12-24: only a person selects "straight home, no avoidance",
// and only the station writes the limits of the return
TEST(AccessModel, CompanionCannotChangeTheReturn)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State state = make_state(i);
        for (const float position : { 0.0f, 1.0f, 2.0f }) {
            mavlink_command_int_t packet {};
            packet.command = MAV_CMD_DO_AUX_FUNCTION;
            packet.param1 = 40;     // RC_Channel::AUX_FUNC::AVOID_PROXIMITY
            packet.param2 = position;
            EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-') << position << ", " << state_names[i];
            EXPECT_EQ(command_cell(Source::UNSIGNED, packet, state), '-') << position << ", " << state_names[i];
            // positive control: the station
            EXPECT_EQ(command_cell(Source::UNRESTRICTED, packet, state), 'Y') << position;
        }
        for (const char *name : { "RTL_OBS_ENABLE", "RTL_OBS_WAIT", "RTL_OBS_CLIMB", "RTL_OBS_BACK", "RTL_OBS_STEP", "RTL_OBS_WAY", "AVOID_OBS_STOP", "AVOID_OBS_DELAY", "AVOID_ENABLE",
                                  "AVOID_MARGIN", "PRX1_TYPE", "BATT_FS_CRT_ACT" }) {
            for (const float value : { 0.0f, 1.0f, 100.0f }) {
                EXPECT_FALSE(GCS_MAVLINK::companion_parameter_permitted(name, value, state.armed, 0.0f)) << name << " " << value;
            }
        }
    }
}

// R2, R3: while a failsafe flies the mission, the companion cannot change it
// and cannot select an item. Each other item has the same result as before
TEST(AccessModel, NoMissionChangeWhileAFailsafeFliesTheMission)
{
    State open = make_state(2);     // armed
    ASSERT_TRUE(open.mission_permitted);
    State failsafe = open;
    failsafe.mission_permitted = false;

    const std::set<uint32_t> mission_messages {
        MAVLINK_MSG_ID_MISSION_COUNT,
        MAVLINK_MSG_ID_MISSION_CLEAR_ALL,
        MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST,
        MAVLINK_MSG_ID_MISSION_ITEM,
        MAVLINK_MSG_ID_MISSION_ITEM_INT,
        MAVLINK_MSG_ID_MISSION_SET_CURRENT,
    };
    for (uint32_t msgid = 0; msgid < MSGID_SWEEP_END; msgid++) {
        const mavlink_message_t msg = correct_message(msgid);
        const char before = message_cell(Source::COMPANION, msg, open);
        const char now = message_cell(Source::COMPANION, msg, failsafe);
        if (mission_messages.count(msgid) == 0) {
            ASSERT_EQ(now, before) << msgid;
            continue;
        }
        EXPECT_EQ(before, 'Y') << msgid;
        EXPECT_EQ(now, msgid == MAVLINK_MSG_ID_MISSION_SET_CURRENT ? '-' : 'a') << msgid;
    }

    for (uint32_t command = 0; command <= UINT16_MAX; command++) {
        const mavlink_command_int_t packet = correct_command(command);
        const char before = command_cell(Source::COMPANION, packet, open);
        const char now = command_cell(Source::COMPANION, packet, failsafe);
        if (command == MAV_CMD_DO_SET_MISSION_CURRENT || command == MAV_CMD_DO_JUMP_TAG) {
            EXPECT_EQ(before, 'Y') << command;
            EXPECT_EQ(now, '-') << command;
        } else {
            ASSERT_EQ(now, before) << command;
        }
    }

    // the rally points are not the mission
    EXPECT_EQ(message_cell(Source::COMPANION, mission_item_int(MAV_CMD_NAV_RALLY_POINT, MAV_MISSION_TYPE_RALLY), failsafe), 'Y');
}

// R3: in make_state() the cut-off also closes the mission. Here only the
// cut-off refuses
TEST(AccessModel, TheCutOffAloneStopsEachMissionChange)
{
    State state = make_state(2);    // armed
    state.cut_off = true;
    ASSERT_TRUE(state.mission_permitted);
    for (const uint32_t msgid : { MAVLINK_MSG_ID_MISSION_COUNT, MAVLINK_MSG_ID_MISSION_CLEAR_ALL,
                                  MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST, MAVLINK_MSG_ID_MISSION_ITEM,
                                  MAVLINK_MSG_ID_MISSION_ITEM_INT }) {
        EXPECT_EQ(message_cell(Source::COMPANION, correct_message(msgid), state), 'a') << msgid;
    }
    EXPECT_EQ(message_cell(Source::COMPANION, correct_message(MAVLINK_MSG_ID_MISSION_SET_CURRENT), state), '-');
    for (const uint16_t command : { MAV_CMD_DO_SET_MISSION_CURRENT, MAV_CMD_DO_JUMP_TAG }) {
        EXPECT_EQ(command_cell(Source::COMPANION, correct_command(command), state), '-') << command;
    }
}

TEST(AccessModel, EachCommandForEachSource)
{
    for (const Source source : restricted_sources) {
        for (uint8_t i = 0; i < NUM_STATES; i++) {
            const State state = make_state(i);
            compare_sets(Kind::COMMAND, 65536, source, i, [&](uint32_t command) {
                return command_cell(source, correct_command(command), state);
            });
        }
    }
}

TEST(AccessModel, StationHasNoCommandGate)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State state = make_state(i);
        for (uint32_t command = 0; command <= UINT16_MAX; command++) {
            mavlink_command_int_t packet = correct_command(command);
            packet.param2 = 21196;
            ASSERT_EQ(command_cell(Source::UNRESTRICTED, packet, state), 'Y') << command;
        }
    }
}

// a refused command stays refused with each value of its fields
TEST(AccessModel, NoValueOpensARefusedCommand)
{
    static const float values[] = { 0, 1, -1, 2, 3, 24, 42, 71, 99, 2989, 21196, 20190226, NAN, INFINITY, -INFINITY };
    const State state = make_state(0);
    for (uint32_t command = 0; command <= UINT16_MAX; command++) {
        if (find_row(Kind::COMMAND, command) != nullptr) {
            continue;
        }
        for (const float value : values) {
            mavlink_command_int_t packet {};
            packet.command = command;
            packet.param1 = value;
            packet.param2 = value;
            packet.param3 = value;
            packet.param4 = value;
            packet.z = value;
            ASSERT_EQ(command_cell(Source::COMPANION, packet, state), '-') << command;
        }
    }
}

/*
  The fields of each command that must be a number, by hand: 1 to 4 for param1
  to param4 and 7 for z. The second text has the fields where NaN has the
  meaning "not set", so that only infinity is refused. A command that is not in
  this list has no such field, or its handler has the check (DO_GRIPPER).
 */
struct NumberFields {
    uint16_t command;
    const char *numbers;
    const char *nan_permitted;
};
static const NumberFields number_fields[] = {
    { MAV_CMD_SET_MESSAGE_INTERVAL, "123", "" },
    { MAV_CMD_GET_MESSAGE_INTERVAL, "1", "" },
    { MAV_CMD_REQUEST_MESSAGE, "1", "2" },
    { MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES, "1", "" },
    { MAV_CMD_DO_SET_MODE, "12", "" },
    { MAV_CMD_COMPONENT_ARM_DISARM, "12", "" },
    { MAV_CMD_DO_SET_MISSION_CURRENT, "12", "" },
    { MAV_CMD_DO_JUMP_TAG, "1", "" },
    { MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, "12347", "" },
    { MAV_CMD_DO_SET_CAM_TRIGG_DIST, "13", "" },
    { MAV_CMD_SET_CAMERA_ZOOM, "12", "" },
    { MAV_CMD_SET_CAMERA_FOCUS, "12", "" },
    { MAV_CMD_SET_CAMERA_SOURCE, "123", "" },
    { MAV_CMD_IMAGE_START_CAPTURE, "123", "" },
    { MAV_CMD_IMAGE_STOP_CAPTURE, "1", "" },
    { MAV_CMD_CAMERA_TRACK_POINT, "12", "" },
    { MAV_CMD_CAMERA_TRACK_RECTANGLE, "1234", "" },
    { MAV_CMD_VIDEO_START_CAPTURE, "1", "" },
    { MAV_CMD_VIDEO_STOP_CAPTURE, "1", "" },
    { MAV_CMD_DO_MOUNT_CONFIGURE, "1", "" },
    { MAV_CMD_DO_MOUNT_CONTROL, "12347", "" },
    { MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW, "7", "1234" },
    { MAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE, "127", "" },
    { MAV_CMD_DO_SET_ROI, "7", "" },
    { MAV_CMD_DO_SET_ROI_LOCATION, "7", "" },
    { MAV_CMD_DO_SET_ROI_SYSID, "1", "" },
};
static const char number_field_names[] = "12347";

static void set_field(mavlink_command_int_t &packet, char field, float value)
{
    switch (field) {
    case '1':
        packet.param1 = value;
        break;
    case '2':
        packet.param2 = value;
        break;
    case '3':
        packet.param3 = value;
        break;
    case '4':
        packet.param4 = value;
        break;
    default:
        packet.z = value;
        break;
    }
}

// true if the command can have this value in this field
static bool value_usable(uint16_t command, char field, float value)
{
    if (isfinite(value)) {
        return true;
    }
    for (const NumberFields &row : number_fields) {
        if (row.command == command) {
            return strchr(row.numbers, field) == nullptr &&
                   (isnan(value) || strchr(row.nan_permitted, field) == nullptr);
        }
    }
    return true;
}

static bool values_usable(const mavlink_command_int_t &packet)
{
    const float values[] = { packet.param1, packet.param2, packet.param3, packet.param4, packet.z };
    for (uint8_t i = 0; i < ARRAY_SIZE(values); i++) {
        if (!value_usable(packet.command, number_field_names[i], values[i])) {
            return false;
        }
    }
    return true;
}

// Each command of the two lists, with a value that is no number in each field.
// SITL stops at a floating point exception, so the gate must not cause one
TEST(AccessModel, ValuesThatAreNoNumber)
{
    const State state = make_state(0);
    uint32_t rows = 0;
    for (const Source source : { Source::COMPANION, Source::UNSIGNED }) {
        for (uint32_t command = 0; command <= UINT16_MAX; command++) {
            const mavlink_command_int_t correct = correct_command(command);
            if (command_cell(source, correct, state) != 'Y') {
                continue;
            }
            rows++;
            for (const char *field = number_field_names; *field != '\0'; field++) {
                for (const float value : { NAN, -NAN, INFINITY, -INFINITY }) {
                    mavlink_command_int_t packet = correct;
                    set_field(packet, *field, value);
                    feclearexcept(FE_ALL_EXCEPT);
                    const char cell = command_cell(source, packet, state);
                    const int exceptions = fetestexcept(FE_INVALID | FE_OVERFLOW | FE_DIVBYZERO);
                    EXPECT_EQ(cell, value_usable(command, *field, value) ? 'Y' : '-')
                        << source_name(source) << ", command " << command << ", param" << *field << " " << value;
                    EXPECT_EQ(exceptions, 0) << "command " << command << ", param" << *field << " " << value;
                }
            }
        }
    }
    feclearexcept(FE_ALL_EXCEPT);
    // positive control: the loop saw each command of the table
    uint32_t want = 0;
    for (const AccessRow &row : access_model) {
        if (row.kind == Kind::COMMAND) {
            want += (row.companion[0] == 'Y' ? 1 : 0) + (row.unsigned_link == 'Y' ? 1 : 0);
        }
    }
    EXPECT_GT(want, 30U);
    EXPECT_EQ(rows, want);
}

// param5 and param6 of COMMAND_LONG become integers, before the gate
TEST(AccessModel, IntegersOfCommandLong)
{
    // volatile: the compiler must not calculate the result
    volatile float value;
    for (const bool location : { false, true }) {
        for (const float large : { INFINITY, 3.0e9f, 1.0e30f }) {
            feclearexcept(FE_ALL_EXCEPT);
            value = large;
            const int32_t highest = Access::convert_COMMAND_LONG_loc_param(value, location);
            value = -large;
            const int32_t lowest = Access::convert_COMMAND_LONG_loc_param(value, location);
            EXPECT_EQ(fetestexcept(FE_INVALID), 0) << large;
            // the limits: more than each latitude, longitude and height
            EXPECT_GE(highest, 2147483000) << large;
            EXPECT_EQ(lowest, -highest) << large;
        }
        // NaN is "not set"
        feclearexcept(FE_ALL_EXCEPT);
        value = NAN;
        EXPECT_EQ(Access::convert_COMMAND_LONG_loc_param(value, location), 0);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0);
        EXPECT_EQ(Access::convert_COMMAND_LONG_loc_param(0, location), 0);
    }
    EXPECT_EQ(Access::convert_COMMAND_LONG_loc_param(20190226, false), 20190226);
    EXPECT_EQ(Access::convert_COMMAND_LONG_loc_param(-5, false), -5);
    EXPECT_EQ(Access::convert_COMMAND_LONG_loc_param(-35.5f, true), -355000000);
    EXPECT_EQ(Access::convert_COMMAND_LONG_loc_param(180, true), 1800000000);
    EXPECT_EQ(Access::convert_COMMAND_LONG_loc_param(-180, true), -1800000000);
    EXPECT_EQ(Access::convert_COMMAND_LONG_loc_param(2147483520.0f, false), 2147483520);
    feclearexcept(FE_ALL_EXCEPT);
}

#if HAL_RALLY_ENABLED
// the companion also writes the rally points
TEST(AccessModel, RallyPointHeight)
{
    mavlink_mission_item_int_t item {};
    item.command = MAV_CMD_NAV_RALLY_POINT;
    item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
    item.x = -353632600;
    item.y = 1491652300;
    RallyLocation point {};
    for (const float height : { -32768.0f, 0.0f, 100.0f, 32767.0f }) {
        item.z = height;
        EXPECT_EQ(MissionItemProtocol_Rally::convert_MISSION_ITEM_INT_to_RallyLocation(item, point), MAV_MISSION_ACCEPTED);
        const float stored = point.alt;
        EXPECT_FLOAT_EQ(stored, height);
    }
    for (const float height : { NAN, INFINITY, -INFINITY, 32768.0f, -32769.0f }) {
        item.z = height;
        feclearexcept(FE_ALL_EXCEPT);
        const MAV_MISSION_RESULT result = MissionItemProtocol_Rally::convert_MISSION_ITEM_INT_to_RallyLocation(item, point);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << height;
        EXPECT_EQ(result, MAV_MISSION_INVALID_PARAM7) << height;
    }
    feclearexcept(FE_ALL_EXCEPT);
}
#endif  // HAL_RALLY_ENABLED

TEST(AccessModel, DoSetModeValues)
{
    // the mode rule permits each number here: only the checks of the
    // values refuse
    State state = make_state(0);
    state.mode_permitted = mode_each;
    mavlink_command_int_t packet = correct_command(MAV_CMD_DO_SET_MODE);

    for (const float mode : { 0.0f, 1.0f, 5.0f, 254.0f, 255.0f }) {
        packet.param2 = mode;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), 'Y') << mode;
    }
    for (const float mode : { NAN, INFINITY, -INFINITY, -1.0f, -0.5f, -1.0e9f, 255.5f, 256.0f, 261.0f, 65541.0f, 1.0e10f, 4.3e9f }) {
        packet.param2 = mode;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-') << mode;
    }
    packet.param2 = 5;
    for (const float base_mode : { 1.0f, 81.0f, 217.0f, 255.0f }) {
        packet.param1 = base_mode;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), 'Y') << base_mode;
    }
    for (const float base_mode : { NAN, INFINITY, -INFINITY, -1.0f, -255.0f, 0.0f, 2.0f, 128.0f, 254.0f, 256.0f, 257.0f, 1.0e10f }) {
        packet.param1 = base_mode;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-') << base_mode;
    }

    // the number of the mode goes to the mode rule
    packet.param1 = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State s = make_state(i);
        for (uint16_t mode = 0; mode <= UINT8_MAX; mode++) {
            packet.param2 = mode;
            EXPECT_EQ(command_cell(Source::COMPANION, packet, s), s.mode_permitted(mode) ? 'Y' : '-') << mode;
        }
    }
    // no mode rule: no mode
    state.mode_permitted = nullptr;
    packet.param2 = 5;
    EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-');
}

// S-101: with no DDS client the cut-off does not stop the gripper. It stops
// each other right
TEST(AccessModel, TheGripperStaysOpenWithNoDdsClient)
{
    for (const uint8_t i : { 1, 3 }) {
        State state = make_state(i);
        ASSERT_TRUE(state.cut_off);
        EXPECT_EQ(command_cell(Source::COMPANION, correct_command(MAV_CMD_DO_GRIPPER), state), 't') << state_names[i];
        state.gripper_locked = false;
        EXPECT_EQ(command_cell(Source::COMPANION, correct_command(MAV_CMD_DO_GRIPPER), state), 'Y') << state_names[i];
        for (const uint16_t command : { MAV_CMD_DO_SET_MODE, MAV_CMD_COMPONENT_ARM_DISARM, MAV_CMD_DO_SET_MISSION_CURRENT }) {
            EXPECT_EQ(command_cell(Source::COMPANION, correct_command(command), state), '-') << command;
        }
    }
}

// in flight, or a Rover that moves: in each state, also with no cut-off
TEST(AccessModel, NoDisarmOfAVehicleThatMoves)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        State state = make_state(i);
        const mavlink_command_int_t packet = correct_command(MAV_CMD_COMPONENT_ARM_DISARM);
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), state.cut_off ? '-' : 'Y') << state_names[i];
        state.disarm_permitted = false;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-') << state_names[i];
        // the station stops the vehicle in each state
        EXPECT_EQ(command_cell(Source::UNRESTRICTED, packet, state), 'Y') << state_names[i];
    }
}

TEST(AccessModel, OnlyADisarmThatIsNotForced)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        const State state = make_state(i);
        mavlink_command_int_t packet = correct_command(MAV_CMD_COMPONENT_ARM_DISARM);
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), state.cut_off ? '-' : 'Y');
        for (const float force : { 21196.0f, 2989.0f, 1.0f, -1.0f, NAN, INFINITY }) {
            packet.param1 = 0;
            packet.param2 = force;
            EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-') << force;
        }
        for (const float arm : { 1.0f, 0.5f, 2.0f, -1.0f, NAN, INFINITY }) {
            for (const float force : { 0.0f, 2989.0f, 21196.0f }) {
                packet.param1 = arm;
                packet.param2 = force;
                EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-') << arm << " " << force;
            }
        }
    }
}

TEST(AccessModel, RebootOfTheCompanion)
{
    const float actions[] = { 1.0f, 3.0f };
    for (const float action : actions) {
        SCOPED_TRACE(action);
        State state = make_state(0);
        mavlink_command_int_t packet = correct_command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN);
        packet.param1 = action;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), 'Y');

        // never while armed, also not with the force value
        state.armed = true;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-');
        packet.y = 20190226;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-');
        state.armed = false;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-');
        packet.y = 0;

        // each other field must be zero
        for (const float value : { 1.0f, -1.0f, 0.5f, 24.0f, 71.0f, 99.0f, NAN, INFINITY }) {
            mavlink_command_int_t p = packet;
            p.param2 = value;
            EXPECT_EQ(command_cell(Source::COMPANION, p, state), '-') << "param2 " << value;
            p = packet;
            p.param3 = value;
            EXPECT_EQ(command_cell(Source::COMPANION, p, state), '-') << "param3 " << value;
            p = packet;
            p.param4 = value;
            EXPECT_EQ(command_cell(Source::COMPANION, p, state), '-') << "param4 " << value;
            p = packet;
            p.z = value;
            EXPECT_EQ(command_cell(Source::COMPANION, p, state), '-') << "z " << value;
        }
        for (const int32_t value : { 1, -1, 20190226, INT32_MAX, INT32_MIN }) {
            mavlink_command_int_t p = packet;
            p.x = value;
            EXPECT_EQ(command_cell(Source::COMPANION, p, state), '-') << "x " << value;
            p = packet;
            p.y = value;
            EXPECT_EQ(command_cell(Source::COMPANION, p, state), '-') << "y " << value;
        }
    }

    // each other action: a shutdown, and the test faults
    const State state = make_state(0);
    for (const float action : { 0.0f, 2.0f, 4.0f, 42.0f, -1.0f, 1.5f, NAN, INFINITY }) {
        mavlink_command_int_t packet = correct_command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN);
        packet.param1 = action;
        EXPECT_EQ(command_cell(Source::COMPANION, packet, state), '-') << action;
    }

    // the bootloader needs the update lease (S-150), a reboot does not
    State no_lease = make_state(0);
    no_lease.bootloader_permitted = false;
    mavlink_command_int_t packet = correct_command(MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN);
    EXPECT_EQ(command_cell(Source::COMPANION, packet, no_lease), 'Y');
    packet.param1 = 3;
    EXPECT_EQ(command_cell(Source::COMPANION, packet, no_lease), '-');
}

// the live state of a program with no vehicle: the safe values
TEST(AccessModel, LiveStateWithNoVehicle)
{
    hal.util->set_soft_armed(false);
    State state = Access::companion_state();
    EXPECT_FALSE(state.armed);
    EXPECT_FALSE(state.safety_mode_permitted);
    EXPECT_FALSE(state.mission_permitted);
    EXPECT_TRUE(state.mode_permitted == nullptr || !state.mode_permitted(5));
#if AP_EXTERNAL_CONTROL_ENABLED && AP_DDS_ENABLED && AP_DDS_COMPANION_CONTROL_ENABLED
    // a build with the update lock, and no lease (S-150)
    EXPECT_FALSE(state.bootloader_permitted);
#endif
    hal.util->set_soft_armed(true);
    state = Access::companion_state();
    EXPECT_TRUE(state.armed);
    hal.util->set_soft_armed(false);
}

// ---------------------------------------------------------------------
// parameters
// ---------------------------------------------------------------------

static char parameter_cell(const std::string &name, bool armed)
{
    const bool zero = GCS_MAVLINK::companion_parameter_permitted(name.c_str(), 0.0f, armed, 0.0f);
    // values that become 0, 1 or a limit in an integer parameter
    bool each = true;
    bool one_value = false;
    for (const float value : { 1.0f, 1800.0f, 0.4f, -1.0f, -1800.0f, 1.0e9f, FLT_MAX, NAN, INFINITY }) {
        const bool permitted = GCS_MAVLINK::companion_parameter_permitted(name.c_str(), value, armed, 0.0f);
        each &= permitted;
        one_value |= permitted;
    }
    if (each != one_value || (each && !zero)) {
        // a rule that is not in the model
        return '?';
    }
    return each ? 'Y' : (zero ? 'Z' : '-');
}

// the row for a name in capital letters, nullptr for no row. This is a
// second form of the rule
static const AccessRow *parameter_row(const std::string &name)
{
    for (const AccessRow &row : access_model) {
        const std::string row_name = row.name;
        if (row.kind == Kind::PARAMETER && name == row_name) {
            return &row;
        }
    }
    return nullptr;
}

static void expect_parameter(const std::string &name, const char *expected)
{
    for (uint8_t i = 0; i < NUM_STATES; i++) {
        EXPECT_EQ(parameter_cell(name, make_state(i).armed), expected[i]) << name << ", " << state_names[i];
    }
}

TEST(AccessModel, ParameterTableIsComplete)
{
    std::set<std::string> firmware;
    for (const ParameterRow &row : companion_parameters) {
        EXPECT_LE(strlen(row.name), size_t(AP_MAX_NAME_SIZE)) << row.name;
        EXPECT_TRUE(firmware.insert(row.name).second) << "two rows for " << row.name;
    }
    std::set<std::string> model;
    for (const AccessRow &row : access_model) {
        if (row.kind == Kind::PARAMETER) {
            model.insert(row.name);
        }
    }
    std::string permitted;
    for (const std::string &name : firmware) {
        permitted += " " + name;
    }
    EXPECT_TRUE(firmware == model) << "the permitted parameters of the firmware:" << permitted;
}

TEST(AccessModel, EachPermittedParameterAndItsNearMisses)
{
    static const char refused[] = "----";
    for (const AccessRow &row : access_model) {
        const std::string name = row.name;
        std::string lower = name;
        std::transform(lower.begin(), lower.end(), lower.begin(), [](char c) { return char(tolower(c)); });
        if (row.kind == Kind::PARAMETER) {
            expect_parameter(name, row.companion);
            expect_parameter(lower, row.companion);
            expect_parameter(name.substr(0, name.size() - 1), refused);
            expect_parameter(name.substr(1), refused);
            expect_parameter(" " + name, refused);
            if (name.size() < AP_MAX_NAME_SIZE) {
                expect_parameter(name + "X", refused);
                expect_parameter(name + "_", refused);
                expect_parameter(name + " ", refused);
            }
        }
    }
    expect_parameter("", refused);
}

// a name of 16 characters has no zero in PARAM_SET. The bytes after it
// must not have an effect
TEST(AccessModel, ParameterNameWithNoZero)
{
    const char *const names[] = {
        "DDS_UPD_LOCKXXXX", "DDS_UPD_LOCK____", "DDS_UPD_LOCK    ", "INS_ACCEL_FILTER",
        "ATC_RAT_RLL_SMAX", "BRD_SAFETYOPTION", "BRD_SAFETY_DEFLT", "FLTMODE_GCSBLOCK",
    };
    for (const char after : { 'X', '_', '\0', char(0xff) }) {
        char field[2 * AP_MAX_NAME_SIZE];
        for (const char *name : names) {
            ASSERT_EQ(strlen(name), size_t(AP_MAX_NAME_SIZE)) << name;
            memset(field, after, sizeof(field));
            memcpy(field, name, AP_MAX_NAME_SIZE);
            EXPECT_FALSE(GCS_MAVLINK::companion_parameter_permitted(field, 1.0f, false, 0.0f)) << name;
            EXPECT_FALSE(GCS_MAVLINK::companion_parameter_permitted(field, 0.0f, true, 0.0f)) << name;
        }
        // positive control: the name ends at its first zero
        static const char lease[] = "DDS_UPD_LOCK";
        memset(field, after, sizeof(field));
        memcpy(field, lease, sizeof(lease));
        EXPECT_TRUE(GCS_MAVLINK::companion_parameter_permitted(field, 1.0f, false, 0.0f));
        EXPECT_TRUE(GCS_MAVLINK::companion_parameter_permitted(field, 0.0f, true, 0.0f));
        EXPECT_FALSE(GCS_MAVLINK::companion_parameter_permitted(field, 1.0f, true, 0.0f));
    }
}

// S-150: the lock with no end by time. The companion starts it and ends it,
// and does not replace it by a time
TEST(AccessModel, CompanionAndTheLockWithNoEnd)
{
    static const char *const lock = "DDS_UPD_LOCK";
    for (const float value : { 1.0f, 600.0f, 1800.0f, 29999.0f, 30001.0f, 32767.0f, 0.4f, -1.0f, NAN, INFINITY }) {
        EXPECT_FALSE(GCS_MAVLINK::companion_parameter_permitted(lock, value, false, 30000.0f)) << value;
        EXPECT_FALSE(GCS_MAVLINK::companion_parameter_permitted(lock, value, true, 30000.0f)) << value;
        EXPECT_TRUE(GCS_MAVLINK::companion_parameter_permitted(lock, value, false, 1800.0f)) << value;
    }
    for (const float present : { 0.0f, 600.0f, 30000.0f }) {
        EXPECT_TRUE(GCS_MAVLINK::companion_parameter_permitted(lock, 30000.0f, false, present)) << present;
        EXPECT_FALSE(GCS_MAVLINK::companion_parameter_permitted(lock, 30000.0f, true, present)) << present;
        EXPECT_TRUE(GCS_MAVLINK::companion_parameter_permitted(lock, 0.0f, false, present)) << present;
        EXPECT_TRUE(GCS_MAVLINK::companion_parameter_permitted(lock, 0.0f, true, present)) << present;
    }
    // the value of a different parameter gives no permission
    EXPECT_FALSE(GCS_MAVLINK::companion_parameter_permitted("DDS_HB_TIMEOUT", 0.0f, false, 30000.0f));
}

// S-150: while the vehicle is armed no source starts a lock. The rule is only
// for this name
TEST(AccessModel, NoSourceStartsTheLockWhileArmed)
{
    for (const char *name : { "DDS_UPD_LOCK", "dds_upd_lock" }) {
        for (const float value : { 1.0f, 600.0f, 30000.0f, -1.0f, NAN }) {
            EXPECT_TRUE(GCS_MAVLINK::update_lock_write_refused(name, value, true)) << name << " " << value;
            EXPECT_FALSE(GCS_MAVLINK::update_lock_write_refused(name, value, false)) << name << " " << value;
        }
        EXPECT_FALSE(GCS_MAVLINK::update_lock_write_refused(name, 0.0f, true)) << name;
    }
    for (const char *name : { "", "DDS_UPD_LOC", "DDS_UPD_LOCKX", "DDS_UPD_LOCK____", "DDS_ENABLE", "RTL_ALT_M" }) {
        EXPECT_FALSE(GCS_MAVLINK::update_lock_write_refused(name, 600.0f, true)) << name;
    }
}

// owner ruling 2026-12-24: no tuning by the companion. The names that the
// companion wrote before this ruling, and one name or more of each group
static const char *const tuning_parameters[] = {
    "ATC_ANG_RLL_P", "ATC_ANG_PIT_P", "ATC_ANG_YAW_P", "ATC_ACC_R_MAX", "ATC_ACC_P_MAX", "ATC_ACC_Y_MAX",
    "ATC_INPUT_TC", "ATC_THR_MIX_MIN", "ATC_THR_MIX_MAX", "ATC_THR_MIX_MAN",
    "ATC_RAT_RLL_P", "ATC_RAT_RLL_I", "ATC_RAT_RLL_D", "ATC_RAT_RLL_FF", "ATC_RAT_RLL_IMAX", "ATC_RAT_RLL_FLTD",
    "ATC_RAT_RLL_SMAX", "ATC_RAT_PIT_P", "ATC_RAT_PIT_D", "ATC_RAT_PIT_FLTT", "ATC_RAT_YAW_P", "ATC_RAT_YAW_FLTE",
    "PSC_NE_POS_P", "PSC_NE_VEL_P", "PSC_NE_VEL_I", "PSC_NE_VEL_D", "PSC_NE_VEL_IMAX",
    "PSC_D_POS_P", "PSC_D_VEL_P", "PSC_D_VEL_I", "PSC_D_ACC_P", "PSC_D_ACC_I", "PSC_D_ACC_D",
    "INS_GYRO_FILTER", "INS_ACCEL_FILTER", "INS_HNTCH_ENABLE", "INS_HNTCH_FREQ", "INS_HNTCH_MODE",
    "INS_HNTC2_ENABLE", "INS_HNTC2_REF", "INS_LOG_BAT_MASK", "INS_LOG_BAT_OPT",
    "FFT_ENABLE", "FFT_MINHZ", "FFT_NUM_FRAMES", "AUTOTUNE_AGGR", "AUTOTUNE_AXES", "AUTOTUNE_MIN_D",
    "MOT_THST_HOVER", "MOT_THST_EXPO", "MOT_HOVER_LEARN",
};

// the limits of the landing pad are a setting of each model. The companion
// sends the data of the pad, so it must not write them
TEST(AccessModel, LandingPadParametersAreRefused)
{
    static const char *const names[] = {
        "PLND_ENABLED", "PLND_TYPE", "PLND_STRICT", "PLND_RET_MAX", "PLND_XY_DIST_MAX", "PLND_OPTIONS",
        "PLND_LIM_DIST", "PLND_LIM_TIME", "PLND_LIM_JUMP", "PLND_LIM_SPD", "PLND_LIM_ALT", "PLND_LIM_ERR",
        "PLND_MOV_SPD", "PLND_MOV_DIST", "PLND_MOV_ACC", "PLND_MOV_RSPD",
        "PLND_MOV_LOST", "PLND_MOV_HOLD", "PLND_MOV_TRY", "PLND_MOV_BATT",
        "RNGFND1_GNDCLR", "RNGFND1_TYPE",
    };
    for (const char *name : names) {
        EXPECT_LE(strlen(name), size_t(AP_MAX_NAME_SIZE)) << name;
        expect_parameter(name, "----");
    }
}

TEST(AccessModel, TuningParametersAreRefused)
{
    for (const char *name : tuning_parameters) {
        EXPECT_LE(strlen(name), size_t(AP_MAX_NAME_SIZE)) << name;
        std::string lower = name;
        std::transform(lower.begin(), lower.end(), lower.begin(), [](char c) { return char(tolower(c)); });
        expect_parameter(name, "----");
        expect_parameter(lower, "----");
    }
}

// parameters that can start a motor, stop a failsafe, open the fence, give
// the control to a different source, or cut a link
static const char *const dangerous_parameters[] = {
    "FENCE_ENABLE", "FENCE_TYPE", "FENCE_ACTION", "FENCE_ALT_MAX", "FENCE_ALT_MIN", "FENCE_RADIUS",
    "FENCE_MARGIN", "FENCE_TOTAL", "FENCE_AUTOENABLE", "FENCE_OPTIONS", "FENCE_BRK_WAIT",
    "FS_THR_ENABLE", "FS_THR_VALUE", "FS_GCS_ENABLE", "FS_GCS_TIMEOUT", "FS_EKF_ACTION", "FS_EKF_THRESH",
    "FS_EKF_HOLD_S",
    "FS_OPTIONS", "FS_CRASH_CHECK", "FS_VIBE_ENABLE", "FS_DR_ENABLE", "THR_FAILSAFE", "THR_FS_VALUE",
    "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT", "BATT2_FS_LOW_ACT", "BATT_LOW_VOLT", "BATT_CRT_VOLT",
    "BATT_LOW_MAH", "BATT_ARM_VOLT", "BATT_MONITOR", "BATT_CAPACITY", "BATT_VOLT_MULT",
    "ARMING_CHECK", "ARMING_SKIPCHK", "ARMING_REQUIRE", "ARMING_RUDDER", "ARMING_OPTIONS",
    "BRD_SAFETY_DEFLT", "BRD_SAFETYOPTION", "BRD_OPTIONS",
    "MOT_PWM_TYPE", "MOT_PWM_MIN", "MOT_PWM_MAX", "MOT_SPIN_ARM", "MOT_SPIN_MIN", "MOT_SPIN_MAX",
    "MOT_BAT_VOLT_MAX", "MOT_SAFE_DISARM", "MOT_SAFE_TIME", "MOT_OPTIONS", "ESC_CALIBRATION", "DISARM_DELAY",
    "SERVO1_FUNCTION", "SERVO1_MIN", "SERVO1_TRIM", "SERVO1_REVERSED", "SERVO9_FUNCTION", "SERVO_BLH_MASK",
    "SERVO_DSHOT_ESC", "RELAY1_FUNCTION", "RELAY1_DEFAULT",
    "RC7_OPTION", "RC1_MIN", "RC1_REVERSED", "RC_OPTIONS", "RC_PROTOCOLS", "RC_OVERRIDE_TIME",
    "RCMAP_THROTTLE", "FLTMODE1", "FLTMODE_CH", "FLTMODE_GCSBLOCK", "SIMPLE", "TUNE", "TUNE_MAX",
    "SCR_ENABLE", "SCR_LD_CHECKSUM", "SCR_DIR_DISABLE", "SCR_USER1", "SCR_DEBUG_OPTS",
    "MAV_SYSID", "MAV_GCS_SYSID", "MAV_OPTIONS", "MAV_CC_PORT", "MAV_PAY_PORTS", "MAV_ADSB_PORT",
    "MAV1_OPTIONS", "SERIAL1_PROTOCOL", "SERIAL2_BAUD", "SERIAL2_OPTIONS", "NET_ENABLE", "NET_P1_TYPE",
    "DDS_ENABLE", "DDS_RC_CUT_CH", "DDS_HB_TIMEOUT", "DDS_SP_TIMEOUT", "DDS_LOSS_ACT", "DDS_OPTIONS",
    "DDS_LOSS_WAIT", "DDS_ALT_MIN", "DDS_SERVO_MASK", "DDS_UDP_PORT", "DDS_IF_VER",
    "FRAME_CLASS", "FRAME_TYPE", "FORMAT_VERSION", "AHRS_EKF_TYPE", "AHRS_ORIENTATION", "AHRS_GPS_USE",
    "EK3_ENABLE", "EK3_SRC1_POSXY", "EK3_SRC1_YAW", "EK3_IMU_MASK", "COMPASS_ENABLE", "COMPASS_USE",
    "COMPASS_OFS_X", "GPS1_TYPE", "INS_USE", "INS_ENABLE_MASK", "INS_ACCOFFS_X", "INS_FAST_SAMPLE",
    "INS_RAW_LOG_OPT", "CAN_P1_DRIVER", "LOG_DISARMED", "LOG_BACKEND_TYPE", "CHUTE_ENABLED", "CHUTE_TYPE",
    "GRIP_TYPE", "GRIP_AUTOCLOSE", "AVD_ENABLE", "TERRAIN_ENABLE", "OSD_TYPE", "SIM_RC_FAIL",
    "ATC_ANGLE_MAX", "ATC_RATE_FF_ENAB", "ATC_RATE_R_MAX", "ATC_ANGLE_BOOST", "ATC_ANG_LIM_TC",
    "PSC_ANGLE_MAX", "PSC_NE_JERK", "PSC_D_JERK", "ATC_LAND_R_MULT",
};

TEST(AccessModel, DangerousParametersAreRefused)
{
    EXPECT_GE(ARRAY_SIZE(dangerous_parameters), 60U);
    for (const char *name : dangerous_parameters) {
        EXPECT_LE(strlen(name), size_t(AP_MAX_NAME_SIZE)) << name;
        expect_parameter(name, "----");
    }
}

// ---------------------------------------------------------------------
// files
// ---------------------------------------------------------------------

static const uint8_t DATA_LEN = GCS_MAVLINK::FTP_DATA_LEN;

static bool file_permitted(uint8_t opcode, const std::string &data, bool armed)
{
    uint8_t field[DATA_LEN] {};
    memcpy(field, data.data(), std::min(data.size(), sizeof(field)));
    return GCS_MAVLINK::companion_file_permitted(opcode, field, sizeof(field), armed);
}

// a folder of the firmware as a request names it: with no "/" and no "./"
// at its start
static std::string folder(const char *name)
{
    std::string ret = name;
    if (ret.compare(0, 2, "./") == 0) {
        ret = ret.substr(2);
    }
    if (ret.compare(0, 1, "/") == 0) {
        ret = ret.substr(1);
    }
    return ret;
}

static const std::string LOGS = folder(HAL_BOARD_LOG_DIRECTORY);
static const std::string SCRIPTS = folder(SCRIPTING_DIRECTORY);

static const char *const readable_sys_files[] = {
    "@SYS/build.json", "@SYS/threads.txt", "@SYS/tasks.txt", "@SYS/dma.txt", "@SYS/memory.txt",
    "@SYS/uarts.txt", "@SYS/timers.txt", "@SYS/can0_stats.txt", "@SYS/can1_stats.txt",
};

struct PathAccess {
    std::string path;
    bool list;
    bool read;
    bool write;     // only while disarmed
};

static std::vector<PathAccess> path_model()
{
    std::string upper_scripts = SCRIPTS;
    std::transform(upper_scripts.begin(), upper_scripts.end(), upper_scripts.begin(), [](char c) { return char(toupper(c)); });
    std::string lower_logs = LOGS;
    std::transform(lower_logs.begin(), lower_logs.end(), lower_logs.begin(), [](char c) { return char(tolower(c)); });

    std::vector<PathAccess> ret = {
        // the folders themselves: only a list
        { "", true, false, false },
        { "/", true, false, false },
        { LOGS, true, false, false },
        { "/" + LOGS, true, false, false },
        { LOGS + "/", true, false, false },
        { SCRIPTS, true, false, false },
        { "/" + SCRIPTS, true, false, false },
        { SCRIPTS + "/", true, false, false },
        { "@PARAM", true, false, false },
        { "@MISSION", true, false, false },
        { "@ROMFS", true, false, false },
        { "@SYS", true, false, false },
        { "@SYS/", true, false, false },
        // the logs
        { LOGS + "/00000001.BIN", true, true, false },
        { "/" + LOGS + "/LASTLOG.TXT", true, true, false },
        { lower_logs + "/1.bin", true, true, false },
        // the scripts
        { SCRIPTS + "/a.lua", true, true, true },
        { "/" + SCRIPTS + "/a.lua", true, true, true },
        { upper_scripts + "/A.LUA", true, true, true },
        { SCRIPTS + "/modules", true, true, true },
        { SCRIPTS + "/modules/", true, true, true },
        { SCRIPTS + "/modules/m.lua", true, true, true },
        { SCRIPTS + "/a b-c_1.lua", true, true, true },
        // the virtual files: read only
        { "@PARAM/param.pck", true, true, false },
        { "/@PARAM/param.pck?withdefaults=1", true, true, false },
        { "@MISSION/mission.dat", true, true, false },
        { "@MISSION/fence.dat", true, true, false },
        { "@MISSION/rally.dat", true, true, false },
        { "@ROMFS/scripts/a.lua", true, true, false },
        // the secrets and the raw memory
        { "@SYS/storage.bin", true, false, false },
        { "/@SYS/storage.bin", true, false, false },
        { "@SYS/STORAGE.BIN", true, false, false },
        { "@sys/storage.bin", true, false, false },
        { "@SYS/storage.bin/", true, false, false },
        { "@SYS/flash.bin", true, false, false },
        { "@SYS/crash_dump.bin", true, false, false },
        { "@SYS/persistent.parm", true, false, false },
        { "@SYS/new_file.txt", true, false, false },
        { "@SYS/build.json/x", true, false, false },
        // the file system reads these as a file of @SYS or @PARAM
        { "@SYSstorage.bin", true, false, false },
        { "@SYSbuild.json", true, false, false },
        { "@PARAMparam.pck", true, false, false },
        // other files of the card
        { "a.txt", true, false, false },
        { "/a.txt", true, false, false },
        { "APM", true, false, false },
        { "APM/TERRAIN/N00E000.DAT", true, false, false },
        { "defaults.parm", true, false, false },
        { "eeprom.bin", true, false, false },
        { SCRIPTS + "x/a.lua", true, false, false },
        { "x" + SCRIPTS + "/a.lua", true, false, false },
        { "x/" + SCRIPTS + "/a.lua", true, false, false },
        { LOGS + "x/1.BIN", true, false, false },
        { "@UNKNOWN/file", true, false, false },
        // the form of the path is wrong
        { "//", false, false, false },
        { "//" + SCRIPTS + "/a.lua", false, false, false },
        { SCRIPTS + "//a.lua", false, false, false },
        { SCRIPTS + "/a.lua//", false, false, false },
        { ".", false, false, false },
        { "..", false, false, false },
        { "./" + SCRIPTS + "/a.lua", false, false, false },
        { SCRIPTS + "/./a.lua", false, false, false },
        { SCRIPTS + "/../a.lua", false, false, false },
        { SCRIPTS + "/..", false, false, false },
        { SCRIPTS + "/../", false, false, false },
        { SCRIPTS + "/.. /a.lua", false, false, false },
        { SCRIPTS + "/m/../../../a.txt", false, false, false },
        { SCRIPTS + "/a.lua.", false, false, false },
        { SCRIPTS + "/a.lua ", false, false, false },
        { SCRIPTS + "\\a.lua", false, false, false },
        { SCRIPTS + "/..\\a.lua", false, false, false },
        { SCRIPTS + "/A~1.LUA", false, false, false },
        { "~/a", false, false, false },
        { "0:/" + SCRIPTS + "/a.lua", false, false, false },
        { SCRIPTS + "/a\x01.lua", false, false, false },
        { SCRIPTS + "/a\n.lua", false, false, false },
        { SCRIPTS + "/a\x7f.lua", false, false, false },
        { SCRIPTS + "/a\xc4\xb1.lua", false, false, false },
        { "@SYS/../@SYS/storage.bin", false, false, false },
        { "@SYS//storage.bin", false, false, false },
        { LOGS + "/../@SYS/storage.bin", false, false, false },
        { "@ROMFS/../eeprom.bin", false, false, false },
    };
    for (const char *file : readable_sys_files) {
        ret.push_back({ file, true, true, false });
    }
    return ret;
}

TEST(AccessModel, PathTableIsComplete)
{
    std::set<std::pair<std::string, char>> firmware;
    for (const FilePathRow &row : companion_file_paths) {
        const char rule = row.rule == PathRule::FILE_READ ? 'f' : (row.rule == PathRule::FOLDER_READ ? 'r' : 'w');
        EXPECT_TRUE(firmware.insert(std::make_pair(folder(row.path), rule)).second) << "two rows for " << row.path;
    }
    std::set<std::pair<std::string, char>> model = {
        { LOGS, 'r' }, { SCRIPTS, 'w' }, { "@PARAM", 'r' }, { "@MISSION", 'r' }, { "@ROMFS", 'r' },
    };
    for (const char *file : readable_sys_files) {
        model.insert(std::make_pair(std::string(file), 'f'));
    }
    std::string permitted;
    for (const auto &row : firmware) {
        permitted += " " + row.first + ":" + row.second;
    }
    EXPECT_TRUE(firmware == model) << "the paths of the firmware:" << permitted;
}

// what an opcode needs: s nothing, d disarmed, l list, r read, w write,
// n two paths to write, - refused
static char opcode_need(uint8_t opcode)
{
    switch (opcode) {
    case MAV_FTP_OPCODE_NONE:
    case MAV_FTP_OPCODE_TERMINATESESSION:
    case MAV_FTP_OPCODE_RESETSESSION:
    case MAV_FTP_OPCODE_READFILE:
    case MAV_FTP_OPCODE_BURSTREADFILE:
    case MAV_FTP_OPCODE_ACK:
    case MAV_FTP_OPCODE_NAK:
        return 's';
    case MAV_FTP_OPCODE_WRITEFILE:
        return 'd';
    case MAV_FTP_OPCODE_LISTDIRECTORY:
        return 'l';
    case MAV_FTP_OPCODE_OPENFILERO:
    case MAV_FTP_OPCODE_CALCFILECRC:
        return 'r';
    case MAV_FTP_OPCODE_OPENFILEWO:
    case MAV_FTP_OPCODE_CREATEFILE:
    case MAV_FTP_OPCODE_TRUNCATEFILE:
    case MAV_FTP_OPCODE_REMOVEFILE:
    case MAV_FTP_OPCODE_CREATEDIRECTORY:
    case MAV_FTP_OPCODE_REMOVEDIRECTORY:
        return 'w';
    case MAV_FTP_OPCODE_RENAME:
        return 'n';
    default:
        break;
    }
    return '-';
}

static bool expected_file(uint8_t opcode, const PathAccess &path, bool armed)
{
    switch (opcode_need(opcode)) {
    case 's':
        return true;
    case 'd':
        return !armed;
    case 'l':
        return path.list;
    case 'r':
        return path.read;
    case 'w':
        return path.write && !armed;
    default:
        break;
    }
    // a rename with one path only, and each other opcode
    return false;
}

TEST(AccessModel, EachPathWithEachOpcode)
{
    for (const PathAccess &path : path_model()) {
        for (uint16_t opcode = 0; opcode <= UINT8_MAX; opcode++) {
            for (const bool armed : { false, true }) {
                EXPECT_EQ(file_permitted(opcode, path.path, armed), expected_file(opcode, path, armed))
                    << "path \"" << path.path << "\", opcode " << opcode << ", armed " << armed;
            }
        }
    }
}

TEST(AccessModel, RenameChecksTheTwoPaths)
{
    const std::vector<PathAccess> paths = path_model();
    for (const PathAccess &from : paths) {
        for (const PathAccess &to : paths) {
            const std::string data = from.path + std::string(1, '\0') + to.path;
            for (const bool armed : { false, true }) {
                EXPECT_EQ(file_permitted(MAV_FTP_OPCODE_RENAME, data, armed), from.write && to.write && !armed)
                    << "\"" << from.path << "\" to \"" << to.path << "\", armed " << armed;
            }
        }
    }
}

// GCS_FTP reads the path up to the first zero of the complete field and
// sets the last byte to zero. The check must see the same path
TEST(AccessModel, PathThatFillsTheField)
{
    const std::string start = SCRIPTS + "/";
    std::string path = start + std::string(DATA_LEN - start.size(), 'a');
    ASSERT_EQ(path.size(), size_t(DATA_LEN));
    EXPECT_TRUE(file_permitted(MAV_FTP_OPCODE_CREATEFILE, path, false));
    // the last byte does not count
    path[DATA_LEN - 1] = '~';
    EXPECT_TRUE(file_permitted(MAV_FTP_OPCODE_CREATEFILE, path, false));
    path[DATA_LEN - 2] = '~';
    EXPECT_FALSE(file_permitted(MAV_FTP_OPCODE_CREATEFILE, path, false));
    // a rename with no second path in the field
    EXPECT_FALSE(file_permitted(MAV_FTP_OPCODE_RENAME, start + std::string(DATA_LEN - start.size(), 'a'), false));
    // text after the first zero is not a part of the path
    EXPECT_TRUE(file_permitted(MAV_FTP_OPCODE_CREATEFILE, SCRIPTS + "/a.lua" + std::string(1, '\0') + "/../x", false));
    EXPECT_FALSE(file_permitted(MAV_FTP_OPCODE_CREATEFILE, std::string(1, '\0') + SCRIPTS + "/a.lua", false));
}

// ---------------------------------------------------------------------
// the class of a link and of a source
// ---------------------------------------------------------------------

static const uint16_t OPTION_UNSIGNED = 1U << 0;
static const uint16_t OPTION_COMPANION = 1U << 14;

static Source link_class(bool channel_0, int16_t port, uint16_t opts, int8_t cc_port, int8_t adsb_port, uint32_t pay_ports,
                         bool key_stored, bool key_loaded)
{
    return Access::class_from_inputs(channel_0,
                                     Access::class_inputs(channel_0, port, opts, cc_port, adsb_port, pay_ports),
                                     Access::link_checks_no_signature((opts & OPTION_UNSIGNED) != 0, key_stored, key_loaded));
}

TEST(AccessModel, LinkClassOfEachCombination)
{
    uint32_t count = 0;
    for (const bool channel_0 : { false, true }) {
        for (const int16_t port : { -1, 0, 1, 2, 9, 20, 21, 31, 32, 127 }) {
            for (const uint16_t opts : { 0x0000, 0x0001, 0x4000, 0x4001, 0xBFFE, 0xBFFF, 0xFFFE, 0xFFFF }) {
                for (const int8_t cc_port : { -1, 0, 1, 2, 21, 32, 127 }) {
                    for (const int8_t adsb_port : { -1, 0, 1, 2, 21, 32, 127 }) {
                        for (const uint32_t pay_ports : { 0UL, 1UL, 2UL, 4UL, 6UL, 0x200000UL, 0x80000000UL, 0xFFFFFFFFUL }) {
                            for (uint8_t key = 0; key < 4; key++) {
                                const bool key_stored = (key & 1) != 0;
                                const bool key_loaded = (key & 2) != 0;
                                // the order of priority, from the text of the rule
                                Source expected = Source::UNRESTRICTED;
                                if ((opts & OPTION_UNSIGNED) != 0 || (key_stored && !key_loaded)) {
                                    expected = Source::UNSIGNED;
                                }
                                if ((opts & OPTION_COMPANION) != 0 || (cc_port != -1 && cc_port == port)) {
                                    expected = Source::COMPANION;
                                }
                                if (adsb_port != -1 && adsb_port == port) {
                                    expected = Source::ADSB;
                                }
                                if (port >= 1 && port <= 31 && ((pay_ports >> port) & 1) == 1) {
                                    expected = Source::PAYLOAD;
                                }
                                if (channel_0) {
                                    // the recovery path: only the mark acts
                                    expected = (opts & OPTION_COMPANION) != 0 ? Source::COMPANION : Source::UNRESTRICTED;
                                }
                                ASSERT_EQ(link_class(channel_0, port, opts, cc_port, adsb_port, pay_ports, key_stored, key_loaded), expected)
                                    << "channel 0: " << channel_0 << ", port " << port << ", options " << opts
                                    << ", cc " << int(cc_port) << ", adsb " << int(adsb_port) << ", pay " << pay_ports
                                    << ", key stored " << key_stored << ", key loaded " << key_loaded;
                                count++;
                            }
                        }
                    }
                }
            }
        }
    }
    EXPECT_EQ(count, 2U * 10 * 8 * 7 * 7 * 8 * 4);
}

// bit 0 of MAVn_OPTIONS goes to the class in two ways. Each one alone is
// sufficient, and also a key that the link did not load
TEST(AccessModel, EachSignOfAnUnsignedLinkIsSufficient)
{
    const uint8_t no_mark = Access::class_inputs(false, 2, 0, -1, -1, 0);
    const uint8_t option = Access::class_inputs(false, 2, OPTION_UNSIGNED, -1, -1, 0);
    EXPECT_EQ(Access::class_from_inputs(false, no_mark, false), Source::UNRESTRICTED);
    EXPECT_EQ(Access::class_from_inputs(false, option, false), Source::UNSIGNED);
    EXPECT_EQ(Access::class_from_inputs(false, no_mark, true), Source::UNSIGNED);

    // the option, a key is stored, the link loaded the key
    EXPECT_FALSE(Access::link_checks_no_signature(false, false, false));
    EXPECT_FALSE(Access::link_checks_no_signature(false, true, true));
    EXPECT_TRUE(Access::link_checks_no_signature(false, true, false));
    EXPECT_TRUE(Access::link_checks_no_signature(true, false, false));
    EXPECT_TRUE(Access::link_checks_no_signature(true, true, true));
}

TEST(AccessModel, LinkClassOrderOfPriority)
{
    // one link that has each mark: the first class of the list applies
    EXPECT_EQ(link_class(false, 2, 0x4001, 2, 2, 1U << 2, true, false), Source::PAYLOAD);
    EXPECT_EQ(link_class(false, 2, 0x4001, 2, 2, 0, true, false), Source::ADSB);
    EXPECT_EQ(link_class(false, 2, 0x4001, 2, -1, 0, true, false), Source::COMPANION);
    EXPECT_EQ(link_class(false, 2, 0x4001, -1, -1, 0, true, false), Source::COMPANION);
    EXPECT_EQ(link_class(false, 2, 0x0001, -1, -1, 0, true, false), Source::UNSIGNED);
    EXPECT_EQ(link_class(false, 2, 0x0000, -1, -1, 0, true, false), Source::UNSIGNED);
    EXPECT_EQ(link_class(false, 2, 0x0000, -1, -1, 0, true, true), Source::UNRESTRICTED);
    EXPECT_EQ(link_class(false, 2, 0x0000, -1, -1, 0, false, false), Source::UNRESTRICTED);
    // the fleet: the PPP link NET_P1 (port 21) with the options 16385
    EXPECT_EQ(link_class(false, 21, 16385, 21, 5, 0, true, false), Source::COMPANION);
}

// S-114: the class comes from the values at boot. A changed value that
// gives a different class at the next boot changes the inputs, and
// port_settings_changed() compares them
TEST(AccessModel, ChangedPortSettingsChangeTheInputs)
{
    const uint8_t boot = Access::class_inputs(false, 2, 0, -1, -1, 0);
    EXPECT_NE(Access::class_inputs(false, 2, 0x4000, -1, -1, 0), boot);
    EXPECT_NE(Access::class_inputs(false, 2, 0x0001, -1, -1, 0), boot);
    EXPECT_NE(Access::class_inputs(false, 2, 0, 2, -1, 0), boot);
    EXPECT_NE(Access::class_inputs(false, 2, 0, -1, 2, 0), boot);
    EXPECT_NE(Access::class_inputs(false, 2, 0, -1, -1, 1U << 2), boot);
    // a setting of a different port, and the other option bits
    EXPECT_EQ(Access::class_inputs(false, 2, 0xBFFE, 3, 4, 1U << 5), boot);
    // channel 0: only the mark
    const uint8_t usb = Access::class_inputs(true, 0, 0, -1, -1, 0);
    EXPECT_EQ(Access::class_inputs(true, 0, 0xBFFF, 0, 0, 0xFFFFFFFFUL), usb);
    EXPECT_NE(Access::class_inputs(true, 0, 0x4000, -1, -1, 0), usb);
}

// the station has a higher rank than the companion: only an upload of the
// companion gives way, and only to the station or USB
TEST(AccessModel, OnlyTheStationTakesAnUploadOfTheCompanion)
{
    for (const Source active : { Source::UNRESTRICTED, Source::COMPANION, Source::PAYLOAD, Source::ADSB, Source::UNSIGNED }) {
        for (const Source source : { Source::UNRESTRICTED, Source::COMPANION, Source::PAYLOAD, Source::ADSB, Source::UNSIGNED }) {
            const bool expected = active == Source::COMPANION && source == Source::UNRESTRICTED;
            EXPECT_EQ(Access::upload_gives_way(active, source), expected) << int(active) << " " << int(source);
        }
    }
}

// the station gets a text when the companion changes the mission. The station
// knows its own changes
TEST(AccessModel, OnlyAMissionOfTheCompanionGivesAText)
{
    for (const Source source : { Source::UNRESTRICTED, Source::COMPANION, Source::PAYLOAD, Source::ADSB, Source::UNSIGNED }) {
        for (const MAV_MISSION_TYPE type : { MAV_MISSION_TYPE_MISSION, MAV_MISSION_TYPE_FENCE, MAV_MISSION_TYPE_RALLY }) {
            const bool expected = source == Source::COMPANION && type == MAV_MISSION_TYPE_MISSION;
            EXPECT_EQ(Access::change_text_due(source, type), expected) << int(source) << " " << int(type);
        }
    }
}

// These commands are only for a disarmed vehicle. The numbers are the ones of
// MAVLink. Each other command, and each other value, keeps its own checks
TEST(CommandWhileArmed, OnlyTheCommandsOfTheRule)
{
    const auto needs_disarm = [](uint16_t command, float p1, float p2, float p3, float p4) {
        mavlink_command_int_t packet {};
        packet.command = command;
        packet.param1 = p1;
        packet.param2 = p2;
        packet.param3 = p3;
        packet.param4 = p4;
        return Access::command_needs_disarm(packet);
    };
    const uint16_t FLASH_BOOTLOADER = 42650;
    const uint16_t PREFLIGHT_STORAGE = 245;
    const uint16_t PREFLIGHT_REBOOT_SHUTDOWN = 246;
    const uint16_t START_RX_PAIR = 500;
    const uint16_t FIXED_MAG_CAL_YAW = 42006;

    for (const uint16_t command : { START_RX_PAIR, FIXED_MAG_CAL_YAW }) {
        EXPECT_TRUE(needs_disarm(command, 0, 0, 0, 0)) << command;
        EXPECT_TRUE(needs_disarm(command, 90, 1, 1, 1)) << command;
    }

    EXPECT_TRUE(needs_disarm(FLASH_BOOTLOADER, 0, 0, 0, 0));
    EXPECT_TRUE(needs_disarm(FLASH_BOOTLOADER, 1, 1, 1, 1));

    // the reset of the parameters is the value 2 only
    EXPECT_TRUE(needs_disarm(PREFLIGHT_STORAGE, 2, 0, 0, 0));
    for (const float value : { 0.0f, 1.0f, 3.0f }) {
        EXPECT_FALSE(needs_disarm(PREFLIGHT_STORAGE, value, 0, 0, 0)) << value;
    }

    // the DFU mode is these four values only. The usual reboot has its own check,
    // and a person can force it
    EXPECT_TRUE(needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 42, 24, 71, 99));
    EXPECT_FALSE(needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 1, 0, 0, 0));
    EXPECT_FALSE(needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 3, 0, 0, 0));
    EXPECT_FALSE(needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 1, 24, 71, 99));
    EXPECT_FALSE(needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 42, 0, 71, 99));
    EXPECT_FALSE(needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 42, 24, 0, 99));
    EXPECT_FALSE(needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 42, 24, 71, 98));

    // a value that is no number, with no floating point exception: SITL stops there
    for (const float bad : { NAN, INFINITY, -INFINITY }) {
        feclearexcept(FE_ALL_EXCEPT);
        const bool result = needs_disarm(PREFLIGHT_STORAGE, bad, 0, 0, 0) ||
                            needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, bad, 24, 71, 99) ||
                            needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 42, bad, 71, 99) ||
                            needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 42, 24, bad, 99) ||
                            needs_disarm(PREFLIGHT_REBOOT_SHUTDOWN, 42, 24, 71, bad);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0) << bad;
        EXPECT_FALSE(result) << bad;
    }
    feclearexcept(FE_ALL_EXCEPT);

    // no other command, for example an arm, a disarm, a mode or a landing
    for (uint32_t command = 0; command <= UINT16_MAX; command++) {
        if (command != FLASH_BOOTLOADER && command != PREFLIGHT_STORAGE && command != PREFLIGHT_REBOOT_SHUTDOWN &&
            command != START_RX_PAIR && command != FIXED_MAG_CAL_YAW) {
            ASSERT_FALSE(needs_disarm(command, 2, 0, 0, 0)) << command;
            ASSERT_FALSE(needs_disarm(command, 42, 24, 71, 99)) << command;
        }
    }
}

#if AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED
// a message waits if it has a time or the blocking flag (value 8), and for no
// other reason
TEST(CommandWhileArmed, SerialControlThatWaits)
{
    for (uint16_t flags = 0; flags <= UINT8_MAX; flags++) {
        mavlink_serial_control_t packet {};
        packet.flags = flags;
        packet.baudrate = 57600;
        packet.count = 70;
        EXPECT_EQ(Access::serial_control_waits(packet), (flags & 8) != 0) << flags;
        for (const uint16_t timeout : { 1, 256, 65535 }) {
            packet.timeout = timeout;
            EXPECT_TRUE(Access::serial_control_waits(packet)) << flags << " " << timeout;
        }
    }
}
#endif

TEST(AccessModel, SourceClassOfEachComponent)
{
    for (uint16_t compid = 0; compid <= UINT8_MAX; compid++) {
        const bool onboard_computer = compid >= 191 && compid <= 194;
        EXPECT_EQ(GCS_MAVLINK::class_of_source(Source::UNRESTRICTED, compid),
                  onboard_computer ? Source::COMPANION : Source::UNRESTRICTED) << compid;
        for (const Source link : restricted_sources) {
            EXPECT_EQ(GCS_MAVLINK::class_of_source(link, compid), link) << compid;
        }
    }
}

#if AP_MAVLINK_SIGNING_ENABLED
TEST(AccessModel, SigningKeyWarning)
{
    EXPECT_TRUE(Access::signing_key_warning_due(21, true, false));
    EXPECT_TRUE(Access::signing_key_warning_due(0, true, false));
    EXPECT_FALSE(Access::signing_key_warning_due(21, true, true));
    EXPECT_FALSE(Access::signing_key_warning_due(21, false, false));
    EXPECT_FALSE(Access::signing_key_warning_due(-1, true, false));
}
#endif

// ---------------------------------------------------------------------
// the forward rules and the route limits
// ---------------------------------------------------------------------

enum class Target : uint8_t { NO_TARGET, BROADCAST, OWN, STATION, OTHER };

static const Target all_targets[] = { Target::NO_TARGET, Target::BROADCAST, Target::OWN, Target::STATION, Target::OTHER };
static const Source all_sources[] = { Source::UNRESTRICTED, Source::COMPANION, Source::PAYLOAD, Source::ADSB, Source::UNSIGNED };

static bool forward(Source source, const mavlink_message_t &msg, Target target, Source out)
{
    int16_t target_system = -1;
    switch (target) {
    case Target::NO_TARGET:
        break;
    case Target::BROADCAST:
        target_system = 0;
        break;
    case Target::OWN:
        target_system = OWN_SYSID;
        break;
    case Target::STATION:
        target_system = STATION_SYSID;
        break;
    case Target::OTHER:
        target_system = OTHER_SYSID;
        break;
    }
    return GCS_MAVLINK::forward_allowed(source, msg, target_system, target == Target::STATION, out);
}

static bool expected_forward(Source source, const mavlink_message_t &msg, uint16_t command, Target target, Source out)
{
    static const std::set<uint32_t> companion_to_station = {
        MAVLINK_MSG_ID_STATUSTEXT, MAVLINK_MSG_ID_CAMERA_INFORMATION, MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION,
        MAVLINK_MSG_ID_GIMBAL_DEVICE_ATTITUDE_STATUS, MAVLINK_MSG_ID_GIMBAL_MANAGER_INFORMATION,
        MAVLINK_MSG_ID_GIMBAL_MANAGER_STATUS,
    };
    static const std::set<uint32_t> companion_to_station_target = {
        MAVLINK_MSG_ID_COMMAND_ACK, MAVLINK_MSG_ID_TUNNEL,
    };
    static const std::set<uint16_t> companion_board_commands = {
        MAV_CMD_USER_1, MAV_CMD_USER_2, MAV_CMD_USER_4, MAV_CMD_REQUEST_MESSAGE,
    };
    static const std::set<uint32_t> payload_ids = {
        MAVLINK_MSG_ID_HEARTBEAT, MAVLINK_MSG_ID_STATUSTEXT, MAVLINK_MSG_ID_COMMAND_ACK, MAVLINK_MSG_ID_NAMED_VALUE_INT,
        MAVLINK_MSG_ID_PARAM_VALUE, MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL, MAVLINK_MSG_ID_AUTOPILOT_VERSION,
    };
    const uint32_t id = msg.msgid;
    const bool to_all = target == Target::NO_TARGET || target == Target::BROADCAST;
    if (id == MAVLINK_MSG_ID_SETUP_SIGNING || out == Source::ADSB) {
        return false;
    }
    switch (source) {
    case Source::UNRESTRICTED:
        return true;
    case Source::COMPANION: {
        const bool computer = msg.compid >= 191 && msg.compid <= 194;
        if (msg.sysid != OWN_SYSID || !(computer || msg.compid == 100 || msg.compid == 154)) {
            return false;
        }
        if (id == MAVLINK_MSG_ID_HEARTBEAT) {
            return true;
        }
        if (companion_to_station.count(id) != 0) {
            return out == Source::UNRESTRICTED;
        }
        if (companion_to_station_target.count(id) != 0) {
            return out == Source::UNRESTRICTED && (to_all || target == Target::STATION);
        }
        if (id == MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL) {
            return out == Source::PAYLOAD && computer;
        }
        if (id == MAVLINK_MSG_ID_COMMAND_LONG) {
            return out == Source::PAYLOAD && computer && companion_board_commands.count(command) != 0;
        }
        return false;
    }
    case Source::PAYLOAD:
        return (out == Source::UNRESTRICTED || out == Source::COMPANION) &&
               target != Target::OTHER && payload_ids.count(id) != 0;
    case Source::ADSB:
        return false;
    case Source::UNSIGNED:
        return id == MAVLINK_MSG_ID_HEARTBEAT && out != Source::PAYLOAD;
    }
    return false;
}

TEST(AccessModel, ForwardRules)
{
    mavlink_system.sysid = OWN_SYSID;
    mavlink_system.compid = 1;
    // each message id. The table above has the listed ids, each other id
    // has no rule
    for (uint32_t msgid = 0; msgid < MSGID_SWEEP_END; msgid++) {
        const mavlink_message_t msg = msgid == MAVLINK_MSG_ID_COMMAND_LONG ? command_long(MAV_CMD_USER_1) : correct_message(msgid);
        for (const Source source : all_sources) {
            for (const Source out : all_sources) {
                for (const Target target : all_targets) {
                    ASSERT_EQ(forward(source, msg, target, out), expected_forward(source, msg, MAV_CMD_USER_1, target, out))
                        << source_name(source) << " to " << source_name(out) << ", message " << msgid
                        << ", target " << int(target);
                }
            }
        }
    }
}

TEST(AccessModel, ForwardRulesUseTheIdentityOfTheSender)
{
    mavlink_system.sysid = OWN_SYSID;
    mavlink_system.compid = 1;
    static const uint32_t ids[] = {
        MAVLINK_MSG_ID_HEARTBEAT, MAVLINK_MSG_ID_STATUSTEXT, MAVLINK_MSG_ID_COMMAND_ACK, MAVLINK_MSG_ID_TUNNEL,
        MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL, MAVLINK_MSG_ID_COMMAND_LONG, MAVLINK_MSG_ID_CAMERA_INFORMATION,
        MAVLINK_MSG_ID_NAMED_VALUE_INT, MAVLINK_MSG_ID_SETUP_SIGNING,
        // three ids with no rule
        MAVLINK_MSG_ID_PARAM_SET, MAVLINK_MSG_ID_SET_MODE, MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE,
    };
    for (const uint32_t msgid : ids) {
        mavlink_message_t msg = msgid == MAVLINK_MSG_ID_COMMAND_LONG ? command_long(MAV_CMD_USER_1) : correct_message(msgid);
        for (const uint8_t sysid : { OWN_SYSID, OTHER_SYSID, STATION_SYSID, uint8_t(0) }) {
            for (uint16_t compid = 0; compid <= UINT8_MAX; compid++) {
                msg.sysid = sysid;
                msg.compid = compid;
                for (const Source source : all_sources) {
                    for (const Source out : all_sources) {
                        for (const Target target : all_targets) {
                            ASSERT_EQ(forward(source, msg, target, out), expected_forward(source, msg, MAV_CMD_USER_1, target, out))
                                << source_name(source) << " to " << source_name(out) << ", message " << msgid
                                << ", target " << int(target) << ", from " << int(sysid) << "/" << compid;
                        }
                    }
                }
            }
        }
    }
}

TEST(AccessModel, ForwardedCommandsToAPayloadBoard)
{
    mavlink_system.sysid = OWN_SYSID;
    mavlink_system.compid = 1;
    for (uint32_t command = 0; command <= UINT16_MAX; command++) {
        const mavlink_message_t msg = command_long(command);
        for (const Source out : all_sources) {
            ASSERT_EQ(forward(Source::COMPANION, msg, Target::OWN, out),
                      expected_forward(Source::COMPANION, msg, command, Target::OWN, out)) << command;
        }
    }
}

TEST(AccessModel, RouteLimits)
{
    mavlink_system.sysid = OWN_SYSID;
    mavlink_message_t msg = correct_message(MAVLINK_MSG_ID_HEARTBEAT);
    for (uint8_t routes = 0; routes <= MAVLINK_MAX_ROUTES; routes++) {
        EXPECT_TRUE(GCS_MAVLINK::route_allowed(Source::UNRESTRICTED, msg, routes));
        EXPECT_EQ(GCS_MAVLINK::route_allowed(Source::PAYLOAD, msg, routes), routes < 4) << int(routes);
        EXPECT_EQ(GCS_MAVLINK::route_allowed(Source::ADSB, msg, routes), routes < 1) << int(routes);
        EXPECT_EQ(GCS_MAVLINK::route_allowed(Source::UNSIGNED, msg, routes), routes < 2) << int(routes);
    }
    // the companion's link: only the identity of the companion
    uint16_t identities = 0;
    for (uint16_t sysid = 0; sysid <= UINT8_MAX; sysid++) {
        for (uint16_t compid = 0; compid <= UINT8_MAX; compid++) {
            msg.sysid = sysid;
            msg.compid = compid;
            const bool expected = sysid == OWN_SYSID &&
                                  ((compid >= 191 && compid <= 194) || compid == 100 || compid == 154);
            ASSERT_EQ(GCS_MAVLINK::route_allowed(Source::COMPANION, msg, 0), expected) << sysid << "/" << compid;
            if (expected) {
                identities++;
            }
        }
    }
    EXPECT_EQ(identities, 6U);
}

// ---------------------------------------------------------------------
// a fuzz with a fixed seed. Each test compares the gate with a second form
// of the rule
// ---------------------------------------------------------------------

static const uint32_t FUZZ_SEED = 0x20261223;
static const uint32_t FUZZ_RUNS = 300000;

class Random
{
public:
    explicit Random(uint32_t seed) : value(seed) {}
    uint32_t next()
    {
        // xorshift32
        value ^= value << 13;
        value ^= value >> 17;
        value ^= value << 5;
        return value;
    }
    // a number from 0 to end - 1
    uint32_t below(uint32_t end) { return next() % end; }
    bool one_in(uint32_t n) { return below(n) == 0; }

private:
    uint32_t value;
};

static std::string hex(const void *data, size_t len)
{
    static const char digits[] = "0123456789abcdef";
    std::string ret;
    for (size_t i = 0; i < len; i++) {
        const uint8_t byte = static_cast<const uint8_t *>(data)[i];
        ret += digits[byte >> 4];
        ret += digits[byte & 0xF];
    }
    return ret;
}

static const AccessRow &random_row(Random &random, Kind kind)
{
    while (true) {
        const AccessRow &row = access_model[random.below(ARRAY_SIZE(access_model))];
        if (row.kind == kind) {
            return row;
        }
    }
}

// a float that is a special value, a small number or random bits
static float random_float(Random &random)
{
    static const float special[] = { 0, 1, -1, 3, 5, 42, 255, 256, 2989, 21196, NAN, INFINITY, -INFINITY };
    if (!random.one_in(4)) {
        return special[random.below(ARRAY_SIZE(special))];
    }
    const uint32_t bits = random.next();
    float ret;
    static_assert(sizeof(ret) == sizeof(bits), "a float has 32 bits");
    memcpy(&ret, &bits, sizeof(ret));
    return ret;
}

TEST(AccessModelFuzz, Messages)
{
    Random random(FUZZ_SEED);
    for (uint32_t run = 0; run < FUZZ_RUNS; run++) {
        uint32_t msgid = random_row(random, Kind::MESSAGE).number;
        if (random.one_in(4)) {
            msgid = random.next() & 0xFFFFFF;
        }
        uint8_t payload[MAVLINK_MAX_PAYLOAD_LEN];
        for (uint8_t &byte : payload) {
            byte = random.one_in(2) ? uint8_t(random.below(5)) : uint8_t(random.next());
        }
        const uint8_t len = random.below(sizeof(payload) + 1);
        // the parser writes zeros after a short payload
        memset(&payload[len], 0, sizeof(payload) - len);
        mavlink_message_t msg = make_raw_message(msgid, payload, sizeof(payload));
        msg.len = len;
        if (random.one_in(2) && (msgid == MAVLINK_MSG_ID_MISSION_ITEM || msgid == MAVLINK_MSG_ID_MISSION_ITEM_INT)) {
            // an item with a correct command, or a command near it
            const uint16_t command = random_row(random, Kind::MISSION_ITEM).number + random.below(3) - 1;
            const uint8_t type = random.below(4);
            const uint8_t current = random.below(5);
            msg = msgid == MAVLINK_MSG_ID_MISSION_ITEM ? mission_item(command, type, current) : mission_item_int(command, type, current);
        }
        if (random.one_in(2) && msgid == MAVLINK_MSG_ID_OBSTACLE_DISTANCE) {
            // random bytes are almost never correct distances
            mavlink_obstacle_distance_t p = obstacle_packet();
            p.increment = random.below(60);
            p.increment_f = random_float(random);
            p.angle_offset = random_float(random);
            p.min_distance = random.below(50);
            p.max_distance = random.below(12000);
            p.distances[random.below(72)] = random.below(40);
            p.frame = random.below(4) + 10;
            p.time_usec += int64_t(random.below(1200)) * 1000 - 600000;
            msg = obstacle_message(p);
        }
        if (msgid == MAVLINK_MSG_ID_TRAJECTORY_REPRESENTATION_WAYPOINTS && random.one_in(2)) {
            msg = way_message(BOOT_US + int64_t(random.below(2000)) * 1000 - 1200000);
        }
        if (msgid == MAVLINK_MSG_ID_LANDING_TARGET && !random.one_in(4)) {
            // a correct position or direction with one value of the fuzz
            mavlink_landing_target_t p = landing_target();
            p.position_valid = random.below(3);
            p.time_usec += int64_t(random.below(1200)) * 1000 - 600000;
            switch (random.below(7)) {
            case 0:
                p.frame = random.below(24);
                break;
            case 1:
                p.x = random_float(random);
                break;
            case 2:
                p.y = random_float(random);
                break;
            case 3:
                p.z = random_float(random);
                break;
            case 4:
                p.distance = random_float(random);
                break;
            case 5:
                p.angle_x = random_float(random);
                break;
            default:
                p.angle_y = random_float(random);
                break;
            }
            msg = make_message(MAVLINK_MSG_ID_LANDING_TARGET, p);
        }
        const Source source = restricted_sources[random.below(ARRAY_SIZE(restricted_sources))];
        const uint8_t state_index = random.below(NUM_STATES);
        const State state = make_state(state_index);

        // the cell of the table, then the content of the message
        char expected = expected_cell(find_row(Kind::MESSAGE, msgid), source, state_index);
        if (source == Source::COMPANION && expected != '-') {
            uint8_t type = MAV_MISSION_TYPE_MISSION;
            switch (msgid) {
            case MAVLINK_MSG_ID_SET_MODE: {
                mavlink_set_mode_t p;
                mavlink_msg_set_mode_decode(&msg, &p);
                if ((p.base_mode & 1) == 0 || !state.mode_permitted(p.custom_mode)) {
                    expected = '-';
                }
                break;
            }
            case MAVLINK_MSG_ID_LANDING_TARGET: {
                mavlink_landing_target_t p;
                mavlink_msg_landing_target_decode(&msg, &p);
                const bool frame = p.frame == 12 || p.frame == 20;
                const bool time = time_permitted(p.time_usec, state.boot_us, DATA_OLD_US);
                const bool far = !(fabsf(p.distance) <= 100) || p.distance < 0;
                const bool pos = p.distance >= 0.01f && fabsf(p.x) <= 100 && fabsf(p.y) <= 100 && fabsf(p.z) <= 100;
                const bool angles = fabsf(p.angle_x) <= 1.396f && fabsf(p.angle_y) <= 1.396f;
                const bool content = p.position_valid == 1 ? pos : (p.position_valid == 0 && angles);
                if (!frame || !time || far || !content) {
                    expected = '-';
                }
                break;
            }
            case MAVLINK_MSG_ID_MISSION_COUNT: {
                mavlink_mission_count_t p;
                mavlink_msg_mission_count_decode(&msg, &p);
                type = p.mission_type;
                break;
            }
            case MAVLINK_MSG_ID_MISSION_CLEAR_ALL: {
                mavlink_mission_clear_all_t p;
                mavlink_msg_mission_clear_all_decode(&msg, &p);
                type = p.mission_type;
                break;
            }
            case MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST: {
                mavlink_mission_write_partial_list_t p;
                mavlink_msg_mission_write_partial_list_decode(&msg, &p);
                type = p.mission_type;
                break;
            }
            case MAVLINK_MSG_ID_MISSION_ITEM:
            case MAVLINK_MSG_ID_MISSION_ITEM_INT: {
                uint16_t command;
                uint8_t current;
                uint8_t item_type;
                if (msgid == MAVLINK_MSG_ID_MISSION_ITEM) {
                    mavlink_mission_item_t p;
                    mavlink_msg_mission_item_decode(&msg, &p);
                    command = p.command;
                    current = p.current;
                    item_type = p.mission_type;
                } else {
                    mavlink_mission_item_int_t p;
                    mavlink_msg_mission_item_int_decode(&msg, &p);
                    command = p.command;
                    current = p.current;
                    item_type = p.mission_type;
                }
                if (current == 2 || current == 3 || (item_type != 0 && item_type != 2)) {
                    expected = '-';
                } else if (item_type == 0 && find_row(Kind::MISSION_ITEM, command) == nullptr) {
                    expected = 'a';
                }
                break;
            }
            case MAVLINK_MSG_ID_TRAJECTORY_REPRESENTATION_WAYPOINTS: {
                if (!time_permitted(mavlink_message_time_usec(msg), state.boot_us, WAY_OLD_US)) {
                    expected = '-';
                }
                break;
            }
            case MAVLINK_MSG_ID_OBSTACLE_DISTANCE: {
                mavlink_obstacle_distance_t p;
                mavlink_msg_obstacle_distance_decode(&msg, &p);
                const double width = fabsf(p.increment_f) < FLT_EPSILON ? double(p.increment) : double(p.increment_f);
                bool correct = p.frame == 12 && width >= 1 && width <= 45 && p.angle_offset >= -360 && p.angle_offset <= 360 &&
                               p.min_distance >= 1 && p.min_distance < p.max_distance;
                if (correct) {
                    const int used = std::min(72, int(360 / width + 0.5));
                    int unknown = 0;
                    for (int i = 0; i < used; i++) {
                        unknown += p.distances[i] == 65535 ? 1 : 0;
                    }
                    correct = unknown < used;
                }
                // CR-0023: the time of the vehicle, and not more than 0.5 s of difference
                correct = correct && time_permitted(p.time_usec, state.boot_us, DATA_OLD_US);
                if (!correct) {
                    expected = '-';
                }
                break;
            }
            default:
                break;
            }
            if (type != MAV_MISSION_TYPE_MISSION && type != MAV_MISSION_TYPE_RALLY) {
                expected = 'a';
            }
        } else if (source == Source::PAYLOAD && msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_command_long_t p;
            mavlink_msg_command_long_decode(&msg, &p);
            expected = p.command == MAV_CMD_SET_MESSAGE_INTERVAL ? 'F' : '-';
        } else if (source == Source::UNSIGNED && msgid == MAVLINK_MSG_ID_MISSION_REQUEST_LIST) {
            mavlink_mission_request_list_t p;
            mavlink_msg_mission_request_list_decode(&msg, &p);
            expected = p.mission_type <= 1 ? 'Y' : '-';
        } else if (source == Source::UNSIGNED && msgid == MAVLINK_MSG_ID_MISSION_REQUEST_INT) {
            mavlink_mission_request_int_t p;
            mavlink_msg_mission_request_int_decode(&msg, &p);
            expected = p.mission_type <= 1 ? 'Y' : '-';
        }
        ASSERT_EQ(message_cell(source, msg, state), expected)
            << "seed " << FUZZ_SEED << ", run " << run << ", " << source_name(source) << ", " << state_names[state_index]
            << ", message " << msgid << ", length " << int(msg.len) << ", payload " << hex(_MAV_PAYLOAD(&msg), MAVLINK_MAX_PAYLOAD_LEN);
    }
}

TEST(AccessModelFuzz, Commands)
{
    Random random(FUZZ_SEED);
    for (uint32_t run = 0; run < FUZZ_RUNS; run++) {
        mavlink_command_int_t packet {};
        packet.command = random_row(random, Kind::COMMAND).number;
        if (random.one_in(3)) {
            packet.command = random.next();
        }
        if (!random.one_in(4)) {
            packet.param1 = random_float(random);
            packet.param2 = random.one_in(2) ? 0 : random_float(random);
        }
        if (random.one_in(3)) {
            packet.param3 = random_float(random);
            packet.param4 = random_float(random);
            packet.z = random_float(random);
            packet.x = random.next();
            packet.y = random.one_in(2) ? 20190226 : random.next();
        }
        const Source source = restricted_sources[random.below(ARRAY_SIZE(restricted_sources))];
        const uint8_t state_index = random.below(NUM_STATES);
        State state = make_state(state_index);
        state.bootloader_permitted = random.one_in(2);
        state.disarm_permitted = random.one_in(2);

        char expected = expected_cell(find_row(Kind::COMMAND, packet.command), source, state_index);
        if (source == Source::COMPANION && expected == 'Y') {
            // copies: the fields of a packed structure have no reference
            const float p1 = packet.param1;
            const float p2 = packet.param2;
            bool correct = true;
            switch (packet.command) {
            case MAV_CMD_DO_SET_MODE:
                correct = p1 >= 0 && p1 <= 255 && p2 >= 0 && p2 <= 255 &&
                          (int(p1) % 2) == 1 && state.mode_permitted(uint32_t(p2));
                break;
            case MAV_CMD_COMPONENT_ARM_DISARM:
                correct = is_zero(p1) && is_zero(p2) && state.disarm_permitted;
                break;
            case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:
                correct = (is_equal(p1, 1.0f) || (is_equal(p1, 3.0f) && state.bootloader_permitted)) &&
                          is_zero(p2) && is_zero(float(packet.param3)) && is_zero(float(packet.param4)) &&
                          is_zero(float(packet.z)) && packet.x == 0 && packet.y == 0;
                break;
            default:
                break;
            }
            if (!correct) {
                expected = '-';
            }
        }
        if (expected == 'Y' && !values_usable(packet)) {
            expected = '-';
        }
        ASSERT_EQ(command_cell(source, packet, state), expected)
            << "seed " << FUZZ_SEED << ", run " << run << ", " << source_name(source) << ", " << state_names[state_index]
            << ", command " << uint32_t(packet.command) << ", packet " << hex(&packet, sizeof(packet));
    }
}

TEST(AccessModelFuzz, ParameterNames)
{
    static const char characters[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789__abcxyz";
    Random random(FUZZ_SEED);
    for (uint32_t run = 0; run < FUZZ_RUNS; run++) {
        // a permitted name, a tuning name or a dangerous name, then some
        // changes of characters
        std::string name;
        switch (random.below(4)) {
        case 0:
            name = random_row(random, Kind::PARAMETER).name;
            break;
        case 1:
            name = tuning_parameters[random.below(ARRAY_SIZE(tuning_parameters))];
            break;
        case 2:
            name = dangerous_parameters[random.below(ARRAY_SIZE(dangerous_parameters))];
            break;
        default:
            break;
        }
        name.resize(std::min(name.size(), size_t(AP_MAX_NAME_SIZE)));
        for (uint32_t changes = random.below(4); changes > 0; changes--) {
            const char c = random.one_in(8) ? char(random.next()) : characters[random.below(sizeof(characters) - 1)];
            const uint32_t position = random.below(name.size() + 1);
            if (position < name.size() && random.one_in(3)) {
                name.erase(position, 1);
            } else if (position < name.size() && random.one_in(2)) {
                name[position] = c;
            } else if (name.size() < AP_MAX_NAME_SIZE) {
                name.insert(position, 1, c);
            }
        }
        char field[AP_MAX_NAME_SIZE + 4];
        memset(field, 'Z', sizeof(field));
        memcpy(field, name.data(), name.size());
        if (name.size() < AP_MAX_NAME_SIZE) {
            field[name.size()] = '\0';
        }
        // the name ends at its first zero. The letters have no case
        std::string upper = name.substr(0, name.find('\0'));
        for (char &c : upper) {
            if (c >= 'a' && c <= 'z') {
                c = c - 'a' + 'A';
            }
        }
        const AccessRow *row = parameter_row(upper);
        const bool armed = random.one_in(2);
        const float value = random.one_in(2) ? 0.0f : 30.0f;
        const char cell = row != nullptr ? row->companion[armed ? 2 : 0] : '-';
        const bool expected = cell == 'Y' || (cell == 'Z' && is_zero(value));
        ASSERT_EQ(GCS_MAVLINK::companion_parameter_permitted(field, value, armed, 0.0f), expected)
            << "seed " << FUZZ_SEED << ", run " << run << ", armed " << armed << ", value " << value << ", name " << hex(field, AP_MAX_NAME_SIZE);
    }
}

// a second form of the path rule: split the path into its parts
struct PathParts {
    bool correct;
    std::vector<std::string> parts;
};

static PathParts split_path(std::string path)
{
    PathParts ret { true, {} };
    if (!path.empty() && path[0] == '/') {
        path.erase(0, 1);
    }
    if (path.empty()) {
        return ret;
    }
    if (path.size() > 1 && path.back() == '/') {
        path.pop_back();
    }
    std::string part;
    for (const char c : path + "/") {
        if (c != '/') {
            part += c;
            if (c < 0x20 || c > 0x7D || c == '\\' || c == ':') {
                ret.correct = false;
            }
            continue;
        }
        if (part.empty() || part.back() == '.' || part.back() == ' ') {
            ret.correct = false;
        }
        for (char &letter : part) {
            letter = char(tolower(uint8_t(letter)));
        }
        ret.parts.push_back(part);
        part.clear();
    }
    return ret;
}

static bool starts_with(const std::vector<std::string> &parts, const std::string &name)
{
    const std::vector<std::string> first = split_path(name).parts;
    return parts.size() > first.size() && std::equal(first.begin(), first.end(), parts.begin());
}

static bool expected_path(const std::string &path, bool write)
{
    const PathParts split = split_path(path);
    if (!split.correct) {
        return false;
    }
    if (starts_with(split.parts, SCRIPTS)) {
        return true;
    }
    if (write) {
        return false;
    }
    for (const std::string &name : { LOGS, std::string("@PARAM"), std::string("@MISSION"), std::string("@ROMFS") }) {
        if (starts_with(split.parts, name)) {
            return true;
        }
    }
    for (const char *file : readable_sys_files) {
        if (split.parts == split_path(file).parts) {
            return true;
        }
    }
    return false;
}

TEST(AccessModelFuzz, Paths)
{
    const std::vector<std::string> pieces = {
        "/", "/", "/", "/", ".", "..", "/../", "//", "~", "~1", "\\", ":", " ", SCRIPTS, SCRIPTS, SCRIPTS + "/", LOGS, LOGS + "/",
        "@SYS", "@SYS/", "@sys/", "@PARAM", "@PARAM/", "@MISSION/", "@ROMFS/", "storage.bin", "build.json", "fence.dat",
        "a.lua", "a", "APM", "scripts", "SCRIPTS", "LOGS", std::string(1, '\0'), std::string(1, '\0'), "\xff", "\x01", "?",
    };
    Random random(FUZZ_SEED);
    for (uint32_t run = 0; run < FUZZ_RUNS; run++) {
        std::string data;
        if (random.one_in(3)) {
            data = (random.one_in(2) ? "/" : "") + SCRIPTS + "/a.lua";
            if (random.one_in(2)) {
                data += std::string(1, '\0') + SCRIPTS + "/b.lua";
            }
        }
        for (uint32_t i = random.below(6); i > 0; i--) {
            data += pieces[random.below(pieces.size())];
        }
        if (random.one_in(50)) {
            data += std::string(DATA_LEN, 'x');
        }
        if (random.one_in(4)) {
            const uint32_t position = random.below(data.size() + 1);
            data.insert(position, 1, char(random.next()));
        }
        uint8_t field[DATA_LEN] {};
        memcpy(field, data.data(), std::min(data.size(), sizeof(field)));

        // the paths as GCS_FTP reads them
        std::string complete(reinterpret_cast<const char *>(field), sizeof(field));
        complete[DATA_LEN - 1] = '\0';
        const std::string first = complete.c_str();
        const bool has_second = first.size() + 1 < DATA_LEN;
        const std::string second = has_second ? std::string(complete.c_str() + first.size() + 1) : "";

        const uint8_t opcode = random.one_in(8) ? uint8_t(random.next()) : uint8_t(random.below(18));
        const bool armed = random.one_in(3);
        bool expected = false;
        switch (opcode_need(opcode)) {
        case 's':
            expected = true;
            break;
        case 'd':
            expected = !armed;
            break;
        case 'l':
            expected = split_path(first).correct;
            break;
        case 'r':
            expected = expected_path(first, false);
            break;
        case 'w':
            expected = !armed && expected_path(first, true);
            break;
        case 'n':
            expected = !armed && expected_path(first, true) && expected_path(second, true);
            break;
        default:
            break;
        }
        ASSERT_EQ(GCS_MAVLINK::companion_file_permitted(opcode, field, sizeof(field), armed), expected)
            << "seed " << FUZZ_SEED << ", run " << run << ", opcode " << int(opcode) << ", armed " << armed
            << ", data " << hex(field, sizeof(field));
    }
}

#endif  // HAL_GCS_ENABLED

AP_GTEST_MAIN()
