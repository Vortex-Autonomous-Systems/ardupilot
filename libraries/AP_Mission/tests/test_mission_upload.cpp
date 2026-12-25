/*
  Tests for a mission upload that is all or nothing (Vortex R4):
  AP_Mission_ItemList (the upload in memory) and AP_Mission::replace_items()
  (the change of the stored mission in one step).

  The tests use the real AP_Mission with the storage of the SITL HAL. A fake
  vehicle records each command that the mission starts.
 */
#include <AP_gtest.h>

#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <vector>

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Filesystem/AP_Filesystem_Mission.h>
#include <AP_Gripper/AP_Gripper_config.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Mission/AP_Mission_ChangeDetector.h>
#include <AP_Mission/AP_Mission_ItemList.h>
#include <AP_Mission/AP_Mission_Speeds.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <GCS_MAVLink/MissionItemProtocol.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_MISSION_ENABLED && HAL_GCS_ENABLED

using Command = AP_Mission::Mission_Command;
using Commands = std::vector<Command>;
using Indexes = std::vector<uint16_t>;

GCS_Dummy _gcs;                                     // AP_Mission sends texts
AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};         // AP_Mission reads home
static AP_Scheduler main_loop;                      // a mission file takes its semaphore

class FakeVehicle
{
public:
    Indexes started;            // the index of each command that the mission started
    bool nav_done = false;      // the present navigation command is at its end
    bool do_done = false;       // the present conditional command is at its end
    uint16_t completed = 0;     // the number of times that the mission completed

    AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&FakeVehicle::start, bool, const Command &),
        FUNCTOR_BIND_MEMBER(&FakeVehicle::verify, bool, const Command &),
        FUNCTOR_BIND_MEMBER(&FakeVehicle::complete, void)};

private:
    bool start(const Command &cmd)
    {
        started.push_back(cmd.index);
        return true;
    }
    bool verify(const Command &cmd)
    {
        return AP_Mission::is_nav_cmd(cmd) ? nav_done : do_done;
    }
    void complete()
    {
        completed++;
    }
};

static FakeVehicle vehicle;
static AP_Mission &mission = vehicle.mission;

// a list that gets no memory
class NoMemoryList : public AP_Mission_ItemList
{
protected:
    uint8_t *allocate(uint32_t size) override
    {
        return nullptr;
    }
};

static Command waypoint(uint16_t index, int32_t lat)
{
    Command cmd {};
    cmd.index = index;
    cmd.id = MAV_CMD_NAV_WAYPOINT;
    cmd.content.location.lat = lat;
    cmd.content.location.lng = 1490000000 + index;
    cmd.content.location.alt = 2000;
    cmd.content.location.relative_alt = true;
    return cmd;
}

static Command command(uint16_t index, uint16_t id)
{
    Command cmd {};
    cmd.index = index;
    cmd.id = id;
    return cmd;
}

static Command jump(uint16_t index, uint16_t target, int16_t num_times)
{
    Command cmd = command(index, MAV_CMD_DO_JUMP);
    cmd.content.jump.target = target;
    cmd.content.jump.num_times = num_times;
    return cmd;
}

static Command delay(uint16_t index)
{
    Command cmd = command(index, MAV_CMD_CONDITION_DELAY);
    cmd.content.delay.seconds = 5;
    return cmd;
}

static Command speed(uint16_t index, float speed_ms)
{
    Command cmd = command(index, MAV_CMD_DO_CHANGE_SPEED);
    cmd.content.speed.speed_type = 1;
    cmd.content.speed.target_ms = speed_ms;
    return cmd;
}

// a companion segment, and its limits
static Command segment(uint16_t index)
{
    Command cmd = command(index, MAV_CMD_NAV_GUIDED_ENABLE);
    cmd.p1 = 1;
    return cmd;
}

static Command limits(uint16_t index, uint16_t time_s)
{
    Command cmd = command(index, MAV_CMD_DO_GUIDED_LIMITS);
    cmd.p1 = time_s;
    cmd.content.guided_limits.alt_min = 5;
    cmd.content.guided_limits.alt_max = 40;
    cmd.content.guided_limits.horiz_max = 60;
    return cmd;
}

// a mission of waypoints. The number of items includes home
static Commands waypoints(uint16_t num_items, int32_t lat = -350000000)
{
    Commands cmds;
    for (uint16_t i = 0; i < num_items; i++) {
        cmds.push_back(waypoint(i, lat + i));
    }
    return cmds;
}

static void fill(AP_Mission_ItemList &list, const Commands &cmds, uint16_t first, uint16_t total)
{
    ASSERT_TRUE(list.begin(first, cmds.size(), total));
    for (const Command &cmd : cmds) {
        ASSERT_EQ(list.append(cmd), MAV_MISSION_ACCEPTED);
    }
}

// a complete upload
static bool upload(const Commands &cmds)
{
    AP_Mission_ItemList list;
    fill(list, cmds, 0, cmds.size());
    return mission.replace_items(list);
}

// each byte of the mission storage
static std::vector<uint8_t> storage_bytes()
{
    const StorageAccess storage(StorageManager::StorageMission);
    std::vector<uint8_t> bytes(storage.size());
    EXPECT_TRUE(storage.read_block(bytes.data(), 0, bytes.size()));
    return bytes;
}

static void expect_stored(const Commands &cmds)
{
    ASSERT_EQ(size_t(mission.num_commands()), cmds.size());
    for (uint16_t i = 1; i < cmds.size(); i++) {
        Command cmd;
        ASSERT_TRUE(mission.read_cmd_from_storage(i, cmd));
        uint8_t got[AP_MISSION_EEPROM_COMMAND_SIZE];
        uint8_t want[AP_MISSION_EEPROM_COMMAND_SIZE];
        AP_Mission::pack_cmd(cmd, got);
        AP_Mission::pack_cmd(cmds[i], want);
        EXPECT_EQ(memcmp(got, want, sizeof(got)), 0) << "item " << i;
    }
}

class MissionUpload : public ::testing::Test
{
protected:
    // the SITL HAL makes its storage file in the present directory
    static void SetUpTestCase()
    {
        // each test suite of this class needs the XXXXXX again
        strcpy(directory, DIRECTORY);
        ASSERT_TRUE(mkdtemp(directory) != nullptr);
        ASSERT_EQ(chdir(directory), 0);
    }
    static void TearDownTestCase()
    {
        unlink("eeprom.bin");
        EXPECT_EQ(chdir("/"), 0);
        rmdir(directory);
    }

    void SetUp() override
    {
        hal.util->set_soft_armed(false);
        mission.stop();
        mission.init();
        ASSERT_TRUE(mission.clear());
        mission.reset();
        vehicle.started.clear();
        vehicle.nav_done = false;
        vehicle.do_done = false;
        vehicle.completed = 0;
    }

    void TearDown() override
    {
        hal.util->set_soft_armed(false);
    }

    // fly a mission in the air
    void fly(const Commands &cmds)
    {
        ASSERT_TRUE(upload(cmds));
        hal.util->set_soft_armed(true);
        mission.start();
        ASSERT_EQ(mission.state(), AP_Mission::MISSION_RUNNING);
    }

    // the present navigation command gets to its end
    void finish_nav()
    {
        vehicle.nav_done = true;
        mission.update();
        vehicle.nav_done = false;
    }

    // give the mission time to start the commands that wait
    void run()
    {
        for (uint8_t i = 0; i < 10; i++) {
            mission.update();
        }
    }

    // finish each navigation command until the mission is complete
    void fly_to_end()
    {
        for (uint8_t i = 0; i < 50 && mission.state() == AP_Mission::MISSION_RUNNING; i++) {
            finish_nav();
        }
        EXPECT_EQ(mission.state(), AP_Mission::MISSION_COMPLETE);
    }

private:
    static constexpr const char *DIRECTORY = "/tmp/mission_test_XXXXXX";
    static char directory[];
};

constexpr const char *MissionUpload::DIRECTORY;
char MissionUpload::directory[] = "/tmp/mission_test_XXXXXX";

TEST_F(MissionUpload, CompleteUploadReplacesTheMission)
{
    ASSERT_TRUE(upload(waypoints(10)));
    expect_stored(waypoints(10));

    // longer, shorter, different content
    ASSERT_TRUE(upload(waypoints(25, -340000000)));
    expect_stored(waypoints(25, -340000000));
    ASSERT_TRUE(upload(waypoints(4)));
    expect_stored(waypoints(4));
    ASSERT_TRUE(upload(Commands{}));
    EXPECT_EQ(mission.num_commands(), 0);
}

// an upload gives the same bytes in the storage as the function that adds
// one item
TEST_F(MissionUpload, SameStorageFormatAsAddCmd)
{
    Commands cmds = waypoints(12);
    cmds[3] = jump(3, 1, 2);
    cmds[5] = speed(5, 4.5f);
    cmds[6] = delay(6);
    cmds[7] = command(7, MAV_CMD_NAV_SCRIPT_TIME);      // an ID above 255
    cmds[7].p1 = 321;
    cmds[8].content.location.relative_alt = false;
    cmds[9].type_specific_bits = 3;
    cmds[10] = command(10, MAV_CMD_DO_SET_ROI_NONE);

    ASSERT_TRUE(upload(cmds));
    const std::vector<uint8_t> uploaded = storage_bytes();

    // different content between the two writes
    ASSERT_TRUE(upload(waypoints(12, -340000000)));
    ASSERT_NE(storage_bytes(), uploaded);

    ASSERT_TRUE(mission.clear());
    for (uint16_t i = 1; i < cmds.size(); i++) {
        ASSERT_TRUE(mission.add_cmd(cmds[i]));
    }
    ASSERT_EQ(size_t(mission.num_commands()), cmds.size());
    EXPECT_EQ(storage_bytes(), uploaded);
}

// an upload that stops after any item leaves the old mission bit for bit
TEST_F(MissionUpload, StoppedUploadChangesNothing)
{
    ASSERT_TRUE(upload(waypoints(20)));
    const std::vector<uint8_t> before = storage_bytes();
    const uint32_t change_ms = mission.last_change_time_ms();

    const Commands other = waypoints(30, -340000000);
    for (uint16_t stop = 0; stop < other.size(); stop++) {
        AP_Mission_ItemList list;
        ASSERT_TRUE(list.begin(0, other.size(), other.size()));
        for (uint16_t i = 0; i < stop; i++) {
            ASSERT_EQ(list.append(other[i]), MAV_MISSION_ACCEPTED);
        }
        EXPECT_FALSE(list.complete());
        EXPECT_FALSE(mission.replace_items(list)) << "stop after " << stop;
        EXPECT_EQ(storage_bytes(), before) << "stop after " << stop;
    }
    EXPECT_EQ(mission.num_commands(), 20);
    EXPECT_EQ(mission.last_change_time_ms(), change_ms);

    // positive control: the complete list changes the storage
    ASSERT_TRUE(upload(other));
    EXPECT_NE(storage_bytes(), before);
}

TEST_F(MissionUpload, ItemsComeInTheirOrder)
{
    AP_Mission_ItemList list;
    ASSERT_TRUE(list.begin(0, 3, 3));
    EXPECT_EQ(list.append(waypoint(1, 1)), MAV_MISSION_INVALID_SEQUENCE);
    EXPECT_EQ(list.append(waypoint(0, 1)), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(list.append(waypoint(0, 1)), MAV_MISSION_INVALID_SEQUENCE);
    EXPECT_EQ(list.append(waypoint(2, 1)), MAV_MISSION_INVALID_SEQUENCE);
    EXPECT_EQ(list.append(waypoint(1, 1)), MAV_MISSION_ACCEPTED);
    EXPECT_FALSE(list.complete());
    EXPECT_EQ(list.append(waypoint(2, 1)), MAV_MISSION_ACCEPTED);
    EXPECT_TRUE(list.complete());
    // one item too many
    EXPECT_EQ(list.append(waypoint(3, 1)), MAV_MISSION_INVALID_SEQUENCE);
}

TEST_F(MissionUpload, JumpTargetIsInTheNewMission)
{
    AP_Mission_ItemList list;
    ASSERT_TRUE(list.begin(0, 5, 5));
    ASSERT_EQ(list.append(waypoint(0, 1)), MAV_MISSION_ACCEPTED);
    EXPECT_EQ(list.append(jump(1, 0, 1)), MAV_MISSION_ERROR);           // home
    EXPECT_EQ(list.append(jump(1, 5, 1)), MAV_MISSION_ERROR);           // after the last item
    EXPECT_EQ(list.append(jump(1, UINT16_MAX, 1)), MAV_MISSION_ERROR);
    EXPECT_EQ(list.append(jump(1, 4, 1)), MAV_MISSION_ACCEPTED);        // the last item
    EXPECT_EQ(list.append(jump(2, 1, 1)), MAV_MISSION_ACCEPTED);        // the first item

    // a partial list: the target can be an item that is not in the list
    ASSERT_TRUE(list.begin(3, 1, 10));
    EXPECT_EQ(list.append(jump(3, 10, 1)), MAV_MISSION_ERROR);
    EXPECT_EQ(list.append(jump(3, 9, 1)), MAV_MISSION_ACCEPTED);
}

TEST_F(MissionUpload, NoMemoryChangesNothing)
{
    ASSERT_TRUE(upload(waypoints(6)));
    const std::vector<uint8_t> before = storage_bytes();

    NoMemoryList list;
    EXPECT_FALSE(list.begin(0, 8, 8));
    EXPECT_EQ(list.append(waypoint(0, 1)), MAV_MISSION_INVALID_SEQUENCE);
    EXPECT_FALSE(list.complete());
    EXPECT_FALSE(mission.replace_items(list));

    // a list with no begin() must not erase the mission
    AP_Mission_ItemList unused;
    EXPECT_FALSE(mission.replace_items(unused));
    // and also not a list that is empty again
    AP_Mission_ItemList cleared;
    fill(cleared, waypoints(8, -340000000), 0, 8);
    ASSERT_TRUE(cleared.complete());
    cleared.clear();
    EXPECT_FALSE(cleared.complete());
    EXPECT_FALSE(mission.replace_items(cleared));

    EXPECT_EQ(storage_bytes(), before);
    EXPECT_EQ(mission.num_commands(), 6);
}

TEST_F(MissionUpload, LargestMission)
{
    const uint16_t max_items = mission.num_commands_max();
    // the unit test has no vehicle type, thus it has only one storage area
    ASSERT_GT(max_items, 600);
    const Commands cmds = waypoints(max_items);
    ASSERT_TRUE(upload(cmds));
    expect_stored(cmds);
    const std::vector<uint8_t> before = storage_bytes();

    EXPECT_FALSE(upload(waypoints(max_items + 1, -340000000)));
    EXPECT_EQ(storage_bytes(), before);
    EXPECT_EQ(mission.num_commands(), max_items);
}

TEST_F(MissionUpload, PartialList)
{
    Commands want = waypoints(10);
    ASSERT_TRUE(upload(want));

    // items 3 and 4
    want[3] = waypoint(3, 1111);
    want[4] = waypoint(4, 2222);
    {
        AP_Mission_ItemList list;
        fill(list, Commands{want[3], want[4]}, 3, 10);
        ASSERT_TRUE(mission.replace_items(list));
    }
    expect_stored(want);

    // the last item and one more item
    want[9] = waypoint(9, 3333);
    want.push_back(waypoint(10, 4444));
    {
        AP_Mission_ItemList list;
        fill(list, Commands{want[9], want[10]}, 9, 11);
        ASSERT_TRUE(mission.replace_items(list));
    }
    expect_stored(want);

    // refused: a gap before the list, a gap after the list
    const std::vector<uint8_t> before = storage_bytes();
    {
        AP_Mission_ItemList list;
        fill(list, Commands{waypoint(12, 1)}, 12, 13);
        EXPECT_FALSE(mission.replace_items(list));
    }
    {
        AP_Mission_ItemList list;
        fill(list, Commands{waypoint(3, 1)}, 3, 12);
        EXPECT_FALSE(mission.replace_items(list));
    }
    // refused: the list has items after the end of the new mission
    {
        AP_Mission_ItemList list;
        fill(list, Commands{waypoint(9, 1), waypoint(10, 1), waypoint(11, 1)}, 9, 11);
        EXPECT_FALSE(mission.replace_items(list));
    }
    EXPECT_EQ(storage_bytes(), before);
    expect_stored(want);
}

TEST_F(MissionUpload, ListGivesOnlyItsOwnItems)
{
    AP_Mission_ItemList list;
    fill(list, Commands{waypoint(3, 1), waypoint(4, 2)}, 3, 10);
    const uint8_t *first = list.item(3);
    ASSERT_TRUE(first != nullptr);
    EXPECT_TRUE(list.item(4) == first + AP_MISSION_EEPROM_COMMAND_SIZE);
    EXPECT_TRUE(list.item(0) == nullptr);
    EXPECT_TRUE(list.item(2) == nullptr);
    EXPECT_TRUE(list.item(5) == nullptr);
}

// item 0 is home. An upload into an empty mission writes the home of the
// vehicle there
TEST_F(MissionUpload, UploadIntoAnEmptyMissionWritesHome)
{
    ASSERT_EQ(mission.num_commands(), 0);
    const StorageAccess storage(StorageManager::StorageMission);
    const uint16_t home_position = 4;       // after the version number
    storage.write_byte(home_position, 0xEE);
    ASSERT_TRUE(upload(waypoints(3)));
    EXPECT_EQ(storage.read_byte(home_position), uint8_t(MAV_CMD_NAV_WAYPOINT));
}

TEST_F(MissionUpload, EachChangeHasItsOwnTime)
{
    uint32_t last_ms = mission.last_change_time_ms();
    for (uint8_t i = 0; i < 20; i++) {
        ASSERT_TRUE(upload(waypoints(3)));
        EXPECT_NE(mission.last_change_time_ms(), last_ms);
        last_ms = mission.last_change_time_ms();
    }
}

// the present item continues. Then the next index of the new mission follows
TEST_F(MissionUpload, FlightContinuesInTheNewMission)
{
    fly(waypoints(5));
    finish_nav();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2}));

    Commands cmds = waypoints(7);
    cmds[3] = waypoint(3, 1111);
    ASSERT_TRUE(upload(cmds));
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2}));
    EXPECT_EQ(mission.get_current_nav_index(), 2);

    finish_nav();
    EXPECT_EQ(mission.get_current_nav_cmd().content.location.lat, 1111);
    fly_to_end();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 3, 4, 5, 6}));
    EXPECT_EQ(vehicle.completed, 1);
}

// the new mission has no item after the present index
TEST_F(MissionUpload, ShorterMissionCompletesAfterThePresentItem)
{
    for (const uint16_t num_items : {4, 2, 1, 0}) {
        SetUp();
        fly(waypoints(8));
        finish_nav();
        finish_nav();
        ASSERT_EQ(mission.get_current_nav_index(), 3);

        ASSERT_TRUE(upload(waypoints(num_items)));
        run();
        EXPECT_EQ(mission.state(), AP_Mission::MISSION_RUNNING) << num_items;
        EXPECT_EQ(vehicle.completed, 0) << num_items;
        finish_nav();
        EXPECT_EQ(mission.state(), AP_Mission::MISSION_COMPLETE) << num_items;
        EXPECT_EQ(vehicle.completed, 1) << num_items;
        EXPECT_EQ(vehicle.started, (Indexes{1, 2, 3})) << num_items;
    }
}

// on the ground an empty mission does nothing, as before
TEST_F(MissionUpload, EmptyMissionOnTheGround)
{
    fly(waypoints(4));
    hal.util->set_soft_armed(false);
    ASSERT_TRUE(upload(Commands{}));
    finish_nav();
    EXPECT_EQ(vehicle.completed, 0);
}

TEST_F(MissionUpload, SelectAnItemAfterTheUpload)
{
    fly(waypoints(5));
    ASSERT_TRUE(upload(waypoints(12, -340000000)));
    ASSERT_TRUE(mission.set_current_cmd(9));
    EXPECT_EQ(mission.get_current_nav_cmd().content.location.lat, -340000000 + 9);
    fly_to_end();
    EXPECT_EQ(vehicle.started, (Indexes{1, 9, 10, 11}));
}

// a mission with a jump: 1, 2, jump to 1, 4
static Commands jump_mission(int16_t num_times, int32_t last_lat)
{
    Commands cmds = waypoints(5);
    cmds[3] = jump(3, 1, num_times);
    cmds[4] = waypoint(4, last_lat);
    return cmds;
}

static Command tag_command(uint16_t index, uint16_t id, uint16_t tag, int16_t num_times = 1)
{
    Command cmd = command(index, id);
    cmd.content.jump.target = tag;
    cmd.content.jump.num_times = num_times;
    return cmd;
}

// 1, tag, 3, jump to a tag, 5
static Commands tag_mission(uint16_t tag, uint16_t jump_tag)
{
    Commands cmds = waypoints(6, -340000000);
    cmds[2] = tag_command(2, MAV_CMD_JUMP_TAG, tag);
    cmds[4] = tag_command(4, MAV_CMD_DO_JUMP_TAG, jump_tag);
    return cmds;
}

// a jump to a tag needs this tag in the new mission, before or after it
TEST_F(MissionUpload, JumpTagIsInTheNewMission)
{
    for (const uint16_t tag : { 0, 5, 7, 8, 255, 256, 65535 }) {
        ASSERT_TRUE(upload(tag_mission(tag, tag))) << tag;
        expect_stored(tag_mission(tag, tag));
    }
    Commands after = waypoints(5);
    after[2] = tag_command(2, MAV_CMD_DO_JUMP_TAG, 9);
    after[4] = tag_command(4, MAV_CMD_JUMP_TAG, 9);
    ASSERT_TRUE(upload(after));

    const auto before = storage_bytes();
    for (const uint16_t jump_tag : { 0, 4, 6, 13, 261, 65535 }) {
        EXPECT_FALSE(upload(tag_mission(5, jump_tag))) << jump_tag;
        EXPECT_EQ(storage_bytes(), before) << jump_tag;
    }
    EXPECT_EQ(mission.num_commands(), 5);

    // the jump goes to the tag
    fly(tag_mission(5, 5));
    fly_to_end();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 3, 2, 3, 5}));
}

// a partial list with a jump uses a stored tag, and it cannot remove a tag
// that a stored jump uses
TEST_F(MissionUpload, JumpTagOfAPartialList)
{
    Commands want = tag_mission(5, 5);
    ASSERT_TRUE(upload(want));
    const auto change = [](const Command &cmd) {
        AP_Mission_ItemList list;
        fill(list, Commands{cmd}, cmd.index, 6);
        return mission.replace_items(list);
    };
    EXPECT_FALSE(change(waypoint(2, 1)));
    EXPECT_FALSE(change(tag_command(4, MAV_CMD_DO_JUMP_TAG, 6)));
    expect_stored(want);

    want[4].content.jump.num_times = 2;
    EXPECT_TRUE(change(want[4]));
    expect_stored(want);
}

// 1, 2, "do" item 3, jump to 1 one time, 5. Somebody selects an item of a
// mission that is stopped. The mission then does the jump one time
TEST_F(MissionUpload, SelectionCountsAJumpOneTime)
{
    Commands cmds = waypoints(6);
    cmds[3] = speed(3, 5);
    cmds[4] = jump(4, 1, 1);
    // the item 4 is the jump: no "do" item is before it
    for (const uint16_t selected : { 3, 4 }) {
        fly(cmds);
        mission.stop();
        vehicle.started.clear();
        ASSERT_TRUE(mission.set_current_cmd(selected));
        mission.resume();
        vehicle.do_done = true;
        run();
        fly_to_end();
        const Indexes want = selected == 3 ? Indexes{3, 1, 2, 3, 5} : Indexes{1, 2, 3, 5};
        EXPECT_EQ(vehicle.started, want) << selected;
        SetUp();
    }
}

// a jump that did not change keeps its counter
TEST_F(MissionUpload, SameJumpKeepsItsCounter)
{
    fly(jump_mission(3, 1));
    finish_nav();
    finish_nav();       // the first of three jumps
    ASSERT_EQ(vehicle.started, (Indexes{1, 2, 1}));

    ASSERT_TRUE(upload(jump_mission(3, 2)));
    fly_to_end();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 1, 2, 1, 2, 1, 2, 4}));
}

// a jump that changed starts to count again
TEST_F(MissionUpload, ChangedJumpHasNoOldCounter)
{
    fly(jump_mission(2, 1));
    finish_nav();
    finish_nav();       // the first of two jumps
    ASSERT_EQ(vehicle.started, (Indexes{1, 2, 1}));

    ASSERT_TRUE(upload(jump_mission(3, 1)));
    fly_to_end();
    // three more jumps, and not two
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 1, 2, 1, 2, 1, 2, 1, 2, 4}));
}

// 1, delay, speed, 4, 5. The speed waits for the delay while the vehicle flies to 4
static Commands do_mission(float speed_ms, int32_t last_lat)
{
    Commands cmds = waypoints(6);
    cmds[2] = delay(2);
    cmds[3] = speed(3, speed_ms);
    cmds[5] = waypoint(5, last_lat);
    return cmds;
}

TEST_F(MissionUpload, SameDoCommandStillWaits)
{
    fly(do_mission(5, 1));
    finish_nav();
    run();
    ASSERT_EQ(vehicle.started, (Indexes{1, 2, 4}));

    ASSERT_TRUE(upload(do_mission(5, 2)));
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4}));
    vehicle.do_done = true;
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4, 3}));
}

TEST_F(MissionUpload, ChangedDoCommandDoesNotStart)
{
    fly(do_mission(5, 1));
    finish_nav();
    run();
    ASSERT_EQ(vehicle.started, (Indexes{1, 2, 4}));

    ASSERT_TRUE(upload(do_mission(9, 1)));
    vehicle.do_done = true;
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4}));
    fly_to_end();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4, 5}));
}

// the present index has a "do" command in the new mission. The search for
// commands that wait must not go past the present index: command 5 starts one time
TEST_F(MissionUpload, DoCommandDoesNotStartTwoTimes)
{
    fly(do_mission(5, 1));
    finish_nav();
    run();
    ASSERT_EQ(vehicle.started, (Indexes{1, 2, 4}));

    Commands cmds = waypoints(7);
    cmds[2] = delay(2);
    cmds[3] = speed(3, 5);
    cmds[4] = speed(4, 6);
    cmds[5] = speed(5, 7);
    ASSERT_TRUE(upload(cmds));
    vehicle.do_done = true;
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4}));
    fly_to_end();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4, 5, 6}));
}

// the new mission ends before the present item. The command that waits
// belongs to the old mission: it does not start
TEST_F(MissionUpload, DoCommandDoesNotStartAfterTheEnd)
{
    fly(do_mission(5, 1));
    finish_nav();
    run();
    ASSERT_EQ(vehicle.started, (Indexes{1, 2, 4}));
    Commands cmds = do_mission(5, 1);
    cmds.resize(4);
    ASSERT_TRUE(upload(cmds));
    vehicle.do_done = true;
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4}));
    fly_to_end();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4}));
}

// a landing restart and a resume go back to the previous item. It must be
// an item that the vehicle flew
TEST_F(MissionUpload, PreviousItemIsAnItemOfTheNewMission)
{
    Commands changed = waypoints(8);
    changed[2] = waypoint(2, 1111);
    const struct {
        Commands cmds;
        uint16_t previous;
    } uploads[] {
        { waypoints(6), 2 },                            // item 2 is the same
        { changed, AP_MISSION_CMD_INDEX_NONE },         // item 2 changed
        { waypoints(2), AP_MISSION_CMD_INDEX_NONE },    // no item 2
    };
    for (const auto &u : uploads) {
        SetUp();
        fly(waypoints(8));
        finish_nav();
        finish_nav();
        ASSERT_EQ(mission.get_current_nav_index(), 3);
        ASSERT_EQ(mission.get_prev_nav_cmd_index(), 2);
        ASSERT_EQ(mission.get_prev_nav_cmd_with_wp_index(), 2);
        ASSERT_TRUE(upload(u.cmds));
        EXPECT_EQ(mission.get_prev_nav_cmd_index(), u.previous) << u.cmds.size();
        EXPECT_EQ(mission.get_prev_nav_cmd_with_wp_index(), u.previous) << u.cmds.size();
    }
}

// Copter and Rover restart the present item after a change of the path
TEST_F(MissionUpload, RestartKeepsTheDoCommandThatWaits)
{
    fly(do_mission(5, 1));
    finish_nav();
    run();
    ASSERT_TRUE(upload(do_mission(5, 2)));
    ASSERT_TRUE(mission.restart_current_nav_cmd());
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4, 4}));
    // the delay is not at its end: the speed still waits
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4, 4}));
    vehicle.do_done = true;
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 4, 4, 3}));
}

TEST_F(MissionUpload, RestartFailsWithNoItemAtThePresentIndex)
{
    fly(waypoints(6));
    finish_nav();
    finish_nav();
    ASSERT_TRUE(upload(waypoints(3)));
    EXPECT_FALSE(mission.restart_current_nav_cmd());
    EXPECT_EQ(mission.state(), AP_Mission::MISSION_RUNNING);
    EXPECT_EQ(mission.get_current_nav_index(), 3);
}

// 1, land start, 3, land, 5
static Commands landing_mission(uint16_t land_id)
{
    Commands cmds = waypoints(6);
    cmds[2] = command(2, MAV_CMD_DO_LAND_START);
    cmds[4].id = land_id;
    return cmds;
}

// a failsafe does not act in a landing sequence. Thus the flag must not stay
// when the new mission has no landing there
TEST_F(MissionUpload, LandingFlagAgreesWithTheNewMission)
{
    fly(landing_mission(MAV_CMD_NAV_LAND));
    EXPECT_FALSE(mission.get_in_landing_sequence_flag());
    ASSERT_TRUE(mission.set_current_cmd(2));
    ASSERT_EQ(mission.get_current_nav_index(), 3);
    ASSERT_TRUE(mission.get_in_landing_sequence_flag());

    // the landing sequence stays, a point changes
    Commands cmds = landing_mission(MAV_CMD_NAV_LAND);
    cmds[3] = waypoint(3, 1111);
    ASSERT_TRUE(upload(cmds));
    EXPECT_TRUE(mission.get_in_landing_sequence_flag());
    ASSERT_TRUE(mission.restart_current_nav_cmd());
    EXPECT_TRUE(mission.get_in_landing_sequence_flag());

    // no landing after the present item
    ASSERT_TRUE(upload(landing_mission(MAV_CMD_NAV_WAYPOINT)));
    EXPECT_FALSE(mission.get_in_landing_sequence_flag());
}

// 1, start of the sequence, 3, 4, 5, land. The vehicle flies to 4 when the
// new mission comes. The two flags have the same rule
TEST_F(MissionUpload, SequenceOfTheNewMission)
{
    const struct {
        uint16_t index;
        uint16_t id;
        bool in_sequence;
    } changes[] {
        { 6, MAV_CMD_NAV_LAND, true },              // no change
        { 6, MAV_CMD_NAV_RETURN_TO_LAUNCH, true },  // a return is also an end
        { 6, MAV_CMD_NAV_WAYPOINT, false },         // no landing
        { 5, MAV_CMD_NAV_TAKEOFF, false },          // a take-off before the landing
        { 3, MAV_CMD_NAV_TAKEOFF, false },          // a take-off after the start
        { 2, MAV_CMD_NAV_WAYPOINT, false },         // no start
    };
    for (const uint16_t start_id : { MAV_CMD_DO_LAND_START, MAV_CMD_DO_RETURN_PATH_START }) {
        const auto flag = [&]() {
            return start_id == MAV_CMD_DO_LAND_START ? mission.get_in_landing_sequence_flag() : mission.get_in_return_path_flag();
        };
        Commands old = waypoints(7);
        old[2] = command(2, start_id);
        old[6].id = MAV_CMD_NAV_LAND;
        const auto fly_sequence = [&](uint16_t index) {
            SetUp();
            fly(old);
            ASSERT_TRUE(mission.set_current_cmd(2));
            while (mission.get_current_nav_index() < index) {
                finish_nav();
                ASSERT_EQ(mission.state(), AP_Mission::MISSION_RUNNING);
            }
            ASSERT_TRUE(flag());
        };
        for (const auto &change : changes) {
            fly_sequence(4);
            Commands cmds = old;
            cmds[change.index].id = change.id;
            ASSERT_TRUE(upload(cmds));
            EXPECT_EQ(flag(), change.in_sequence) << start_id << ", item " << change.index << " is " << change.id;
        }
        // the landing itself continues with each new mission
        fly_sequence(6);
        ASSERT_TRUE(upload(waypoints(3)));
        EXPECT_TRUE(flag()) << start_id;
        // a restart of the present item is not a jump out of the sequence
        fly_sequence(4);
        ASSERT_TRUE(mission.restart_current_nav_cmd());
        EXPECT_TRUE(flag()) << start_id;
    }
}

// The start of the sequence waits for a delay, and it then comes while the
// vehicle takes off. A restart of the take-off clears the flag, as each start of
// a take-off. A waypoint in its place keeps it (control)
TEST_F(MissionUpload, RestartOfATakeOffHasNoLandingState)
{
    for (const uint16_t start_id : { MAV_CMD_DO_LAND_START, MAV_CMD_DO_RETURN_PATH_START }) {
        for (const uint16_t nav_id : { MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT }) {
            SCOPED_TRACE(testing::Message() << "start " << start_id << ", item 3 is " << nav_id);
            const auto flag = [&]() {
                return start_id == MAV_CMD_DO_LAND_START ? mission.get_in_landing_sequence_flag() : mission.get_in_return_path_flag();
            };
            SetUp();
            Commands cmds = waypoints(6);
            cmds[1] = delay(1);
            cmds[2] = command(2, start_id);
            cmds[3].id = nav_id;
            cmds[5].id = MAV_CMD_NAV_LAND;
            fly(cmds);
            ASSERT_EQ(vehicle.started, (Indexes{1, 3}));
            ASSERT_FALSE(flag());
            vehicle.do_done = true;
            run();
            ASSERT_EQ(vehicle.started, (Indexes{1, 3, 2}));
            ASSERT_TRUE(flag());
            ASSERT_TRUE(mission.restart_current_nav_cmd());
            EXPECT_EQ(vehicle.started, (Indexes{1, 3, 2, 3}));
            EXPECT_EQ(mission.get_current_nav_index(), 3);
            EXPECT_EQ(flag(), nav_id == MAV_CMD_NAV_WAYPOINT);
        }
    }
}

using Limits = AP_Mission::GuidedLimits;

// The index of the limits item of a segment, 0 if it has none. The search
// must not use the old contents of the command
static uint16_t limits_index(uint16_t segment_index)
{
    Command cmd = segment(segment_index);
    const Limits result = mission.find_guided_limits(segment_index, cmd);
    EXPECT_NE(result, Limits::FAILED) << "segment " << segment_index;
    if (result != Limits::FOUND) {
        return 0;
    }
    EXPECT_EQ(cmd.id, MAV_CMD_DO_GUIDED_LIMITS);
    return cmd.index;
}

static Limits limits_result(uint16_t segment_index)
{
    Command cmd = segment(segment_index);
    return mission.find_guided_limits(segment_index, cmd);
}

// the "do" items directly before a segment have its limits, back to the
// navigation item before it
TEST_F(MissionUpload, LimitsBelongToTheirSegment)
{
    Commands cmds = waypoints(16);
    cmds[1] = segment(1);           // the first item
    cmds[2] = limits(2, 5);
    cmds[3] = segment(3);
    cmds[4] = limits(4, 9);
    cmds[5] = speed(5, 4.5f);       // a different "do" item between
    cmds[6] = segment(6);
    cmds[7] = segment(7);           // two segments in a row
    cmds[8] = limits(8, 11);        // 9 is a waypoint
    cmds[10] = segment(10);
    cmds[11] = limits(11, 1);
    cmds[12] = limits(12, 2);
    cmds[13] = jump(13, 9, 1);      // back to 9 one time, and then on to 14
    cmds[14] = segment(14);
    ASSERT_TRUE(upload(cmds));

    const struct {
        uint16_t segment;
        uint16_t limits;
    } rows[] = { { 1, 0 }, { 3, 2 }, { 6, 4 }, { 7, 0 }, { 10, 0 }, { 14, 12 } };
    for (const auto &row : rows) {
        EXPECT_EQ(limits_index(row.segment), row.limits) << "segment " << row.segment;
    }

    Command cmd = segment(14);
    ASSERT_EQ(mission.find_guided_limits(14, cmd), Limits::FOUND);
    EXPECT_EQ(cmd.p1, 2);
    // a reference to a packed member is not possible
    const float alt_min_m = cmd.content.guided_limits.alt_min;
    const float alt_max_m = cmd.content.guided_limits.alt_max;
    const float horiz_max_m = cmd.content.guided_limits.horiz_max;
    EXPECT_FLOAT_EQ(alt_min_m, 5);
    EXPECT_FLOAT_EQ(alt_max_m, 40);
    EXPECT_FLOAT_EQ(horiz_max_m, 60);

    // the limits can be the first item
    cmds = waypoints(3);
    cmds[1] = limits(1, 5);
    cmds[2] = segment(2);
    ASSERT_TRUE(upload(cmds));
    EXPECT_EQ(limits_index(2), 1);
}

// A jump to a segment does not start its limits item, and a second "do" item
// starts after the segment. The limits of the segment are the same
TEST_F(MissionUpload, LimitsDoNotNeedAStartOfTheirItem)
{
    Commands cmds = waypoints(6);
    cmds[2] = speed(2, 4.5f);
    cmds[3] = limits(3, 5);
    cmds[4] = segment(4);
    fly(cmds);
    ASSERT_TRUE(mission.set_current_cmd(4));
    EXPECT_EQ(vehicle.started, (Indexes{1, 4}));
    EXPECT_EQ(limits_index(4), 3);

    ASSERT_TRUE(mission.set_current_cmd(1));
    finish_nav();
    EXPECT_EQ(vehicle.started, (Indexes{1, 4, 1, 2, 4}));
    EXPECT_EQ(limits_index(4), 3);
    vehicle.do_done = true;
    run();
    EXPECT_EQ(vehicle.started, (Indexes{1, 4, 1, 2, 4, 3}));
}

// an upload while the segment runs
TEST_F(MissionUpload, LimitsOfTheNewMission)
{
    Commands cmds = waypoints(6);
    cmds[2] = limits(2, 120);
    cmds[3] = segment(3);
    fly(cmds);
    finish_nav();
    ASSERT_EQ(mission.get_current_nav_index(), 3);
    const uint32_t change_ms = mission.last_change_time_ms();

    cmds[2] = limits(2, 8);
    ASSERT_TRUE(upload(cmds));
    EXPECT_NE(mission.last_change_time_ms(), change_ms);
    Command cmd {};
    ASSERT_EQ(mission.find_guided_limits(3, cmd), Limits::FOUND);
    EXPECT_EQ(cmd.p1, 8);

    // the new mission has no limits there, and then no segment
    cmds[2] = waypoint(2, 1);
    ASSERT_TRUE(upload(cmds));
    EXPECT_EQ(limits_result(3), Limits::NONE);
    ASSERT_TRUE(upload(waypoints(6)));
    EXPECT_EQ(limits_result(3), Limits::FAILED);
    ASSERT_TRUE(upload(waypoints(2)));
    EXPECT_EQ(limits_result(3), Limits::FAILED);
}

TEST_F(MissionUpload, LimitsThatCannotBeRead)
{
    Commands cmds = waypoints(7);
    cmds[2] = limits(2, 5);
    cmds[3] = speed(3, 4.5f);
    cmds[4] = segment(4);
    cmds[6] = segment(6);
    ASSERT_TRUE(upload(cmds));
    EXPECT_EQ(limits_result(4), Limits::FOUND);
    // home, a waypoint, the limits, and the first index after the mission
    for (const uint16_t index : { 0, 1, 2, 7 }) {
        EXPECT_EQ(limits_result(index), Limits::FAILED) << "index " << index;
    }

    // an item with no ID between the limits and the segment
    cmds[3] = command(3, 0);
    ASSERT_TRUE(upload(cmds));
    EXPECT_EQ(limits_result(4), Limits::FAILED);
    // it does not change the next segment, which has a waypoint before it
    EXPECT_EQ(limits_result(6), Limits::NONE);
}

// 1, start of the sequence, 3, 4, 5, land. Fly to the item, then a person stops the mission
class StoppedSequence : public MissionUpload
{
protected:
    void fly_and_stop(uint16_t id_of_start, uint16_t index)
    {
        SetUp();
        start_id = id_of_start;
        cmds = waypoints(7);
        cmds[2] = command(2, start_id);
        cmds[6].id = MAV_CMD_NAV_LAND;
        fly(cmds);
        ASSERT_TRUE(mission.set_current_cmd(2));
        while (mission.get_current_nav_index() < index) {
            finish_nav();
            ASSERT_EQ(mission.state(), AP_Mission::MISSION_RUNNING);
        }
        vehicle.do_done = true;
        run();
        vehicle.do_done = false;
        ASSERT_TRUE(flag());
        mission.stop();
        vehicle.started.clear();
    }
    bool flag() const
    {
        return start_id == MAV_CMD_DO_LAND_START ? mission.get_in_landing_sequence_flag() : mission.get_in_return_path_flag();
    }

    static constexpr uint16_t START_IDS[] { MAV_CMD_DO_LAND_START, MAV_CMD_DO_RETURN_PATH_START };
    uint16_t start_id = 0;
    Commands cmds;
};
constexpr uint16_t StoppedSequence::START_IDS[];

// a failsafe does not stop a landing sequence, also after a stop of a person
TEST_F(StoppedSequence, ResumeKeepsTheState)
{
    for (const uint16_t id : START_IDS) {
        for (uint16_t index = 3; index <= 6; index++) {
            fly_and_stop(id, index);
            mission.start_or_resume();
            EXPECT_EQ(vehicle.started, Indexes{index});
            EXPECT_TRUE(flag()) << id << ", item " << index;

            // two entries into AUTO with no stop between them, as for an AUTO_RTL
            mission.start_or_resume();
            EXPECT_TRUE(flag()) << id << ", item " << index;

            // the state ends with the mission
            fly_to_end();
            EXPECT_FALSE(flag()) << id << ", item " << index;
        }
    }
}

// the "do" command before the present item did not end
TEST_F(StoppedSequence, ResumeWithADoCommandThatWaits)
{
    for (const uint16_t id : START_IDS) {
        fly_and_stop(id, 3);
        cmds[3] = delay(3);
        SetUp();
        fly(cmds);
        ASSERT_TRUE(mission.set_current_cmd(2));
        vehicle.do_done = true;
        mission.update();
        vehicle.do_done = false;
        run();
        ASSERT_EQ(mission.get_current_nav_index(), 4);
        ASSERT_EQ(mission.get_current_do_cmd().index, 3);
        ASSERT_TRUE(flag());
        mission.stop();
        vehicle.started.clear();
        mission.resume();
        EXPECT_EQ(vehicle.started, (Indexes{3, 4}));
        EXPECT_TRUE(flag()) << id;
    }
}

// the selection of an item is a jump, also if it is the present item
TEST_F(StoppedSequence, SelectedItemHasNoOldState)
{
    for (const uint16_t id : START_IDS) {
        for (const uint16_t index : { 1, 3, 4, 5 }) {
            fly_and_stop(id, 4);
            ASSERT_TRUE(mission.set_current_cmd(index));
            mission.resume();
            EXPECT_EQ(vehicle.started, Indexes{index});
            EXPECT_FALSE(flag()) << id << ", item " << index;
        }
    }
}

// the resume counts a jump again. Its end sends the vehicle out of the sequence
TEST_F(StoppedSequence, ResumeAtADifferentItem)
{
    for (const uint16_t id : START_IDS) {
        start_id = id;
        cmds = waypoints(8);
        cmds[2] = command(2, id);
        cmds[4] = delay(4);
        cmds[5] = jump(5, 1, 1);
        cmds[7].id = MAV_CMD_NAV_LAND;
        SetUp();
        fly(cmds);
        ASSERT_TRUE(mission.set_current_cmd(2));
        ASSERT_EQ(mission.get_current_nav_index(), 3);
        finish_nav();
        ASSERT_EQ(mission.get_current_nav_index(), 1);
        ASSERT_TRUE(flag());
        mission.stop();
        mission.resume();
        EXPECT_EQ(mission.get_current_nav_index(), 6);
        EXPECT_FALSE(flag()) << id;
    }
}

TEST_F(StoppedSequence, GroundHasNoOldState)
{
    for (const uint16_t id : START_IDS) {
        fly_and_stop(id, 4);
        hal.util->set_soft_armed(false);
        mission.resume();
        EXPECT_EQ(vehicle.started, Indexes{4});
        EXPECT_FALSE(flag()) << id;
    }
}

// a new mission comes while the mission does not run
TEST_F(StoppedSequence, NewMission)
{
    for (const uint16_t id : START_IDS) {
        // the present item was the landing, and now it is a waypoint with no landing after it
        fly_and_stop(id, 6);
        cmds[6].id = MAV_CMD_NAV_WAYPOINT;
        ASSERT_TRUE(upload(cmds));
        mission.resume();
        EXPECT_EQ(vehicle.started, Indexes{6});
        EXPECT_FALSE(flag()) << id;

        // the landing comes later in the new mission
        fly_and_stop(id, 6);
        cmds[6].id = MAV_CMD_NAV_WAYPOINT;
        cmds.push_back(command(7, MAV_CMD_NAV_LAND));
        ASSERT_TRUE(upload(cmds));
        mission.resume();
        EXPECT_EQ(vehicle.started, Indexes{6});
        EXPECT_TRUE(flag()) << id;

        // a person selected the item before the new mission came
        fly_and_stop(id, 4);
        ASSERT_TRUE(mission.set_current_cmd(4));
        cmds[4].id = MAV_CMD_NAV_LOITER_UNLIM;
        ASSERT_TRUE(upload(cmds));
        mission.resume();
        EXPECT_EQ(vehicle.started, Indexes{4});
        EXPECT_FALSE(flag()) << id;

        // the present item is a take-off now
        fly_and_stop(id, 4);
        cmds[4].id = MAV_CMD_NAV_TAKEOFF;
        ASSERT_TRUE(upload(cmds));
        mission.resume();
        EXPECT_EQ(vehicle.started, Indexes{4});
        EXPECT_FALSE(flag()) << id;

        // the item of the stop is not in the new mission
        fly_and_stop(id, 4);
        ASSERT_TRUE(upload(waypoints(3)));
        mission.resume();
        EXPECT_EQ(vehicle.started, Indexes{1});
        EXPECT_FALSE(flag()) << id;
    }
}

// the speeds of a mission that a person stopped at item 3 of 7
class PausedSpeeds : public MissionUpload
{
protected:
    using Axis = AP_Mission_Speeds::Axis;

    void TearDown() override
    {
        set_restart(0);
        mission.set_force_resume(false);
        MissionUpload::TearDown();
    }

    void set_restart(float value)
    {
        ASSERT_TRUE(AP_Param::set_object_value(&mission, AP_Mission::var_info, "RESTART", value));
    }

    void fly_to_3()
    {
        SetUp();
        set_restart(0);
        mission.set_force_resume(false);
        speeds = {};
        fly(waypoints(8));
        finish_nav();
        finish_nav();
        ASSERT_EQ(mission.get_current_nav_index(), 3);
        speeds.xy = 3;
        speeds.up = 1;
        speeds.down = 0.5;
    }
    void fly_and_pause()
    {
        fly_to_3();
        mission.stop();
        speeds.pause(mission);
    }
    void expect_speeds(float xy, float up, float down, const char *what)
    {
        EXPECT_FLOAT_EQ(speeds.xy, xy) << what;
        EXPECT_FLOAT_EQ(speeds.up, up) << what;
        EXPECT_FLOAT_EQ(speeds.down, down) << what;
    }

    AP_Mission_Speeds speeds {};
};

TEST_F(PausedSpeeds, SameItem)
{
    fly_and_pause();
    speeds.start_or_resume(mission);
    expect_speeds(3, 1, 0.5, "resume");
    mission.start_or_resume();
    EXPECT_EQ(mission.get_current_nav_index(), 3);

    // MISSION_START starts the mission, and the first loop of AUTO starts it again
    speeds.start_or_resume(mission);
    expect_speeds(3, 1, 0.5, "second start");

    // a second pause at a later item
    finish_nav();
    mission.stop();
    speeds.pause(mission);
    speeds.start_or_resume(mission);
    expect_speeds(3, 1, 0.5, "second pause");
}

TEST_F(PausedSpeeds, FirstStartKeepsTheSpeedOfAuto)
{
    // a person can set a speed in AUTO before the mission starts
    fly_to_3();
    speeds.start_or_resume(mission);
    expect_speeds(3, 1, 0.5, "no pause");
}

TEST_F(PausedSpeeds, OtherStartsHaveNoOldSpeed)
{
    enum class Event { SAME_MISSION, NEW_MISSION, OTHER_ITEM, DISARM, RESTART, COMPLETE, JUMP_OF_A_RETURN, CLEARED };
    const struct {
        Event event;
        const char *name;
    } events[] {
        { Event::SAME_MISSION, "the same mission again" },
        { Event::NEW_MISSION, "a new mission" },
        { Event::OTHER_ITEM, "a different item" },
        { Event::DISARM, "a disarm, and the selection of the same item" },
        { Event::RESTART, "MIS_RESTART 1" },
        { Event::COMPLETE, "a complete mission" },
        { Event::JUMP_OF_A_RETURN, "a mission that runs already" },
        { Event::CLEARED, "no mission" },
    };
    for (const auto &e : events) {
        fly_to_3();
        if (e.event == Event::COMPLETE) {
            fly_to_end();
        } else {
            mission.stop();
        }
        speeds.pause(mission);
        switch (e.event) {
        case Event::SAME_MISSION:
            ASSERT_TRUE(upload(waypoints(8)));
            break;
        case Event::NEW_MISSION:
            ASSERT_TRUE(upload(waypoints(8, -340000000)));
            break;
        case Event::OTHER_ITEM:
            ASSERT_TRUE(mission.set_current_cmd(4));
            break;
        case Event::DISARM:
            mission.reset();
            ASSERT_TRUE(mission.set_current_cmd(3));
            break;
        case Event::RESTART:
            set_restart(1);
            break;
        case Event::COMPLETE:
            break;
        case Event::JUMP_OF_A_RETURN:
            mission.resume();
            break;
        case Event::CLEARED:
            ASSERT_TRUE(mission.clear());
            break;
        }
        // a person cannot set a speed for a mission that does not continue
        EXPECT_FALSE(speeds.set_in_pause(mission, Axis::HORIZONTAL, 5)) << e.name;
        speeds.start_or_resume(mission);
        expect_speeds(0, 0, 0, e.name);
        EXPECT_FALSE(speeds.any()) << e.name;
    }
}

// a mission that must continue ignores MIS_RESTART
TEST_F(PausedSpeeds, ForcedResume)
{
    fly_and_pause();
    set_restart(1);
    mission.set_force_resume(true);
    speeds.start_or_resume(mission);
    expect_speeds(3, 1, 0.5, "forced");
}

TEST_F(PausedSpeeds, SpeedOfAPersonInThePause)
{
    const struct {
        Axis axis;
        float xy;
        float up;
        float down;
    } sets[] {
        { Axis::HORIZONTAL, 5, 1, 0.5 },
        { Axis::CLIMB, 3, 5, 0.5 },
        { Axis::DESCENT, 3, 1, 5 },
    };
    for (const auto &s : sets) {
        fly_and_pause();
        EXPECT_FALSE(speeds.set_in_pause(mission, s.axis, 0));
        expect_speeds(3, 1, 0.5, "zero is no speed");
        EXPECT_TRUE(speeds.set_in_pause(mission, s.axis, 5));
        speeds.start_or_resume(mission);
        expect_speeds(s.xy, s.up, s.down, "resume");

        // the mission runs: this function does not set a speed
        EXPECT_FALSE(speeds.set_in_pause(mission, s.axis, 7));
        expect_speeds(s.xy, s.up, s.down, "in AUTO");
    }

    // the mission had no own speed
    fly_and_pause();
    speeds.xy = 0;
    speeds.up = 0;
    speeds.down = 0;
    EXPECT_FALSE(speeds.any());
    EXPECT_TRUE(speeds.set_in_pause(mission, Axis::DESCENT, 2));
    EXPECT_TRUE(speeds.any());
    speeds.start_or_resume(mission);
    expect_speeds(0, 0, 2, "no speed before");
}

// a landing ends the mission. The mission goes on only with MIS_OPTIONS bit 2 and a take-off behind the landing.
// Copter uses the rule for NAV_LAND and for the landing of an RTL item
TEST_F(MissionUpload, ContinueAfterLand)
{
    const struct {
        uint16_t next;          // the item behind the landing
        uint16_t after_next;    // the item behind it
        bool goes_on;           // with the option
    } missions[] {
        { MAV_CMD_NAV_TAKEOFF, MAV_CMD_NAV_WAYPOINT, true },
        { MAV_CMD_NAV_DELAY, MAV_CMD_NAV_TAKEOFF, true },
        { MAV_CMD_NAV_WAYPOINT, MAV_CMD_NAV_TAKEOFF, false },
        { MAV_CMD_NAV_LAND, MAV_CMD_NAV_TAKEOFF, false },
        { MAV_CMD_NAV_DELAY, MAV_CMD_NAV_WAYPOINT, false },
    };
    for (const uint16_t landing : { MAV_CMD_NAV_LAND, MAV_CMD_NAV_RETURN_TO_LAUNCH }) {
        for (const auto &mi : missions) {
            for (const uint16_t options : { 0, 4 }) {
                SetUp();
                ASSERT_TRUE(AP_Param::set_object_value(&mission, AP_Mission::var_info, "OPTIONS", options));
                Commands cmds = waypoints(5);
                cmds[2].id = landing;
                cmds[3].id = mi.next;
                cmds[4].id = mi.after_next;
                fly(cmds);
                finish_nav();
                ASSERT_EQ(mission.get_current_nav_index(), 2);
                EXPECT_EQ(mission.continue_after_land_check_for_takeoff(), mi.goes_on && options == 4)
                        << landing << ", " << mi.next << ", " << mi.after_next << ", options " << options;
            }
        }
    }
    // no item behind the landing
    SetUp();
    Commands cmds = waypoints(3);
    cmds[2].id = MAV_CMD_NAV_RETURN_TO_LAUNCH;
    fly(cmds);
    finish_nav();
    EXPECT_FALSE(mission.continue_after_land_check_for_takeoff());
    ASSERT_TRUE(AP_Param::set_object_value(&mission, AP_Mission::var_info, "OPTIONS", 0));
}

TEST_F(MissionUpload, ChangeDetector)
{
    AP_Mission_ChangeDetector detector {};
    fly(waypoints(12));
    IGNORE_RETURN(detector.check_for_mission_change());
    EXPECT_FALSE(detector.check_for_mission_change());

    // the same mission again, and a change far ahead
    ASSERT_TRUE(upload(waypoints(12)));
    EXPECT_FALSE(detector.check_for_mission_change());
    Commands cmds = waypoints(12);
    cmds[9] = waypoint(9, 1111);
    ASSERT_TRUE(upload(cmds));
    EXPECT_FALSE(detector.check_for_mission_change());

    // the present item and the two items after it
    for (uint16_t i = 1; i <= 3; i++) {
        cmds[i] = waypoint(i, 2222);
        ASSERT_TRUE(upload(cmds));
        EXPECT_TRUE(detector.check_for_mission_change()) << i;
    }

    // the next item starts: no change
    finish_nav();
    EXPECT_FALSE(detector.check_for_mission_change());

    // the next item starts with its old content, and then the content changes
    finish_nav();
    cmds[3] = waypoint(3, 3333);
    ASSERT_TRUE(upload(cmds));
    EXPECT_TRUE(detector.check_for_mission_change());
}

/*
  Copter loads the leg to the next waypoint in advance. The leg is correct
  only if its item is the item that then starts (ModeAuto::drop_next_leg_unless())
 */
TEST_F(MissionUpload, LoadedLegIsForTheItemThatStarts)
{
    // positive control: with no change it is always the same item, also
    // with jumps. If not, the vehicle stops at each waypoint
    fly(jump_mission(3, 1));
    uint8_t legs = 0;
    while (true) {
        Command loaded;
        const bool have_leg = mission.get_next_nav_cmd(mission.get_current_nav_index() + 1, loaded);
        finish_nav();
        if (mission.state() != AP_Mission::MISSION_RUNNING) {
            EXPECT_FALSE(have_leg);
            break;
        }
        ASSERT_TRUE(have_leg);
        EXPECT_TRUE(mission.get_current_nav_cmd().is_same_item(loaded)) << unsigned(legs);
        legs++;
        ASSERT_LT(legs, 20);
    }
    EXPECT_EQ(legs, 8);

    // an upload between the load of the leg and the start of the item
    SetUp();
    fly(waypoints(6));
    Command loaded;
    ASSERT_TRUE(mission.get_next_nav_cmd(2, loaded));
    Commands cmds = waypoints(6);
    cmds[2].content.location.alt += 100;
    ASSERT_TRUE(upload(cmds));
    finish_nav();
    ASSERT_EQ(mission.get_current_nav_index(), 2);
    EXPECT_FALSE(mission.get_current_nav_cmd().is_same_item(loaded));

    // the selection of an item
    ASSERT_TRUE(mission.get_next_nav_cmd(3, loaded));
    ASSERT_TRUE(mission.set_current_cmd(5));
    EXPECT_FALSE(mission.get_current_nav_cmd().is_same_item(loaded));
}

TEST_F(MissionUpload, SameItemComparesEachField)
{
    const Command a = waypoint(3, 1111);
    EXPECT_TRUE(a.is_same_item(waypoint(3, 1111)));
    Command b = a;
    b.index++;
    EXPECT_FALSE(a.is_same_item(b));
    b = a;
    b.id = MAV_CMD_NAV_SPLINE_WAYPOINT;
    EXPECT_FALSE(a.is_same_item(b));
    b = a;
    b.p1++;
    EXPECT_FALSE(a.is_same_item(b));
    b = a;
    b.type_specific_bits ^= 1;
    EXPECT_FALSE(a.is_same_item(b));
    b = a;
    b.content.location.lat++;
    EXPECT_FALSE(a.is_same_item(b));
    b = a;
    b.content.location.lng++;
    EXPECT_FALSE(a.is_same_item(b));
    b = a;
    b.content.location.alt++;
    EXPECT_FALSE(a.is_same_item(b));
    b = a;
    b.content.location.relative_alt = false;
    EXPECT_FALSE(a.is_same_item(b));
    b = a;
    b.content.location.loiter_ccw = true;
    EXPECT_FALSE(a.is_same_item(b));
}

// the bytes between the fields of a command have no defined value. The
// comparison must not read them: the vehicle restarts an item that "changed"
TEST_F(MissionUpload, EqualItemsWithDifferentUnusedBytes)
{
    alignas(Command) uint8_t memory[2][sizeof(Command)];
    memset(memory[0], 0x00, sizeof(memory[0]));
    memset(memory[1], 0xFF, sizeof(memory[1]));
    Command *cmds[2];
    for (uint8_t i = 0; i < 2; i++) {
        cmds[i] = reinterpret_cast<Command *>(memory[i]);
        cmds[i]->index = 3;
        cmds[i]->id = MAV_CMD_NAV_WAYPOINT;
        cmds[i]->p1 = 7;
        cmds[i]->type_specific_bits = 0;
        memset((void *)&cmds[i]->content, 0, sizeof(cmds[i]->content));
        cmds[i]->content.location.lat = 1111;
    }
    ASSERT_NE(memcmp(memory[0], memory[1], sizeof(Command)), 0);
    EXPECT_TRUE(*cmds[0] == *cmds[1]);
    EXPECT_FALSE(*cmds[0] != *cmds[1]);

    // each real difference counts
    cmds[1]->index = 4;
    EXPECT_FALSE(*cmds[0] == *cmds[1]);
    cmds[1]->index = 3;
    cmds[1]->id = MAV_CMD_NAV_SPLINE_WAYPOINT;
    EXPECT_FALSE(*cmds[0] == *cmds[1]);
    cmds[1]->id = MAV_CMD_NAV_WAYPOINT;
    cmds[1]->p1 = 8;
    EXPECT_FALSE(*cmds[0] == *cmds[1]);
    cmds[1]->p1 = 7;
    cmds[1]->content.location.lat = 1112;
    EXPECT_FALSE(*cmds[0] == *cmds[1]);
    cmds[1]->content.location.lat = 1111;
    EXPECT_TRUE(*cmds[0] == *cmds[1]);
}

#if AP_FILESYSTEM_MISSION_ENABLED
/*
  @MISSION/mission.dat: a client writes a file, and close() replaces the
  mission
 */
static AP_Filesystem_Mission mission_files;

using Bytes = std::vector<uint8_t>;

static constexpr uint16_t NO_CLEAR = 1;     // the option for a part of the mission

static Bytes file_bytes(const Commands &cmds, uint16_t options = 0, uint16_t start = 0)
{
    const uint16_t header[5] { 0x763d, MAV_MISSION_TYPE_MISSION, options, start, uint16_t(cmds.size()) };
    Bytes bytes(sizeof(header) + cmds.size() * MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN);
    memcpy(bytes.data(), header, sizeof(header));
    for (size_t i = 0; i < cmds.size(); i++) {
        mavlink_mission_item_int_t item;
        EXPECT_TRUE(AP_Mission::mission_cmd_to_mavlink_int(cmds[i], item));
        memcpy(&bytes[sizeof(header) + i * MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN], &item, MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN);
    }
    return bytes;
}

static int open_mission_file()
{
    const int fd = mission_files.open("mission.dat", O_WRONLY | O_CREAT);
    EXPECT_GE(fd, 0);
    return fd;
}

// write the first length bytes in blocks, as the FTP worker does
static void write_bytes(int fd, const Bytes &bytes, uint32_t length)
{
    for (uint32_t ofs = 0; ofs < length; ofs += 239) {
        const uint32_t n = MIN(length - ofs, uint32_t(239));
        ASSERT_EQ(mission_files.lseek(fd, ofs, SEEK_SET), int32_t(ofs));
        ASSERT_EQ(mission_files.write(fd, &bytes[ofs], n), int32_t(n));
    }
}

static bool upload_file(const Bytes &bytes, uint32_t length)
{
    const int fd = open_mission_file();
    write_bytes(fd, bytes, length);
    return mission_files.close(fd) == 0;
}

static bool upload_file(const Bytes &bytes)
{
    return upload_file(bytes, bytes.size());
}

TEST_F(MissionUpload, FileReplacesTheMissionInFlight)
{
    fly(waypoints(20));
    finish_nav();
    // a shorter mission: no item of the old mission stays
    ASSERT_TRUE(upload_file(file_bytes(waypoints(5, -340000000))));
    expect_stored(waypoints(5, -340000000));
    EXPECT_EQ(mission.get_current_nav_index(), 2);
    fly_to_end();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 3, 4}));
}

// a mission that does not run starts at its first item after a new file
TEST_F(MissionUpload, FileResetsAStoppedMission)
{
    fly(waypoints(8));
    finish_nav();
    finish_nav();
    mission.stop();
    ASSERT_TRUE(upload_file(file_bytes(waypoints(8, -340000000))));
    mission.resume();
    EXPECT_EQ(vehicle.started, (Indexes{1, 2, 3, 1}));
}

TEST_F(MissionUpload, FileWithAWrongItemChangesNothing)
{
    fly(waypoints(8));
    const Bytes before = storage_bytes();
    const Commands other = waypoints(10, -340000000);

    for (size_t wrong = 0; wrong < other.size(); wrong++) {
        // a command that does not exist
        Bytes bytes = file_bytes(other);
        const size_t command_position = 10 + wrong * MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN + 30;
        bytes[command_position] = 0xFF;
        bytes[command_position + 1] = 0xFF;
        EXPECT_FALSE(upload_file(bytes)) << wrong;
        EXPECT_EQ(storage_bytes(), before) << wrong;
    }

    Commands cmds = other;
    cmds[5] = jump(5, 10, 1);
    EXPECT_FALSE(upload_file(file_bytes(cmds)));
    EXPECT_EQ(storage_bytes(), before);
    EXPECT_EQ(mission.num_commands(), 8);

    // positive control
    cmds[5] = jump(5, 9, 1);
    EXPECT_TRUE(upload_file(file_bytes(cmds)));
    expect_stored(cmds);
}

// the client stops after any number of bytes, also inside the last item
TEST_F(MissionUpload, ShortFileChangesNothing)
{
    ASSERT_TRUE(upload(waypoints(8)));
    const Bytes before = storage_bytes();
    const Bytes bytes = file_bytes(waypoints(5, -340000000));
    for (uint32_t length = 0; length < bytes.size(); length++) {
        EXPECT_FALSE(upload_file(bytes, length)) << length;
        EXPECT_EQ(storage_bytes(), before) << length;
    }
    EXPECT_EQ(mission.num_commands(), 8);

    // positive control
    EXPECT_TRUE(upload_file(bytes));
    expect_stored(waypoints(5, -340000000));
}

TEST_F(MissionUpload, FileWithAPartOfTheMission)
{
    Commands want = waypoints(8);
    ASSERT_TRUE(upload(want));

    // two items in the middle, one with a jump to an item that is not in the file
    want[3] = waypoint(3, 1111);
    want[4] = jump(4, 7, 1);
    ASSERT_TRUE(upload_file(file_bytes(Commands{want[3], want[4]}, NO_CLEAR, 3)));
    expect_stored(want);

    // one item after the end
    want.push_back(waypoint(8, 2222));
    ASSERT_TRUE(upload_file(file_bytes(Commands{want[8]}, NO_CLEAR, 8)));
    expect_stored(want);

    // refused: a gap, a bad item after a good one, too many items, and a
    // start index in a complete mission
    const Bytes before = storage_bytes();
    EXPECT_FALSE(upload_file(file_bytes(Commands{waypoint(10, 1)}, NO_CLEAR, 10)));
    EXPECT_FALSE(upload_file(file_bytes(Commands{waypoint(3, 1), jump(4, 9, 1)}, NO_CLEAR, 3)));
    EXPECT_FALSE(upload_file(file_bytes(Commands{waypoint(3, 1)}, NO_CLEAR, UINT16_MAX)));
    EXPECT_FALSE(upload_file(file_bytes(Commands{waypoint(3, 1)}, 0, 3)));
    EXPECT_EQ(storage_bytes(), before);

    // refused: the mission changed after the client opened the file
    const Bytes part = file_bytes(Commands{waypoint(3, 3333)}, NO_CLEAR, 3);
    const int fd = open_mission_file();
    write_bytes(fd, part, part.size());
    want[6] = waypoint(6, 4444);
    ASSERT_TRUE(upload(want));
    EXPECT_NE(mission_files.close(fd), 0);
    expect_stored(want);

    // positive control: the same part with no change
    want[3] = waypoint(3, 3333);
    EXPECT_TRUE(upload_file(part));
    expect_stored(want);
}
#endif  // AP_FILESYSTEM_MISSION_ENABLED

// the result of the conversion of a received item
static MAV_MISSION_RESULT convert(uint16_t id, float param1, float param2, Command &cmd)
{
    mavlink_mission_item_int_t packet {};
    packet.command = id;
    packet.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
    packet.param1 = param1;
    packet.param2 = param2;
    return AP_Mission::mavlink_int_to_mission_cmd(packet, cmd);
}

#if AP_GRIPPER_ENABLED
TEST(MissionItemExactParam, Gripper)
{
    for (const uint8_t num : { 0, 1 }) {
        for (const uint8_t action : { 0, 1 }) {
            Command cmd {};
            ASSERT_EQ(convert(MAV_CMD_DO_GRIPPER, num, action, cmd), MAV_MISSION_ACCEPTED);
            EXPECT_EQ(cmd.content.gripper.num, num);
            EXPECT_EQ(cmd.content.gripper.action, action);
        }
    }
    for (const float value : { 0.5f, -0.5f, 1.5f, 2.0f, 256.0f, NAN }) {
        Command cmd {};
        EXPECT_EQ(convert(MAV_CMD_DO_GRIPPER, 1, value, cmd), MAV_MISSION_INVALID_PARAM2) << value;
        EXPECT_EQ(convert(MAV_CMD_DO_GRIPPER, value, 1, cmd), MAV_MISSION_INVALID_PARAM1) << value;
    }
}
#endif

TEST(MissionItemExactParam, SwitchFunction)
{
    // 19 is the function of the gripper. The low position releases it
    for (const uint8_t position : { 0, 1, 2 }) {
        Command cmd {};
        ASSERT_EQ(convert(MAV_CMD_DO_AUX_FUNCTION, 19, position, cmd), MAV_MISSION_ACCEPTED);
        EXPECT_EQ(uint16_t(cmd.content.auxfunction.function), 19);
        EXPECT_EQ(cmd.content.auxfunction.switchpos, position);
    }
    Command cmd {};
    for (const float value : { 0.5f, -0.5f, 1.5f, 3.0f, 256.0f, NAN }) {
        EXPECT_EQ(convert(MAV_CMD_DO_AUX_FUNCTION, 19, value, cmd), MAV_MISSION_INVALID_PARAM2) << value;
    }
    for (const float value : { 19.5f, -19.0f, 65536.0f, NAN }) {
        EXPECT_EQ(convert(MAV_CMD_DO_AUX_FUNCTION, value, 2, cmd), MAV_MISSION_INVALID_PARAM1) << value;
    }
}

TEST(MissionUploadTimeout, AlsoWhenTheTimeGoesThroughZero)
{
    EXPECT_FALSE(MissionItemProtocol::upload_timed_out(1000, 1000));
    EXPECT_FALSE(MissionItemProtocol::upload_timed_out(9000, 1000));
    EXPECT_TRUE(MissionItemProtocol::upload_timed_out(9001, 1000));

    const uint32_t last_ms = UINT32_MAX - 999;      // 1000 ms before zero
    EXPECT_FALSE(MissionItemProtocol::upload_timed_out(UINT32_MAX, last_ms));
    EXPECT_FALSE(MissionItemProtocol::upload_timed_out(0, last_ms));
    EXPECT_FALSE(MissionItemProtocol::upload_timed_out(7000, last_ms));
    EXPECT_TRUE(MissionItemProtocol::upload_timed_out(7001, last_ms));
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_MISSION_ENABLED && HAL_GCS_ENABLED

AP_GTEST_MAIN()
