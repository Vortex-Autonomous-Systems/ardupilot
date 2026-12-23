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
#include <AP_HAL/AP_HAL.h>
#include <AP_Mission/AP_Mission_ChangeDetector.h>
#include <AP_Mission/AP_Mission_ItemList.h>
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
    static char directory[];
};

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
