/*
  Tests for a rally upload that is all or nothing (Vortex R4):
  AP_Rally_PointList (the upload in memory), AP_Rally::replace_points() (the
  change of the stored points in one step) and the rally file.

  The tests use the real AP_Rally with the storage of the SITL HAL.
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
#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>
#include <AP_Rally/AP_Rally.h>
#include <AP_Rally/AP_Rally_PointList.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && HAL_RALLY_ENABLED && HAL_GCS_ENABLED

using Points = std::vector<RallyLocation>;

GCS_Dummy _gcs;
AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
static AP_Scheduler main_loop;                      // a rally file takes its semaphore
static AP_Rally rally;

// a list that gets no memory
class NoMemoryList : public AP_Rally_PointList
{
protected:
    RallyLocation *allocate(uint16_t count) override
    {
        return nullptr;
    }
};

static RallyLocation point(int32_t lat)
{
    RallyLocation ret {};
    ret.lat = lat;
    ret.lng = 1490000000;
    ret.alt = 50;
    ret.alt_frame_valid = 1;
    ret.alt_frame = uint8_t(Location::AltFrame::ABOVE_HOME);
    return ret;
}

static Points make_points(uint16_t count, int32_t lat)
{
    Points points;
    for (uint16_t i = 0; i < count; i++) {
        points.push_back(point(lat + i));
    }
    return points;
}

static void fill(AP_Rally_PointList &list, const Points &points, uint16_t first, uint16_t total)
{
    ASSERT_TRUE(list.begin(first, points.size(), total));
    for (size_t i = 0; i < points.size(); i++) {
        ASSERT_TRUE(list.append(first + i, points[i]));
    }
    ASSERT_TRUE(list.complete());
}

static bool replace(const Points &points, uint16_t first, uint16_t total)
{
    AP_Rally_PointList list;
    fill(list, points, first, total);
    return rally.replace_points(list);
}

static bool upload(const Points &points)
{
    return replace(points, 0, points.size());
}

static void expect_stored(const Points &points)
{
    ASSERT_EQ(size_t(rally.get_rally_total()), points.size());
    for (size_t i = 0; i < points.size(); i++) {
        RallyLocation stored;
        ASSERT_TRUE(rally.get_rally_point_with_index(i, stored)) << i;
        EXPECT_EQ(memcmp(&stored, &points[i], sizeof(stored)), 0) << i;
    }
}

class RallyUpload : public ::testing::Test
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

private:
    static char directory[];
};

char RallyUpload::directory[] = "/tmp/rally_test_XXXXXX";

TEST_F(RallyUpload, CompleteUploadReplacesThePoints)
{
    for (const uint16_t count : { 3, 5, 2, 2, 1 }) {
        const Points points = make_points(count, -350000000 + 100 * count);
        ASSERT_TRUE(upload(points));
        expect_stored(points);
    }
}

// no point is a valid upload: it clears the points
TEST_F(RallyUpload, UploadOfNoPointClears)
{
    ASSERT_TRUE(upload(make_points(3, -350000000)));
    ASSERT_TRUE(upload({}));
    EXPECT_EQ(rally.get_rally_total(), 0);
}

// the upload stops before each point
TEST_F(RallyUpload, StoppedUploadChangesNothing)
{
    const Points old_points = make_points(3, -350000000);
    const Points points = make_points(4, -340000000);
    ASSERT_TRUE(upload(old_points));
    for (size_t taken = 0; taken < points.size(); taken++) {
        AP_Rally_PointList list;
        ASSERT_TRUE(list.begin(0, points.size(), points.size()));
        for (size_t i = 0; i < taken; i++) {
            ASSERT_TRUE(list.append(i, points[i]));
        }
        EXPECT_FALSE(list.complete()) << taken;
        EXPECT_FALSE(rally.replace_points(list)) << taken;
        expect_stored(old_points);
    }
    // a list with no begin(), and a list that is empty again
    AP_Rally_PointList list;
    EXPECT_FALSE(rally.replace_points(list));
    ASSERT_TRUE(list.begin(0, 0, 0));
    EXPECT_TRUE(list.complete());
    list.clear();
    EXPECT_FALSE(rally.replace_points(list));
    expect_stored(old_points);
}

TEST_F(RallyUpload, PointsComeInTheirOrder)
{
    AP_Rally_PointList list;
    ASSERT_TRUE(list.begin(2, 2, 4));
    for (const uint16_t wrong : { 0, 1, 3, 4 }) {
        EXPECT_FALSE(list.append(wrong, point(1))) << wrong;
    }
    EXPECT_TRUE(list.append(2, point(1)));
    EXPECT_FALSE(list.append(2, point(1)));
    EXPECT_TRUE(list.append(3, point(2)));
    // not more points than announced
    EXPECT_FALSE(list.append(4, point(3)));
    EXPECT_TRUE(list.complete());
}

TEST_F(RallyUpload, NoMemoryChangesNothing)
{
    const Points old_points = make_points(3, -350000000);
    ASSERT_TRUE(upload(old_points));
    NoMemoryList list;
    EXPECT_FALSE(list.begin(0, 2, 2));
    EXPECT_FALSE(list.complete());
    EXPECT_FALSE(rally.replace_points(list));
    expect_stored(old_points);
}

TEST_F(RallyUpload, PartialList)
{
    Points want = make_points(4, -350000000);
    ASSERT_TRUE(upload(want));

    // two points in the middle
    want[1] = point(1111);
    want[2] = point(2222);
    ASSERT_TRUE(replace({want[1], want[2]}, 1, 4));
    expect_stored(want);

    // one point after the end
    want.push_back(point(3333));
    ASSERT_TRUE(replace({want[4]}, 4, 5));
    expect_stored(want);

    // refused: a gap before the points, a gap after them, and a total that
    // is too small
    EXPECT_FALSE(replace({point(1)}, 6, 7));
    EXPECT_FALSE(replace({point(1)}, 5, 7));
    EXPECT_FALSE(replace({point(1), point(2)}, 0, 1));
    expect_stored(want);
}

TEST_F(RallyUpload, TheStorageHasALimit)
{
    const uint16_t largest = rally.get_rally_max();
    ASSERT_GT(largest, 5);
    const Points points = make_points(largest, -350000000);
    ASSERT_TRUE(upload(points));
    expect_stored(points);
    EXPECT_FALSE(upload(make_points(largest + 1, -340000000)));
    expect_stored(points);
}

// the terrain data and a partial list use the time to see a change
TEST_F(RallyUpload, EachChangeHasItsOwnTime)
{
    ASSERT_TRUE(upload(make_points(2, -350000000)));
    uint32_t last = rally.last_change_time_ms();
    for (uint8_t i = 0; i < 5; i++) {
        ASSERT_TRUE(upload(make_points(2, -340000000 + 10 * i)));
        EXPECT_NE(rally.last_change_time_ms(), last);
        last = rally.last_change_time_ms();
    }
}

#if AP_FILESYSTEM_MISSION_ENABLED
static AP_Filesystem_Mission mission_files;

// write the first length bytes of a rally file. The point with the index
// wrong gets a latitude that is not on the earth
static bool upload_file(const Points &points, size_t wrong = SIZE_MAX, uint32_t length = UINT32_MAX)
{
    const uint16_t header[5] { 0x763d, MAV_MISSION_TYPE_RALLY, 0, 0, uint16_t(points.size()) };
    std::vector<uint8_t> bytes(sizeof(header) + points.size() * MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN);
    memcpy(bytes.data(), header, sizeof(header));
    for (size_t i = 0; i < points.size(); i++) {
        mavlink_mission_item_int_t item {};
        item.command = MAV_CMD_NAV_RALLY_POINT;
        item.frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
        item.mission_type = MAV_MISSION_TYPE_RALLY;
        item.seq = i;
        item.x = i == wrong ? 910000000 : points[i].lat;
        item.y = points[i].lng;
        item.z = points[i].alt;
        memcpy(&bytes[sizeof(header) + i * MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN], &item, MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN);
    }
    const int fd = mission_files.open("rally.dat", O_WRONLY | O_CREAT);
    EXPECT_GE(fd, 0);
    const uint32_t n = MIN(length, uint32_t(bytes.size()));
    EXPECT_EQ(mission_files.write(fd, bytes.data(), n), int32_t(n));
    return mission_files.close(fd) == 0;
}

TEST_F(RallyUpload, FileIsAllOrNothing)
{
    const Points old_points = make_points(3, -350000000);
    const Points points = make_points(4, -340000000);
    ASSERT_TRUE(upload(old_points));
    for (size_t wrong = 0; wrong < points.size(); wrong++) {
        EXPECT_FALSE(upload_file(points, wrong)) << wrong;
        expect_stored(old_points);
    }
    // the file stops in its last point
    EXPECT_FALSE(upload_file(points, SIZE_MAX, 10 + 3 * MAVLINK_MSG_ID_MISSION_ITEM_INT_LEN + 20));
    expect_stored(old_points);
    // too many points
    EXPECT_FALSE(upload_file(make_points(rally.get_rally_max() + 1, -340000000)));
    expect_stored(old_points);

    // positive controls
    EXPECT_TRUE(upload_file(points));
    expect_stored(points);
    EXPECT_TRUE(upload_file({}));
    EXPECT_EQ(rally.get_rally_total(), 0);
}
#endif  // AP_FILESYSTEM_MISSION_ENABLED

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL && HAL_RALLY_ENABLED && HAL_GCS_ENABLED

AP_GTEST_MAIN()
