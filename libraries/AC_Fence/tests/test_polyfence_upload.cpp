/*
  Tests for the stored fence after an upload (AC_PolyFence_loader): the
  number of the items is correct at once, before the next update().

  The tests use the real loader with the storage of the SITL HAL. There is no
  position, so the loader does not make the fence active here.
 */
#include <AP_gtest.h>

#include <stdlib.h>
#include <unistd.h>
#include <vector>

#include <AC_Fence/AC_PolyFence_loader.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_FENCE_ENABLED && HAL_GCS_ENABLED

// the library of the unit tests has no vehicle type, so it holds the dummy
// loader. Compile the real loader here. The linker uses it for each caller
#define AC_FENCE_DUMMY_METHODS_ENABLED 0
#include <AC_Fence/AC_PolyFence_loader.cpp>

using Items = std::vector<AC_PolyFenceItem>;

GCS_Dummy _gcs;
AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
static AP_Logger logger;                            // write_fence() logs the fence

static AP_Int8 fence_total;
static AP_Int16 fence_options;
static AC_PolyFence_loader loader{fence_total, fence_options};

// a polygon with count vertices
static Items polygon(uint8_t count)
{
    Items items;
    for (uint8_t i = 0; i < count; i++) {
        AC_PolyFenceItem item {};
        item.type = AC_PolyFenceType::POLYGON_INCLUSION;
        item.loc = Vector2l(-350000000 + 1000 * i, 1490000000 + 1000 * i * i);
        item.vertex_count = count;
        items.push_back(item);
    }
    return items;
}

static AC_PolyFenceItem circle(float radius)
{
    AC_PolyFenceItem item {};
    item.type = AC_PolyFenceType::CIRCLE_EXCLUSION;
    item.loc = Vector2l(-350000000, 1490000000);
    item.radius = radius;
    return item;
}

static bool upload(const Items &items)
{
    return loader.write_fence(items.data(), items.size());
}

static void expect_stored(const Items &items)
{
    ASSERT_EQ(size_t(loader.num_stored_items()), items.size());
    for (size_t i = 0; i < items.size(); i++) {
        AC_PolyFenceItem stored {};
        ASSERT_TRUE(loader.get_item(i, stored)) << i;
        EXPECT_EQ(stored.type, items[i].type) << i;
        EXPECT_EQ(stored.loc.x, items[i].loc.x) << i;
        EXPECT_EQ(stored.loc.y, items[i].loc.y) << i;
    }
}

class PolyFenceUpload : public ::testing::Test
{
protected:
    // the SITL HAL makes its storage file in the present directory
    static void SetUpTestCase()
    {
        ASSERT_TRUE(mkdtemp(directory) != nullptr);
        ASSERT_EQ(chdir(directory), 0);
        loader.init();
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

char PolyFenceUpload::directory[] = "/tmp/fence_test_XXXXXX";

// FENCE_TOTAL is the number of the points + 2, 0 for less than 3 points
TEST_F(PolyFenceUpload, TheNumberOfItemsIsCorrectAtOnce)
{
    for (const uint8_t count : { 4, 6, 3 }) {
        ASSERT_TRUE(upload(polygon(count)));
        EXPECT_EQ(loader.num_stored_items(), count);
        EXPECT_EQ(fence_total.get(), count + 2);
        loader.update();
        expect_stored(polygon(count));
    }

    // a circle after a polygon: the next update() keeps it
    const Items circles { circle(50) };
    ASSERT_TRUE(upload(circles));
    EXPECT_EQ(loader.num_stored_items(), 1);
    EXPECT_EQ(fence_total.get(), 0);
    loader.update();
    expect_stored(circles);

    Items both = polygon(5);
    both.push_back(circle(30));
    ASSERT_TRUE(upload(both));
    EXPECT_EQ(loader.num_stored_items(), 6);
    EXPECT_EQ(fence_total.get(), 8);
    expect_stored(both);

    // no item clears the fence at once
    ASSERT_TRUE(upload({}));
    EXPECT_EQ(loader.num_stored_items(), 0);
    loader.update();
    EXPECT_EQ(loader.num_stored_items(), 0);
}

TEST_F(PolyFenceUpload, AWrongFenceChangesNothing)
{
    const Items good = polygon(4);
    ASSERT_TRUE(upload(good));
    Items wrong = polygon(4);
    wrong.pop_back();
    EXPECT_FALSE(upload(wrong));
    expect_stored(good);
    EXPECT_FALSE(upload({ circle(0) }));
    expect_stored(good);
    EXPECT_EQ(fence_total.get(), 6);
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_FENCE_ENABLED && HAL_GCS_ENABLED

AP_GTEST_MAIN()
