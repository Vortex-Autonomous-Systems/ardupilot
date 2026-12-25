/*
  The times of the search for a gimbal and for a camera.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS_DeviceSearch.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// the time between two calls of a driver at 50 Hz
static constexpr uint32_t CALL_MS = 20;

// the number of searches from start_ms to before end_ms
static uint32_t searches(GCS_DeviceSearch &search, uint32_t start_ms, uint32_t end_ms, bool armed, bool answered)
{
    uint32_t count = 0;
    for (uint32_t now_ms = start_ms; now_ms < end_ms; now_ms += CALL_MS) {
        count += search.due(now_ms, armed, answered);
    }
    return count;
}

TEST(DeviceSearch, NoSearchInTheFirstSeconds)
{
    for (const bool armed : { false, true }) {
        GCS_DeviceSearch search;
        EXPECT_EQ(searches(search, 0, 10000, armed, false), 0U);
        EXPECT_TRUE(search.due(10000, armed, false));
    }
}

TEST(DeviceSearch, EachCallInTheFirstMinute)
{
    GCS_DeviceSearch search;
    EXPECT_EQ(searches(search, 10000, 60000, true, false), 50000U / CALL_MS);
    EXPECT_TRUE(search.due(60000, true, false));
}

TEST(DeviceSearch, EachCallWhileDisarmed)
{
    GCS_DeviceSearch search;
    EXPECT_EQ(searches(search, 100000, 200000, false, false), 100000U / CALL_MS);
}

TEST(DeviceSearch, Each10SecondsWhileArmed)
{
    GCS_DeviceSearch search;
    searches(search, 0, 60000, true, false);
    // the last search was 20 ms before
    EXPECT_FALSE(search.due(60020, true, false));
    EXPECT_FALSE(search.due(69979, true, false));
    EXPECT_TRUE(search.due(69980, true, false));
    EXPECT_FALSE(search.due(69981, true, false));
    EXPECT_FALSE(search.due(79979, true, false));
    EXPECT_TRUE(search.due(79980, true, false));
    // 10 minutes
    EXPECT_NEAR(searches(search, 80000, 680000, true, false), 60, 1);
}

TEST(DeviceSearch, ADeviceThatAnsweredDoesNotWait)
{
    GCS_DeviceSearch search;
    EXPECT_TRUE(search.due(100000, true, false));
    EXPECT_FALSE(search.due(100020, true, false));
    EXPECT_TRUE(search.due(100040, true, true));
    EXPECT_TRUE(search.due(100060, true, true));
}

TEST(DeviceSearch, ADisarmStartsTheFastSearch)
{
    GCS_DeviceSearch search;
    EXPECT_TRUE(search.due(100000, true, false));
    EXPECT_FALSE(search.due(100020, true, false));
    EXPECT_TRUE(search.due(100040, false, false));
    // the time of the last search also counts after the next arm
    EXPECT_FALSE(search.due(100060, true, false));
    EXPECT_TRUE(search.due(110040, true, false));
}

AP_GTEST_MAIN()
