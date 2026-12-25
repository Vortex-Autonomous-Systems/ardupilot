/*
  Tests for the breaches of AC_Fence when a fence goes off and comes on again:
  a fence that is not enabled has no recorded breach. When it is enabled again
  and the vehicle is outside, this is a new breach.

  Also the tests for a breach that is new in the 10 s of the manual recovery:
  check() returns it at the end of this time.

  The tests use the real AC_Fence. There is no position and no sensor data: the
  distance from home and the height are 0. A limit below 0 thus puts the vehicle
  outside the fence.
 */
// AC_Fence.cpp needs a vehicle type. The library of the unit tests has the same one
#define APM_BUILD_DIRECTORY APM_BUILD_UNKNOWN

#include <AP_gtest.h>

#include <stdlib.h>
#include <unistd.h>

#include <AC_Fence/AC_Fence.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_FENCE_ENABLED && HAL_GCS_ENABLED

// the library of the unit tests has no vehicle type, so it holds the dummy
// fence. Compile the real one here, as test_polyfence_upload.cpp does
#define AC_FENCE_DUMMY_METHODS_ENABLED 0
#include <AC_Fence/AC_Fence.cpp>
#include <AC_Fence/AC_PolyFence_loader.cpp>

GCS_Dummy _gcs;
AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
static AP_Baro barometer;       // the height with no position
static AP_Logger logger;        // the fence logs its changes
static AC_Fence test_fence;

static constexpr uint8_t ALT_MAX = AC_FENCE_TYPE_ALT_MAX;
static constexpr uint8_t ALT_MIN = AC_FENCE_TYPE_ALT_MIN;
static constexpr uint8_t CIRCLE = AC_FENCE_TYPE_CIRCLE;

// FENCE_ALT_MAX_TP
static constexpr uint8_t ABSOLUTE = 0;
static constexpr uint8_t ABOVE_HOME = 1;

class FenceOffAndOn : public ::testing::Test
{
protected:
    // the SITL HAL makes its storage file in the present directory
    static void SetUpTestCase()
    {
        ASSERT_TRUE(mkdtemp(directory) != nullptr);
        ASSERT_EQ(chdir(directory), 0);
        test_fence.init();
    }
    static void TearDownTestCase()
    {
        unlink("eeprom.bin");
        EXPECT_EQ(chdir("/"), 0);
        rmdir(directory);
    }

    // each limit is far away, and the fence is off
    void SetUp() override
    {
        hal.util->set_soft_armed(true);
        set("ENABLE", 0);
        set("TYPE", ALT_MAX | CIRCLE);
        set("ALT_MAX", 100);
        set("ALT_MAX_TP", ABOVE_HOME);
        set("ALT_MIN", -100);
        set("RADIUS", 100);
        test_fence.update();
        test_fence.enable(false, AC_FENCE_ALL_FENCES);
        EXPECT_EQ(test_fence.check(), 0);
        ASSERT_EQ(test_fence.get_breaches(), 0);
    }
    void TearDown() override
    {
        hal.util->set_soft_armed(false);
        // the real clock
        hal.scheduler->stop_clock(0);
    }

    static void set(const char *name, float value)
    {
        ASSERT_TRUE(AP_Param::set_object_value(&test_fence, AC_Fence::var_info, name, value)) << name;
    }

    // a station writes FENCE_ENABLE
    static void write_enable(bool on)
    {
        set("ENABLE", on);
        test_fence.update();
    }

    // the vehicle is outside. The first check gives the breach, and the next one does not (control)
    static void expect_new_breach(uint8_t fences)
    {
        EXPECT_EQ(test_fence.check(), fences);
        EXPECT_EQ(test_fence.get_breaches(), fences);
        EXPECT_EQ(test_fence.check(), 0);
        EXPECT_EQ(test_fence.get_breaches(), fences);
    }

    // The clock stands at a time after the start of the test. The start is
    // not 0: this value says "no recovery"
    static void set_time_ms(uint32_t time_ms)
    {
        hal.scheduler->stop_clock((1000000U + uint64_t(time_ms)) * 1000U);
    }

    // The circle has a breach, and at 0 ms the pilot selects a mode
    static void start_recovery()
    {
        set_time_ms(0);
        set("RADIUS", -10);
        write_enable(true);
        expect_new_breach(CIRCLE);
        test_fence.manual_recovery_start();
    }

    // one check at this time: the new breaches, and the part of them that waited
    static void expect_check(uint32_t time_ms, uint8_t new_breaches, uint8_t kept)
    {
        SCOPED_TRACE(time_ms);
        set_time_ms(time_ms);
        EXPECT_EQ(test_fence.check(), new_breaches);
        EXPECT_EQ(test_fence.get_kept_breaches(), kept);
    }

private:
    static char directory[];
};

char FenceOffAndOn::directory[] = "/tmp/fence_off_XXXXXX";

TEST_F(FenceOffAndOn, TheParameterGivesANewBreach)
{
    set("RADIUS", -10);
    set("ALT_MAX", -10);
    write_enable(true);
    expect_new_breach(ALT_MAX | CIRCLE);

    // off: no breach, at once and at the next checks
    write_enable(false);
    EXPECT_EQ(test_fence.get_breaches(), 0);
    EXPECT_EQ(test_fence.check(), 0);
    EXPECT_EQ(test_fence.get_breaches(), 0);
    write_enable(true);
    expect_new_breach(ALT_MAX | CIRCLE);

    // off and on between two checks
    write_enable(false);
    write_enable(true);
    expect_new_breach(ALT_MAX | CIRCLE);
}

TEST_F(FenceOffAndOn, TheCommandGivesANewBreach)
{
    set("RADIUS", -10);
    write_enable(true);
    expect_new_breach(CIRCLE);
    test_fence.enable_configured(false);
    EXPECT_EQ(test_fence.get_breaches(), 0);
    test_fence.enable_configured(true);
    expect_new_breach(CIRCLE);
}

// one fence goes off with its breach. The breach of the other fence stays
TEST_F(FenceOffAndOn, OneFenceDoesNotChangeTheOther)
{
    set("RADIUS", -10);
    set("ALT_MAX", -10);
    write_enable(true);
    expect_new_breach(ALT_MAX | CIRCLE);
    test_fence.enable(false, ALT_MAX);
    EXPECT_EQ(test_fence.check(), 0);
    EXPECT_EQ(test_fence.get_breaches(), CIRCLE);
}

// FENCE_ENABLE comes on while only the floor is on: the floor goes off, and its
// automatic start waits for the height. check() removes its breach
TEST_F(FenceOffAndOn, TheFloorThatGoesOffHasNoBreach)
{
    set("TYPE", ALT_MIN);
    set("ALT_MIN", 10);
    test_fence.update();
    test_fence.enable_floor();
    expect_new_breach(ALT_MIN);

    write_enable(true);
    EXPECT_EQ(test_fence.get_enabled_fences(), 0);
    EXPECT_EQ(test_fence.check(), 0);
    EXPECT_EQ(test_fence.get_breaches(), 0);
}

// After a mode change in a breach the pilot has 10 s with no fence action. A
// fence that goes off ends this time, by the parameter as by the command
TEST_F(FenceOffAndOn, TheRecoveryTimeOfThePilot)
{
    // 0 is "no recovery"
    for (uint16_t i = 0; i < 1000 && AP_HAL::millis() == 0; i++) {
        usleep(1000);
    }
    ASSERT_GT(AP_HAL::millis(), 0U);

    set("RADIUS", -10);
    write_enable(true);
    expect_new_breach(CIRCLE);

    // control: with the fence on, the time of the pilot stays
    test_fence.manual_recovery_start();
    set("RADIUS", 100);
    EXPECT_EQ(test_fence.check(), 0);
    EXPECT_EQ(test_fence.get_breaches(), 0);
    set("RADIUS", -10);
    EXPECT_EQ(test_fence.check(), 0);
    EXPECT_EQ(test_fence.get_breaches(), CIRCLE);

    write_enable(false);
    write_enable(true);
    expect_new_breach(CIRCLE);

    test_fence.manual_recovery_start();
    test_fence.enable_configured(false);
    test_fence.enable_configured(true);
    expect_new_breach(CIRCLE);
}

// The ceiling has its breach in the recovery time of the circle. It comes one
// time, at the end of the 10 s
TEST_F(FenceOffAndOn, ANewBreachInTheRecoveryTime)
{
    start_recovery();
    expect_check(2960, 0, 0);
    set("ALT_MAX", -10);
    expect_check(3000, 0, 0);
    EXPECT_EQ(test_fence.get_breaches(), ALT_MAX | CIRCLE);
    expect_check(9999, 0, 0);
    expect_check(10000, ALT_MAX, ALT_MAX);
    expect_check(10040, 0, 0);
    expect_check(30000, 0, 0);
    EXPECT_EQ(test_fence.get_breaches(), ALT_MAX | CIRCLE);
}

// The pilot knows a breach that was there before. check_fence_alt_max() reports
// it again in the 10 s: with no position the absolute altitude is not known
TEST_F(FenceOffAndOn, AnOldBreachInTheRecoveryTime)
{
    set_time_ms(0);
    set("RADIUS", -10);
    set("ALT_MAX", -10);
    write_enable(true);
    expect_new_breach(ALT_MAX | CIRCLE);
    test_fence.manual_recovery_start();
    set("ALT_MAX_TP", ABSOLUTE);
    expect_check(3000, 0, 0);
    EXPECT_EQ(test_fence.get_breaches(), ALT_MAX | CIRCLE);
    set("ALT_MAX_TP", ABOVE_HOME);
    expect_check(5000, 0, 0);
    expect_check(10000, 0, 0);
    EXPECT_EQ(test_fence.get_breaches(), ALT_MAX | CIRCLE);

    // control: with no manual recovery the same report comes at once
    set("ALT_MAX_TP", ABSOLUTE);
    expect_check(10040, ALT_MAX, 0);
}

TEST_F(FenceOffAndOn, ABreachThatEndsInTheRecoveryTime)
{
    start_recovery();
    set("ALT_MAX", -10);
    expect_check(3000, 0, 0);
    set("ALT_MAX", 100);
    expect_check(9000, 0, 0);
    expect_check(10000, 0, 0);
    EXPECT_EQ(test_fence.get_breaches(), CIRCLE);

    // the time is over: a new breach comes at once
    set("ALT_MAX", -10);
    expect_check(10040, ALT_MAX, 0);
}

// the pilot flies back, and then out again
TEST_F(FenceOffAndOn, TheSameFenceASecondTime)
{
    start_recovery();
    set("RADIUS", 100);
    expect_check(3000, 0, 0);
    EXPECT_EQ(test_fence.get_breaches(), 0);
    set("RADIUS", -10);
    expect_check(6000, 0, 0);
    expect_check(10000, CIRCLE, CIRCLE);
}

// a breach that comes at the end of the time did not wait
TEST_F(FenceOffAndOn, ABreachAtTheEndOfTheRecoveryTime)
{
    start_recovery();
    expect_check(9999, 0, 0);
    set("ALT_MAX", -10);
    expect_check(10000, ALT_MAX, 0);
    expect_check(10040, 0, 0);
}

// each mode change of the pilot starts the 10 s again, and the breach waits
TEST_F(FenceOffAndOn, ASecondModeChangeInTheRecoveryTime)
{
    start_recovery();
    set("ALT_MAX", -10);
    expect_check(3000, 0, 0);
    set_time_ms(8000);
    test_fence.manual_recovery_start();
    expect_check(10000, 0, 0);
    expect_check(17999, 0, 0);
    expect_check(18000, ALT_MAX, ALT_MAX);
}

TEST_F(FenceOffAndOn, TheFenceGoesOffInTheRecoveryTime)
{
    // one fence, by the vehicle: the time of the pilot goes on
    start_recovery();
    set("ALT_MAX", -10);
    expect_check(3000, 0, 0);
    test_fence.enable(false, ALT_MAX, false);
    expect_check(10000, 0, 0);
    EXPECT_EQ(test_fence.get_breaches(), CIRCLE);

    // all fences, by the station: nothing waits after that
    test_fence.enable(true, ALT_MAX, false);
    set("ALT_MAX", 100);
    expect_check(10040, 0, 0);
    test_fence.manual_recovery_start();
    set("ALT_MAX", -10);
    expect_check(13000, 0, 0);
    write_enable(false);
    write_enable(true);
    expect_check(13040, ALT_MAX | CIRCLE, 0);
    test_fence.manual_recovery_start();
    expect_check(23040, 0, 0);
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_FENCE_ENABLED && HAL_GCS_ENABLED

AP_GTEST_MAIN()
