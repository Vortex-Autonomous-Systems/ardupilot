/*
  The rule for a critical level of the battery that can come and that has an
  action.
 */
#include <AP_gtest.h>

#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_BattMonitor/AP_BattMonitor_Critical.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_BattMonitor_Critical Critical;

// a monitor with the two levels
static Critical::Setup complete()
{
    return { 1, 9.5f, 10, 500.0f, true };
}

TEST(BatteryCritical, EachLevelAloneIsSufficient)
{
    EXPECT_TRUE(Critical::ready(complete()));

    Critical::Setup voltage = complete();
    voltage.capacity_mah = 0;
    voltage.has_current = false;
    EXPECT_TRUE(Critical::ready(voltage));

    Critical::Setup capacity = complete();
    capacity.voltage = 0;
    capacity.voltage_timer_s = 0;
    EXPECT_TRUE(Critical::ready(capacity));
}

TEST(BatteryCritical, NoAction)
{
    for (const int action : { 0, -1 }) {
        Critical::Setup setup = complete();
        setup.action = action;
        EXPECT_FALSE(Critical::ready(setup));
    }
    for (int action = 1; action <= 7; action++) {
        Critical::Setup setup = complete();
        setup.action = action;
        EXPECT_TRUE(Critical::ready(setup));
    }
}

TEST(BatteryCritical, TheVoltageNeedsItsTimer)
{
    Critical::Setup setup = complete();
    setup.capacity_mah = 0;
    ASSERT_TRUE(Critical::ready(setup));
    for (const int timer_s : { 0, -1 }) {
        setup.voltage_timer_s = timer_s;
        EXPECT_FALSE(Critical::ready(setup));
    }
    setup.voltage_timer_s = 1;
    EXPECT_TRUE(Critical::ready(setup));
    for (const float voltage : { 0.0f, -1.0f, NAN }) {
        setup.voltage = voltage;
        EXPECT_FALSE(Critical::ready(setup));
    }
}

TEST(BatteryCritical, TheCapacityNeedsACurrentSensor)
{
    Critical::Setup setup = complete();
    setup.voltage = 0;
    ASSERT_TRUE(Critical::ready(setup));
    setup.has_current = false;
    EXPECT_FALSE(Critical::ready(setup));
    setup.has_current = true;
    for (const float capacity_mah : { 0.0f, -1.0f, NAN }) {
        setup.capacity_mah = capacity_mah;
        EXPECT_FALSE(Critical::ready(setup));
    }
}

TEST(BatteryCritical, NoLevel)
{
    EXPECT_FALSE(Critical::ready({ 1, 0, 10, 0, true }));
    // each level has one of its two parts
    EXPECT_FALSE(Critical::ready({ 1, 9.5f, 0, 500.0f, false }));
    EXPECT_FALSE(Critical::ready({ 1, 0, 10, 0, false }));
}

AP_GTEST_MAIN()
