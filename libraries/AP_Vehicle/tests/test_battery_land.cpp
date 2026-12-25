/*
  Vortex: the landing that the failsafe of a critical battery selected. A lost
  link, a fence breach or a second battery does not change it. A person does.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/AP_Vehicle_BatteryLand.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_Vehicle_BatteryLand Land;

// the largest number of ModeReason
static const uint8_t LAST_REASON = uint8_t(ModeReason::COMPANION_COMMAND);

// each reason, the mode LAND or a different mode, the same mode or a new one, before and after the landing started
TEST(BatteryLand, EachSelection)
{
    unsigned count = 0;
    unsigned active_count = 0;
    for (const bool before : { false, true }) {
        for (uint8_t i = 0; i <= LAST_REASON; i++) {
            const ModeReason reason = ModeReason(i);
            for (const bool lands : { false, true }) {
                for (const bool same_mode : { false, true }) {
                    for (const bool critical : { false, true }) {
                        Land l;
                        EXPECT_FALSE(l.is_active());
                        if (before) {
                            l.mode_selected(true, false, ModeReason::BATTERY_FAILSAFE, true);
                            EXPECT_TRUE(l.is_active());
                        }
                        l.mode_selected(lands, same_mode, reason, critical);
                        const bool starts = lands && i == 4 && critical;    // BATTERY_FAILSAFE
                        const bool continues = before && lands && same_mode;
                        EXPECT_EQ(starts || continues, l.is_active())
                                << "before " << before << " reason " << unsigned(i) << " lands " << lands
                                << " same mode " << same_mode << " critical " << critical;
                        active_count += l.is_active();
                        count++;
                    }
                }
            }
        }
    }
    EXPECT_EQ(912U, count);
    // 4 starts of the landing, and 114 selections of the same mode that continue it. 1 is in the two groups
    EXPECT_EQ(117U, active_count);
}

TEST(BatteryLand, SomeFailsafesInSequence)
{
    Land l;
    l.mode_selected(true, false, ModeReason::BATTERY_FAILSAFE, true);
    // the RC link, the station and the fence change only the reason. The battery can get its level back
    for (const ModeReason reason : { ModeReason::RADIO_FAILSAFE, ModeReason::GCS_FAILSAFE, ModeReason::FENCE_BREACHED,
                                     ModeReason::RADIO_FAILSAFE, ModeReason::BATTERY_FAILSAFE }) {
        l.mode_selected(true, true, reason, false);
        EXPECT_TRUE(l.is_active());
    }
    // the pilot takes over. A new LAND of the pilot is his own landing
    l.mode_selected(false, false, ModeReason::RC_COMMAND, true);
    EXPECT_FALSE(l.is_active());
    l.mode_selected(true, false, ModeReason::RC_COMMAND, true);
    EXPECT_FALSE(l.is_active());
    l.mode_selected(true, true, ModeReason::RADIO_FAILSAFE, true);
    EXPECT_FALSE(l.is_active());
}

TEST(BatteryLand, ASecondBattery)
{
    Land l;
    for (const bool has_action : { false, true }) {
        for (const bool terminates : { false, true }) {
            EXPECT_FALSE(l.replaces_battery_action(has_action, terminates));
        }
    }
    l.mode_selected(true, false, ModeReason::BATTERY_FAILSAFE, true);
    EXPECT_TRUE(l.replaces_battery_action(true, false));
    EXPECT_FALSE(l.replaces_battery_action(true, true));
    EXPECT_FALSE(l.replaces_battery_action(false, false));
}

TEST(BatteryLand, OnlyTheBatteryLandsInAFenceRecovery)
{
    for (uint8_t i = 0; i <= LAST_REASON; i++) {
        EXPECT_EQ(i == 4, Land::passes_fence_lock(true, ModeReason(i))) << unsigned(i);
        EXPECT_FALSE(Land::passes_fence_lock(false, ModeReason(i))) << unsigned(i);
    }
}

AP_GTEST_MAIN()
