/*
  FLTMODE_GCSBLOCK stops a mode of the station and of the companion, over
  MAVLink and over DDS (R2). It never stops the pilot or a failsafe.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/ModeReason.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// each number, so that a new reason does not obey the block with no notice
TEST(ModeBlock, OnlyTheStationAndTheCompanionObeyIt)
{
    for (uint16_t number = 0; number <= UINT8_MAX; number++) {
        const ModeReason reason = ModeReason(number);
        const bool obeys = reason == ModeReason::GCS_COMMAND ||
                           reason == ModeReason::DDS_COMMAND ||
                           reason == ModeReason::COMPANION_COMMAND;
        EXPECT_EQ(mode_reason_obeys_gcs_block(reason), obeys) << "reason " << number;
    }
}

// a safety action must select its mode at all times
TEST(ModeBlock, ItNeverStopsASafetyAction)
{
    for (const ModeReason reason : {
            ModeReason::RC_COMMAND, ModeReason::RADIO_FAILSAFE, ModeReason::BATTERY_FAILSAFE,
            ModeReason::GCS_FAILSAFE, ModeReason::EKF_FAILSAFE, ModeReason::GPS_GLITCH,
            ModeReason::FENCE_BREACHED, ModeReason::TERRAIN_FAILSAFE, ModeReason::AVOIDANCE,
            ModeReason::TERMINATE, ModeReason::CRASH_FAILSAFE,
            ModeReason::FAILSAFE,       // the loss action of the companion
            ModeReason::DEADRECKON_FAILSAFE, ModeReason::AUX_FUNCTION, ModeReason::FENCE_REENABLE }) {
        EXPECT_FALSE(mode_reason_obeys_gcs_block(reason)) << "reason " << unsigned(reason);
    }
}

AP_GTEST_MAIN()
