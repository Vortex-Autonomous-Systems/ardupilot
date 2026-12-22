/*
  The decisions of a payload place about a release that a payload board
  must confirm: no take-off after a failed release on the ground.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Gripper/AP_Gripper_Place.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using Place = AP_Gripper_Place;

// start times, also some before an overflow of millis()
static const uint32_t starts[] { 0, 1, 123456, UINT32_MAX - 5000, UINT32_MAX - 4999, UINT32_MAX - 2500, UINT32_MAX };

TEST(PayloadPlace, WaitForTheBoard)
{
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        EXPECT_EQ(Place::Wait::CONTINUE, Place::wait_for_release(false, start, start));
        EXPECT_EQ(Place::Wait::CONTINUE, Place::wait_for_release(false, start, start + 4999));
        EXPECT_EQ(Place::Wait::FAILED, Place::wait_for_release(false, start, start + 5000));
        EXPECT_EQ(Place::Wait::FAILED, Place::wait_for_release(false, start, start + 5001));
        // a confirmed release is a release at each time
        EXPECT_EQ(Place::Wait::RELEASED, Place::wait_for_release(true, start, start));
        EXPECT_EQ(Place::Wait::RELEASED, Place::wait_for_release(true, start, start + 5000));
    }
}

TEST(PayloadPlace, NoClimbWhenLandedOrPossiblyLanded)
{
    // each combination and each time: a vehicle that landed stays on the
    // ground, and a vehicle that possibly landed does not climb
    for (const uint32_t start : starts) {
        for (uint32_t dt = 0; dt <= 20000; dt += 250) {
            for (const bool touchdown : {false, true}) {
                for (const bool maybe : {false, true}) {
                    ASSERT_EQ(Place::Failure::STAY_ON_GROUND,
                              Place::failed_release(true, maybe, touchdown, start, start + dt));
                }
                ASSERT_EQ(Place::Failure::CHECK_GROUND,
                          Place::failed_release(false, true, touchdown, start, start + dt));
            }
        }
    }
}

TEST(PayloadPlace, ATouchdownIsCheckedFor3Seconds)
{
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        EXPECT_EQ(Place::Failure::CHECK_GROUND, Place::failed_release(false, false, true, start, start));
        EXPECT_EQ(Place::Failure::CHECK_GROUND, Place::failed_release(false, false, true, start, start + 2999));
        EXPECT_EQ(Place::Failure::CLIMB, Place::failed_release(false, false, true, start, start + 3000));
        EXPECT_EQ(Place::Failure::CLIMB, Place::failed_release(false, false, true, start, start + 60000));
    }
}

TEST(PayloadPlace, InTheAirItClimbsAtOnce)
{
    for (const uint32_t start : starts) {
        EXPECT_EQ(Place::Failure::CLIMB, Place::failed_release(false, false, false, start, start));
        EXPECT_EQ(Place::Failure::CLIMB, Place::failed_release(false, false, false, start, start + 1));
    }
}

TEST(PayloadPlace, TheCheckIsShortAndSlow)
{
    // in the air the vehicle does not go down more than 1.5 m
    const float drop_m = Place::GROUND_CHECK_SPEED_MAX_MS * float(Place::GROUND_CHECK_MS) * 0.001f;
    EXPECT_LE(drop_m, 1.5f + 1.0e-6f);
    // and the land detector (1 s, after the thrust is low) has the time
    const uint32_t check_ms = Place::GROUND_CHECK_MS;
    EXPECT_GE(check_ms, 2000U);
}

AP_GTEST_MAIN()
