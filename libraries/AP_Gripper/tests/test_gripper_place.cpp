/*
  The decisions of a payload place about a release that a payload board
  must confirm: no take-off after a failed release on the ground.
 */
#include <AP_gtest.h>

#include <math.h>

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

TEST(PayloadPlace, TheDelayStartsAtTheEndOfTheRelease)
{
    for (const uint32_t placed : starts) {
        SCOPED_TRACE(placed);
        // the touchdown is sure after 500 ms, and the board confirms 4 s later
        const uint32_t released = placed + 4500;
        EXPECT_TRUE(Place::climb_waits(released, placed, released, 3.0f));
        EXPECT_TRUE(Place::climb_waits(released + 2999, placed, released, 3.0f));
        EXPECT_FALSE(Place::climb_waits(released + 3000, placed, released, 3.0f));
        // no delay: the climb starts with the confirmation
        EXPECT_FALSE(Place::climb_waits(released, placed, released, 0.0f));
        EXPECT_FALSE(Place::climb_waits(released, placed, released, -1.0f));
    }
}

TEST(PayloadPlace, TheDelayIsNotShorterThanFromTheTouchdown)
{
    for (const uint32_t placed : starts) {
        SCOPED_TRACE(placed);
        // the land detector was first: the release starts in the same loop
        EXPECT_TRUE(Place::climb_waits(placed + 3499, placed, placed, 3.0f));
        EXPECT_FALSE(Place::climb_waits(placed + 3500, placed, placed, 3.0f));
        EXPECT_TRUE(Place::climb_waits(placed + 499, placed, placed, 0.0f));
        EXPECT_FALSE(Place::climb_waits(placed + 500, placed, placed, 0.0f));
    }
}

TEST(PayloadPlace, NoClimbWhenLandedOrPossiblyLanded)
{
    // each combination: a vehicle that landed stays on the ground, and a
    // vehicle that possibly landed does not climb
    for (const bool touchdown : {false, true}) {
        for (const bool in_the_air : {false, true}) {
            for (const bool maybe : {false, true}) {
                EXPECT_EQ(Place::Failure::STAY_ON_GROUND, Place::failed_release(true, maybe, touchdown, in_the_air));
            }
            EXPECT_EQ(Place::Failure::CHECK_GROUND, Place::failed_release(false, true, touchdown, in_the_air));
        }
    }
}

TEST(PayloadPlace, AfterATouchdownOnlyTheHeightGivesAClimb)
{
    EXPECT_EQ(Place::Failure::CHECK_GROUND, Place::failed_release(false, false, true, false));
    EXPECT_EQ(Place::Failure::CLIMB, Place::failed_release(false, false, true, true));
}

TEST(PayloadPlace, InTheAirItClimbsAtOnce)
{
    EXPECT_EQ(Place::Failure::CLIMB, Place::failed_release(false, false, false, false));
    EXPECT_EQ(Place::Failure::CLIMB, Place::failed_release(false, false, false, true));
}

// The time in ms to the climb of a vehicle that makes this part of the
// demanded descent, or 0 for no climb in time_ms
static uint32_t time_to_climb(uint32_t start_ms, float speed_ms, float part, uint32_t time_ms, float drift_m = 0.0f)
{
    Place::DescentCheck check;
    check.start(start_ms, 100.0f);
    for (uint32_t dt = 0; dt <= time_ms; dt += 10) {
        const float height_m = 100.0f - speed_ms * part * float(dt) * 0.001f - drift_m;
        if (check.in_the_air(start_ms + dt, height_m, speed_ms)) {
            return dt;
        }
    }
    return 0;
}

TEST(PayloadPlace, InTheAirTheCheckEndsAfter3Seconds)
{
    // a vehicle that hangs over its load follows the descent
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        EXPECT_EQ(3000U, time_to_climb(start, 0.5f, 0.8f, 60000));
        EXPECT_EQ(3000U, time_to_climb(start, 0.5f, 0.52f, 60000));
        EXPECT_EQ(3000U, time_to_climb(start, 0.4f, 0.8f, 60000));
    }
}

TEST(PayloadPlace, OnTheGroundTheTimeGivesNoClimb)
{
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        // the land detector can need this time with a soft tune
        EXPECT_EQ(0U, time_to_climb(start, 0.5f, 0.0f, 120000));
        // the height estimate moves up or down
        EXPECT_EQ(0U, time_to_climb(start, 0.5f, 0.48f, 120000));
        EXPECT_EQ(0U, time_to_climb(start, 0.5f, -1.0f, 120000));
        // one step of the height estimate, in the first part of the check
        EXPECT_EQ(0U, time_to_climb(start, 0.5f, 0.0f, 120000, 0.7f));
    }
    EXPECT_EQ(0U, time_to_climb(0, 0.5f, nanf(""), 120000));
}

TEST(PayloadPlace, ALowDescentSpeedHasALongerCheck)
{
    // the demanded descent is 1 m. In the noise of 0.2 m the vehicle stays on
    // the ground
    EXPECT_NEAR(5000, int32_t(time_to_climb(0, 0.2f, 0.8f, 60000)), 10);
    EXPECT_NEAR(10000, int32_t(time_to_climb(0, 0.1f, 0.8f, 60000)), 10);
    EXPECT_EQ(0U, time_to_climb(0, 0.1f, 0.0f, 120000, 0.2f));
}

TEST(PayloadPlace, TheCheckStartsAgainAfterAnUpdraft)
{
    // an updraft holds the vehicle for 8 s, and then it goes down
    Place::DescentCheck check;
    check.start(1000, 50.0f);
    uint32_t climb_ms = 0;
    for (uint32_t dt = 0; dt <= 60000 && climb_ms == 0; dt += 10) {
        const float height_m = dt < 8000 ? 50.0f : 50.0f - 0.5f * float(dt - 8000) * 0.001f;
        if (check.in_the_air(1000 + dt, height_m, 0.5f)) {
            climb_ms = dt;
        }
    }
    // the parts end after 3 s, 6 s, 9 s and 12 s. The part from 9 s is the first in the descent
    EXPECT_EQ(12000U, climb_ms);
}

TEST(PayloadPlace, TheCheckIsShortAndSlow)
{
    // in the air the vehicle does not go down more than 1.5 m
    const float drop_m = Place::GROUND_CHECK_SPEED_MAX_MS * float(Place::GROUND_CHECK_MS) * 0.001f;
    EXPECT_LE(drop_m, 1.5f + 1.0e-6f);
    const float slow_drop_m = Place::GROUND_CHECK_DISTANCE_M;
    EXPECT_LE(slow_drop_m, 1.5f);
    // and the land detector (1 s, after the thrust is low) has the time
    const uint32_t check_ms = Place::GROUND_CHECK_MS;
    EXPECT_GE(check_ms, 2000U);
}

using FailedClimb = AP_Gripper_Place::FailedClimb;

TEST(PayloadPlaceFailedClimb, AClimbThatHangs)
{
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        // the end of the path is not the end of the climb: the vehicle is 2 m lower
        for (const bool path_ended : { false, true }) {
            FailedClimb climb;
            climb.start(6.0f, start);
            for (uint32_t dt = 0; dt < 60000; dt += 100) {
                // a small movement is no progress
                ASSERT_EQ(climb.update(path_ended, 6.0f + (dt % 300) * 0.001f, 8.0f, start + dt), FailedClimb::Step::CLIMB);
            }
            EXPECT_EQ(climb.update(path_ended, 6.4f, 8.0f, start + 60000), FailedClimb::Step::NO_PROGRESS);
        }
    }
}

TEST(PayloadPlaceFailedClimb, ProgressStartsTheTimeAgain)
{
    FailedClimb climb;
    climb.start(2.0f, 1000);
    EXPECT_EQ(climb.update(false, 2.5f, 20.0f, 50000), FailedClimb::Step::CLIMB);
    // down and up again is no progress
    EXPECT_EQ(climb.update(false, 1.5f, 20.0f, 80000), FailedClimb::Step::CLIMB);
    EXPECT_EQ(climb.update(false, 2.9f, 20.0f, 109999), FailedClimb::Step::CLIMB);
    EXPECT_EQ(climb.update(false, 2.9f, 20.0f, 110000), FailedClimb::Step::NO_PROGRESS);
}

TEST(PayloadPlaceFailedClimb, TheSlowestClimbIsNoFault)
{
    FailedClimb climb;
    climb.start(0.0f, 0);
    // 0.1 m/s to 40 m
    for (uint32_t now_ms = 0; now_ms < 395000; now_ms += 100) {
        ASSERT_EQ(climb.update(false, now_ms * 0.0001f, 40.0f, now_ms), FailedClimb::Step::CLIMB);
    }
    EXPECT_EQ(climb.update(true, 39.6f, 40.0f, 396000), FailedClimb::Step::ARRIVED);
}

TEST(PayloadPlaceFailedClimb, TheEndOfTheClimb)
{
    FailedClimb climb;
    climb.start(5.0f, 0);
    // the path is not at its end
    EXPECT_EQ(climb.update(false, 9.9f, 10.0f, 1000), FailedClimb::Step::CLIMB);
    EXPECT_EQ(climb.update(true, 9.4f, 10.0f, 1000), FailedClimb::Step::CLIMB);
    EXPECT_EQ(climb.update(true, 9.6f, 10.0f, 1000), FailedClimb::Step::ARRIVED);
    EXPECT_EQ(climb.update(true, 10.2f, 10.0f, 1000), FailedClimb::Step::ARRIVED);
}

TEST(PayloadPlaceFailedClimb, TheHoldIsNotAboveTheVehicle)
{
    for (float height_m = -5; height_m < 12; height_m += 0.25f) {
        const float arrived_m = FailedClimb::hold_height_m(FailedClimb::Step::ARRIVED, height_m, 10);
        EXPECT_NEAR(arrived_m, height_m < 10 ? height_m : 10, 1.0e-4f);
        const float stuck_m = FailedClimb::hold_height_m(FailedClimb::Step::NO_PROGRESS, height_m, 10);
        EXPECT_LE(stuck_m, 10);
        if (height_m < 10) {
            // lower, so that the pull ends, but not more than 0.3 m
            EXPECT_NEAR(stuck_m, height_m - 0.3f, 1.0e-4f);
        }
    }
}

using Delivery = AP_Gripper_Place::Delivery;

static const Delivery::Item ITEM { 2, 5000, 1000 };

// the item starts, and it finds an open gripper
static bool not_released(Delivery &delivery, const Delivery::Item &item)
{
    delivery.start(item, true);
    return delivery.not_released();
}

TEST(PayloadPlaceDelivery, AnOpenGripperAtTheStart)
{
    Delivery delivery;
    EXPECT_TRUE(not_released(delivery, ITEM));
    // the item sent no release, so a new start is the same
    EXPECT_TRUE(not_released(delivery, ITEM));
    // the pilot opens the gripper after the start
    delivery.start(ITEM, false);
    EXPECT_TRUE(delivery.not_released());
}

TEST(PayloadPlaceDelivery, NoItemHasTheNumber0)
{
    // an item with only zeros is not a delivery
    Delivery delivery;
    EXPECT_TRUE(not_released(delivery, Delivery::Item{ 0, 0, 0 }));
}

TEST(PayloadPlaceDelivery, TheItemThatStartsAgainAfterItsRelease)
{
    Delivery delivery;
    delivery.start(ITEM, false);
    delivery.release();
    // each new start
    EXPECT_FALSE(not_released(delivery, ITEM));
    EXPECT_FALSE(not_released(delivery, ITEM));
}

TEST(PayloadPlaceDelivery, ADifferentItem)
{
    Delivery delivery;
    delivery.start(ITEM, false);
    delivery.release();
    Delivery::Item item = ITEM;
    item.index = 4;
    EXPECT_TRUE(not_released(delivery, item));
    // the same number in the next flight
    item = ITEM;
    item.arm_ms = 5001;
    EXPECT_TRUE(not_released(delivery, item));
    // the same number in a mission that changed
    item = ITEM;
    item.mission_ms = 1001;
    EXPECT_TRUE(not_released(delivery, item));
    // positive control
    EXPECT_FALSE(not_released(delivery, ITEM));
}

TEST(PayloadPlaceDelivery, ACompleteItemOrAClosedGripperStartsANewDelivery)
{
    Delivery delivery;
    delivery.start(ITEM, false);
    delivery.release();
    delivery.complete();
    // a jump in the mission starts the item again
    EXPECT_TRUE(not_released(delivery, ITEM));

    delivery.release();
    EXPECT_FALSE(not_released(delivery, ITEM));
    delivery.start(ITEM, false);
    // the gripper opened after the new start
    EXPECT_TRUE(delivery.not_released());
}

AP_GTEST_MAIN()
