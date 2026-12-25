/*
  Tests for the throttle stick in a mode that no person selected.

  Vortex: the class has explicit arguments, thus this file needs no vehicle. Each
  case starts with a new object: a step before it must not hide an error.
 */
#include <AP_gtest.h>

#include <AP_ExternalControl/AP_ExternalControl_ClimbStick.h>

#include <AP_HAL/AP_HAL.h>

#include <string.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using ClimbStick = AP_ExternalControl_ClimbStick;

static constexpr float STICK_LOW = -2.5f;
static constexpr float STICK_MIDDLE = 0.0f;
static constexpr float STICK_HIGH = 1.5f;
// the climb rate of a QuadPlane with no valid RC input
static constexpr float NO_RC = -0.5f;
static constexpr uint32_t T0 = 100000;
static constexpr uint32_t TEXT_MS = ClimbStick::TEXT_AFTER_MS;

// an armed vehicle in flight with a valid RC input
static float rate(ClimbStick &stick, float stick_rate, uint32_t now_ms = T0)
{
    return stick.climb_rate(true, true, stick_rate, now_ms);
}

static float rate_with_no_rc(ClimbStick &stick)
{
    return stick.climb_rate(true, false, NO_RC, T0);
}

// a new object after an entry from a mode in which the stick has no effect
static ClimbStick entry(ModeReason reason, bool stick_flew = false)
{
    ClimbStick stick;
    stick.mode_entry(reason, true, stick_flew);
    return stick;
}

TEST(ClimbStick, WithNoEntryTheStickActs)
{
    ClimbStick stick;
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), STICK_LOW);
    EXPECT_FLOAT_EQ(rate(stick, STICK_HIGH), STICK_HIGH);
    EXPECT_FLOAT_EQ(rate_with_no_rc(stick), NO_RC);
    EXPECT_FALSE(stick.ignored());
}

TEST(ClimbStick, LowStickActsAfterTheMiddle)
{
    ClimbStick stick = entry(ModeReason::DDS_COMMAND);
    EXPECT_TRUE(stick.ignored());
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), 0.0f);
    // a stick that moves on the same side
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW * 0.1f), 0.0f);
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW, T0 + 600000), 0.0f);
    EXPECT_TRUE(stick.ignored());
    EXPECT_FLOAT_EQ(rate(stick, STICK_MIDDLE), 0.0f);
    EXPECT_FALSE(stick.ignored());
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), STICK_LOW);
    EXPECT_FLOAT_EQ(rate(stick, STICK_HIGH), STICK_HIGH);
}

TEST(ClimbStick, HighStickActsAfterTheMiddle)
{
    ClimbStick stick = entry(ModeReason::COMPANION_COMMAND);
    EXPECT_FLOAT_EQ(rate(stick, STICK_HIGH), 0.0f);
    EXPECT_FLOAT_EQ(rate(stick, STICK_HIGH * 0.1f), 0.0f);
    EXPECT_FLOAT_EQ(rate(stick, STICK_MIDDLE), 0.0f);
    EXPECT_FLOAT_EQ(rate(stick, STICK_HIGH), STICK_HIGH);
}

TEST(ClimbStick, StickInTheMiddleAtTheEntry)
{
    ClimbStick stick = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(stick, STICK_MIDDLE), 0.0f);
    EXPECT_FALSE(stick.ignored());
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), STICK_LOW);
}

// a fast movement: no sample is in the middle zone
TEST(ClimbStick, StickGoesThroughTheMiddle)
{
    ClimbStick up = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(up, STICK_LOW), 0.0f);
    EXPECT_FLOAT_EQ(rate(up, STICK_HIGH), STICK_HIGH);

    ClimbStick down = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(down, STICK_HIGH), 0.0f);
    EXPECT_FLOAT_EQ(rate(down, STICK_LOW), STICK_LOW);
}

TEST(ClimbStick, NoRcInput)
{
    ClimbStick stick = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate_with_no_rc(stick), 0.0f);
    EXPECT_TRUE(stick.ignored());

    // also after the stick had its effect
    ClimbStick centred = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(centred, STICK_MIDDLE), 0.0f);
    EXPECT_FLOAT_EQ(rate(centred, STICK_LOW), STICK_LOW);
    EXPECT_FLOAT_EQ(rate_with_no_rc(centred), 0.0f);
    // the RC input is back: the stick was in the middle one time
    EXPECT_FLOAT_EQ(rate(centred, STICK_LOW), STICK_LOW);
}

// the position of the stick before a loss of the RC input says nothing about its way
TEST(ClimbStick, StickMovesWithNoRcInput)
{
    ClimbStick stick = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), 0.0f);
    EXPECT_FLOAT_EQ(rate_with_no_rc(stick), 0.0f);
    EXPECT_FLOAT_EQ(rate(stick, STICK_HIGH), 0.0f);
    EXPECT_FLOAT_EQ(rate(stick, STICK_MIDDLE), 0.0f);
    EXPECT_FLOAT_EQ(rate(stick, STICK_HIGH), STICK_HIGH);
}

static const ModeReason PERSON[] {
    ModeReason::RC_COMMAND,
    ModeReason::AUX_FUNCTION,
    ModeReason::TOY_MODE,
    ModeReason::THROTTLE_LAND_ESCAPE,
    ModeReason::GCS_COMMAND,
    ModeReason::FRSKY_COMMAND,
};

TEST(ClimbStick, PersonGetsTheStickAtOnce)
{
    for (const ModeReason reason : PERSON) {
        // a different mode
        ClimbStick other = entry(ModeReason::DDS_COMMAND);
        EXPECT_FLOAT_EQ(rate(other, STICK_LOW), 0.0f);
        other.mode_entry(reason, true, true);
        EXPECT_FALSE(other.ignored()) << unsigned(reason);
        EXPECT_FLOAT_EQ(rate(other, STICK_LOW), STICK_LOW) << unsigned(reason);
        EXPECT_FLOAT_EQ(rate_with_no_rc(other), NO_RC) << unsigned(reason);

        // the same mode
        ClimbStick same = entry(ModeReason::DDS_COMMAND);
        EXPECT_FLOAT_EQ(rate(same, STICK_LOW), 0.0f);
        same.same_mode(reason);
        EXPECT_FALSE(same.ignored()) << unsigned(reason);
        EXPECT_FLOAT_EQ(rate(same, STICK_LOW), STICK_LOW) << unsigned(reason);
        EXPECT_FLOAT_EQ(rate_with_no_rc(same), NO_RC) << unsigned(reason);
    }
}

TEST(ClimbStick, SameModeOfNoPerson)
{
    for (const ModeReason reason : {ModeReason::DDS_COMMAND, ModeReason::COMPANION_COMMAND, ModeReason::AVOIDANCE,
                                    ModeReason::SCRIPTING, ModeReason::EKF_FAILSAFE}) {
        ClimbStick ignored = entry(ModeReason::DDS_COMMAND);
        ignored.same_mode(reason);
        EXPECT_FLOAT_EQ(rate(ignored, STICK_LOW), 0.0f) << unsigned(reason);

        // it is no new entry
        ClimbStick centred = entry(ModeReason::DDS_COMMAND);
        EXPECT_FLOAT_EQ(rate(centred, STICK_MIDDLE), 0.0f);
        centred.same_mode(reason);
        EXPECT_FLOAT_EQ(rate(centred, STICK_LOW), STICK_LOW) << unsigned(reason);

        // the mode of a person
        ClimbStick person = entry(ModeReason::RC_COMMAND);
        person.same_mode(reason);
        EXPECT_FLOAT_EQ(rate(person, STICK_LOW), STICK_LOW) << unsigned(reason);
    }
}

static const ModeReason AUTOPILOT[] {
    ModeReason::AVOIDANCE,
    ModeReason::AVOIDANCE_RECOVERY,
    ModeReason::SCRIPTING,
    ModeReason::BRAKE_TIMEOUT,
    ModeReason::THROW_COMPLETE,
    ModeReason::FENCE_RETURN_PREVIOUS_MODE,
    ModeReason::RADIO_FAILSAFE_RECOVERY,
    ModeReason::EKF_FAILSAFE,
};

TEST(ClimbStick, EntryOfTheAutopilot)
{
    for (const ModeReason reason : AUTOPILOT) {
        ClimbStick stick = entry(reason);
        EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), 0.0f) << unsigned(reason);
        EXPECT_FLOAT_EQ(rate(stick, STICK_MIDDLE), 0.0f) << unsigned(reason);
        EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), STICK_LOW) << unsigned(reason);
    }
}

// the pilot flies with the stick, and the autopilot changes the mode
TEST(ClimbStick, EntryOfTheAutopilotWhileTheStickFlies)
{
    for (const ModeReason reason : AUTOPILOT) {
        ClimbStick pilot = entry(ModeReason::RC_COMMAND);
        pilot.mode_entry(reason, true, true);
        EXPECT_FLOAT_EQ(rate(pilot, STICK_LOW), STICK_LOW) << unsigned(reason);

        // a stick that has no effect does not get it by this
        ClimbStick ignored = entry(ModeReason::DDS_COMMAND);
        EXPECT_FLOAT_EQ(rate(ignored, STICK_LOW), 0.0f);
        ignored.mode_entry(reason, true, true);
        EXPECT_FLOAT_EQ(rate(ignored, STICK_LOW), 0.0f) << unsigned(reason);

        ClimbStick centred = entry(ModeReason::DDS_COMMAND);
        EXPECT_FLOAT_EQ(rate(centred, STICK_MIDDLE), 0.0f);
        centred.mode_entry(reason, true, true);
        EXPECT_FLOAT_EQ(rate(centred, STICK_LOW), STICK_LOW) << unsigned(reason);
    }
}

TEST(ClimbStick, EachEntryOfTheCompanionIsNew)
{
    for (const bool stick_flew : {false, true}) {
        ClimbStick stick = entry(ModeReason::DDS_COMMAND);
        EXPECT_FLOAT_EQ(rate(stick, STICK_MIDDLE), 0.0f);
        EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), STICK_LOW);
        stick.mode_entry(ModeReason::COMPANION_COMMAND, true, stick_flew);
        EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), 0.0f);
    }
}

// the sample before the entry is no part of the way of the stick
TEST(ClimbStick, StickMovesBetweenTwoEntries)
{
    ClimbStick stick = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), 0.0f);
    stick.mode_entry(ModeReason::DDS_COMMAND, true, false);
    EXPECT_FLOAT_EQ(rate(stick, STICK_HIGH), 0.0f);
}

TEST(ClimbStick, EkfFailsafeWithNoRcInput)
{
    ClimbStick stick = entry(ModeReason::EKF_FAILSAFE);
    EXPECT_FLOAT_EQ(rate_with_no_rc(stick), NO_RC);

    // also from the mode of the companion
    ClimbStick companion = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate_with_no_rc(companion), 0.0f);
    companion.mode_entry(ModeReason::EKF_FAILSAFE, true, true);
    EXPECT_FLOAT_EQ(rate_with_no_rc(companion), NO_RC);

    // the next entry of the companion holds again
    companion.mode_entry(ModeReason::DDS_COMMAND, true, true);
    EXPECT_FLOAT_EQ(rate_with_no_rc(companion), 0.0f);
}

TEST(ClimbStick, DisarmedVehicle)
{
    // an entry on the ground: the arm has its own check of the stick
    ClimbStick ground;
    ground.mode_entry(ModeReason::DDS_COMMAND, false, false);
    EXPECT_FALSE(ground.ignored());
    EXPECT_FLOAT_EQ(rate(ground, STICK_HIGH), STICK_HIGH);

    // the disarm ends the state, also with no RC input
    ClimbStick stick = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(stick.climb_rate(false, true, STICK_HIGH, T0), STICK_HIGH);
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW), STICK_LOW);
    ClimbStick no_rc = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(no_rc.climb_rate(false, false, NO_RC, T0), NO_RC);
}

TEST(ClimbStick, TextForThePilot)
{
    EXPECT_LE(strlen(ClimbStick::text()), 50U);

    ClimbStick stick = entry(ModeReason::DDS_COMMAND);
    // no sample of the stick
    EXPECT_FALSE(stick.text_due(T0 + 10 * TEXT_MS));
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW, T0), 0.0f);
    EXPECT_FALSE(stick.text_due(T0));
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW, T0 + TEXT_MS - 1), 0.0f);
    EXPECT_FALSE(stick.text_due(T0 + TEXT_MS - 1));
    EXPECT_TRUE(stick.text_due(T0 + TEXT_MS));
    // one time for each entry
    EXPECT_FALSE(stick.text_due(T0 + TEXT_MS + 1));
    EXPECT_FALSE(stick.text_due(T0 + 10 * TEXT_MS));
    stick.mode_entry(ModeReason::DDS_COMMAND, true, false);
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW, T0 + 20 * TEXT_MS), 0.0f);
    EXPECT_FALSE(stick.text_due(T0 + 20 * TEXT_MS));
    EXPECT_TRUE(stick.text_due(T0 + 21 * TEXT_MS));
}

TEST(ClimbStick, NoTextWhenTheStickActs)
{
    ClimbStick centred = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(centred, STICK_LOW, T0), 0.0f);
    EXPECT_FLOAT_EQ(rate(centred, STICK_MIDDLE, T0 + 1), 0.0f);
    EXPECT_FALSE(centred.text_due(T0 + 10 * TEXT_MS));

    ClimbStick person = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(person, STICK_LOW, T0), 0.0f);
    person.same_mode(ModeReason::GCS_COMMAND);
    EXPECT_FALSE(person.text_due(T0 + 10 * TEXT_MS));
}

// with no RC input the pilot has no stick. The time starts again when the input is back
TEST(ClimbStick, NoTextWithNoRcInput)
{
    ClimbStick stick = entry(ModeReason::DDS_COMMAND);
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW, T0), 0.0f);
    EXPECT_FLOAT_EQ(stick.climb_rate(true, false, NO_RC, T0 + 1), 0.0f);
    EXPECT_FALSE(stick.text_due(T0 + 2 * TEXT_MS));
    EXPECT_FLOAT_EQ(rate(stick, STICK_LOW, T0 + 2 * TEXT_MS), 0.0f);
    EXPECT_FALSE(stick.text_due(T0 + 2 * TEXT_MS));
    EXPECT_TRUE(stick.text_due(T0 + 3 * TEXT_MS));
}

AP_GTEST_MAIN()
