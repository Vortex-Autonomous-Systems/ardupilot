/*
  Tests for the wait before the return after a companion loss.

  Vortex (owner ruling of 2026-12-24): the vehicle holds for DDS_LOSS_WAIT, and
  then it returns. The class has explicit arguments, thus this file needs no
  vehicle.
 */
#include <AP_gtest.h>

#include <AP_ExternalControl/AP_ExternalControl_LossWait.h>

#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using LossWait = AP_ExternalControl_LossWait;
using Step = LossWait::Step;
using Battery = LossWait::Battery;

// the vehicle holds in flight, and nobody acts
static LossWait::Input flight()
{
    LossWait::Input in {};
    in.armed = true;
    in.same_mode = true;
    return in;
}

static LossWait::Input ground()
{
    LossWait::Input in = flight();
    in.landed = true;
    return in;
}

// a wait of 300 s that ran for 100 s in flight
class LossWaitRuns : public ::testing::Test
{
protected:
    static constexpr uint32_t START = 7000;
    static constexpr uint32_t NOW = START + 100000;
    LossWait wait;

    void SetUp() override
    {
        wait.start(START, false);
        ASSERT_EQ(wait.update(NOW, flight(), 300), Step::NOTHING);
    }
};

TEST(LossWaitTime, Limits)
{
    const struct {
        int16_t parameter;
        uint16_t wait_s;
    } rows[] = {
        { 0, 0 }, { 1, 10 }, { 9, 10 }, { 10, 10 }, { 11, 11 }, { 300, 300 }, { 900, 900 }, { 901, 900 },
        { 32767, 900 }, { -1, 900 }, { -32768, 900 },
    };
    for (const auto &row : rows) {
        EXPECT_EQ(LossWait::limit_wait_s(row.parameter), row.wait_s) << row.parameter;
    }
}

TEST(LossWaitTime, NoStartNoStep)
{
    LossWait wait;
    EXPECT_FALSE(wait.active());
    EXPECT_EQ(wait.update(1000000, flight(), 300), Step::NOTHING);
    EXPECT_EQ(wait.seconds_left(1000000, 300), 0);
}

TEST_F(LossWaitRuns, ReturnsAtTheEnd)
{
    EXPECT_EQ(wait.update(START + 299999, flight(), 300), Step::NOTHING);
    EXPECT_TRUE(wait.active());
    EXPECT_EQ(wait.update(START + 300000, flight(), 300), Step::RETURN);
    EXPECT_FALSE(wait.active());
    EXPECT_EQ(wait.update(START + 300050, flight(), 300), Step::NOTHING);
}

// a new loss does not start the time again
TEST_F(LossWaitRuns, SecondStartKeepsTheTime)
{
    wait.start(NOW, false);
    EXPECT_EQ(wait.seconds_left(NOW, 300), 200);
    EXPECT_EQ(wait.update(START + 300000, flight(), 300), Step::RETURN);
}

// the clock of the vehicle starts again at 0 after 49 days
TEST(LossWaitTime, ClockWrap)
{
    LossWait wait;
    const uint32_t start = UINT32_MAX - 50000U;
    wait.start(start, false);
    EXPECT_EQ(wait.update(start + 299999U, flight(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(start + 300000U, flight(), 300), Step::RETURN);
}

TEST_F(LossWaitRuns, EndsWithNoReturn)
{
    const struct {
        const char *what;
        void (*change)(LossWait::Input &in);
        Step step;
    } rows[] = {
        { "positive control", [](LossWait::Input &in) {}, Step::RETURN },
        { "disarm", [](LossWait::Input &in) { in.armed = false; }, Step::NOTHING },
        { "a different mode", [](LossWait::Input &in) { in.same_mode = false; }, Step::NOTHING },
        { "a person", [](LossWait::Input &in) { in.person = true; }, Step::ENDED },
        { "the companion flies", [](LossWait::Input &in) { in.in_control = true; in.accepted = true; }, Step::ENDED },
        { "the companion is back in its own hold", [](LossWait::Input &in) { in.back = true; }, Step::ENDED },
        // these two do not end it
        { "a heartbeat only", [](LossWait::Input &in) { in.in_control = true; }, Step::RETURN },
        { "no control", [](LossWait::Input &in) { in.accepted = true; }, Step::RETURN },
    };
    for (const auto &row : rows) {
        LossWait w = wait;
        LossWait::Input in = flight();
        row.change(in);
        const Step first = w.update(NOW + 50, in, 300);
        if (row.step == Step::RETURN) {
            EXPECT_EQ(first, Step::NOTHING) << row.what;
            EXPECT_EQ(w.update(START + 300000, in, 300), Step::RETURN) << row.what;
        } else {
            EXPECT_EQ(first, row.step) << row.what;
            EXPECT_FALSE(w.active()) << row.what;
        }
    }
}

// a person acts in the run in which the time ends, or with a low battery
TEST_F(LossWaitRuns, PersonIsFirst)
{
    LossWait::Input in = flight();
    in.person = true;
    in.battery = Battery::RETURN;
    EXPECT_EQ(wait.update(START + 300000, in, 300), Step::ENDED);
}

TEST_F(LossWaitRuns, StickNeedsHalfASecond)
{
    LossWait::Input in = flight();
    in.sticks = true;
    EXPECT_EQ(wait.update(NOW, in, 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 450, in, 300), Step::NOTHING);
    // a break starts the 500 ms again
    EXPECT_EQ(wait.update(NOW + 460, flight(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 500, in, 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 999, in, 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 1000, in, 300), Step::ENDED);
}

TEST_F(LossWaitRuns, LowBatteryDoesNotWait)
{
    LossWait::Input in = flight();
    LossWait critical = wait;
    in.battery = Battery::RETURN;
    EXPECT_EQ(wait.update(NOW + 50, in, 300), Step::BATTERY_RETURN);
    EXPECT_FALSE(wait.active());
    in.battery = Battery::LAND;
    EXPECT_EQ(critical.update(NOW + 50, in, 300), Step::BATTERY_LAND);
    EXPECT_FALSE(critical.active());
}

TEST_F(LossWaitRuns, LandingEndsTheWait)
{
    // an error of the detection that is shorter than 2 s does not
    EXPECT_EQ(wait.update(NOW, ground(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 1950, ground(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 1960, flight(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 2000, ground(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 3999, ground(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(NOW + 4000, ground(), 300), Step::ENDED);
}

// such an error at the end of the time only delays the return
TEST_F(LossWaitRuns, NoReturnWhileTheVehicleShowsTheGround)
{
    LossWait::Input in = ground();
    in.battery = Battery::RETURN;
    EXPECT_EQ(wait.update(START + 299000, in, 300), Step::NOTHING);
    EXPECT_EQ(wait.update(START + 300500, in, 300), Step::NOTHING);
    EXPECT_EQ(wait.update(START + 300550, flight(), 300), Step::RETURN);
}

// the loss came on the ground, or before the vehicle found that it flies
TEST(LossWaitGround, StartOnTheGround)
{
    LossWait wait;
    wait.start(1000, false);
    EXPECT_EQ(wait.update(1050, ground(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(11000, ground(), 300), Step::NOTHING);
    EXPECT_TRUE(wait.active());

    LossWait stays = wait;
    EXPECT_EQ(wait.update(12000, flight(), 300), Step::NOTHING);
    EXPECT_EQ(wait.update(301000, flight(), 300), Step::RETURN);

    // it stays on the ground: the wait ends in silence
    LossWait person = stays;
    EXPECT_EQ(stays.update(300999, ground(), 300), Step::NOTHING);
    EXPECT_TRUE(stays.active());
    EXPECT_EQ(stays.update(301000, ground(), 300), Step::NOTHING);
    EXPECT_FALSE(stays.active());
    LossWait::Input in = ground();
    in.person = true;
    EXPECT_EQ(person.update(12000, in, 300), Step::NOTHING);
    EXPECT_FALSE(person.active());
}

// the parameter changes in the wait: the new value counts from the start
TEST_F(LossWaitRuns, NewValueOfTheParameter)
{
    LossWait off = wait;
    EXPECT_EQ(off.update(NOW + 50, flight(), 0), Step::ENDED);
    EXPECT_FALSE(off.active());

    LossWait shorter = wait;
    EXPECT_EQ(shorter.update(START + 119999, flight(), 120), Step::NOTHING);
    EXPECT_EQ(shorter.update(START + 120000, flight(), 120), Step::RETURN);

    // the new time is over already
    LossWait over = wait;
    EXPECT_EQ(over.update(NOW + 50, flight(), 60), Step::RETURN);

    EXPECT_EQ(wait.update(START + 300000, flight(), 600), Step::NOTHING);
    EXPECT_EQ(wait.update(START + 600000, flight(), 600), Step::RETURN);
}

// the fence went off: the control comes back with the fence and with no command.
// After a loss of the companion this is not sufficient
TEST(LossWaitFence, ControlEndsTheWaitOfTheFence)
{
    LossWait::Input in = flight();
    in.in_control = true;

    LossWait wait;
    wait.start(1000, true);
    EXPECT_TRUE(wait.fence());
    wait.start(2000, true);
    EXPECT_TRUE(wait.fence());
    LossWait lost = wait;
    EXPECT_EQ(wait.update(3000, in, 300), Step::ENDED);

    lost.start(3000, false);
    EXPECT_FALSE(lost.fence());
    EXPECT_EQ(lost.update(3050, in, 300), Step::NOTHING);
    lost.start(4000, true);
    EXPECT_FALSE(lost.fence());
}

TEST(LossWaitText, Times)
{
    LossWait wait;
    EXPECT_EQ(wait.first_text(1000, 300), 0);
    wait.start(1000, false);
    EXPECT_EQ(wait.first_text(1000, 300), 300);
    uint32_t count = 0;
    const uint16_t expected[] = { 240, 180, 120, 60, 10 };
    for (uint32_t ms = 50; ms < 300000; ms += 50) {
        const uint16_t left_s = wait.reminder(1000 + ms, 300);
        if (left_s != 0) {
            ASSERT_LT(count, ARRAY_SIZE(expected));
            EXPECT_EQ(left_s, expected[count]);
            EXPECT_EQ(ms, (300U - expected[count]) * 1000U);
            count++;
        }
    }
    EXPECT_EQ(count, ARRAY_SIZE(expected));
    EXPECT_EQ(wait.reminder(301000, 300), 0);
}

// a longer time gives a text at once
TEST(LossWaitText, LongerTime)
{
    LossWait wait;
    wait.start(1000, false);
    EXPECT_EQ(wait.first_text(1000, 100), 100);
    EXPECT_EQ(wait.reminder(2000, 100), 0);
    EXPECT_EQ(wait.reminder(3000, 400), 398);
    EXPECT_EQ(wait.reminder(3050, 400), 0);
}

// the end of the state "companion lost" with no heartbeat
TEST(LossWait, EndOfTheLoss)
{
    const struct {
        const char *what;
        LossWait::LossState state;  // armed, in_mode, was_in_mode, new_entry, segment, new_segment, person
        bool ends;
    } rows[] = {
        { "GUIDED continues",                      { true, true, true, false, false, false, true }, false },
        { "disarmed",                              { false, true, true, false, false, false, false }, true },
        { "a selection of GUIDED",                 { true, true, true, true, false, false, false }, true },
        { "GUIDED was of a failsafe",              { true, true, false, false, false, false, false }, true },
        { "a selection of a different mode",       { true, false, true, true, false, false, true }, false },
        { "the segment continues",                 { true, true, true, false, true, false, true }, false },
        { "the mission reaches a segment",         { true, true, false, false, true, true, false }, false },
        { "the next segment directly",             { true, true, true, false, true, true, false }, false },
        { "a segment that a person ordered",       { true, true, false, false, true, true, true }, true },
        { "a selection of AUTO in the segment",    { true, true, false, true, true, true, false }, true },
    };
    for (const auto &row : rows) {
        EXPECT_EQ(LossWait::loss_ends(row.state), row.ends) << row.what;
    }
}

// the hold that the companion selected itself
TEST(LossWait, OwnHold)
{
    EXPECT_TRUE(LossWait::own_hold({ true, true, true, true }));
    EXPECT_FALSE(LossWait::own_hold({ false, true, true, true }));
    EXPECT_FALSE(LossWait::own_hold({ true, false, true, true }));
    EXPECT_FALSE(LossWait::own_hold({ true, true, false, true }));
    EXPECT_FALSE(LossWait::own_hold({ true, true, true, false }));

    EXPECT_TRUE(LossWait::guards_own_hold({ true, true, true, false, false }));
    EXPECT_FALSE(LossWait::guards_own_hold({ false, true, true, false, false }));
    EXPECT_FALSE(LossWait::guards_own_hold({ true, false, true, false, false }));
    EXPECT_FALSE(LossWait::guards_own_hold({ true, true, false, false, false }));
    EXPECT_FALSE(LossWait::guards_own_hold({ true, true, true, true, false }));
    EXPECT_FALSE(LossWait::guards_own_hold({ true, true, true, false, true }));
}

TEST(LossWait, FenceEndsFlight)
{
    EXPECT_TRUE(LossWait::fence_ends_flight({ true, true, false, false, true, false }));
    EXPECT_FALSE(LossWait::fence_ends_flight({ false, true, false, false, true, false }));
    EXPECT_FALSE(LossWait::fence_ends_flight({ true, false, false, false, true, false }));
    EXPECT_FALSE(LossWait::fence_ends_flight({ true, true, true, false, true, false }));
    EXPECT_FALSE(LossWait::fence_ends_flight({ true, true, false, true, true, false }));
    EXPECT_FALSE(LossWait::fence_ends_flight({ true, true, false, false, false, false }));
    EXPECT_FALSE(LossWait::fence_ends_flight({ true, true, false, false, true, true }));
}

AP_GTEST_MAIN()
