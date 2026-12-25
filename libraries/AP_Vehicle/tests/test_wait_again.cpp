/*
  Vortex: the time after a lost position. No person acts and no position comes:
  the vehicle lands. The position is good again: the vehicle waits, and then it
  returns.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/AP_Vehicle_WaitAgain.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_Vehicle_WaitAgain Again;
typedef Again::Wait Wait;
typedef Again::Step Step;

class WaitAgain : public ::testing::Test
{
protected:
    void SetUp() override
    {
        in = {};
        in.flies = true;
        in.in_hold = true;
        in.wait_on = true;
        in.sticks_valid = true;
        for (uint8_t i = 0; i < 3; i++) {
            in.sticks[i] = { 1500, 1500, 20 };
        }
        // the throttle stick is low since the start of an automatic flight, and nobody touches it
        in.sticks[3] = { 0, 500, 100 };
        now = first_ms;
        w.start(Wait::FENCE, false);
    }
    // calls at 10 Hz. Returns the last step, and stops at a step
    Step run(uint32_t ms)
    {
        Step step = Step::NOTHING;
        for (uint32_t t = 0; t < ms && step == Step::NOTHING; t += 100) {
            now += 100;
            step = w.update(now, in);
        }
        return step;
    }
    Again::Input in;
    Again w;
    uint32_t now;
    uint32_t first_ms = 100000;
};

TEST_F(WaitAgain, TheWaitThatStopped)
{
    for (const Wait wait : { Wait::FENCE, Wait::COMPANION }) {
        w.start(wait, false);
        EXPECT_EQ(wait, w.wait());
        // no end while the position is lost
        in.position_good = false;
        EXPECT_EQ(Step::NOTHING, run(3600000));
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(5000));
        EXPECT_EQ(Step::START, run(100));
        EXPECT_EQ(wait, w.wait());
        w.stop();
        EXPECT_EQ(Wait::NONE, w.wait());
        EXPECT_EQ(Step::NOTHING, run(60000));
    }
    // no wait stopped
    w.start(Wait::NONE, false);
    EXPECT_EQ(Step::NOTHING, run(60000));
}

// a GPS that comes and goes: the position must be good for 5 s with no break
TEST_F(WaitAgain, ThePositionComesAndGoes)
{
    // the time of the autopilot starts again in the second run
    for (const uint32_t start_ms : { uint32_t(100000), uint32_t(UINT32_MAX - 12000U) }) {
        first_ms = start_ms;
        SetUp();
        for (uint8_t i = 0; i < 2; i++) {
            in.position_good = true;
            EXPECT_EQ(Step::NOTHING, run(4900));
            in.position_good = false;
            EXPECT_EQ(Step::NOTHING, run(100));
        }
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(5000));
        EXPECT_EQ(Step::START, run(100));
    }
}

// The position was lost on the return after the wait: the return comes again with no new wait. Each act of a person stops it
TEST_F(WaitAgain, TheReturn)
{
    for (const Wait wait : { Wait::FENCE, Wait::COMPANION }) {
        SetUp();
        w.start(wait, true);
        EXPECT_EQ(Step::NOTHING, run(100000));
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(4900));
        in.position_good = false;
        EXPECT_EQ(Step::NOTHING, run(100));
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(5000));
        EXPECT_EQ(wait, w.wait());
        EXPECT_EQ(Step::RETURN, run(100));

        w.start(wait, true);
        in.sticks[0].value += 100;
        EXPECT_EQ(Step::RETURN, run(60000));
        w.start(wait, true);
        EXPECT_EQ(Step::NOTHING, run(1000));
        in.sticks[0].value += 100;
        EXPECT_EQ(Step::ENDED, run(60000));

        w.start(wait, true);
        in.in_hold = false;
        in.selected = true;
        EXPECT_EQ(Step::ENDED, run(100));
        in.in_hold = true;
        in.selected = false;
        // the next loss is in a wait
        w.start(wait, false);
        EXPECT_EQ(Step::START, run(60000));
    }
}

// the vehicle cannot hold: it tries again after 5 s, and not in each call
TEST_F(WaitAgain, TheHoldIsNotPossible)
{
    in.position_good = true;
    for (uint8_t i = 0; i < 5; i++) {
        EXPECT_EQ(Step::NOTHING, run(5000));
        EXPECT_EQ(Step::START, run(100));
    }
}

TEST_F(WaitAgain, AModeEndsIt)
{
    for (const bool selected : { false, true }) {
        for (const bool position_good : { false, true }) {
            SetUp();
            in.position_good = position_good;
            EXPECT_EQ(Step::NOTHING, run(3000));
            // also ALT_HOLD again: the reason is then the one of the person
            in.in_hold = false;
            in.selected = selected;
            EXPECT_EQ(selected ? Step::ENDED : Step::NOTHING, run(100));
            EXPECT_EQ(Wait::NONE, w.wait());
            in.in_hold = true;
            in.selected = false;
            in.position_good = true;
            EXPECT_EQ(Step::NOTHING, run(60000));
        }
    }
}

TEST_F(WaitAgain, AStickEndsIt)
{
    for (uint8_t i = 0; i < Again::NUM_STICKS; i++) {
        for (const bool position_good : { false, true }) {
            for (const int16_t move : { -400, 400 }) {
                SCOPED_TRACE(testing::Message() << unsigned(i) << " " << move);
                SetUp();
                in.sticks[3].value = 500;
                in.position_good = position_good;
                EXPECT_EQ(Step::NOTHING, run(1000));
                in.sticks[i].value += move;
                EXPECT_EQ(Step::NOTHING, run(500));
                EXPECT_EQ(Step::ENDED, run(100));
                EXPECT_EQ(Wait::NONE, w.wait());
            }
        }
    }
    // Pulses of 0.4 s are no pilot. A low throttle that has a pulse to the middle is again at its place
    SetUp();
    EXPECT_EQ(Step::NOTHING, run(100));
    for (uint8_t i = 0; i < 4; i++) {
        in.sticks[i].value += 500;
        EXPECT_EQ(Step::NOTHING, run(400));
        in.sticks[i].value -= 500;
        EXPECT_EQ(Step::NOTHING, run(1000));
    }
    EXPECT_EQ(Wait::FENCE, w.wait());
}

// Nobody touches the sticks. They can be at each place, and the return comes
TEST_F(WaitAgain, AStickThatNobodyMoves)
{
    for (uint8_t i = 0; i < Again::NUM_STICKS; i++) {
        const int16_t low = i == 3 ? 0 : 1000;
        for (int16_t place = 0; place <= 1000; place += 50) {
            SCOPED_TRACE(testing::Message() << unsigned(i) << " " << place);
            SetUp();
            in.sticks[i].value = low + place;
            // the position is lost for some time
            for (uint8_t k = 0; k < 20; k++) {
                // the noise of the receiver
                in.sticks[i].value = low + place + (k % 2 == 0 ? 5 : -5);
                EXPECT_EQ(Step::NOTHING, run(600));
            }
            in.position_good = true;
            EXPECT_EQ(Step::START, run(5100));
        }
    }
}

// The limits: the dead zone since the entry, and the edge of the middle
TEST_F(WaitAgain, TheMovementOfAStick)
{
    struct Row {
        int16_t entry;
        int16_t value;
        int16_t dead_zone;
        bool act;
    };
    static const Row rows[] = {
        // a low stick
        { 0, 100, 100, false },
        { 0, 101, 100, true },
        // to the middle: the pilot takes the climb rate
        { 0, 500, 100, true },
        // it goes back into the middle zone by a small movement
        { 350, 420, 100, false },
        // in the middle at the entry
        { 500, 600, 100, false },
        { 500, 601, 100, true },
        { 590, 601, 100, true },
        // only noise at the edge of the zone
        { 595, 605, 100, false },
        { 595, 606, 100, true },
        { 405, 394, 100, true },
        // a dead zone of 0: the noise is no act
        { 500, 510, 0, false },
        { 500, 511, 0, true },
        { 0, 10, 0, false },
        { 0, 11, 0, true },
        { 1000, 989, 0, true },
    };
    for (const Row &row : rows) {
        SCOPED_TRACE(testing::Message() << row.entry << " " << row.value << " " << row.dead_zone);
        SetUp();
        in.sticks[3] = { row.entry, 500, row.dead_zone };
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(1000));
        in.sticks[3].value = row.value;
        EXPECT_EQ(row.act ? Step::ENDED : Step::START, run(60000));
    }
    // each start has its own place of the stick
    SetUp();
    EXPECT_EQ(Step::NOTHING, run(1000));
    in.sticks[3].value = 1000;
    w.start(Wait::FENCE, false);
    EXPECT_EQ(Step::NOTHING, run(60000));
}

// With a lost RC link the values of the sticks are not the ones of the pilot
TEST_F(WaitAgain, NoRCLink)
{
    in.sticks_valid = false;
    in.sticks[0].value = 900;
    in.sticks[3].value = -100;
    EXPECT_EQ(Step::NOTHING, run(10000));
    // the first valid value is the place of the stick
    in.sticks_valid = true;
    in.sticks[0].value = 1500;
    in.sticks[3].value = 500;
    EXPECT_EQ(Step::NOTHING, run(10000));
    in.sticks[0].value = 1700;
    EXPECT_EQ(Step::NOTHING, run(300));
    in.sticks_valid = false;
    EXPECT_EQ(Step::NOTHING, run(1000));
    in.sticks_valid = true;
    EXPECT_EQ(Step::NOTHING, run(500));
    EXPECT_EQ(Step::ENDED, run(100));
}

TEST_F(WaitAgain, TheParameterOrTheGround)
{
    // the wait is off now: the rule of a flight applies, and a return does not start again with no wait
    for (const bool returning : { false, true }) {
        w.start(Wait::FENCE, returning);
        in.place_s = 300;
        in.wait_on = false;
        EXPECT_EQ(Step::NOTHING, run(100));
        EXPECT_EQ(Wait::FLIGHT, w.wait());
        in.wait_on = true;
        in.position_good = true;
        EXPECT_EQ(Step::START, run(60000));
        in.position_good = false;
    }
    SetUp();
    in.flies = false;
    EXPECT_EQ(Step::NOTHING, run(100));
    in.flies = true;
    in.position_good = true;
    EXPECT_EQ(Step::NOTHING, run(60000));
    EXPECT_EQ(Wait::NONE, w.wait());
}

// The parameter FS_EKF_HOLD_S
TEST(WaitAgainLimits, HeightTime)
{
    EXPECT_EQ(60, Again::limit_height_s(-1));
    EXPECT_EQ(60, Again::limit_height_s(INT16_MIN));
    EXPECT_EQ(0, Again::limit_height_s(0));
    EXPECT_EQ(10, Again::limit_height_s(1));
    EXPECT_EQ(10, Again::limit_height_s(9));
    EXPECT_EQ(10, Again::limit_height_s(10));
    EXPECT_EQ(11, Again::limit_height_s(11));
    EXPECT_EQ(60, Again::limit_height_s(Again::HEIGHT_S_DEFAULT));
    EXPECT_EQ(600, Again::limit_height_s(600));
    EXPECT_EQ(600, Again::limit_height_s(601));
    EXPECT_EQ(600, Again::limit_height_s(INT16_MAX));
}

// A flight with no wait before it, and the default times
class NoPosition : public WaitAgain
{
protected:
    void SetUp() override
    {
        WaitAgain::SetUp();
        in.height_s = 60;
        in.place_s = 300;
        in.battery_good = true;
        w.start(Wait::FLIGHT, false);
    }
    // the texts and the landing: one text at the start, and one each 10 s
    void expect_landing(uint16_t full_s)
    {
        EXPECT_EQ(Step::WARN, run(100));
        EXPECT_EQ(full_s, w.height_left_s(now, full_s));
        for (uint16_t left_s = full_s - 10; left_s > 0; left_s -= 10) {
            EXPECT_EQ(Step::NOTHING, run(9900));
            EXPECT_EQ(Step::WARN, run(100));
            EXPECT_EQ(left_s, w.height_left_s(now, full_s));
        }
        EXPECT_EQ(Step::NOTHING, run(9900));
        EXPECT_EQ(Step::LAND, run(100));
        EXPECT_EQ(0, w.height_left_s(now, full_s));
    }
    // the position is good again: BRAKE, and the wait
    void hold_place()
    {
        in.position_good = true;
        Step step = run(10000);
        while (step == Step::WARN) {
            step = run(10000);
        }
        ASSERT_EQ(Step::START, step);
        w.holds_place(now);
        EXPECT_EQ(Again::Part::PLACE, w.part());
    }
};

TEST_F(NoPosition, TheVehicleLands)
{
    // the time of the autopilot starts again in the second run
    for (const uint32_t start_ms : { uint32_t(100000), uint32_t(UINT32_MAX - 30000U) }) {
        for (const Wait wait : { Wait::FENCE, Wait::COMPANION, Wait::FLIGHT }) {
            for (const bool returning : { false, true }) {
                for (const uint16_t full_s : { 10, 60, 600 }) {
                    first_ms = start_ms;
                    SetUp();
                    in.height_s = full_s;
                    w.start(wait, returning);
                    expect_landing(full_s);
                    // it tries again if LAND is not possible
                    EXPECT_EQ(Step::LAND, run(100));
                    w.lands();
                    EXPECT_EQ(Again::Part::LANDS, w.part());
                    EXPECT_EQ(Step::NOTHING, run(100000));
                }
            }
        }
    }
}

// The landing continues when the position is good again, and it then holds its place. No stick ends it
TEST_F(NoPosition, TheLandingContinues)
{
    expect_landing(60);
    w.lands();
    in.sticks[0].value += 300;
    for (uint8_t i = 0; i < 2; i++) {
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(4900));
        in.position_good = false;
        EXPECT_EQ(Step::NOTHING, run(100));
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(5000));
        EXPECT_EQ(Step::LAND_AT_PLACE, run(100));
        // the position can be lost again
        in.position_good = false;
        EXPECT_EQ(Step::NOTHING, run(10000));
        EXPECT_EQ(Again::Part::LANDS, w.part());
    }
    // a different mode ends it, with no text of a wait
    in.in_hold = false;
    in.selected = true;
    EXPECT_EQ(Step::NOTHING, run(100));
    EXPECT_EQ(Wait::NONE, w.wait());
    // the vehicle is on the ground
    SetUp();
    expect_landing(60);
    w.lands();
    in.flies = false;
    EXPECT_EQ(Step::NOTHING, run(100));
    EXPECT_EQ(Wait::NONE, w.wait());
}

// The position is lost in the last part of a landing: LAND at once, also with the time 0, and no hold and no return
TEST_F(NoPosition, TheLastPartOfALanding)
{
    for (const uint16_t height_s : { 0, 60 }) {
        SetUp();
        in.height_s = height_s;
        w.stop();
        EXPECT_FALSE(w.continues_landing(false));
        EXPECT_EQ(Wait::NONE, w.wait());
        EXPECT_TRUE(w.continues_landing(true));
        EXPECT_EQ(Wait::FLIGHT, w.wait());
        EXPECT_EQ(Again::Part::LANDS, w.part());
        // no text of a time, and a stick only moves the vehicle
        in.sticks[0].value += 300;
        EXPECT_EQ(Step::NOTHING, run(100000));
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(5000));
        EXPECT_EQ(Step::LAND_AT_PLACE, run(100));
        EXPECT_EQ(Again::Part::LANDS, w.part());
        // a mode of a person
        in.in_hold = false;
        in.selected = true;
        EXPECT_EQ(Step::NOTHING, run(100));
        EXPECT_EQ(Wait::NONE, w.wait());
    }
    // it replaces the state of an older loss
    SetUp();
    w.start(Wait::FENCE, true);
    EXPECT_TRUE(w.continues_landing(true));
    EXPECT_EQ(Wait::FLIGHT, w.wait());
}

// The time starts with the loss. Only a position that is good for 5 s gives the full time again
TEST_F(NoPosition, AShortPosition)
{
    EXPECT_EQ(Step::WARN, run(100));
    for (uint8_t i = 0; i < 5; i++) {
        EXPECT_EQ(Step::NOTHING, run(5000));
        in.position_good = true;
        EXPECT_EQ(Step::NOTHING, run(4900));
        in.position_good = false;
        EXPECT_EQ(Step::WARN, run(100));
    }
    EXPECT_EQ(10, w.height_left_s(now, 60));
    EXPECT_EQ(Step::NOTHING, run(9000));
    // no landing while the position is good
    in.position_good = true;
    EXPECT_EQ(Step::NOTHING, run(4900));
    in.position_good = false;
    EXPECT_EQ(Step::LAND, run(100));

    // BRAKE is not possible after the 5 s: the next loss has the full time
    SetUp();
    EXPECT_EQ(Step::WARN, run(100));
    EXPECT_EQ(Step::NOTHING, run(5000));
    in.position_good = true;
    EXPECT_EQ(Step::NOTHING, run(5000));
    EXPECT_EQ(Step::START, run(100));
    in.position_good = false;
    expect_landing(60);
    // each loss has the full time
    w.start(Wait::FLIGHT, false);
    expect_landing(60);
}

TEST_F(NoPosition, TheLandingIsOff)
{
    in.height_s = 0;
    EXPECT_EQ(Step::NOTHING, run(3600000));
    // a person sets it to on: the full time
    in.height_s = 60;
    expect_landing(60);
    SetUp();
    EXPECT_EQ(Step::WARN, run(100));
    in.height_s = 0;
    EXPECT_EQ(Step::NOTHING, run(3600000));
    in.height_s = 60;
    expect_landing(60);
    // the return comes also with no landing
    SetUp();
    in.height_s = 0;
    hold_place();
}

TEST_F(NoPosition, ThePersonAndTheLanding)
{
    // a stick at 30 s
    EXPECT_EQ(Step::WARN, run(100));
    for (uint8_t i = 0; i < 3; i++) {
        EXPECT_EQ(Step::WARN, run(10000));
    }
    in.sticks[1].value -= 100;
    EXPECT_EQ(Step::NOTHING, run(500));
    EXPECT_EQ(Step::ENDED, run(100));
    EXPECT_EQ(Step::NOTHING, run(600000));
    // a mode of a person, and the mode of a failsafe
    for (const bool selected : { false, true }) {
        SetUp();
        EXPECT_EQ(Step::WARN, run(100));
        in.in_hold = false;
        in.selected = selected;
        EXPECT_EQ(selected ? Step::ENDED : Step::NOTHING, run(100));
        in.in_hold = true;
        in.selected = false;
        EXPECT_EQ(Step::NOTHING, run(600000));
    }
    // a vehicle with no receiver
    SetUp();
    in.sticks_valid = false;
    in.sticks[0].value = 900;
    expect_landing(60);
}

// BRAKE: the full wait, a text at 60 s and at 10 s, and the return
TEST_F(NoPosition, TheWaitOfAFlight)
{
    struct Row {
        uint16_t wait_s;
        bool at_60;
        bool at_10;
    };
    static const Row rows[] = {
        { 10, false, false },
        { 11, false, true },
        { 60, false, true },
        { 61, true, true },
        { 300, true, true },
        { 900, true, true },
    };
    for (const uint32_t start_ms : { uint32_t(100000), uint32_t(UINT32_MAX - 8000U) }) {
        for (const Row &row : rows) {
            SCOPED_TRACE(row.wait_s);
            first_ms = start_ms;
            SetUp();
            in.place_s = row.wait_s;
            hold_place();
            const uint32_t start = now;
            if (row.at_60) {
                EXPECT_EQ(Step::REMIND, run(1000000));
                EXPECT_EQ(60, w.place_left_s(now, row.wait_s));
            }
            if (row.at_10) {
                EXPECT_EQ(Step::REMIND, run(1000000));
                EXPECT_EQ(10, w.place_left_s(now, row.wait_s));
            }
            EXPECT_EQ(Step::RETURN, run(1000000));
            EXPECT_EQ(row.wait_s * 1000U, now - start);
            EXPECT_EQ(Wait::FLIGHT, w.wait());
        }
    }
}

TEST_F(NoPosition, TheEndOfTheWaitOfAFlight)
{
    // each stick, also if it was out of its middle before
    for (uint8_t i = 0; i < Again::NUM_STICKS; i++) {
        SetUp();
        hold_place();
        EXPECT_EQ(Step::NOTHING, run(10000));
        in.sticks[i].value += 300;
        EXPECT_EQ(Step::NOTHING, run(500));
        EXPECT_EQ(Step::ENDED, run(100));
        EXPECT_EQ(Step::NOTHING, run(600000));
    }
    // a movement that ends with the entry of BRAKE is an act before it
    SetUp();
    in.position_good = true;
    EXPECT_EQ(Step::NOTHING, run(5000));
    in.sticks[0].value += 300;
    EXPECT_EQ(Step::START, run(100));
    w.holds_place(now);
    EXPECT_EQ(Step::REMIND, run(300000));

    // a mode of a person, and the mode of a failsafe
    for (const bool selected : { false, true }) {
        SetUp();
        hold_place();
        in.in_hold = false;
        in.selected = selected;
        EXPECT_EQ(selected ? Step::ENDED : Step::NOTHING, run(100));
        EXPECT_EQ(Wait::NONE, w.wait());
    }
    // a low battery: the return at once
    SetUp();
    hold_place();
    EXPECT_EQ(Step::NOTHING, run(1000));
    in.battery_good = false;
    EXPECT_EQ(Step::RETURN, run(100));
    // the parameter gets the value 0: no return
    SetUp();
    hold_place();
    in.place_s = 0;
    in.battery_good = false;
    EXPECT_EQ(Step::ENDED, run(100));
    EXPECT_EQ(Wait::NONE, w.wait());
    // the position is lost again, and comes back: a new full wait
    SetUp();
    hold_place();
    EXPECT_EQ(Step::REMIND, run(250000));
    w.start(Wait::FLIGHT, false);
    in.position_good = false;
    EXPECT_EQ(Step::WARN, run(100));
    hold_place();
    EXPECT_EQ(Step::NOTHING, run(239000));
    EXPECT_EQ(Step::REMIND, run(1100));
}

// The return of a flight starts again with no new wait. With the time 0 there is no return
TEST_F(NoPosition, TheReturnOfAFlight)
{
    w.start(Wait::FLIGHT, true);
    EXPECT_EQ(Step::WARN, run(100));
    in.position_good = true;
    EXPECT_EQ(Step::NOTHING, run(5000));
    EXPECT_EQ(Step::RETURN, run(100));
    in.place_s = 0;
    w.start(Wait::FLIGHT, true);
    EXPECT_EQ(Step::START, run(60000));
    // a wait at a fence has its own time
    w.start(Wait::FENCE, true);
    EXPECT_EQ(Step::RETURN, run(60000));
}

// Does a pilot fly with the sticks, in a mode such as LOITER?
class PilotFlies : public ::testing::Test
{
protected:
    void SetUp() override
    {
        for (uint8_t i = 0; i < 3; i++) {
            sticks[i] = { 1500, 1500, 20 };
        }
        sticks[3] = { 500, 500, 100 };
    }
    void run(uint32_t ms)
    {
        for (uint32_t t = 0; t < ms; t += 100) {
            now += 100;
            w.watch(now, valid, sticks, ignored);
        }
    }
    Again w;
    Again::Stick sticks[Again::NUM_STICKS];
    bool valid = true;
    bool ignored = false;
    uint32_t now = UINT32_MAX - 20000U;     // the time starts again at 0 in the test
};

TEST_F(PilotFlies, AStickThatMoved)
{
    EXPECT_FALSE(w.pilot_flies());
    run(100);
    EXPECT_FALSE(w.pilot_flies());
    for (uint8_t i = 0; i < Again::NUM_STICKS; i++) {
        SCOPED_TRACE(unsigned(i));
        const int16_t middle = sticks[i].middle;
        const int16_t zone = sticks[i].dead_zone;
        // small movements are no pilot
        for (const int16_t value : { int16_t(middle + zone), middle, int16_t(middle - zone), middle }) {
            sticks[i].value = value;
            run(1000);
            EXPECT_FALSE(w.pilot_flies());
        }
        // out of its middle, for each time
        for (const int16_t value : { int16_t(middle + zone + 1), int16_t(middle - zone - 1) }) {
            sticks[i].value = value;
            run(100);
            EXPECT_TRUE(w.pilot_flies());
            run(100000);
            EXPECT_TRUE(w.pilot_flies());
        }
        // 10 s after the last movement
        sticks[i].value = middle;
        run(100);
        EXPECT_TRUE(w.pilot_flies());
        run(9900);
        EXPECT_TRUE(w.pilot_flies());
        run(100);
        EXPECT_FALSE(w.pilot_flies());
        run(100000);
        EXPECT_FALSE(w.pilot_flies());
    }
}

// The companion selected LOITER, and the low throttle stick has no effect
TEST_F(PilotFlies, TheThrottleThatIsIgnored)
{
    sticks[3].value = 0;
    run(20000);
    EXPECT_TRUE(w.pilot_flies());
    ignored = true;
    run(100);
    EXPECT_FALSE(w.pilot_flies());
    // the other sticks have their effect
    sticks[2].value = 1600;
    run(20000);
    EXPECT_TRUE(w.pilot_flies());
    sticks[2].value = 1500;
    run(20000);
    EXPECT_FALSE(w.pilot_flies());
    // a pilot touches it
    sticks[3].value = 200;
    run(100);
    EXPECT_TRUE(w.pilot_flies());
}

TEST_F(PilotFlies, NoRCLink)
{
    run(100);
    sticks[0].value = 1900;
    run(100);
    EXPECT_TRUE(w.pilot_flies());
    valid = false;
    run(100);
    EXPECT_FALSE(w.pilot_flies());
    // the first valid value is no movement
    sticks[0].value = 1500;
    valid = true;
    run(100);
    EXPECT_FALSE(w.pilot_flies());
}

AP_GTEST_MAIN()
