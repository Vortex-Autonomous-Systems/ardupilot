/*
  Vortex: a landing on a target that moves, with no target. The numbers are
  here as values, and not as names of the header: a test must fail when
  somebody changes them.
 */
#include <AP_gtest.h>

#include <fenv.h>
#include <math.h>
#include <string.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_PrecLand/AC_PrecLand_Lost.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_PrecLand_Lost Lost;
typedef AC_PrecLand_Limit Limit;
typedef Limit::Refusal Refusal;
typedef Lost::Action Action;
typedef Lost::Pad Pad;
typedef Lost::Battery Battery;
typedef Lost::Phase Phase;
typedef Lost::Vertical Vertical;
typedef Lost::Horizontal Horizontal;

// the callback of the class
static bool can_return;
static uint32_t return_questions;
static bool return_possible()
{
    return_questions++;
    return can_return;
}

// a landing with a loop of 100 ms
class LostLanding : public testing::Test
{
protected:
    void SetUp() override { begin(Action::ONE_TRY); }

    // a new flight and a new landing. The vehicle is lower than the height
    // where the source can see a target, and lower than its start
    void begin(Action action)
    {
        can_return = true;
        return_questions = 0;
        set = Lost::settings(int8_t(action), 20, 3, 0, 10);
        in = Lost::Input {};
        in.now_ms = now_ms;
        in.pad = Pad::USED;
        in.battery_ends = true;
        in.at_search_height = true;
        in.climb_ms = 30000;
        in.return_possible = return_possible;
        in.rangefinder = Limit::Rangefinder::GOOD;
        in.rangefinder_m = 0.4f;
        in.last_part_m = 0.5f;
        in.last_part_ms = 20000;
        lost.start_flight();
        lost.start_landing(false);
    }

    Lost::Step step()
    {
        in.now_ms += 100;
        now_ms = in.now_ms;
        return lost.update(in, set);
    }

    void run(float seconds, Phase want)
    {
        for (uint16_t i = 0; i < uint16_t(seconds * 10 + 0.5f); i++) {
            step();
            ASSERT_EQ(int(lost.get_phase()), int(want)) << i;
        }
    }

    // the target is refused for this reason in one loop, then the source has
    // none
    void lose(Refusal reason = Refusal::LOST)
    {
        in.pad = Pad::NONE;
        in.refusal = reason;
        step();
        in.refusal = Refusal::NONE;
    }

    void expect_report(const char *reason, const char *what)
    {
        const char *got_reason = nullptr;
        const char *got_what = nullptr;
        ASSERT_TRUE(lost.take_report(got_reason, got_what));
        EXPECT_STREQ(got_reason, reason);
        EXPECT_STREQ(got_what, what);
        EXPECT_FALSE(lost.take_report(got_reason, got_what));
    }

    void expect_step(const Lost::Step &got, Vertical vertical, Horizontal horizontal)
    {
        EXPECT_EQ(int(got.vertical), int(vertical));
        EXPECT_EQ(int(got.horizontal), int(horizontal));
        EXPECT_EQ(int(lost.vertical()), int(vertical));
    }

    Lost lost;
    Lost::Settings set;
    Lost::Input in;
    uint32_t now_ms = 5000;
};

TEST_F(LostLanding, LandsOnTheTarget)
{
    expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
    run(30, Phase::APPROACH);
    EXPECT_FALSE(lost.keeps_flying());
    EXPECT_TRUE(lost.obeys_fence());
    in.pad = Pad::LAST_PART;
    expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
    EXPECT_TRUE(lost.in_last_part());
    EXPECT_FALSE(lost.obeys_fence());
    const char *reason = nullptr;
    const char *what = nullptr;
    EXPECT_FALSE(lost.take_report(reason, what));
}

// The pilot uses the cut-off, and then releases it. While it is on,
// AC_PrecLand_Limit refuses the target, and this hides the rule. After the
// release only this rule stops a new try
TEST_F(LostLanding, NoNewTryAfterTheCutOffInTheHold)
{
    for (const Action action : { Action::ONE_TRY, Action::TRIES }) {
        for (const bool cut_off : { false, true }) {
            begin(action);
            step();
            lose();
            expect_report("pad lost", "climb");
            in.at_climb_height = true;
            run(1, Phase::HOLD);
            if (cut_off) {
                in.refusal = Refusal::CUT_OFF;
                step();
                in.refusal = Refusal::NONE;
            }
            EXPECT_EQ(lost.wants_target(set), !cut_off);
            // the target is back, and there are tries left
            in.pad = Pad::USED;
            EXPECT_EQ(lost.get_tries(), 0);
            if (!cut_off) {
                // the control: the same target gives a new try
                run(1, Phase::TRY);
                EXPECT_EQ(lost.get_tries(), 1);
                continue;
            }
            // 20 s of hold, and 1.1 s are over
            run(18.8, Phase::HOLD);
            EXPECT_EQ(lost.get_tries(), 0);
            run(0.3, Phase::RETURN);
            expect_report("pad not back", "return");
        }
    }
}

// the cut-off stops the descent to the target
TEST_F(LostLanding, NoNewTryAfterTheCutOffInTheApproach)
{
    begin(Action::TRIES);
    step();
    lose(Refusal::CUT_OFF);
    EXPECT_EQ(int(lost.get_phase()), int(Phase::CLIMB));
    EXPECT_FALSE(lost.wants_target(set));
    in.pad = Pad::USED;
    run(1, Phase::CLIMB);
    in.at_climb_height = true;
    run(19, Phase::HOLD);
    EXPECT_EQ(lost.get_tries(), 0);
}

TEST_F(LostLanding, Choice1ClimbsHoldsAndReturns)
{
    step();
    lose();
    expect_step(step(), Vertical::CLIMB, Horizontal::HERE);
    expect_report("pad lost", "climb");
    EXPECT_TRUE(lost.keeps_flying());
    EXPECT_TRUE(lost.obeys_fence());
    run(5, Phase::CLIMB);
    in.at_climb_height = true;
    expect_step(step(), Vertical::STAY, Horizontal::HERE);
    // 20 s, and the first loop is over
    run(19.8, Phase::HOLD);
    EXPECT_EQ(return_questions, 0U);
    step();
    EXPECT_TRUE(lost.wants_return());
    expect_report("pad not back", "return");
    // the vehicle stays here until the mode changes
    expect_step(step(), Vertical::STAY, Horizontal::HERE);
    EXPECT_EQ(return_questions, 1U);
    lost.return_started(true);
    EXPECT_FALSE(lost.wants_return());
    EXPECT_FALSE(lost.keeps_flying());
    EXPECT_EQ(int(lost.vertical()), int(Vertical::DESCEND));
}

TEST_F(LostLanding, Choice1HasOneTryInAFlight)
{
    step();
    lose();
    // the target is back before the end of the climb
    in.pad = Pad::SEEN;
    run(1, Phase::CLIMB);
    in.pad = Pad::USED;
    expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
    EXPECT_EQ(int(lost.get_phase()), int(Phase::TRY));
    expect_report("pad is back", "new try");
    EXPECT_TRUE(lost.keeps_flying());
    // a second loss in the same landing
    lose();
    EXPECT_TRUE(lost.wants_return());
    expect_report("pad lost", "return");
    lost.return_started(true);

    // the landing at the end of the return: the try is used, and a second
    // return is not possible
    lost.start_landing(false);
    EXPECT_EQ(lost.get_tries(), 1);
    in.pad = Pad::USED;
    run(2, Phase::APPROACH);
    lose();
    EXPECT_TRUE(lost.lands_straight());
    expect_report("pad lost", "straight down");
    EXPECT_FALSE(lost.obeys_fence());
    EXPECT_FALSE(lost.keeps_flying());
    // nothing changes this
    in.pad = Pad::USED;
    expect_step(step(), Vertical::DESCEND, Horizontal::HERE);

    // the next flight
    lost.start_flight();
    lost.start_landing(false);
    step();
    lose();
    EXPECT_EQ(int(lost.get_phase()), int(Phase::CLIMB));
}

TEST_F(LostLanding, Choice2HasNoTry)
{
    begin(Action::HOLD);
    step();
    lose();
    in.at_climb_height = true;
    in.pad = Pad::USED;
    EXPECT_FALSE(lost.wants_target(set));
    run(19.9, Phase::HOLD);
    step();
    EXPECT_TRUE(lost.wants_return());
    EXPECT_EQ(lost.get_tries(), 0);
}

TEST_F(LostLanding, Choice3HasThreeTriesAtThePredictedPlace)
{
    begin(Action::TRIES);
    step();
    for (uint8_t i = 1; i <= 3; i++) {
        lose();
        expect_step(step(), Vertical::CLIMB, Horizontal::PREDICTED);
        in.at_climb_height = true;
        expect_step(step(), Vertical::STAY, Horizontal::PREDICTED);
        EXPECT_TRUE(lost.wants_target(set));
        run(10, Phase::HOLD);
        in.at_climb_height = false;
        in.pad = Pad::USED;
        run(5, Phase::TRY);
        EXPECT_EQ(lost.get_tries(), i);
    }
    lose();
    EXPECT_TRUE(lost.wants_return());
}

TEST_F(LostLanding, Choice4LandsAndChoice5Returns)
{
    begin(Action::LAND);
    step();
    lose();
    EXPECT_TRUE(lost.lands_straight());
    EXPECT_EQ(return_questions, 0U);

    begin(Action::RETURN);
    step();
    lose();
    EXPECT_TRUE(lost.wants_return());
    // the vehicle refuses the mode
    lost.return_started(false);
    EXPECT_TRUE(lost.lands_straight());

    // the return point is the place of this landing
    begin(Action::RETURN);
    can_return = false;
    step();
    lose();
    EXPECT_TRUE(lost.lands_straight());
}

// The hold and the tries operate also at the return point, and then the
// vehicle lands straight down
TEST_F(LostLanding, NoReturnAtTheReturnPoint)
{
    for (const Action action : { Action::ONE_TRY, Action::HOLD, Action::TRIES }) {
        begin(action);
        can_return = false;
        step();
        lose();
        in.at_climb_height = true;
        run(19.9, Phase::HOLD);
        step();
        EXPECT_TRUE(lost.lands_straight()) << int(action);
    }
}

// each refusal of a target that moves has the action of the model
TEST_F(LostLanding, EachRefusal)
{
    const Refusal lost_reasons[] = {
        Refusal::CUT_OFF, Refusal::BAD_DATA, Refusal::NO_RANGEFINDER, Refusal::TOO_FAR, Refusal::FENCE,
        Refusal::JUMP, Refusal::TIME, Refusal::LOST, Refusal::NO_FENCE, Refusal::TOO_FAST, Refusal::WAY,
    };
    for (const Refusal reason : lost_reasons) {
        for (const bool used : { false, true }) {
            begin(Action::HOLD);
            in.pad = used ? Pad::USED : Pad::SEEN;
            step();
            lose(reason);
            EXPECT_EQ(int(lost.get_phase()), int(Phase::CLIMB)) << int(reason);
            const char *text = nullptr;
            const char *what = nullptr;
            ASSERT_TRUE(lost.take_report(text, what));
            EXPECT_STREQ(text, Limit::text(reason));
            // "PrecLand: %s, %s" has 50 characters at most
            EXPECT_LE(strlen("PrecLand: , straight down") + strlen(text), size_t(50)) << text;
        }
    }
    // a model with no setup never climbs
    begin(Action::HOLD);
    in.pad = Pad::SEEN;
    lose(Refusal::NOT_SET_UP);
    EXPECT_TRUE(lost.lands_straight());
    expect_report("moving pad not set up", "straight down");
}

TEST_F(LostLanding, NotSelectedIsANormalLanding)
{
    begin(Action::NOT_SELECTED);
    in.pad = Pad::NONE;
    for (uint16_t i = 0; i < 1000; i++) {
        expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    }
    EXPECT_FALSE(lost.obeys_fence());
    EXPECT_FALSE(lost.keeps_flying());
    const char *reason = nullptr;
    const char *what = nullptr;
    EXPECT_FALSE(lost.take_report(reason, what));
}

TEST_F(LostLanding, NeverSeen)
{
    in.pad = Pad::NONE;
    in.at_search_height = false;
    expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    run(60, Phase::APPROACH);
    in.at_search_height = true;
    expect_step(step(), Vertical::STAY, Horizontal::HERE);
    EXPECT_TRUE(lost.keeps_flying());
    // the vehicle can go up a little, and it does not go down again
    in.at_search_height = false;
    expect_step(step(), Vertical::STAY, Horizontal::HERE);
    // PLND_LIM_TIME is 10 s, and 0.2 s are over
    run(9.7, Phase::SEARCH);
    step();
    EXPECT_EQ(int(lost.get_phase()), int(Phase::CLIMB));
    expect_report("pad not seen", "climb");
}

// Never stable, and the data has gaps: the time does not start again
TEST_F(LostLanding, TheSearchTimeCountsInTheFullLanding)
{
    for (uint8_t i = 0; i < 9; i++) {
        in.pad = Pad::SEEN;
        run(1, Phase::SEARCH);
        in.pad = Pad::USED;
        run(5, Phase::APPROACH);
    }
    in.pad = Pad::SEEN;
    expect_step(step(), Vertical::STAY, Horizontal::HERE);
    // PLND_LIM_TIME is 10 s, and 9 s are over. The first step of a landing has no time
    run(0.9, Phase::SEARCH);
    step();
    EXPECT_EQ(int(lost.get_phase()), int(Phase::CLIMB));
    expect_report("pad not usable", "climb");
}

// LAND of a person with a target that this landing never sees
TEST_F(LostLanding, PersonSelectsLandWithNoTarget)
{
    in.pad = Pad::NONE;
    lost.person_selects_land();
    for (uint16_t i = 0; i < 600; i++) {
        expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    }
    // a target that comes into view is used, and a loss has the action
    in.pad = Pad::USED;
    expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
    lose();
    EXPECT_EQ(int(lost.get_phase()), int(Phase::CLIMB));
}

TEST_F(LostLanding, PersonSelectsLandAfterTheLoss)
{
    for (const Phase phase : { Phase::SEARCH, Phase::CLIMB, Phase::HOLD, Phase::TRY }) {
        begin(Action::ONE_TRY);
        if (phase == Phase::SEARCH) {
            in.pad = Pad::NONE;
            step();
        } else {
            step();
            lose();
            in.at_climb_height = phase == Phase::HOLD;
            in.pad = phase == Phase::TRY ? Pad::USED : Pad::NONE;
            step();
        }
        ASSERT_EQ(int(lost.get_phase()), int(phase));
        lost.person_selects_land();
        EXPECT_TRUE(lost.lands_straight()) << int(phase);
        EXPECT_EQ(int(lost.vertical()), int(Vertical::DESCEND));
        expect_report("LAND selected", "straight down");
        in.pad = Pad::USED;
        expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    }
    // with a target that was never lost, the landing on it continues
    begin(Action::ONE_TRY);
    step();
    lost.person_selects_land();
    expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
}

// the fence or a failsafe of the navigation selects LAND
TEST_F(LostLanding, FailsafeSelectsLand)
{
    step();
    lost.failsafe_selects_land();
    EXPECT_TRUE(lost.lands_straight());
    expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    // it starts a landing: no wait for a target
    begin(Action::ONE_TRY);
    lost.failsafe_selects_land();
    in.pad = Pad::NONE;
    expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
}

TEST_F(LostLanding, StickOfThePilot)
{
    in.pilot_moves = true;
    in.pad = Pad::NONE;
    // the pilot selects the place of the landing, and gets one text
    expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    expect_report("stick moved", "landing with no pad");
    EXPECT_LE(strlen("PrecLand: stick moved, landing with no pad"), size_t(50));
    for (uint16_t i = 0; i < 600; i++) {
        expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    }
    const char *reason = nullptr;
    const char *what = nullptr;
    EXPECT_FALSE(lost.take_report(reason, what));
    in.pilot_moves = false;
    in.pad = Pad::USED;
    step();
    lose();
    in.at_climb_height = true;
    in.pilot_moves = true;
    // in the hold the stick moves the vehicle, and the hold has its end
    run(19.9, Phase::HOLD);
    step();
    EXPECT_TRUE(lost.wants_return());
}

// the camera always loses the target on the deck
TEST_F(LostLanding, NothingStopsTheLastPart)
{
    in.pad = Pad::LAST_PART;
    in.battery = Battery::CRITICAL;
    in.refusal = Refusal::LOST;
    step();
    lost.person_selects_land();
    lost.failsafe_selects_land();
    lost.start_landing(true);
    expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
    EXPECT_TRUE(lost.in_last_part());
    EXPECT_FALSE(lost.keeps_flying());
    lost.start_landing(false);
    EXPECT_FALSE(lost.in_last_part());
}

// ---- the present state of the battery, in each phase. The class gets no
// state of the radio and of the station: they change nothing ----

struct BatteryCase {
    Battery battery;
    Action action;
    bool in_view;
    int8_t critical_action; // PLND_MOV_BATT
    Phase want;             // after a loss
};

static const BatteryCase battery_cases[] = {
    { Battery::GOOD, Action::ONE_TRY, true, 0, Phase::CLIMB },
    { Battery::GOOD, Action::ONE_TRY, false, 1, Phase::CLIMB },
    { Battery::LOW, Action::ONE_TRY, true, 0, Phase::HOLD },
    { Battery::LOW, Action::TRIES, true, 0, Phase::HOLD },
    { Battery::LOW, Action::ONE_TRY, false, 0, Phase::RETURN },
    { Battery::LOW, Action::TRIES, false, 0, Phase::RETURN },
    { Battery::LOW, Action::HOLD, true, 0, Phase::RETURN },
    { Battery::LOW, Action::HOLD, false, 0, Phase::RETURN },
    { Battery::LOW, Action::LAND, true, 1, Phase::STRAIGHT },
    { Battery::LOW, Action::RETURN, true, 0, Phase::RETURN },
    { Battery::CRITICAL, Action::ONE_TRY, true, 0, Phase::STRAIGHT },
    { Battery::CRITICAL, Action::ONE_TRY, true, 1, Phase::RETURN },
    { Battery::CRITICAL, Action::HOLD, false, 0, Phase::STRAIGHT },
    { Battery::CRITICAL, Action::HOLD, false, 1, Phase::RETURN },
    { Battery::CRITICAL, Action::TRIES, false, 0, Phase::STRAIGHT },
    { Battery::CRITICAL, Action::LAND, false, 1, Phase::RETURN },
    { Battery::CRITICAL, Action::RETURN, false, 0, Phase::STRAIGHT },
};

TEST_F(LostLanding, BatteryAtTheLoss)
{
    for (const BatteryCase &c : battery_cases) {
        begin(c.action);
        set.battery_returns = c.critical_action == 1;
        in.battery = c.battery;
        // with a target the landing continues in each state
        run(5, Phase::APPROACH);
        in.pad = c.in_view ? Pad::SEEN : Pad::NONE;
        in.refusal = Refusal::JUMP;
        step();
        EXPECT_EQ(int(lost.get_phase()), int(c.want)) << (&c - battery_cases);

        // at the return point each return is a landing straight down
        if (c.want == Phase::RETURN) {
            begin(c.action);
            set.battery_returns = c.critical_action == 1;
            can_return = false;
            in.battery = c.battery;
            step();
            in.pad = c.in_view ? Pad::SEEN : Pad::NONE;
            in.refusal = Refusal::JUMP;
            step();
            EXPECT_TRUE(lost.lands_straight()) << (&c - battery_cases);
        }
    }
}

// the state changes in the climb and in the hold, with no event
TEST_F(LostLanding, BatteryInTheClimbAndInTheHold)
{
    for (const bool at_height : { false, true }) {
        for (const BatteryCase &c : battery_cases) {
            if (c.action == Action::LAND || c.action == Action::RETURN) {
                continue;
            }
            begin(c.action);
            set.battery_returns = c.critical_action == 1;
            step();
            lose();
            in.at_climb_height = at_height;
            in.pad = c.in_view ? Pad::SEEN : Pad::NONE;
            run(1, at_height ? Phase::HOLD : Phase::CLIMB);
            in.battery = c.battery;
            step();
            const Phase want = c.battery == Battery::GOOD ? (at_height ? Phase::HOLD : Phase::CLIMB) : c.want;
            EXPECT_EQ(int(lost.get_phase()), int(want)) << (&c - battery_cases) << " " << at_height;
        }
    }
}

// a low battery gives a target in view 4 s, and one try
TEST_F(LostLanding, LowBatteryHasOneTryWithATargetInView)
{
    begin(Action::TRIES);
    in.battery = Battery::LOW;
    step();
    in.pad = Pad::SEEN;
    in.refusal = Refusal::JUMP;
    expect_step(step(), Vertical::STAY, Horizontal::PREDICTED);
    in.refusal = Refusal::NONE;
    run(3.9, Phase::HOLD);
    step();
    EXPECT_TRUE(lost.wants_return());

    begin(Action::TRIES);
    in.battery = Battery::LOW;
    step();
    in.pad = Pad::SEEN;
    in.refusal = Refusal::JUMP;
    step();
    in.refusal = Refusal::NONE;
    in.pad = Pad::USED;
    run(10, Phase::TRY);
    // no second try, also with the setting 3
    in.pad = Pad::SEEN;
    in.refusal = Refusal::JUMP;
    step();
    EXPECT_TRUE(lost.wants_return());
}

// A critical battery in the search: a target in view gets 4 s
TEST_F(LostLanding, CriticalBatteryInTheSearch)
{
    in.battery = Battery::CRITICAL;
    in.pad = Pad::SEEN;
    in.at_search_height = false;
    expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    in.at_search_height = true;
    run(3.9, Phase::SEARCH);
    step();
    EXPECT_TRUE(lost.lands_straight());

    begin(Action::ONE_TRY);
    in.battery = Battery::CRITICAL;
    in.pad = Pad::NONE;
    step();
    EXPECT_TRUE(lost.lands_straight());

    // a low battery is the usual reason of a return: the search has its time
    begin(Action::ONE_TRY);
    in.battery = Battery::LOW;
    in.pad = Pad::NONE;
    run(9.8, Phase::SEARCH);
}

// PLND_MOV_BATT 1: a critical battery returns only after a target that this
// landing used. It does not matter who started the landing
TEST_F(LostLanding, CriticalBatteryReturnsOnlyAfterAUse)
{
    for (const bool person : { false, true }) {
        for (const bool used : { false, true }) {
            // a target in view that the landing cannot use, and none
            for (const Pad pad : { Pad::SEEN, Pad::NONE }) {
                begin(Action::ONE_TRY);
                set.battery_returns = true;
                if (person) {
                    lost.person_selects_land();
                }
                in.battery = Battery::CRITICAL;
                if (used) {
                    step();
                }
                in.pad = pad;
                // the wait for a target in view is 4 s
                for (uint8_t i = 0; i < 45 && !lost.wants_return() && !lost.lands_straight(); i++) {
                    step();
                }
                // a landing of a person with no target goes straight down with no other decision
                const bool straight = person && !used;
                EXPECT_EQ(lost.wants_return(), used) << person << int(pad);
                EXPECT_EQ(lost.lands_straight(), !used && !straight) << person << int(pad);
                expect_step(step(), used ? Vertical::STAY : Vertical::DESCEND, Horizontal::HERE);
            }
        }
    }

    // a refusal before the first use
    begin(Action::ONE_TRY);
    set.battery_returns = true;
    in.battery = Battery::CRITICAL;
    in.pad = Pad::SEEN;
    in.refusal = Refusal::TOO_FAR;
    step();
    EXPECT_TRUE(lost.lands_straight());

    // The battery gets critical in the hold after a target that was never used,
    // and in the hold after a target that was used
    for (const bool used : { false, true }) {
        begin(Action::HOLD);
        set.battery_returns = true;
        in.at_climb_height = true;
        if (used) {
            step();
        }
        lose();
        run(5, Phase::HOLD);
        in.battery = Battery::CRITICAL;
        step();
        EXPECT_EQ(lost.wants_return(), used);
        EXPECT_EQ(lost.lands_straight(), !used);
        expect_report("battery critical", used ? "return" : "straight down");
    }

    // a new landing did not use the target of the landing before
    begin(Action::RETURN);
    set.battery_returns = true;
    step();
    lost.start_landing(false);
    in.battery = Battery::CRITICAL;
    in.pad = Pad::NONE;
    step();
    EXPECT_TRUE(lost.lands_straight());
}

// ---- the last part with no touchdown ----

TEST_F(LostLanding, LastPartWithNoTouchdown)
{
    // the reading of the rangefinder does not end the time
    for (const Limit::Rangefinder state : { Limit::Rangefinder::GOOD, Limit::Rangefinder::NONE, Limit::Rangefinder::LOW }) {
        begin(Action::ONE_TRY);
        step();
        in.pad = Pad::LAST_PART;
        in.rangefinder = state;
        in.rangefinder_m = state == Limit::Rangefinder::GOOD ? 2.4f : 100.0f;
        const char *reason = nullptr;
        const char *what = nullptr;
        for (uint16_t i = 0; i < 199; i++) {
            expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
            ASSERT_FALSE(lost.take_report(reason, what)) << i;
        }
        step();
        expect_report("no touchdown", "take control");
        // one text, and the vehicle continues
        for (uint16_t i = 0; i < 600; i++) {
            expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
            ASSERT_FALSE(lost.take_report(reason, what)) << i;
        }
    }
}

TEST_F(LostLanding, LastPartWithNoDeck)
{
    for (const bool above_range : { false, true }) {
        begin(Action::ONE_TRY);
        step();
        in.pad = Pad::LAST_PART;
        const char *reason = nullptr;
        const char *what = nullptr;
        // a short reading is an error of the sensor
        for (uint8_t n = 0; n < 5; n++) {
            in.rangefinder = above_range ? Limit::Rangefinder::HIGH : Limit::Rangefinder::GOOD;
            in.rangefinder_m = 2.6f;
            for (uint8_t i = 0; i < 4; i++) {
                expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
            }
            in.rangefinder = Limit::Rangefinder::GOOD;
            in.rangefinder_m = 0.3f;
            step();
            ASSERT_FALSE(lost.take_report(reason, what));
        }
        in.rangefinder = above_range ? Limit::Rangefinder::HIGH : Limit::Rangefinder::GOOD;
        in.rangefinder_m = 2.6f;
        for (uint8_t i = 0; i < 5; i++) {
            ASSERT_FALSE(lost.take_report(reason, what));
            step();
        }
        expect_report("no deck below", "take control");
        for (uint16_t i = 0; i < 600; i++) {
            expect_step(step(), Vertical::DESCEND, Horizontal::PAD);
            ASSERT_FALSE(lost.take_report(reason, what)) << i;
        }
    }
    // a value that is not a number is no reading
    feclearexcept(FE_ALL_EXCEPT);
    begin(Action::ONE_TRY);
    in.pad = Pad::LAST_PART;
    in.rangefinder_m = NAN;
    for (uint8_t i = 0; i < 20; i++) {
        step();
    }
    EXPECT_EQ(fetestexcept(FE_INVALID), 0);
    const char *reason = nullptr;
    const char *what = nullptr;
    EXPECT_FALSE(lost.take_report(reason, what));
}

// ---- the end of each phase ----

TEST_F(LostLanding, NoSecondReturnAfterTheBatteryEndedOne)
{
    for (const bool ended : { false, true }) {
        for (const Battery battery : { Battery::LOW, Battery::CRITICAL }) {
            // no target there, and a target that is lost
            for (const bool target : { false, true }) {
                begin(Action::RETURN);
                set.battery_returns = true;
                in.battery = battery;
                if (ended) {
                    lost.battery_ends_return();
                }
                if (target) {
                    step();
                    lose();
                } else {
                    in.pad = Pad::NONE;
                    // with a low battery the search has its full time
                    for (uint16_t i = 0; i < 110 && !lost.wants_return() && !lost.lands_straight(); i++) {
                        step();
                    }
                }
                // a critical battery and a target that was never used: no return
                const bool returns = !ended && (target || battery == Battery::LOW);
                EXPECT_EQ(lost.wants_return(), returns) << int(battery) << target;
                EXPECT_EQ(lost.lands_straight(), !returns) << int(battery) << target;
            }
        }
    }
    // with a critical battery and no target there is no search
    begin(Action::ONE_TRY);
    lost.battery_ends_return();
    in.battery = Battery::CRITICAL;
    in.pad = Pad::NONE;
    expect_step(step(), Vertical::DESCEND, Horizontal::HERE);
    EXPECT_TRUE(lost.lands_straight());
}

// the land detector sees no landing while the vehicle does not go down
TEST_F(LostLanding, StaysUp)
{
    EXPECT_FALSE(lost.stays_up());
    step();
    EXPECT_FALSE(lost.stays_up());
    lose();
    EXPECT_EQ(int(lost.get_phase()), int(Phase::CLIMB));
    EXPECT_TRUE(lost.stays_up());
    in.at_climb_height = true;
    run(1, Phase::HOLD);
    EXPECT_TRUE(lost.stays_up());
    in.pad = Pad::USED;
    run(1, Phase::TRY);
    EXPECT_FALSE(lost.stays_up());
    in.pad = Pad::LAST_PART;
    step();
    EXPECT_FALSE(lost.stays_up());
    // a search
    begin(Action::ONE_TRY);
    in.pad = Pad::NONE;
    run(1, Phase::SEARCH);
    EXPECT_TRUE(lost.stays_up());
    // a different landing or a different mode
    lost.stop();
    EXPECT_FALSE(lost.stays_up());
}

TEST_F(LostLanding, TheClimbHasAnEnd)
{
    step();
    in.climb_ms = 30000;
    lose();
    // the way gets smaller, but the time of the climb is from its start
    in.climb_ms = 20000;
    run(29.9, Phase::CLIMB);
    step();
    EXPECT_EQ(int(lost.get_phase()), int(Phase::HOLD));
}

TEST_F(LostLanding, TheHoldHas300SecondsWithNoBatteryFailsafe)
{
    for (const bool ends : { false, true }) {
        begin(Action::HOLD);
        set = Lost::settings(2, 900, 1, 0, 10);
        in.battery_ends = ends;
        step();
        lose();
        in.at_climb_height = true;
        uint32_t loops = 0;
        while (!lost.wants_return() && loops < 20000) {
            step();
            loops++;
        }
        EXPECT_EQ(loops, ends ? 9000U : 3000U);
    }
}

TEST_F(LostLanding, TimeWrap)
{
    now_ms = UINT32_MAX - 10000;
    begin(Action::HOLD);
    step();
    lose();
    in.at_climb_height = true;
    run(19.9, Phase::HOLD);
    step();
    EXPECT_TRUE(lost.wants_return());
}

// ---- no loop: a vehicle, a target that comes and goes, and both classes ----

static bool always_in_fence(const Vector2p &from, const Vector2p &to) { return true; }

class RandomTarget
{
public:
    explicit RandomTarget(uint32_t seed) : state(seed * 2654435761U + 1) {}
    uint32_t random(uint32_t limit)
    {
        state = state * 1664525U + 1013904223U;
        return (state >> 8) % limit;
    }
private:
    uint32_t state;
};

// The time of one landing until the ground or until the return, in s. The
// target, the rangefinder and the fence come and go. seed 0 is a good target
static float landing_time(Lost &lost, const Lost::Settings &set, uint32_t seed, uint32_t &now_ms, bool &on_target)
{
    const Limit::Limits limits = Limit::limits(5, 20, 1, 1, 0.5, 0.5);
    const Limit::MovingLimits moving_limits = Limit::moving_limits(3, 200, 0.5, 0.3, limits);
    const float dt = 0.05f;
    const Vector2f pad_vel(0.5, 0);
    RandomTarget random(seed);
    Limit limit;
    Vector2p vehicle(0, 0);
    Vector2p pad(-1, 0);
    Vector2f vehicle_vel;
    float height_m = 10;
    bool visible = true;
    bool reading = true;
    bool fence = true;
    uint32_t loops = 0;
    limit.start(false);
    lost.start_landing(false);
    while (height_m > 0 && loops < 100000) {
        loops++;
        now_ms += 50;
        pad += (pad_vel * dt).topostype();
        if (seed != 0 && random.random(60) == 0) {
            visible = random.random(3) != 0;
            reading = random.random(4) != 0;
            fence = random.random(5) != 0;
            if (random.random(4) == 0) {
                // a jump to a place near the vehicle
                pad = vehicle + Vector2p(float(random.random(80)) * 0.1f - 4.0f, float(random.random(80)) * 0.1f - 4.0f);
            }
        }
        const Limit::Rangefinder rangefinder = reading ? Limit::Rangefinder::GOOD : Limit::Rangefinder::NONE;
        Limit::MovingTarget moving {};
        moving.vel_ne_ms = pad_vel;
        moving.vehicle_vel_ne_ms = vehicle_vel;
        moving.measured_ms = now_ms;
        moving.accel_mss = 2.5;
        moving.jerk_msss = 5;
        moving.fence_limits = fence;
        moving.descent_waits = true;

        Lost::Input in {};
        in.now_ms = now_ms;
        if (limit.last_part_started()) {
            in.pad = Pad::LAST_PART;
        } else if (!lost.lands_straight()) {
            limit.update(vehicle, vehicle_vel.length(), false, limits);
            limit.update_rangefinder(now_ms, rangefinder);
            if (!visible) {
                limit.no_target(true);
            } else if (!lost.wants_target(set)) {
                in.pad = Pad::SEEN;
            } else {
                Limit::Target target {};
                target.pos_ne_m = pad;
                target.height_m = height_m;
                target.rangefinder = rangefinder;
                target.rangefinder_m = height_m;
                target.way_in_fence = always_in_fence;
                switch (limit.use_moving(now_ms, vehicle, target, moving, limits, moving_limits)) {
                case Limit::Moving::NO_USE:
                    in.pad = Pad::SEEN;
                    break;
                case Limit::Moving::FOLLOW:
                case Limit::Moving::WAIT:
                    in.pad = Pad::USED;
                    break;
                case Limit::Moving::LAST_PART:
                    in.pad = Pad::LAST_PART;
                    break;
                }
            }
            in.refusal = limit.reason();
        }
        in.battery_ends = true;
        in.at_search_height = height_m <= 8;
        in.at_climb_height = height_m >= 9.7f;
        in.climb_ms = 20000;
        in.return_possible = return_possible;
        const Lost::Step step = lost.update(in, set);
        if (lost.wants_return()) {
            break;
        }
        if (lost.looks_for_target() && limit.ended()) {
            limit.start_try();
        }

        vehicle_vel.zero();
        if (step.horizontal == Horizontal::PAD) {
            vehicle_vel = in.pad == Pad::USED ? limit.follow_velocity(vehicle, pad, moving, limits, 1, 10) : limit.target_velocity();
        } else if (step.horizontal == Horizontal::PREDICTED) {
            limit.lost_velocity(now_ms, vehicle, always_in_fence, moving, limits, moving_limits, 1, 10, vehicle_vel);
        }
        vehicle += (vehicle_vel * dt).topostype();
        switch (step.vertical) {
        case Vertical::DESCEND:
            if (in.pad == Pad::USED && limit.waits_at_height()) {
                limit.descent_waits(now_ms, limits);
            } else {
                height_m -= 0.5f * dt;
            }
            break;
        case Vertical::STAY:
            break;
        case Vertical::CLIMB:
            height_m += 2.0f * dt;
            break;
        }
    }
    on_target = limit.last_part_started() && (pad - vehicle).tofloat().length() < 0.8f;
    return loops * dt;
}

TEST(LostFlight, NoSequenceOfFoundAndLostIsEndless)
{
    uint32_t now_ms = 1000;
    uint32_t returns = 0;
    uint32_t straight = 0;
    uint32_t landed = 0;
    uint32_t with_tries = 0;
    for (const Action action : { Action::ONE_TRY, Action::HOLD, Action::TRIES }) {
        const Lost::Settings set = Lost::settings(int8_t(action), 20, 5, 0, 20);
        const uint8_t tries = action == Action::TRIES ? 5 : (action == Action::ONE_TRY ? 1 : 0);
        // For each approach: 20 s of descent, 20 s of PLND_LIM_TIME, 5 s of
        // climb and 20 s of hold. Then 20 s of search and 20 s straight down
        const float limit_s = (tries + 1) * 65.0f + 40.0f;
        for (uint32_t seed = 0; seed < 150; seed++) {
            Lost lost;
            lost.start_flight();
            can_return = true;
            bool on_target = false;
            const float first_s = landing_time(lost, set, seed, now_ms, on_target);
            ASSERT_LT(first_s, limit_s) << int(action) << " " << seed;
            if (seed == 0) {
                // the control: a good target
                EXPECT_TRUE(on_target);
                EXPECT_LT(first_s, 25);
            }
            landed += on_target;
            with_tries += lost.get_tries() > 0;
            if (!lost.wants_return()) {
                straight += lost.lands_straight();
                continue;
            }
            returns++;
            lost.return_started(true);
            // the landing at the end of the return: it always gets to the ground
            const float second_s = landing_time(lost, set, seed + 1000, now_ms, on_target);
            ASSERT_LT(second_s, limit_s) << int(action) << " " << seed;
            EXPECT_FALSE(lost.wants_return()) << int(action) << " " << seed;
            EXPECT_LE(lost.get_tries(), tries);
        }
    }
    // the sequences did use each way
    EXPECT_GT(returns, 20U);
    EXPECT_GT(landed, 5U);
    EXPECT_GT(with_tries, 10U);
    EXPECT_EQ(straight, 0U);
}

// ---- the return point ----

TEST(LostPlace, SamePlace)
{
    // home on the place of the landing, PLND_LIM_DIST 5 m, WP_RADIUS_M 2 m
    EXPECT_TRUE(Lost::same_place(0, 5, 2));
    EXPECT_TRUE(Lost::same_place(4.9, 5, 2));
    EXPECT_FALSE(Lost::same_place(5.1, 5, 2));
    // a large radius of the waypoints: an RTL can start its landing there
    EXPECT_TRUE(Lost::same_place(9.9, 5, 10));
    EXPECT_FALSE(Lost::same_place(10.1, 5, 10));
    // a rally point or home that is far from both
    EXPECT_FALSE(Lost::same_place(800, 5, 2));
    // an unknown distance gives no return
    for (const float bad : { NAN, INFINITY }) {
        feclearexcept(FE_INVALID);
        volatile bool same = Lost::same_place(bad, 5, 2);
        EXPECT_EQ(fetestexcept(FE_INVALID), 0);
        EXPECT_TRUE(bool(same));
        EXPECT_TRUE(Lost::same_place(1, bad, 2));
        EXPECT_TRUE(Lost::same_place(1, 5, bad));
    }
}

// ---- the parameters ----

TEST(LostSettings, Ranges)
{
    for (int16_t value = -128; value < 128; value++) {
        const Lost::Settings set = Lost::settings(int8_t(value), 20, int8_t(value), int8_t(value), 20);
        EXPECT_EQ(int(set.action), value >= 1 && value <= 5 ? value : 0) << value;
        EXPECT_EQ(int(set.tries), value < 1 ? 1 : (value > 5 ? 5 : value)) << value;
        EXPECT_EQ(set.battery_returns, value == 1) << value;
    }
    EXPECT_EQ(Lost::settings(1, 0, 1, 0, 0).hold_ms, 1000U);
    EXPECT_EQ(Lost::settings(1, 5000, 1, 0, 5000).hold_ms, 900000U);
    EXPECT_EQ(Lost::settings(1, 0, 1, 0, 0).search_ms, 1000U);
    EXPECT_EQ(Lost::settings(1, 5000, 1, 0, 5000).search_ms, 60000U);
    feclearexcept(FE_INVALID);
    const Lost::Settings bad = Lost::settings(1, NAN, 1, 0, NAN);
    volatile uint32_t sum = bad.hold_ms + bad.search_ms;
    EXPECT_EQ(fetestexcept(FE_INVALID), 0);
    EXPECT_EQ(uint32_t(sum), 2000U);
    EXPECT_FLOAT_EQ(float(Lost::HOLD_S_DEFAULT), 20);
}

// the text at the arm
TEST(LostSettings, CanReturn)
{
    EXPECT_FALSE(Lost::can_return(Lost::settings(0, 20, 1, 1, 20)));
    EXPECT_FALSE(Lost::can_return(Lost::settings(4, 20, 1, 0, 20)));
    EXPECT_TRUE(Lost::can_return(Lost::settings(4, 20, 1, 1, 20)));
    for (const int8_t action : { 1, 2, 3, 5 }) {
        EXPECT_TRUE(Lost::can_return(Lost::settings(action, 20, 1, 0, 20))) << int(action);
    }
}

AP_GTEST_MAIN()
