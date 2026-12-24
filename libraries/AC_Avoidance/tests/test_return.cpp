/*
  Vortex: the Return around obstacles (owner rulings of 2026-12-24): each
  step of the decisions. The numbers of the states are a contract (VX_RETURN).
  test_return_view.cpp has the data.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_Avoidance/AC_Avoid_Return.h>

#include <string.h>
#include <vector>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_Avoid_ReturnView::Way Way;
typedef AC_Avoid_ReturnPath::Result Result;
typedef AC_Avoid_Return Return;
typedef Return::State State;
typedef Return::Cause Cause;
typedef Return::Action Action;
typedef Return::Goal Goal;

// ---------------------------------------------------------------------
// the decisions
// ---------------------------------------------------------------------

class ReturnRules : public ::testing::Test
{
protected:
    void SetUp() override
    {
        in = {};
        in.avoid = true;
        in.data_good = true;
        in.data_plausible = true;
        in.way = Way::FREE;
        in.stands = true;
        in.can_go_back = true;
        in.back_m = 5;
        in.back_speed_ms = 2;
        in.room_m = 30;
        in.step_m = 10;
        in.climb_min_m = 2;
        in.climb_speed_ms = 1;
        in.look_ms = 8000;
        // travel_ms(): 10 s and 2 x 37 s for the way. The two legs: 2 x 18 s. The limit is 120 s
        in.speed_ms = 5;
        in.path_m = 185;
        in.battery_ends = true;
        in.wait_ms = 5000;
        now = 100000;
        r.start(now);
    }
    // one message each 100 ms, and one call each 100 ms
    Action step(uint32_t ms = 100)
    {
        Action last = Action::NONE;
        for (uint32_t t = 0; t < ms; t += 100) {
            now += 100;
            in.messages++;
            const Action a = r.update(now, in);
            if (a != Action::NONE) {
                EXPECT_EQ(Action::NONE, last) << "two actions in " << ms;
                last = a;
                // the vehicle starts a new movement
                in.arrived = false;
            }
        }
        return last;
    }
    void to_clear()
    {
        ASSERT_EQ(Action::FLY_HOME, step());
        ASSERT_EQ(State::CLEAR, r.get_state());
    }
    void to_wait()
    {
        to_clear();
        in.way = Way::BLOCKED;
        ASSERT_EQ(Action::HOLD, step(200));
        ASSERT_EQ(State::WAIT, r.get_state());
    }
    void to_climb()
    {
        to_wait();
        ASSERT_EQ(Action::FLY_BACK, step(5000));
        in.arrived = true;
        ASSERT_EQ(Action::CLIMB_STEP, step());
        ASSERT_EQ(State::CLIMB, r.get_state());
    }
    Return::Input in;
    Return r;
    uint32_t now;
};

TEST_F(ReturnRules, OffDoesNothing)
{
    Return off;
    EXPECT_FALSE(off.active());
    EXPECT_TRUE(off.flies_home());
    in.way = Way::BLOCKED;
    in.battery_critical = true;
    for (uint32_t t = 0; t < 1000; t++) {
        in.messages++;
        EXPECT_EQ(Action::NONE, off.update(t * 100, in));
    }
    EXPECT_FALSE(off.active());
    EXPECT_EQ(0, off.value(Result::NONE));
    SetUp();
    to_wait();
    r.stop();
    EXPECT_FALSE(r.active());
    EXPECT_EQ(Action::NONE, step(20000));
}

TEST_F(ReturnRules, FreeWay)
{
    to_clear();
    EXPECT_TRUE(r.flies_home());
    EXPECT_TRUE(r.limits_speed());
    EXPECT_EQ(Action::NONE, step(60000));
    in.near_home = true;
    EXPECT_EQ(Action::NONE, step());
    EXPECT_EQ(State::HOME, r.get_state());
    // no obstacle and no lost data stops the landing
    in.way = Way::BLOCKED;
    in.data_good = false;
    in.battery_critical = true;
    EXPECT_EQ(Action::NONE, step(60000));
    EXPECT_EQ(State::HOME, r.get_state());
}

// the way must be free for 2 s: the time before that does not count
TEST_F(ReturnRules, FreeTimeInTheWait)
{
    to_wait();
    // the wait is older than 2 s, and the obstacle is there all the time
    EXPECT_EQ(Action::NONE, step(2500));
    in.way = Way::FREE;
    EXPECT_EQ(Action::NONE, step(1000));
    // an obstacle again: the time starts again
    in.way = Way::BLOCKED;
    EXPECT_EQ(Action::NONE, step());
    in.way = Way::FREE;
    // the wait for the climb (5 s) ends in this time: give it more
    in.wait_ms = 60000;
    EXPECT_EQ(Action::NONE, step(1900));
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::CLEAR, r.get_state());
}

TEST_F(ReturnRules, StartNearHome)
{
    in.near_home = true;
    in.way = Way::BLOCKED;
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::HOME, r.get_state());
}

TEST_F(ReturnRules, OneMessageDoesNotStop)
{
    to_clear();
    for (uint8_t i = 0; i < 10; i++) {
        in.way = Way::BLOCKED;
        EXPECT_EQ(Action::NONE, step());
        // the same message again does not count
        for (uint8_t k = 0; k < 9; k++) {
            now++;
            EXPECT_EQ(Action::NONE, r.update(now, in));
        }
        in.way = Way::FREE;
        EXPECT_EQ(Action::NONE, step());
    }
}

TEST_F(ReturnRules, WaitBackClimbTry)
{
    to_wait();
    EXPECT_EQ(Cause::OBSTACLE, r.get_cause());
    EXPECT_TRUE(r.holds());
    EXPECT_FALSE(r.flies_home());
    EXPECT_EQ(0, r.get_tries());
    EXPECT_EQ(Action::NONE, step(4900));
    // back first, then the climb
    EXPECT_EQ(Action::FLY_BACK, step());
    EXPECT_EQ(Goal::BACK, r.goal());
    EXPECT_EQ(1, r.get_tries());
    in.way = Way::FREE;
    EXPECT_EQ(Action::NONE, step(3000));
    in.arrived = true;
    EXPECT_EQ(Action::CLIMB_STEP, step());
    in.way = Way::BLOCKED;
    EXPECT_EQ(Action::NONE, step(12000));
    in.arrived = true;
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(State::WAIT, r.get_state());
    // the second climb: the vehicle left the place of the stop
    EXPECT_EQ(Action::CLIMB_STEP, step(5000));
    EXPECT_EQ(2, r.get_tries());
    in.arrived = true;
    EXPECT_EQ(Action::HOLD, step());
    // the way over the obstacle is free for 2 s
    in.way = Way::FREE;
    EXPECT_EQ(Action::NONE, step(1900));
    EXPECT_EQ(Action::FLY_HOME, step(200));
    EXPECT_EQ(State::CLEAR, r.get_state());
    // the next obstacle: back again
    in.way = Way::BLOCKED;
    EXPECT_EQ(Action::HOLD, step(200));
    EXPECT_EQ(Action::FLY_BACK, step(5000));
}

TEST_F(ReturnRules, ObstacleBehindEndsTheWayBack)
{
    to_wait();
    ASSERT_EQ(Action::FLY_BACK, step(5000));
    EXPECT_EQ(Action::CLIMB_STEP, step(200));
}

TEST_F(ReturnRules, MovementsHaveATimeLimit)
{
    to_wait();
    ASSERT_EQ(Action::FLY_BACK, step(5000));
    in.way = Way::FREE;
    EXPECT_EQ(Action::NONE, step(14900));
    EXPECT_EQ(Action::CLIMB_STEP, step());
    // 10 m: 30 s
    in.way = Way::BLOCKED;
    EXPECT_EQ(Action::NONE, step(29900));
    EXPECT_EQ(Action::HOLD, step());
}

TEST_F(ReturnRules, StandsIsAlmostNoSpeed)
{
    EXPECT_TRUE(Return::stands(0.0f));
    EXPECT_TRUE(Return::stands(0.09f));
    EXPECT_FALSE(Return::stands(0.11f));
    EXPECT_FALSE(Return::stands(10.0f));
}

// The data stops while the vehicle brakes before the obstacle: the state comes at once, the climb after the brake
TEST_F(ReturnRules, LostDataInTheBrake)
{
    to_wait();
    in.stands = false;
    in.data_good = false;
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(State::RISE, r.get_state());
    EXPECT_EQ(Cause::NO_DATA, r.get_cause());
    EXPECT_TRUE(r.holds());
    EXPECT_EQ(Action::NONE, step(80000));
    EXPECT_TRUE(r.holds());
    in.stands = true;
    EXPECT_EQ(Action::CLIMB_ALL, step());
    EXPECT_FALSE(r.holds());
    // the time limit of the climb starts now: 30 m with 1 m/s are 70 s
    EXPECT_EQ(Action::NONE, step(69900));
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::STRAIGHT, r.get_state());
}

TEST_F(ReturnRules, TheBrakeCanEndWithNoClimb)
{
    // good data again: the wait, and no late climb
    to_wait();
    in.stands = false;
    in.data_good = false;
    ASSERT_EQ(Action::HOLD, step());
    in.data_good = true;
    EXPECT_EQ(Action::HOLD, step(3100));
    EXPECT_EQ(State::WAIT, r.get_state());
    in.stands = true;
    EXPECT_EQ(Action::NONE, step());

    // the critical battery lands at once: LAND has the same brake
    SetUp();
    to_wait();
    in.stands = false;
    in.data_good = false;
    ASSERT_EQ(Action::HOLD, step());
    in.battery_critical = true;
    EXPECT_EQ(Action::LAND, step());
    EXPECT_FALSE(r.holds());
    in.stands = true;
    EXPECT_EQ(Action::NONE, step(1000));
}

// a brake that is longer than RTL_OBS_WAIT
TEST_F(ReturnRules, NoTryInTheBrake)
{
    to_wait();
    in.stands = false;
    EXPECT_EQ(Action::NONE, step(8000));
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(0, r.get_tries());
    in.stands = true;
    EXPECT_EQ(Action::FLY_BACK, step());
    EXPECT_EQ(1, r.get_tries());
}

TEST_F(ReturnRules, EachMovementStartsAfterTheBrake)
{
    // an obstacle behind ends the way back
    to_wait();
    ASSERT_EQ(Action::FLY_BACK, step(5000));
    in.stands = false;
    EXPECT_EQ(Action::HOLD, step(200));
    EXPECT_EQ(State::CLIMB, r.get_state());
    EXPECT_EQ(Action::NONE, step(1000));
    in.stands = true;
    EXPECT_EQ(Action::CLIMB_STEP, step());

    // a leg of the companion
    SetUp();
    to_wait();
    in.path_points = 1;
    in.stands = false;
    ASSERT_EQ(Action::HOLD, step());
    in.way = Way::FREE;
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(State::DETOUR, r.get_state());
    EXPECT_TRUE(r.holds());
    EXPECT_EQ(Action::NONE, step(1000));
    in.stands = true;
    EXPECT_EQ(Action::FLY_LEG, step());
    EXPECT_FALSE(r.holds());
    // the data stops in the flight on this leg: the vehicle must brake
    in.stands = false;
    in.data_good = false;
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(State::RISE, r.get_state());
    EXPECT_TRUE(r.holds());
}

TEST_F(ReturnRules, NoTrackNoWayBack)
{
    in.can_go_back = false;
    to_wait();
    EXPECT_EQ(Action::CLIMB_STEP, step(5000));
}

TEST_F(ReturnRules, CeilingAndNoEndWithAGoodBattery)
{
    in.room_m = 1.9f;
    to_wait();
    // no climb: the vehicle holds for hours, and it counts a try each 30 s
    for (uint32_t s = 0; s < 3 * 3600; s++) {
        ASSERT_EQ(Action::NONE, step(1000));
    }
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(255, r.get_tries());
    EXPECT_EQ(0, r.seconds_left());
    // the critical battery ends it
    in.battery_critical = true;
    EXPECT_EQ(Action::LAND, step());
    EXPECT_EQ(State::LANDS, r.get_state());
    EXPECT_EQ(Cause::BATTERY, r.get_cause());
    EXPECT_EQ(Action::NONE, step(10000));
}

TEST_F(ReturnRules, CriticalBatteryInEachStop)
{
    // a flight home does not stop: the failsafe of the vehicle has its own action
    to_clear();
    in.battery_critical = true;
    EXPECT_EQ(Action::NONE, step(10000));
    // but a stop does
    in.way = Way::BLOCKED;
    EXPECT_EQ(Action::HOLD, step(200));
    EXPECT_EQ(Action::LAND, step());

    SetUp();
    to_climb();
    in.battery_critical = true;
    EXPECT_EQ(Action::LAND, step());

    SetUp();
    to_wait();
    ASSERT_EQ(Action::FLY_BACK, step(5000));
    in.battery_critical = true;
    EXPECT_EQ(Action::LAND, step());

    SetUp();
    to_wait();
    in.data_good = false;
    ASSERT_EQ(Action::CLIMB_ALL, step());
    in.battery_critical = true;
    EXPECT_EQ(Action::LAND, step());

    // the way of the companion: before its first leg, and on the leg
    SetUp();
    to_wait();
    in.path_points = 2;
    ASSERT_EQ(Action::HOLD, step());
    in.battery_critical = true;
    EXPECT_EQ(Action::LAND, step());

    SetUp();
    to_wait();
    in.path_points = 2;
    ASSERT_EQ(Action::HOLD, step());
    in.way = Way::FREE;
    ASSERT_EQ(Action::FLY_LEG, step());
    in.battery_critical = true;
    EXPECT_EQ(Action::LAND, step());
    EXPECT_EQ(State::LANDS, r.get_state());

    // the look at the second leg, and the look to home after the last leg
    for (uint8_t legs = 1; legs < 3; legs++) {
        SetUp();
        to_wait();
        in.path_points = legs;
        ASSERT_EQ(Action::HOLD, step());
        in.way = Way::FREE;
        ASSERT_EQ(Action::FLY_LEG, step());
        in.arrived = true;
        ASSERT_EQ(Action::HOLD, step());
        ASSERT_EQ(State::LOOK, r.get_state());
        in.battery_critical = true;
        EXPECT_EQ(Action::LAND, step()) << unsigned(legs);
    }
}

// a return that starts with a critical battery, for example after a lost landing target (PLND_MOV_BATT 1) or with
// BATT_FS_CRT_ACT RTL
TEST_F(ReturnRules, CriticalBatteryWithNoObstacle)
{
    // the way is free: home
    in.battery_critical = true;
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::CLEAR, r.get_state());
    // a direction with no data does not stop the vehicle now
    in.way = Way::NOT_KNOWN;
    EXPECT_EQ(Action::NONE, step(200));
    EXPECT_EQ(State::STRAIGHT, r.get_state());
    EXPECT_EQ(Cause::NOT_KNOWN, r.get_cause());
    EXPECT_EQ(Action::NONE, step(60000));
    EXPECT_EQ(State::STRAIGHT, r.get_state());

    // no data of the way at the start: one look, then home
    SetUp();
    in.battery_critical = true;
    in.way = Way::NOT_KNOWN;
    EXPECT_EQ(Action::NONE, step(7900));
    EXPECT_EQ(State::LOOK, r.get_state());
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::STRAIGHT, r.get_state());

    // no data at all
    SetUp();
    in.battery_critical = true;
    in.data_good = false;
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::STRAIGHT, r.get_state());

    // an obstacle at the start, and one on the way: the vehicle stops, and lands there
    SetUp();
    in.battery_critical = true;
    in.way = Way::BLOCKED;
    EXPECT_EQ(Action::HOLD, step(200));
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(Action::LAND, step());
    SetUp();
    in.battery_critical = true;
    to_wait();
    EXPECT_EQ(Action::LAND, step());
}

// a stop at an obstacle goes before BATT_FS_LOW_ACT and BATT_FS_CRT_ACT, and a flight home does not
TEST_F(ReturnRules, BatteryActionInAStop)
{
    typedef Return::Battery Battery;
    // the look at the start: no obstacle holds the vehicle
    EXPECT_FALSE(r.flies_home());
    EXPECT_EQ(Battery::PARAMETER, r.battery_action(false));
    EXPECT_EQ(Battery::PARAMETER, r.battery_action(true));
    to_clear();
    EXPECT_EQ(Battery::PARAMETER, r.battery_action(false));
    EXPECT_EQ(Battery::PARAMETER, r.battery_action(true));
    SetUp();
    to_wait();
    EXPECT_EQ(Battery::NONE, r.battery_action(false));
    EXPECT_EQ(Battery::LAND, r.battery_action(true));
    SetUp();
    to_climb();
    EXPECT_EQ(Battery::NONE, r.battery_action(false));
    EXPECT_EQ(Battery::LAND, r.battery_action(true));
    // a person selected straight home, and the end of the function
    in.avoid = false;
    ASSERT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(Battery::PARAMETER, r.battery_action(true));
    r.stop();
    EXPECT_EQ(Battery::PARAMETER, r.battery_action(false));
}

TEST_F(ReturnRules, TimeLimitWithNoBatteryEnd)
{
    in.battery_ends = false;
    in.room_m = 1;
    to_wait();
    EXPECT_TRUE(r.has_time_limit());
    // the look and the stop have 0.2 s
    EXPECT_EQ(300, r.seconds_left());
    EXPECT_EQ(Action::NONE, step(299000));
    EXPECT_EQ(1, r.seconds_left());
    // no room for a climb: straight home
    EXPECT_EQ(Action::FLY_HOME, step(1000));
    EXPECT_EQ(State::STRAIGHT, r.get_state());
    EXPECT_EQ(Cause::TIME, r.get_cause());
    EXPECT_EQ(0, r.seconds_left());
    // good data does not start the tries again
    EXPECT_EQ(Action::NONE, step(60000));
    EXPECT_EQ(State::STRAIGHT, r.get_state());

    // with room: it climbs first
    SetUp();
    in.battery_ends = false;
    in.wait_ms = 400000;
    to_wait();
    EXPECT_EQ(Action::CLIMB_ALL, step(300000));
    in.arrived = true;
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(Cause::TIME, r.get_cause());
}

TEST_F(ReturnRules, TimeOfAGoodBatteryDoesNotCount)
{
    in.room_m = 1;
    to_wait();
    EXPECT_EQ(Action::NONE, step(1000000));
    // the battery monitor stops now: the full time starts
    in.battery_ends = false;
    EXPECT_EQ(Action::NONE, step(299900));
    EXPECT_EQ(Action::FLY_HOME, step());
}

TEST_F(ReturnRules, LostDataInFlight)
{
    to_clear();
    in.data_good = false;
    // no stop and no new target
    EXPECT_EQ(Action::NONE, step());
    EXPECT_EQ(State::STRAIGHT, r.get_state());
    EXPECT_EQ(Cause::NO_DATA, r.get_cause());
    EXPECT_FALSE(r.limits_speed());
    in.data_good = true;
    EXPECT_EQ(Action::NONE, step(2900));
    EXPECT_EQ(State::STRAIGHT, r.get_state());
    EXPECT_EQ(Action::NONE, step(200));
    EXPECT_EQ(State::CLEAR, r.get_state());
    // it comes back with an obstacle
    in.data_plausible = false;
    EXPECT_EQ(Action::NONE, step());
    EXPECT_EQ(Cause::NOT_PLAUSIBLE, r.get_cause());
    in.data_plausible = true;
    in.way = Way::BLOCKED;
    EXPECT_EQ(Action::HOLD, step(3100));
    EXPECT_EQ(State::WAIT, r.get_state());
}

TEST_F(ReturnRules, LostDataAtTheStart)
{
    in.data_good = false;
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::STRAIGHT, r.get_state());
}

TEST_F(ReturnRules, LostDataInAStop)
{
    // each stop: climb to the ceiling, then straight home
    for (uint8_t i = 0; i < 4; i++) {
        SetUp();
        if (i == 0) {
            to_wait();
        } else if (i == 1) {
            to_climb();
        } else {
            to_wait();
            in.path_points = 1;
            ASSERT_EQ(Action::HOLD, step());
            if (i == 3) {
                in.way = Way::FREE;
                ASSERT_EQ(Action::FLY_LEG, step());
            }
        }
        in.data_good = false;
        EXPECT_EQ(Action::CLIMB_ALL, step()) << unsigned(i);
        EXPECT_EQ(State::RISE, r.get_state());
        in.arrived = true;
        EXPECT_EQ(Action::FLY_HOME, step());
        EXPECT_EQ(State::STRAIGHT, r.get_state());
        EXPECT_EQ(Cause::NO_DATA, r.get_cause());
    }
    // the climb of 30 m has 70 s at most
    SetUp();
    to_wait();
    in.data_good = false;
    ASSERT_EQ(Action::CLIMB_ALL, step());
    EXPECT_EQ(Action::NONE, step(69900));
    EXPECT_EQ(Action::FLY_HOME, step());
    // the data comes back in the climb: the vehicle tries again
    SetUp();
    to_wait();
    in.data_good = false;
    ASSERT_EQ(Action::CLIMB_ALL, step());
    in.data_good = true;
    EXPECT_EQ(Action::HOLD, step(3100));
    EXPECT_EQ(State::WAIT, r.get_state());
}

// An obstacle stopped the vehicle, the data is not good, and there is no height for a climb: it does not fly to the
// obstacle. It stays in the wait
TEST_F(ReturnRules, NoGoodDataAndNoClimb)
{
    for (const Cause cause : { Cause::NO_DATA, Cause::NOT_PLAUSIBLE, Cause::NOT_KNOWN }) {
        auto no_good_data = [&]() -> void {
            SetUp();
            in.room_m = 1.9f;
            to_wait();
            in.data_good = cause != Cause::NO_DATA;
            in.data_plausible = cause != Cause::NOT_PLAUSIBLE;
            if (cause == Cause::NOT_KNOWN) {
                in.way = Way::NOT_KNOWN;
                // the time of the look
                ASSERT_EQ(Action::NONE, step(7900));
                ASSERT_EQ(Cause::OBSTACLE, r.get_cause());
            }
            const uint32_t start_ms = r.get_state_ms();
            ASSERT_EQ(Action::NONE, step(200));
            ASSERT_EQ(State::WAIT, r.get_state());
            ASSERT_EQ(cause, r.get_cause());
            // the same wait
            ASSERT_EQ(start_ms, r.get_state_ms());
        };
        no_good_data();
        for (uint32_t s = 0; s < 3 * 3600; s++) {
            ASSERT_EQ(Action::NONE, step(1000));
        }
        EXPECT_EQ(State::WAIT, r.get_state());
        EXPECT_EQ(cause, r.get_cause());
        EXPECT_TRUE(r.holds());
        EXPECT_TRUE(r.held());
        EXPECT_EQ(3 | (int(cause) << 4), r.value(Result::NONE) & 0xff);
        // a critical battery lands there
        in.battery_critical = true;
        EXPECT_EQ(Action::LAND, step());

        // a person selects straight home
        no_good_data();
        in.avoid = false;
        EXPECT_EQ(Action::FLY_HOME, step());
        EXPECT_EQ(State::SWITCHED_OFF, r.get_state());

        // Height for a climb: one step of 10 m, less 1 m for the error of the height. A smaller climb does not show that
        // the way is free
        no_good_data();
        in.room_m = 8.9f;
        EXPECT_EQ(Action::NONE, step(60000));
        EXPECT_EQ(State::WAIT, r.get_state());
        in.room_m = 9;
        EXPECT_EQ(Action::CLIMB_ALL, step());
        EXPECT_FLOAT_EQ(9, r.get_climb_m());
        EXPECT_EQ(State::RISE, r.get_state());
        EXPECT_EQ(cause, r.get_cause());

        // good data with the obstacle: the normal wait after 3 s, and the wait has its full time
        no_good_data();
        in.data_good = true;
        in.data_plausible = true;
        in.way = Way::BLOCKED;
        EXPECT_EQ(Action::NONE, step(2900));
        EXPECT_EQ(cause, r.get_cause());
        EXPECT_EQ(Action::NONE, step());
        EXPECT_EQ(Cause::OBSTACLE, r.get_cause());
        in.room_m = 30;
        EXPECT_EQ(Action::NONE, step(4900));
        EXPECT_EQ(Action::FLY_BACK, step());

        // good data and a free way
        no_good_data();
        in.data_good = true;
        in.data_plausible = true;
        in.way = Way::FREE;
        EXPECT_EQ(Action::NONE, step(1900));
        EXPECT_EQ(Action::FLY_HOME, step());
        EXPECT_EQ(State::CLEAR, r.get_state());

        // the battery cannot end it: the time limit
        no_good_data();
        in.battery_ends = false;
        EXPECT_EQ(Action::NONE, step(299900));
        EXPECT_EQ(Action::FLY_HOME, step());
        EXPECT_EQ(State::STRAIGHT, r.get_state());
        EXPECT_EQ(Cause::TIME, r.get_cause());
    }
}

// the height that the climb with no good data needs
TEST_F(ReturnRules, SmallClimbWithNoGoodData)
{
    // some climbs with good data, up to 5 m below the ceiling. Then the data stops
    in.can_go_back = false;
    in.room_m = 25;
    to_wait();
    for (uint8_t i = 0; i < 2; i++) {
        ASSERT_EQ(Action::CLIMB_STEP, step(5000));
        in.room_m -= r.get_climb_m();
        in.arrived = true;
        ASSERT_EQ(Action::HOLD, step());
    }
    ASSERT_FLOAT_EQ(5, in.room_m);
    in.data_good = false;
    EXPECT_EQ(Action::NONE, step(60000));
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(Cause::NO_DATA, r.get_cause());
    // with good data the climb of the rest is permitted: the vehicle looks again after it
    // The wait of 5 s starts after 3 s of good data
    in.data_good = true;
    EXPECT_EQ(Action::NONE, step(7900));
    EXPECT_EQ(Action::CLIMB_STEP, step());
    EXPECT_FLOAT_EQ(5, r.get_climb_m());

    // the data stops with sufficient height: the rest gets small in the climb, and the climb continues to its end
    SetUp();
    to_wait();
    in.data_good = false;
    ASSERT_EQ(Action::CLIMB_ALL, step());
    for (in.room_m = 30; in.room_m > 0.5f; in.room_m -= 1) {
        EXPECT_EQ(Action::NONE, step(1000));
        EXPECT_EQ(State::RISE, r.get_state());
    }
    in.arrived = true;
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::STRAIGHT, r.get_state());

    // a step of 0 is 1 m: AVOID_MARGIN is the limit
    SetUp();
    in.step_m = 0;
    in.room_m = 1.9f;
    to_wait();
    in.data_good = false;
    EXPECT_EQ(Action::NONE, step());
    in.room_m = 2;
    EXPECT_EQ(Action::CLIMB_ALL, step());

    // the time limit has its rule from before: each climb is permitted
    SetUp();
    in.battery_ends = false;
    in.room_m = 5;
    to_wait();
    in.data_good = false;
    EXPECT_EQ(Action::NONE, step(299800));
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(Action::CLIMB_ALL, step(200));
    EXPECT_EQ(Cause::TIME, r.get_cause());
}

// the same from each other part of a stop
TEST_F(ReturnRules, NoGoodDataAndNoClimbInAMovement)
{
    for (uint8_t i = 0; i < 5; i++) {
        SetUp();
        if (i == 0) {
            to_climb();
        } else if (i == 1) {
            to_wait();
            ASSERT_EQ(Action::FLY_BACK, step(5000));
        } else {
            to_wait();
            in.path_points = 1;
            ASSERT_EQ(Action::HOLD, step());
            if (i > 2) {
                in.way = Way::FREE;
                ASSERT_EQ(Action::FLY_LEG, step());
            }
        }
        in.room_m = 1;
        Cause cause = Cause::NO_DATA;
        if (i == 4) {
            // the look to home after the last leg does not see the way
            in.arrived = true;
            in.way = Way::NOT_KNOWN;
            ASSERT_EQ(Action::HOLD, step());
            ASSERT_EQ(State::LOOK, r.get_state());
            EXPECT_EQ(Action::HOLD, step(8000));
            cause = Cause::NOT_KNOWN;
        } else {
            in.data_good = false;
            EXPECT_EQ(Action::HOLD, step()) << unsigned(i);
        }
        EXPECT_EQ(State::WAIT, r.get_state()) << unsigned(i);
        EXPECT_EQ(cause, r.get_cause()) << unsigned(i);
        EXPECT_EQ(Goal::HOME, r.goal());
        in.path_points = 0;
        EXPECT_EQ(Action::NONE, step(60000)) << unsigned(i);
        EXPECT_EQ(State::WAIT, r.get_state()) << unsigned(i);
    }
}

// the way was free before the data stopped: this time does not count
TEST_F(ReturnRules, FreeWayBeforeTheLossDoesNotCount)
{
    in.room_m = 1;
    to_wait();
    in.way = Way::FREE;
    EXPECT_EQ(Action::NONE, step(1500));
    in.data_good = false;
    EXPECT_EQ(Action::NONE, step(10000));
    in.data_good = true;
    EXPECT_EQ(Action::NONE, step(1900));
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(Action::FLY_HOME, step());
}

// the vehicle needs its own data to look at a way of the companion
TEST_F(ReturnRules, NoWayOfTheCompanionWithNoData)
{
    in.room_m = 1;
    EXPECT_FALSE(r.takes_way());
    to_wait();
    EXPECT_TRUE(r.takes_way());
    in.data_good = false;
    EXPECT_EQ(Action::NONE, step());
    EXPECT_FALSE(r.takes_way());
    in.path_points = 1;
    in.data_good = true;
    EXPECT_EQ(Action::NONE, step(2900));
    EXPECT_EQ(Action::HOLD, step(100));
    EXPECT_EQ(State::LOOK, r.get_state());

    // the sensor operates, but it does not see the way to home: a way in a different direction can help
    SetUp();
    in.room_m = 1;
    to_wait();
    in.way = Way::NOT_KNOWN;
    EXPECT_EQ(Action::NONE, step(8100));
    EXPECT_EQ(Cause::NOT_KNOWN, r.get_cause());
    EXPECT_TRUE(r.takes_way());
    in.path_points = 1;
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(State::LOOK, r.get_state());
}

TEST_F(ReturnRules, TextsOfTheWaitWithNoGoodData)
{
    in.room_m = 1;
    to_wait();
    in.data_good = false;
    step();
    const uint32_t start = now;
    EXPECT_STREQ("no data, wait. Way out: straight home", r.text(State::WAIT, false));
    EXPECT_STREQ("no data, wait. Way out: straight home", r.text(State::DETOUR, true));
    EXPECT_TRUE(r.is_warning());
    // it comes again after 60 s
    EXPECT_FALSE(r.remind(start + 59900));
    EXPECT_TRUE(r.remind(start + 60000));
    EXPECT_STREQ("no data, wait. Way out: straight home", r.wait_text());
    in.data_good = true;
    in.data_plausible = false;
    step();
    EXPECT_STREQ("wrong data, wait. Way out: straight home", r.text(State::WAIT, false));
    in.data_plausible = true;
    step(3100);
    EXPECT_STREQ("obstacle data is back, wait", r.text(State::WAIT, false));
    EXPECT_STREQ("obstacle, wait. Way out: straight home", r.wait_text());
    in.way = Way::NOT_KNOWN;
    step(8100);
    EXPECT_STREQ("way not seen, wait. Way out: straight home", r.text(State::WAIT, false));
    // "Return: " and the text must be one message of 50 characters
    EXPECT_LE(strlen("Return: ") + strlen(r.wait_text()), 50U);
}

TEST_F(ReturnRules, DirectionWithNoData)
{
    // the vehicle turns the sensor to the way. Then it flies
    in.way = Way::NOT_KNOWN;
    EXPECT_EQ(Action::NONE, step(7000));
    EXPECT_EQ(State::LOOK, r.get_state());
    in.way = Way::FREE;
    EXPECT_EQ(Action::FLY_HOME, step());
    // it is lost in flight: one message is not sufficient
    in.way = Way::NOT_KNOWN;
    EXPECT_EQ(Action::HOLD, step(200));
    EXPECT_EQ(State::LOOK, r.get_state());
    // no turn helps: straight home, with no climb, because no obstacle was there
    EXPECT_EQ(Action::NONE, step(7900));
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::STRAIGHT, r.get_state());
    EXPECT_EQ(Cause::NOT_KNOWN, r.get_cause());
    // data that does not have the direction does not start the checks again
    EXPECT_EQ(Action::NONE, step(20000));
    EXPECT_EQ(State::STRAIGHT, r.get_state());
    // in a stop: climb first
    SetUp();
    in.wait_ms = 60000;
    to_wait();
    in.way = Way::NOT_KNOWN;
    EXPECT_EQ(Action::CLIMB_ALL, step(8100));
}

TEST_F(ReturnRules, WayOfTheCompanion)
{
    to_wait();
    in.path_points = 2;
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(State::LOOK, r.get_state());
    EXPECT_EQ(Goal::LEG, r.goal());
    EXPECT_EQ(0, r.get_leg());
    in.way = Way::FREE;
    EXPECT_EQ(Action::FLY_LEG, step());
    EXPECT_EQ(State::DETOUR, r.get_state());
    EXPECT_TRUE(r.limits_speed());
    EXPECT_FALSE(r.flies_home());
    EXPECT_EQ(Action::NONE, step(10000));
    in.arrived = true;
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(1, r.get_leg());
    EXPECT_EQ(Action::FLY_LEG, step());
    in.arrived = true;
    EXPECT_EQ(Action::HOLD, step());
    // the last point: now to the return point
    EXPECT_EQ(Goal::HOME, r.goal());
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::CLEAR, r.get_state());
}

TEST_F(ReturnRules, WayThatFails)
{
    // an obstacle on the way
    to_wait();
    in.path_points = 2;
    ASSERT_EQ(Action::HOLD, step());
    in.way = Way::FREE;
    ASSERT_EQ(Action::FLY_LEG, step());
    in.way = Way::BLOCKED;
    in.path_points = 0;
    EXPECT_EQ(Action::HOLD, step(200));
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(Goal::HOME, r.goal());

    // the longest time
    SetUp();
    to_wait();
    in.path_points = 2;
    ASSERT_EQ(Action::HOLD, step());
    in.way = Way::FREE;
    ASSERT_EQ(Action::FLY_LEG, step());
    EXPECT_EQ(Action::NONE, step(119800));
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(State::WAIT, r.get_state());

    // the vehicle looks at the first leg, and the way is not permitted any more
    SetUp();
    to_wait();
    in.path_points = 2;
    ASSERT_EQ(Action::HOLD, step());
    in.path_points = 0;
    in.way = Way::FREE;
    EXPECT_EQ(Action::HOLD, step());
    EXPECT_EQ(State::WAIT, r.get_state());
    EXPECT_EQ(Goal::HOME, r.goal());

    // a direction with no data: turn the sensor, and then the wait
    SetUp();
    to_wait();
    in.path_points = 2;
    in.way = Way::NOT_KNOWN;
    ASSERT_EQ(Action::HOLD, step());
    EXPECT_EQ(Action::HOLD, step(8000));
    EXPECT_EQ(State::WAIT, r.get_state());
}

// the time limits come from the speeds of the vehicle and from the distances
TEST_F(ReturnRules, TimesOfTheVehicle)
{
    EXPECT_EQ(15000U, Return::travel_ms(5, 2));
    EXPECT_EQ(30000U, Return::travel_ms(10, 1));
    EXPECT_EQ(18000U, Return::travel_ms(10, 2.5f));
    EXPECT_EQ(10000U, Return::travel_ms(-3, 2));
    // a speed of 0 has an end too
    EXPECT_NEAR(Return::travel_ms(10, 0), 210000, 10);
    // 60 deg/s is the default of ATC_RATE_WPY_MAX. A slow vehicle gets more time
    EXPECT_NEAR(Return::look_ms(radians(60)), 8000, 2);
    EXPECT_NEAR(Return::look_ms(radians(15)), 17000, 2);
    EXPECT_LT(Return::look_ms(0), 70000U);
    EXPECT_FLOAT_EQ(Return::home_m(2, 2), 5);
    EXPECT_FLOAT_EQ(Return::home_m(6, 3), 9);

    // the flight back with 0.5 m/s: 5 m need 10 s, and the limit is 30 s
    in.back_speed_ms = 0.5f;
    to_wait();
    ASSERT_EQ(Action::FLY_BACK, step(5000));
    in.way = Way::FREE;
    EXPECT_EQ(Action::NONE, step(29900));
    EXPECT_EQ(Action::CLIMB_STEP, step());
    // the climb with 0.5 m/s: 50 s
    SetUp();
    in.climb_speed_ms = 0.5f;
    in.can_go_back = false;
    to_wait();
    ASSERT_EQ(Action::CLIMB_STEP, step(5000));
    EXPECT_EQ(Action::NONE, step(49900));
    EXPECT_EQ(Action::HOLD, step());

    // the range of the data makes the flight back slower than AVOID_BACKUP_SPD
    SetUp();
    in.speed_ms = 0.5f;
    to_wait();
    ASSERT_EQ(Action::FLY_BACK, step(5000));
    in.way = Way::FREE;
    EXPECT_EQ(Action::NONE, step(29900));
    EXPECT_EQ(Action::CLIMB_STEP, step());

    // a slow turn: the look has more time
    SetUp();
    in.look_ms = 17000;
    in.way = Way::NOT_KNOWN;
    EXPECT_EQ(Action::NONE, step(16900));
    EXPECT_EQ(Action::FLY_HOME, step());
    EXPECT_EQ(State::STRAIGHT, r.get_state());
}

// The climbs with each RTL_OBS_STEP and each RTL_OBS_CLIMB: they come to the ceiling, and never above it
TEST_F(ReturnRules, StepAndCeiling)
{
    for (const float ceiling : { 0.0f, 1.0f, 1.9f, 2.0f, 5.0f, 12.0f, 30.0f, 100.0f }) {
        for (const float step_m : { -5.0f, 0.0f, 1.0f, 3.0f, 10.0f, 29.0f, 30.0f, 31.0f, 1000.0f }) {
            for (const float min_m : { 1.0f, 2.0f, 10.0f }) {
                SetUp();
                in.can_go_back = false;
                in.step_m = step_m;
                in.climb_min_m = min_m;
                in.room_m = ceiling;
                to_wait();
                float height = 0;
                uint16_t climbs = 0;
                for (uint16_t s = 0; s < 1500; s++) {
                    if (step(1000) == Action::CLIMB_STEP) {
                        ASSERT_GE(r.get_climb_m(), 1.0f) << ceiling << " " << step_m << " " << min_m;
                        height += r.get_climb_m();
                        in.room_m = ceiling - height;
                        in.arrived = true;
                        climbs++;
                    }
                }
                EXPECT_NEAR(height, ceiling < min_m ? 0 : ceiling, 0.01f) << ceiling << " " << step_m << " " << min_m;
                if (step_m >= ceiling && ceiling >= min_m) {
                    EXPECT_EQ(1, climbs) << ceiling << " " << step_m << " " << min_m;
                }
                EXPECT_EQ(State::WAIT, r.get_state());
            }
        }
    }
    // the rise to the ceiling does not use the step
    SetUp();
    to_wait();
    in.data_good = false;
    ASSERT_EQ(Action::CLIMB_ALL, step());
    EXPECT_FLOAT_EQ(30, r.get_climb_m());
}

TEST_F(ReturnRules, WrongWaysDoNotStopTheClimbs)
{
    // the companion proposes a way with an obstacle at each time
    to_wait();
    in.path_points = 1;
    bool climbs = false;
    for (uint16_t i = 0; i < 300 && !climbs; i++) {
        now += 100;
        in.messages++;
        const Action a = r.update(now, in);
        climbs = a == Action::FLY_BACK || a == Action::CLIMB_STEP;
        // a new way needs some loops for its checks
        in.path_points = i % 5 == 0 ? 1 : 0;
    }
    EXPECT_TRUE(climbs);
}

TEST_F(ReturnRules, StraightHomeOfThePilot)
{
    for (uint8_t i = 0; i < 4; i++) {
        SetUp();
        Action expected = Action::FLY_HOME;
        if (i == 0) {
            to_clear();
            expected = Action::NONE;
        } else if (i == 1) {
            to_wait();
        } else if (i == 2) {
            to_climb();
        } else {
            to_wait();
            in.data_good = false;
            ASSERT_EQ(Action::CLIMB_ALL, step());
            in.data_good = true;
        }
        in.avoid = false;
        in.way = Way::BLOCKED;
        EXPECT_EQ(expected, step()) << unsigned(i);
        EXPECT_EQ(State::SWITCHED_OFF, r.get_state());
        EXPECT_FALSE(r.limits_speed());
        // it applies to the end of the return
        in.battery_critical = true;
        in.data_good = false;
        EXPECT_EQ(Action::NONE, step(60000));
        EXPECT_EQ(State::SWITCHED_OFF, r.get_state());
    }
    // on again: the checks start after 3 s of good data
    in.avoid = true;
    in.data_good = true;
    in.battery_critical = false;
    in.way = Way::FREE;
    EXPECT_EQ(Action::NONE, step(2900));
    EXPECT_EQ(State::STRAIGHT, r.get_state());
    EXPECT_EQ(Action::NONE, step(300));
    EXPECT_EQ(State::CLEAR, r.get_state());
}

TEST_F(ReturnRules, Value)
{
    in.battery_ends = false;
    to_wait();
    // state 3, cause 1, way 5, try 0, 300 s
    EXPECT_EQ(3 | (1 << 4) | (5 << 8) | (300 << 20), r.value(Result::NOT_NEARER));
    in.battery_ends = true;
    ASSERT_EQ(Action::FLY_BACK, step(5000));
    EXPECT_EQ(5 | (1 << 4) | (1 << 12), r.value(Result::NONE));
    // the contract
    EXPECT_EQ(1, int(State::CLEAR));
    EXPECT_EQ(2, int(State::LOOK));
    EXPECT_EQ(4, int(State::DETOUR));
    EXPECT_EQ(6, int(State::CLIMB));
    EXPECT_EQ(7, int(State::RISE));
    EXPECT_EQ(8, int(State::STRAIGHT));
    EXPECT_EQ(9, int(State::SWITCHED_OFF));
    EXPECT_EQ(10, int(State::HOME));
    EXPECT_EQ(11, int(State::LANDS));
    EXPECT_EQ(2, int(Cause::NO_DATA));
    EXPECT_EQ(3, int(Cause::NOT_KNOWN));
    EXPECT_EQ(4, int(Cause::NOT_PLAUSIBLE));
    EXPECT_EQ(5, int(Cause::SWITCH));
    EXPECT_EQ(6, int(Cause::TIME));
    EXPECT_EQ(7, int(Cause::BATTERY));
    EXPECT_EQ(1, int(Result::ACCEPTED));
    EXPECT_EQ(2, int(Result::FORM));
    EXPECT_EQ(3, int(Result::HEIGHT));
    EXPECT_EQ(4, int(Result::LENGTH));
    EXPECT_EQ(6, int(Result::FENCE));
    EXPECT_EQ(7, int(Result::WAY));
}

TEST_F(ReturnRules, Texts)
{
    // each stop has a text. The text of lost data comes one time
    to_clear();
    EXPECT_TRUE(r.text(State::LOOK, false) == nullptr);
    in.way = Way::BLOCKED;
    step(200);
    EXPECT_STREQ("obstacle, wait. Way out: straight home", r.text(State::CLEAR, false));
    EXPECT_STREQ("way around is not free, wait", r.text(State::LOOK, true));
    EXPECT_TRUE(r.text(State::CLIMB, false) == nullptr);
    EXPECT_TRUE(r.is_warning());
    in.data_good = false;
    step();
    EXPECT_STREQ("no obstacle data, straight home", r.text(State::WAIT, false));
    in.arrived = true;
    step();
    EXPECT_EQ(State::STRAIGHT, r.get_state());
    EXPECT_TRUE(r.text(State::RISE, false) == nullptr);
    in.data_good = true;
    in.way = Way::FREE;
    step(3200);
    EXPECT_EQ(State::CLEAR, r.get_state());
    EXPECT_STREQ("obstacle data is back", r.text(State::STRAIGHT, false));
    EXPECT_STREQ("way is free", r.text(State::WAIT, false));
    EXPECT_FALSE(r.is_warning());
    in.data_plausible = false;
    step();
    EXPECT_STREQ("wrong obstacle data, straight home", r.text(State::CLEAR, false));
    in.avoid = false;
    step();
    EXPECT_STREQ("straight home, no avoidance", r.text(State::STRAIGHT, false));
}

TEST_F(ReturnRules, TextOfTheWaitComesAgain)
{
    to_clear();
    EXPECT_FALSE(r.remind(now + 100000));
    in.way = Way::BLOCKED;
    ASSERT_EQ(Action::HOLD, step(200));
    const uint32_t start = now;
    // in each part of the stop: the wait, the way back, the climb
    std::vector<uint32_t> texts;
    for (uint16_t i = 0; i < 2000; i++) {
        step();
        if (r.remind(now)) {
            texts.push_back(now - start);
        }
    }
    ASSERT_EQ(3U, texts.size());
    EXPECT_EQ(60000U, texts[0]);
    EXPECT_EQ(120000U, texts[1]);
    EXPECT_EQ(180000U, texts[2]);
    // the climb to the flight straight home has its own text
    in.data_good = false;
    ASSERT_EQ(Action::CLIMB_ALL, step());
    EXPECT_FALSE(r.remind(now + 100000));
}

TEST_F(ReturnRules, NoWayTextOneTime)
{
    in.room_m = 0;
    to_wait();
    uint8_t texts = 0;
    for (uint16_t i = 0; i < 2000; i++) {
        const uint8_t tries = r.get_tries();
        step();
        texts += r.no_way_left(tries) ? 1 : 0;
    }
    EXPECT_EQ(1, texts);
    EXPECT_GT(r.get_tries(), 5);
}

// Random inputs: with no battery end, the time of the stops has a limit. A
// critical battery ends each stop
TEST_F(ReturnRules, EachStateHasAnEnd)
{
    uint32_t seed = 1;
    auto random = [&seed](uint32_t below) {
        seed = seed * 1103515245U + 12345U;
        return (seed >> 16) % below;
    };
    for (uint16_t run = 0; run < 200; run++) {
        SetUp();
        in.battery_ends = false;
        uint32_t away_ms = 0;
        for (uint32_t t = 0; t < 1200000; t += 100) {
            if (random(20) == 0) {
                in.way = Way(random(3));
            }
            if (random(200) == 0) {
                in.data_good = random(4) != 0;
            }
            if (random(200) == 0) {
                in.data_plausible = random(8) != 0;
            }
            in.arrived = random(60) == 0;
            in.stands = random(3) != 0;
            in.path_points = random(40) == 0 ? 1 + random(5) : 0;
            in.can_go_back = random(2) == 0;
            in.room_m = random(35);
            now += 100;
            in.messages++;
            r.update(now, in);
            // the rise to the ceiling has its own time limit
            away_ms += r.flies_home() || r.get_state() == State::RISE ? 0 : 100;
        }
        EXPECT_LE(away_ms, 300100U) << run;
        in.battery_critical = true;
        if (r.held()) {
            in.near_home = false;
            EXPECT_EQ(Action::LAND, r.update(now + 100, in));
        }
        EXPECT_GT(away_ms, 0U);
    }
}

AP_GTEST_MAIN()
