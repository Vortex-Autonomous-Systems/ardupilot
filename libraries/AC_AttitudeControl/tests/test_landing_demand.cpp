/*
  The descent demand of the land detector.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_AttitudeControl/AC_LandingDemand.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static constexpr uint32_t DT_MS = 10;           // 100 Hz
static constexpr uint32_t LANDING_MS = 1000;    // the landing time
static constexpr uint32_t START_MS = 100000;

// a vehicle with all signs of a landing, at a height of 50 m, with no demand.
// Its mode states that a descent is a landing
class Vehicle {
public:
    AC_LandingDemand rule;
    AC_LandingDemand::Input in {};
    bool complete = false;

    Vehicle()
    {
        in.now_ms = START_MS;
        in.count_limit = LANDING_MS / DT_MS;
        in.controller_active = true;
        in.landing_stated = true;
        in.height_m = 50.0f;
        in.signs = true;
        in.motors_low = true;
        in.landing_ms = LANDING_MS;
        in.mix_at_min = true;
        in.slow_permitted = true;
    }

    void step()
    {
        in.now_ms += DT_MS;
        complete = rule.update(in);
    }

    // Returns the time to the landing, or time_ms + 1 for no landing
    uint32_t run(uint32_t time_ms)
    {
        const uint32_t start_ms = in.now_ms;
        while (in.now_ms - start_ms < time_ms) {
            step();
            if (complete) {
                return in.now_ms - start_ms;
            }
        }
        return time_ms + 1;
    }
    bool lands_in(uint32_t time_ms) { return run(time_ms) <= time_ms; }

    // the motors are not at the lower limit for this time
    void absent(uint32_t time_ms)
    {
        in.motors_low = false;
        EXPECT_FALSE(lands_in(time_ms));
        in.motors_low = true;
    }

    // a descent with no sign of a landing, then its end
    void descend()
    {
        in.signs = false;
        in.vel_desired_ms = -1.5f;
        EXPECT_FALSE(lands_in(2000));
        in.vel_desired_ms = 0.0f;
        in.signs = true;
    }
};

TEST(LandingDemand, ADescentLandsAfterTheLandingTime)
{
    Vehicle v;
    v.in.slow_permitted = false;
    v.in.vel_desired_ms = -0.5f;
    // the limit of the count, and one more loop
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));
    EXPECT_TRUE(v.rule.landing_permitted());
    EXPECT_FALSE(v.rule.slow_runs());
}

TEST(LandingDemand, TheLandingTimeIsAnArgument)
{
    Vehicle v;
    v.in.count_limit = 300;
    v.in.vel_desired_ms = -0.5f;
    EXPECT_EQ(3000U + DT_MS, v.run(5000));
}

TEST(LandingDemand, EachSignIsNecessary)
{
    Vehicle v;
    v.in.vel_desired_ms = -0.5f;
    v.in.signs = false;
    EXPECT_FALSE(v.lands_in(30000));
    v.in.signs = true;
    v.in.mix_at_min = false;
    EXPECT_FALSE(v.lands_in(30000));
}

TEST(LandingDemand, AnInterruptionStartsTheTimeAgain)
{
    Vehicle v;
    v.in.vel_desired_ms = -0.5f;
    EXPECT_FALSE(v.lands_in(900));
    v.in.mix_at_min = false;
    v.step();
    v.in.mix_at_min = true;
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));
}

TEST(LandingDemand, TheLowestDemand)
{
    // the desired speed decays after a descent
    Vehicle hold;
    hold.in.slow_permitted = false;
    hold.in.vel_desired_ms = -0.049f;
    EXPECT_FALSE(hold.lands_in(60000));
    EXPECT_FALSE(hold.rule.landing_permitted());
    EXPECT_FALSE(hold.rule.contact_permitted(false));

    // precision landing demands 0.1 m/s
    Vehicle land;
    land.in.slow_permitted = false;
    land.in.vel_desired_ms = -0.051f;
    EXPECT_TRUE(land.lands_in(1100));
    EXPECT_TRUE(land.rule.contact_permitted(false));

    Vehicle climb;
    climb.in.slow_permitted = false;
    climb.in.vel_desired_ms = 1.0f;
    EXPECT_FALSE(climb.lands_in(60000));
}

TEST(LandingDemand, AHoldAfterADescentDoesNotLand)
{
    // the signs start more than 2 s after the end of the demand
    Vehicle v;
    v.in.slow_permitted = false;
    v.descend();
    v.in.signs = false;
    EXPECT_FALSE(v.lands_in(2100));
    v.in.signs = true;
    EXPECT_FALSE(v.lands_in(120000));
}

TEST(LandingDemand, TheDemandContinuesForThreeSeconds)
{
    Vehicle v;
    v.in.slow_permitted = false;
    v.descend();
    v.in.signs = false;
    EXPECT_FALSE(v.lands_in(2980));
    EXPECT_TRUE(v.rule.landing_permitted());
    v.step();
    EXPECT_TRUE(v.rule.landing_permitted());
    v.step();
    EXPECT_FALSE(v.rule.landing_permitted());

    // a touchdown at the end of the demand
    Vehicle touchdown;
    touchdown.in.slow_permitted = false;
    touchdown.descend();
    EXPECT_EQ(LANDING_MS + DT_MS, touchdown.run(5000));
}

TEST(LandingDemand, ADescentWithNoStatementOfTheModeDoesNotLand)
{
    // a mode that states nothing: an updraft lifts the vehicle, and the controller demands a descent
    EXPECT_FALSE(AC_LandingDemand::Input{}.landing_stated);
    Vehicle v;
    v.in.landing_stated = false;
    v.in.slow_permitted = false;
    v.in.vel_desired_ms = -1.5f;
    EXPECT_FALSE(v.lands_in(120000));
    EXPECT_FALSE(v.rule.landing_permitted());
    // the rule of the ground contact uses the demand of the controller
    EXPECT_TRUE(v.rule.contact_permitted(false));

    // the same vehicle on the ground: the height stays constant
    v.in.slow_permitted = true;
    v.step();
    EXPECT_TRUE(v.rule.slow_runs());
    EXPECT_EQ(10000U, v.run(20000));

    // or a rangefinder shows the ground
    Vehicle ground;
    ground.in.landing_stated = false;
    ground.in.vel_desired_ms = -1.5f;
    ground.in.ground_shown = true;
    EXPECT_EQ(LANDING_MS + DT_MS, ground.run(5000));

    // then the mode states a landing
    Vehicle land;
    land.in.landing_stated = false;
    land.in.slow_permitted = false;
    land.in.vel_desired_ms = -1.5f;
    EXPECT_FALSE(land.lands_in(5000));
    land.in.landing_stated = true;
    EXPECT_EQ(LANDING_MS + DT_MS, land.run(5000));
}

TEST(LandingDemand, TheStatementAloneIsNoDemand)
{
    Vehicle v;
    v.in.slow_permitted = false;
    EXPECT_FALSE(v.lands_in(60000));
    // it does not continue until a later descent
    v.in.landing_stated = false;
    v.in.vel_desired_ms = -1.5f;
    EXPECT_FALSE(v.lands_in(60000));
}

TEST(LandingDemand, TheStatementContinuesUntilTheEndOfTheDescent)
{
    // the stick goes to the centre, and the desired speed decays for some seconds
    Vehicle v;
    v.in.slow_permitted = false;
    v.in.vel_desired_ms = -1.5f;
    v.in.signs = false;
    v.step();
    v.in.landing_stated = false;
    v.in.vel_desired_ms = -0.3f;
    EXPECT_FALSE(v.lands_in(5000));
    v.in.signs = true;
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));

    // one loop with no descent ends it
    Vehicle end;
    end.in.slow_permitted = false;
    end.in.vel_desired_ms = -1.5f;
    end.in.signs = false;
    end.step();
    end.in.landing_stated = false;
    end.in.vel_desired_ms = 0.0f;
    end.step();
    end.in.vel_desired_ms = -1.5f;
    EXPECT_FALSE(end.lands_in(3000));
    end.in.signs = true;
    EXPECT_FALSE(end.lands_in(60000));
}

TEST(LandingDemand, AModeChangeEndsTheStatementAndTheTarget)
{
    Vehicle v;
    v.in.slow_permitted = false;
    v.in.vel_desired_ms = -1.5f;
    v.in.signs = false;
    v.step();
    v.rule.mode_changed();
    v.in.landing_stated = false;
    EXPECT_FALSE(v.lands_in(3000));
    v.in.signs = true;
    EXPECT_FALSE(v.lands_in(60000));

    // the vehicle was at a target before the change
    Vehicle target;
    target.in.slow_permitted = false;
    target.in.has_target = true;
    target.step();
    target.rule.mode_changed();
    target.in.above_target_m = 5.0f;
    target.in.vel_desired_ms = -0.5f;
    EXPECT_TRUE(target.lands_in(1100));
}

TEST(LandingDemand, APauseDoesNotEndTheTarget)
{
    Vehicle v;
    v.in.slow_permitted = false;
    v.in.has_target = true;
    v.step();
    // a pause has no statement and no target
    v.in.landing_stated = false;
    v.in.has_target = false;
    v.step();
    // an updraft lifted the vehicle, and the same target comes again
    v.in.landing_stated = true;
    v.in.has_target = true;
    v.in.above_target_m = 8.0f;
    v.in.vel_desired_ms = -1.5f;
    EXPECT_FALSE(v.lands_in(60000));
}

TEST(LandingDemand, ADescentAfterALongHoldNeedsTheFullTime)
{
    // the signs are true for a long time, then a descent starts
    Vehicle v;
    v.in.slow_permitted = false;
    EXPECT_FALSE(v.lands_in(60000));
    v.in.vel_desired_ms = -1.0f;
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));
}

TEST(LandingDemand, WithoutTheControllerTheSignsAreSufficient)
{
    // STABILIZE and ACRO
    Vehicle v;
    v.in.controller_active = false;
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));
    EXPECT_FALSE(v.rule.slow_runs());

    // the signs with the mix are necessary
    Vehicle mix;
    mix.in.controller_active = false;
    mix.in.mix_at_min = false;
    EXPECT_FALSE(mix.lands_in(30000));
}

TEST(LandingDemand, SlowLandingAfterTenSeconds)
{
    Vehicle v;
    v.step();
    EXPECT_TRUE(v.rule.slow_runs());
    EXPECT_EQ(10000U, v.run(20000));

    // the throttle mix is not a condition
    Vehicle mix;
    mix.in.mix_at_min = false;
    mix.step();
    EXPECT_EQ(10000U, mix.run(20000));
}

TEST(LandingDemand, SlowLandingNeedsEachSign)
{
    Vehicle v;
    EXPECT_FALSE(v.lands_in(9000));
    v.in.signs = false;
    v.step();
    EXPECT_FALSE(v.rule.slow_runs());
    v.in.signs = true;
    v.step();
    EXPECT_EQ(10000U, v.run(20000));
}

TEST(LandingDemand, SlowLandingOnlyWithNoDemand)
{
    // the usual landing has the decision while there is a demand
    Vehicle v;
    v.in.mix_at_min = false;
    v.in.vel_desired_ms = -0.5f;
    EXPECT_FALSE(v.lands_in(60000));
    EXPECT_FALSE(v.rule.slow_runs());
    v.in.vel_desired_ms = 0.0f;
    v.step();
    EXPECT_EQ(10000U, v.run(20000));
}

TEST(LandingDemand, SlowLandingNotInAPayloadRelease)
{
    Vehicle v;
    v.in.slow_permitted = false;
    EXPECT_FALSE(v.lands_in(120000));
    v.in.slow_permitted = true;
    v.step();
    EXPECT_EQ(10000U, v.run(20000));
}

TEST(LandingDemand, SlowLandingNeedsAConstantHeight)
{
    // 0.45 m in 10 s, up or down
    for (const float speed_ms : {0.045f, -0.045f}) {
        Vehicle v;
        bool landed = false;
        for (uint32_t i = 0; i < 1100 && !landed; i++) {
            v.in.height_m += speed_ms * DT_MS * 0.001f;
            v.step();
            landed = v.complete;
        }
        EXPECT_TRUE(landed);
    }
    // 0.55 m in 10 s: the time starts again each time
    for (const float speed_ms : {0.055f, -0.055f}) {
        Vehicle v;
        for (uint32_t i = 0; i < 12000; i++) {
            v.in.height_m += speed_ms * DT_MS * 0.001f;
            v.step();
            ASSERT_FALSE(v.complete) << i;
        }
        EXPECT_TRUE(v.rule.slow_runs());
    }
}

TEST(LandingDemand, SlowLandingStartsAgainAtTheNewHeight)
{
    Vehicle v;
    EXPECT_FALSE(v.lands_in(9000));
    v.in.height_m += 0.6f;
    v.step();
    EXPECT_EQ(10000U, v.run(20000));
}

TEST(LandingDemand, ATargetThatTheVehicleHoldsGivesNoLanding)
{
    Vehicle v;
    v.in.slow_permitted = false;
    v.in.has_target = true;
    v.in.target_m = 50.0f;
    v.in.above_target_m = 0.2f;
    v.in.signs = false;
    EXPECT_FALSE(v.lands_in(5000));

    // the updraft lifts the vehicle, and the controller demands a descent
    v.in.signs = true;
    v.in.above_target_m = 8.0f;
    v.in.vel_desired_ms = -1.5f;
    EXPECT_FALSE(v.lands_in(120000));
    EXPECT_FALSE(v.rule.landing_permitted());
    // the rule of the ground contact uses the demand of the controller
    EXPECT_TRUE(v.rule.contact_permitted(false));

    // a new target below: the vehicle descends to land
    v.in.target_m = -2.0f;
    v.in.above_target_m = 52.0f;
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));
}

TEST(LandingDemand, ATargetBelowTheGroundLands)
{
    Vehicle v;
    v.in.slow_permitted = false;
    v.in.has_target = true;
    v.in.target_m = -0.31f;
    v.in.above_target_m = 0.31f;
    v.in.vel_desired_ms = -0.3f;
    EXPECT_TRUE(v.lands_in(1100));

    // the target is almost at the ground: no demand for a landing
    Vehicle near;
    near.in.slow_permitted = false;
    near.in.has_target = true;
    near.in.target_m = -0.29f;
    near.in.above_target_m = 0.29f;
    near.in.vel_desired_ms = -0.3f;
    EXPECT_FALSE(near.lands_in(60000));

    // the estimate of the vehicle can also be below the target
    Vehicle below;
    below.in.slow_permitted = false;
    below.in.has_target = true;
    below.in.target_m = 0.31f;
    below.in.above_target_m = -0.31f;
    below.in.vel_desired_ms = -0.3f;
    EXPECT_TRUE(below.lands_in(1100));
}

TEST(LandingDemand, TheSameTargetAgainIsNotANewTarget)
{
    Vehicle v;
    v.in.slow_permitted = false;
    v.in.has_target = true;
    v.in.target_m = 50.0f;
    v.in.above_target_m = 0.0f;
    v.step();
    v.in.above_target_m = 8.0f;
    v.in.vel_desired_ms = -1.5f;
    v.in.target_m = 50.09f;
    EXPECT_FALSE(v.lands_in(5000));
    v.in.target_m = 49.91f;
    EXPECT_FALSE(v.lands_in(5000));
    v.in.target_m = 49.89f;
    EXPECT_TRUE(v.lands_in(1100));
}

TEST(LandingDemand, TheRuleEndsWithTheTarget)
{
    // a position target, then a velocity target
    Vehicle v;
    v.in.slow_permitted = false;
    v.in.has_target = true;
    v.in.target_m = 50.0f;
    v.step();
    v.in.has_target = false;
    v.in.vel_desired_ms = -0.5f;
    EXPECT_TRUE(v.lands_in(1100));

    // no target: its values have no effect
    Vehicle no_target;
    no_target.in.slow_permitted = false;
    no_target.in.target_m = 0.0f;
    no_target.in.above_target_m = 0.0f;
    no_target.in.vel_desired_ms = -0.5f;
    EXPECT_TRUE(no_target.lands_in(1100));
}

TEST(LandingDemand, AHeldTargetOnTheGroundLandsSlowly)
{
    // the target is at the ground: no demand for a landing, but the vehicle does not move
    Vehicle v;
    v.in.has_target = true;
    v.in.target_m = 0.0f;
    v.in.above_target_m = 0.0f;
    v.in.vel_desired_ms = -0.3f;
    v.step();
    EXPECT_EQ(10000U, v.run(20000));
}

TEST(LandingDemand, GroundContactStartsOnlyInADescent)
{
    Vehicle v;
    v.in.slow_permitted = false;
    v.step();
    EXPECT_FALSE(v.rule.contact_permitted(false));
    EXPECT_FALSE(v.rule.contact_permitted(true));

    v.descend();
    v.step();
    // the demand is at its end: a contact continues, and no contact starts
    EXPECT_FALSE(v.rule.contact_permitted(false));
    EXPECT_TRUE(v.rule.contact_permitted(true));
    v.in.signs = false;
    v.run(2980);
    EXPECT_TRUE(v.rule.contact_permitted(true));
    v.step();
    EXPECT_FALSE(v.rule.contact_permitted(true));
}

TEST(LandingDemand, TheGroundReadingLandsWithNoDemand)
{
    Vehicle v;
    v.in.ground_shown = true;
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));

    // the throttle mix is not a condition
    Vehicle mix;
    mix.in.ground_shown = true;
    mix.in.mix_at_min = false;
    EXPECT_EQ(LANDING_MS + DT_MS, mix.run(5000));

    // the signs are necessary
    Vehicle signs;
    signs.in.ground_shown = true;
    signs.in.signs = false;
    EXPECT_FALSE(signs.lands_in(60000));

    // a payload place that releases its load does not land
    Vehicle release;
    release.in.ground_shown = true;
    release.in.slow_permitted = false;
    EXPECT_FALSE(release.lands_in(60000));

    // the rule is for the modes with the vertical controller
    Vehicle manual;
    manual.in.ground_shown = true;
    manual.in.controller_active = false;
    manual.in.mix_at_min = false;
    EXPECT_FALSE(manual.lands_in(60000));
}

TEST(LandingDemand, TheGroundReadingStaysTrueForTheLandingTime)
{
    // a hold at 1.5 m in an updraft: the reading is not the ground
    Vehicle v;
    v.in.mix_at_min = false;
    EXPECT_FALSE(v.lands_in(5000));
    v.in.ground_shown = true;
    EXPECT_FALSE(v.lands_in(900));
    v.in.ground_shown = false;
    v.step();
    v.in.ground_shown = true;
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(3000));

    // after a reset too
    v.rule.reset();
    EXPECT_FALSE(v.lands_in(900));
    v.rule.reset();
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(3000));
}

TEST(LandingDemand, AResetEndsTheDemandAndTheTimes)
{
    Vehicle v;
    v.in.vel_desired_ms = -0.5f;
    v.run(900);
    EXPECT_TRUE(v.rule.contact_permitted(true));
    v.rule.reset();
    EXPECT_FALSE(v.rule.contact_permitted(true));
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));

    // the demand before the reset gives no landing after it
    v.rule.reset();
    v.in.vel_desired_ms = 0.0f;
    v.in.slow_permitted = false;
    EXPECT_FALSE(v.lands_in(5000));

    // the statement before the reset also ends
    Vehicle stated;
    stated.in.slow_permitted = false;
    stated.in.vel_desired_ms = -0.5f;
    stated.step();
    stated.rule.reset();
    stated.in.landing_stated = false;
    EXPECT_FALSE(stated.lands_in(60000));

    Vehicle slow;
    slow.run(9000);
    slow.rule.reset();
    EXPECT_FALSE(slow.rule.slow_runs());
    slow.step();
    EXPECT_EQ(10000U, slow.run(20000));

    // the vehicle can hold a target again after a takeoff from it
    Vehicle target;
    target.in.has_target = true;
    target.step();
    target.rule.reset();
    target.in.above_target_m = 5.0f;
    target.in.vel_desired_ms = -0.5f;
    EXPECT_TRUE(target.lands_in(1100));
}

TEST(LandingDemand, TheHeightChangeOfTheLandingTime)
{
    Vehicle v;
    v.in.vel_desired_ms = -0.5f;
    v.step();
    EXPECT_FLOAT_EQ(0.0f, v.rule.get_height_change_m());
    v.in.height_m -= 0.25f;
    v.step();
    EXPECT_FLOAT_EQ(-0.25f, v.rule.get_height_change_m());
    EXPECT_TRUE(v.lands_in(1100));
    // the log of the landing comes after the reset
    v.rule.reset();
    EXPECT_FLOAT_EQ(-0.25f, v.rule.get_height_change_m());

    Vehicle slow;
    slow.step();
    slow.in.height_m += 0.375f;     // this sum is exact in a float
    slow.step();
    EXPECT_FLOAT_EQ(0.375f, slow.rule.get_height_change_m());
    slow.in.signs = false;
    slow.step();
    EXPECT_FLOAT_EQ(0.0f, slow.rule.get_height_change_m());
}

TEST(LandingDemand, TheTimeCanStartAgainAtZero)
{
    Vehicle v;
    v.in.now_ms = UINT32_MAX - 1500;
    v.in.mix_at_min = false;
    v.descend();
    EXPECT_EQ(10000U + DT_MS, v.run(20000));

    // no demand since the start
    Vehicle start;
    start.in.now_ms = 0;
    start.in.slow_permitted = false;
    EXPECT_FALSE(start.lands_in(2900));
    EXPECT_FALSE(start.rule.landing_permitted());
}

// A touchdown in the simulator, from its onboard log: the times in which the
// motors were not at the lower limit, in ms after the ground contact. The
// throttle was 0.000 and the vehicle did not move. The log has at most one
// record in 20 ms, so an absence can be shorter than its value here
struct Period {
    uint32_t start_ms;
    uint32_t time_ms;
};
static const Period TOUCHDOWN[] = {
    {1000, 30}, {1050, 40}, {1110, 30}, {1180, 30}, {1270, 20}, {1340, 20}, {1420, 20}, {1480, 20}, {1520, 20},
    {1560, 20}, {1620, 20}, {1700, 20}, {1850, 20}, {1910, 20}, {1950, 20}, {1990, 20}, {2130, 20}, {2850, 20},
    {3560, 20}, {3780, 20}, {4120, 20}, {4580, 20}, {5670, 20}, {7120, 20}, {9230, 20}, {11390, 20}, {15070, 20},
};

TEST(LandingDemand, ATouchdownWithShortAbsencesOfTheLimit)
{
    Vehicle v;
    v.in.now_ms = 440;
    v.in.height_m = 0.02f;
    v.in.vel_desired_ms = -1.0f;
    uint32_t landed_ms = 0;
    while (v.in.now_ms < 23600 && landed_ms == 0) {
        const uint32_t next_ms = v.in.now_ms + DT_MS;
        v.in.motors_low = true;
        for (const Period &period : TOUCHDOWN) {
            if (next_ms > period.start_ms && next_ms <= period.start_ms + period.time_ms) {
                v.in.motors_low = false;
            }
        }
        // the stick is at the centre again
        if (next_ms >= 2490) {
            v.in.vel_desired_ms = 0.0f;
        }
        v.step();
        if (v.complete) {
            landed_ms = v.in.now_ms;
        }
    }
    EXPECT_EQ(12490U, landed_ms);
}

TEST(LandingDemand, AShortAbsenceOfTheLimitDoesNotStopTheTime)
{
    Vehicle v;
    v.step();
    EXPECT_FALSE(v.lands_in(5000));
    v.absent(50);
    EXPECT_EQ(4950U, v.run(20000));

    // a longer absence starts the full time again
    Vehicle longer;
    longer.step();
    EXPECT_FALSE(longer.lands_in(5000));
    longer.absent(60);
    EXPECT_FALSE(longer.rule.slow_runs());
    longer.step();
    EXPECT_EQ(10000U, longer.run(20000));
}

TEST(LandingDemand, ManyAbsencesOfTheLimitStartTheTimeAgain)
{
    // 10 absences of 50 ms are 5 % of the 10 s
    Vehicle v;
    v.step();
    for (uint32_t i = 0; i < 10; i++) {
        EXPECT_FALSE(v.lands_in(500));
        v.absent(50);
    }
    EXPECT_EQ(4500U, v.run(20000));

    // one loop more
    Vehicle more;
    more.step();
    for (uint32_t i = 0; i < 10; i++) {
        EXPECT_FALSE(more.lands_in(500));
        more.absent(50);
    }
    EXPECT_FALSE(more.lands_in(500));
    more.absent(10);
    EXPECT_FALSE(more.rule.slow_runs());
    more.step();
    // the absences before the new start do not count
    for (uint32_t i = 0; i < 10; i++) {
        EXPECT_FALSE(more.lands_in(500));
        more.absent(50);
    }
    EXPECT_EQ(4500U, more.run(20000));
}

TEST(LandingDemand, AHoldWithAThrottleNearZeroDoesNotLand)
{
    // in the air the controller needs some throttle to hold the height: 6 % of the time
    Vehicle v;
    v.in.ground_shown = true;
    for (uint32_t i = 0; i < 750; i++) {
        EXPECT_FALSE(v.lands_in(150));
        v.absent(10);
    }

    // no rangefinder, and a longer period: 3 absences of 20 ms in each second
    Vehicle hold;
    for (uint32_t i = 0; i < 360; i++) {
        EXPECT_FALSE(hold.lands_in(310));
        hold.absent(20);
    }
}

TEST(LandingDemand, ATakeoffEndsTheTimeInOneStep)
{
    // the vehicle stands on the ground, and the landing is almost complete
    Vehicle v;
    v.step();
    EXPECT_FALSE(v.lands_in(9900));
    v.absent(50);
    EXPECT_TRUE(v.rule.slow_runs());
    // no landing while the throttle is above zero, also at the end of the time
    v.absent(10);
    EXPECT_FALSE(v.rule.slow_runs());
    v.absent(300);
    v.step();
    EXPECT_EQ(10000U, v.run(20000));

    // each other sign ends it at once, also in an absence
    Vehicle moves;
    moves.step();
    EXPECT_FALSE(moves.lands_in(9900));
    moves.absent(20);
    moves.in.motors_low = false;
    moves.in.signs = false;
    moves.step();
    EXPECT_FALSE(moves.rule.slow_runs());
    moves.in.signs = true;
    moves.step();
    EXPECT_FALSE(moves.rule.slow_runs());
    moves.in.motors_low = true;
    moves.step();
    EXPECT_EQ(10000U, moves.run(20000));
}

TEST(LandingDemand, TheLandingNeedsTheLimitAtItsEnd)
{
    Vehicle v;
    v.step();
    EXPECT_FALSE(v.lands_in(9980));
    v.absent(40);
    EXPECT_EQ(DT_MS, v.run(5000));

    Vehicle ground;
    ground.in.ground_shown = true;
    EXPECT_FALSE(ground.lands_in(990));
    ground.absent(40);
    EXPECT_EQ(DT_MS, ground.run(5000));
}

TEST(LandingDemand, TheGroundReadingAcceptsShortAbsences)
{
    // 5 % of the 1 s
    Vehicle v;
    v.in.ground_shown = true;
    EXPECT_FALSE(v.lands_in(500));
    v.absent(50);
    EXPECT_EQ(LANDING_MS + DT_MS - 550, v.run(5000));

    Vehicle longer;
    longer.in.ground_shown = true;
    EXPECT_FALSE(longer.lands_in(500));
    longer.absent(60);
    // the absences before the new start do not count
    EXPECT_FALSE(longer.lands_in(500));
    longer.absent(50);
    EXPECT_EQ(LANDING_MS + DT_MS - 550, longer.run(5000));

    Vehicle two;
    two.in.ground_shown = true;
    EXPECT_FALSE(two.lands_in(300));
    two.absent(30);
    EXPECT_FALSE(two.lands_in(300));
    two.absent(30);
    EXPECT_EQ(LANDING_MS + DT_MS, two.run(5000));

    // the total time is a part of the landing time
    Vehicle slow;
    slow.in.ground_shown = true;
    slow.in.count_limit = 300;
    slow.in.landing_ms = 3000;
    EXPECT_FALSE(slow.lands_in(500));
    slow.absent(50);
    EXPECT_FALSE(slow.lands_in(500));
    slow.absent(50);
    EXPECT_EQ(3000U + DT_MS - 1100, slow.run(5000));
}

TEST(LandingDemand, TheLandingWithADemandAcceptsNoAbsence)
{
    Vehicle v;
    v.in.vel_desired_ms = -0.5f;
    EXPECT_FALSE(v.lands_in(900));
    v.absent(10);
    EXPECT_EQ(LANDING_MS + DT_MS, v.run(5000));

    // also in a mode with no vertical controller
    Vehicle manual;
    manual.in.controller_active = false;
    EXPECT_FALSE(manual.lands_in(900));
    manual.absent(10);
    EXPECT_EQ(LANDING_MS + DT_MS, manual.run(5000));
}

TEST(LandingDemand, TheAbsencesStartAgainAtANewHeight)
{
    Vehicle v;
    v.step();
    for (uint32_t i = 0; i < 9; i++) {
        EXPECT_FALSE(v.lands_in(500));
        v.absent(50);
    }
    v.in.height_m += 0.6f;
    v.step();
    for (uint32_t i = 0; i < 9; i++) {
        EXPECT_FALSE(v.lands_in(500));
        v.absent(50);
    }
    EXPECT_EQ(10000U - 9 * 550, v.run(20000));

    // the time can start again at zero in an absence
    Vehicle again;
    again.in.now_ms = UINT32_MAX - 5020;
    again.step();
    EXPECT_FALSE(again.lands_in(5000));
    again.absent(50);
    EXPECT_EQ(4950U, again.run(20000));
}

AP_GTEST_MAIN()
