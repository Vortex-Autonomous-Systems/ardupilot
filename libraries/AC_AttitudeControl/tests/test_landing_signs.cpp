/*
  What the land detector of a multicopter gives to the rules of a landing.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_AttitudeControl/AC_LandingSigns.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// a vehicle on the ground
static AC_LandingSigns on_ground()
{
    AC_LandingSigns s {};
    s.accel_low = true;
    s.speed_low = true;
    s.rangefinder_low = true;
    s.weight_on_wheels = true;
    s.motors_low = true;
    s.mix_at_min = true;
    return s;
}

static AC_LandingDemand::Input filled(const AC_LandingSigns &s)
{
    AC_LandingDemand::Input in {};
    s.fill(in);
    return in;
}

TEST(LandingSigns, AVehicleOnTheGroundHasAllSigns)
{
    const AC_LandingSigns s = on_ground();
    EXPECT_TRUE(s.landing());
    EXPECT_TRUE(s.contact(true, true, true));
    const AC_LandingDemand::Input in = filled(s);
    EXPECT_TRUE(in.signs);
    EXPECT_TRUE(in.motors_low);
    EXPECT_TRUE(in.mix_at_min);
    EXPECT_TRUE(in.slow_permitted);
}

TEST(LandingSigns, EachOfTheseSignsIsNecessaryForEachRule)
{
    for (uint8_t i = 0; i < 5; i++) {
        SCOPED_TRACE(unsigned(i));
        AC_LandingSigns s = on_ground();
        s.stays_up = i == 0;
        s.accel_low = i != 1;
        s.speed_low = i != 2;
        s.rangefinder_low = i != 3;
        s.weight_on_wheels = i != 4;
        EXPECT_FALSE(s.landing());
        EXPECT_FALSE(s.contact(true, true, true));
        EXPECT_FALSE(filled(s).signs);
    }
}

TEST(LandingSigns, ALeanDemandStopsALandingButNotAContact)
{
    // the contact relaxes the horizontal controller, and the lean demand ends
    AC_LandingSigns request = on_ground();
    request.large_angle_request = true;
    AC_LandingSigns error = on_ground();
    error.large_angle_error = true;
    for (const AC_LandingSigns &s : {request, error}) {
        EXPECT_FALSE(s.landing());
        EXPECT_FALSE(filled(s).signs);
        EXPECT_TRUE(s.contact(true, true, true));
    }
}

TEST(LandingSigns, TheMotorsAndTheMix)
{
    AC_LandingSigns motors = on_ground();
    motors.motors_low = false;
    EXPECT_FALSE(motors.landing());
    EXPECT_FALSE(motors.contact(true, true, true));
    // AC_LandingDemand has its own rules for these two signs
    EXPECT_TRUE(filled(motors).signs);
    EXPECT_FALSE(filled(motors).motors_low);
    EXPECT_TRUE(filled(motors).mix_at_min);

    // the contact gives the minimum mix, so the mix is not a condition for it
    AC_LandingSigns mix = on_ground();
    mix.mix_at_min = false;
    EXPECT_FALSE(mix.landing());
    EXPECT_TRUE(mix.contact(true, true, true));
    EXPECT_TRUE(filled(mix).signs);
    EXPECT_TRUE(filled(mix).motors_low);
    EXPECT_FALSE(filled(mix).mix_at_min);
}

TEST(LandingSigns, AContactNeedsTheControllersAndTheDemand)
{
    const AC_LandingSigns s = on_ground();
    EXPECT_FALSE(s.contact(false, true, true));
    EXPECT_FALSE(s.contact(true, false, true));
    EXPECT_FALSE(s.contact(true, true, false));
}

TEST(LandingSigns, NoSlowLandingWhileAPlaceReleasesItsLoad)
{
    AC_LandingSigns s = on_ground();
    s.releases_load = true;
    EXPECT_FALSE(filled(s).slow_permitted);
    // the place needs these signs: they show its touchdown
    EXPECT_TRUE(s.landing());
    EXPECT_TRUE(s.contact(true, true, true));
}

TEST(LandingStatement, WithNoStatementThereIsNoLanding)
{
    const AC_LandingStatement statement {};
    AC_LandingDemand::Input in {};
    in.landing_stated = true;
    in.has_target = true;
    in.height_m = 5.0f;
    statement.fill(in, 1.0f, 2.0f);
    EXPECT_FALSE(in.landing_stated);
    EXPECT_FALSE(in.has_target);
}

TEST(LandingStatement, TheStatementOfOneLoop)
{
    AC_LandingStatement statement;
    statement.state();
    AC_LandingDemand::Input in {};
    statement.fill(in, 0.0f, 0.0f);
    EXPECT_TRUE(in.landing_stated);
    EXPECT_FALSE(in.has_target);

    // the last statement of the loop applies
    statement.state_target(-3.0f);
    statement.fill(in, 0.0f, 0.0f);
    EXPECT_TRUE(in.landing_stated);
    EXPECT_TRUE(in.has_target);
    statement.state();
    statement.fill(in, 0.0f, 0.0f);
    EXPECT_TRUE(in.landing_stated);
    EXPECT_FALSE(in.has_target);

    statement.clear();
    statement.fill(in, 0.0f, 0.0f);
    EXPECT_FALSE(in.landing_stated);

    statement.state_target(-3.0f);
    statement.clear();
    statement.fill(in, 0.0f, 0.0f);
    EXPECT_FALSE(in.landing_stated);
    EXPECT_FALSE(in.has_target);
}

TEST(LandingStatement, TheHeightAboveTheTarget)
{
    // the target is 10 m up. The vehicle is 12 m up
    AC_LandingStatement statement;
    statement.state_target(-10.0f);
    AC_LandingDemand::Input in {};
    in.height_m = 12.0f;
    statement.fill(in, 0.0f, 0.0f);
    EXPECT_FLOAT_EQ(10.0f, in.target_m);
    EXPECT_FLOAT_EQ(2.0f, in.above_target_m);

    // The controller holds the target plus the offset (up is positive) and the
    // terrain (down is positive). A vehicle at this height is at its target
    in.height_m = 10.0f + 4.0f;
    statement.fill(in, 4.0f, 0.0f);
    EXPECT_FLOAT_EQ(0.0f, in.above_target_m);
    in.height_m = 10.0f - 3.0f;
    statement.fill(in, 0.0f, 3.0f);
    EXPECT_FLOAT_EQ(0.0f, in.above_target_m);
}

TEST(LandingStatement, ATargetWithAClimbRate)
{
    // the companion demands a descent, and the controller gets it
    EXPECT_TRUE(AC_LandingStatement::goes_down(-0.5f, -0.5f));
    // the avoidance makes it slower
    EXPECT_TRUE(AC_LandingStatement::goes_down(-0.5f, -0.1f));
    // the target is too old, or the avoidance stops the vehicle
    EXPECT_FALSE(AC_LandingStatement::goes_down(-0.5f, 0.0f));
    // the avoidance moves a vehicle down that holds its height or climbs
    EXPECT_FALSE(AC_LandingStatement::goes_down(0.0f, -0.5f));
    EXPECT_FALSE(AC_LandingStatement::goes_down(1.0f, -0.5f));
    EXPECT_FALSE(AC_LandingStatement::goes_down(1.0f, 1.0f));
}

TEST(LandingStatement, TheStickEndsALanding)
{
    EXPECT_TRUE(AC_LandingStatement::lands(-0.5f, true));
    // the stick changed the mode to LOITER in this loop
    EXPECT_FALSE(AC_LandingStatement::lands(-0.5f, false));
    // a pause, or a climb after a lost pad
    EXPECT_FALSE(AC_LandingStatement::lands(0.0f, true));
    EXPECT_FALSE(AC_LandingStatement::lands(1.0f, true));
}

AP_GTEST_MAIN()
