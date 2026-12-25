/*
  A failsafe finishes a landing: the return waits while the vehicle has the
  first signs of the ground.
 */
#include <AP_gtest.h>

#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_AttitudeControl/AC_LandingFailsafe.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using Failsafe = AC_LandingFailsafe;
using Source = AC_LandingFailsafe::Source;
using Step = AC_LandingFailsafe::Step;

static constexpr uint32_t DT_MS = 10;

// a vehicle in flight. The time starts before an overflow of millis()
class Vehicle {
public:
    Failsafe failsafe;
    Failsafe::Input in {};

    Vehicle()
    {
        in.now_ms = UINT32_MAX - 5000;
        in.armed = true;
        in.speed_known = true;
    }

    // returns the time (ms) of the first step that is not NOTHING, 0 for none
    uint32_t run(uint32_t time_ms, Step &step)
    {
        for (uint32_t t = DT_MS; t <= time_ms; t += DT_MS) {
            in.now_ms += DT_MS;
            step = failsafe.update(in);
            if (step != Step::NOTHING) {
                return t;
            }
        }
        return 0;
    }

    uint32_t run(uint32_t time_ms)
    {
        Step step;
        return run(time_ms, step);
    }

    // a descent to land, the first signs, and then the mode holds its height
    void touchdown()
    {
        in.descent_stated = true;
        in.signs = true;
        run(200);
        in.first_signs = true;
        run(100);
        in.descent_stated = false;
        in.first_signs = false;
    }

    bool request(Source source = Source::RADIO) { return failsafe.request(source, in.now_ms); }
};

TEST(LandingFailsafe, InTheAirNothingWaits)
{
    Vehicle v;
    EXPECT_FALSE(v.request());
    EXPECT_FALSE(v.failsafe.waits());

    // a descent to land with no signs
    v.in.descent_stated = true;
    v.run(1000);
    EXPECT_FALSE(v.request());

    // the signs, but not for the time that the land detector needs
    v.in.signs = true;
    v.run(1000);
    EXPECT_FALSE(v.request());
}

TEST(LandingFailsafe, SignsWithNoDescentToLand)
{
    // a hold in an updraft
    Vehicle v;
    v.in.signs = true;
    v.in.first_signs = true;
    v.run(20000);
    EXPECT_FALSE(v.request());
}

// A lost position selects LAND in this state, and no failsafe waits
TEST(LandingFailsafe, TheVehicleFinishesALanding)
{
    Vehicle v;
    EXPECT_FALSE(v.failsafe.finishes_landing());
    v.touchdown();
    EXPECT_TRUE(v.failsafe.finishes_landing());
    EXPECT_FALSE(v.failsafe.waits());
    v.in.signs = false;
    v.run(1000);
    EXPECT_FALSE(v.failsafe.finishes_landing());

    v.touchdown();
    v.in.landed = true;
    v.run(100);
    EXPECT_FALSE(v.failsafe.finishes_landing());
}

TEST(LandingFailsafe, TheLandingCompletes)
{
    Vehicle v;
    v.touchdown();
    EXPECT_EQ(0U, v.run(8000));
    EXPECT_TRUE(v.request());
    EXPECT_TRUE(v.failsafe.waits());
    EXPECT_EQ(0U, v.run(10500));
    v.in.landed = true;
    Step step;
    EXPECT_EQ(DT_MS, v.run(1000, step));
    EXPECT_EQ(Step::LANDED, step);
    EXPECT_EQ(Source::RADIO, v.failsafe.take());
    EXPECT_FALSE(v.failsafe.waits());
    EXPECT_EQ(0U, v.run(1000));
}

TEST(LandingFailsafe, ALandingWithNoFailsafeGivesNoStep)
{
    Vehicle v;
    v.touchdown();
    v.in.landed = true;
    EXPECT_EQ(0U, v.run(100));
    // the vehicle takes off again at once: the old signs do not count
    v.in.landed = false;
    v.in.signs = false;
    v.run(DT_MS);
    EXPECT_FALSE(v.request());
}

TEST(LandingFailsafe, TheTimeLimit)
{
    Vehicle v;
    v.touchdown();
    EXPECT_TRUE(v.request());
    Step step;
    EXPECT_EQ(13000U, v.run(20000, step));
    EXPECT_EQ(Step::ACTION, step);
    EXPECT_EQ(Source::RADIO, v.failsafe.take());
    // the signs are there, but a second failsafe does not wait again
    v.run(1000);
    EXPECT_FALSE(v.request(Source::BATTERY));
}

TEST(LandingFailsafe, ASecondFailsafeDoesNotMakeTheTimeLonger)
{
    Vehicle v;
    v.touchdown();
    EXPECT_TRUE(v.request(Source::STATION));
    EXPECT_EQ(0U, v.run(9000));
    EXPECT_TRUE(v.request(Source::BATTERY));
    EXPECT_EQ(4000U, v.run(20000));
    EXPECT_EQ(Source::BATTERY, v.failsafe.take());
}

TEST(LandingFailsafe, TheSignsGoAway)
{
    Vehicle v;
    v.touchdown();
    EXPECT_TRUE(v.request());
    // short absences
    for (uint8_t i = 0; i < 5; i++) {
        v.in.signs = false;
        EXPECT_EQ(0U, v.run(500));
        v.in.signs = true;
        EXPECT_EQ(0U, v.run(DT_MS));
    }
    v.in.signs = false;
    Step step;
    EXPECT_EQ(510U, v.run(5000, step));
    EXPECT_EQ(Step::ACTION, step);
}

TEST(LandingFailsafe, TheSignsWentAwayBefore)
{
    Vehicle v;
    v.touchdown();
    v.in.signs = false;
    v.run(600);
    EXPECT_FALSE(v.request());
    // the signs again, with no new descent
    v.in.signs = true;
    v.in.first_signs = true;
    v.run(5000);
    EXPECT_FALSE(v.request());
}

TEST(LandingFailsafe, AVehicleThatMoves)
{
    Vehicle v;
    v.touchdown();
    v.in.speed_ne_ms = 0.49f;
    EXPECT_TRUE(v.request(Source::FENCE));
    EXPECT_EQ(0U, v.run(5000));
    v.in.speed_ne_ms = 0.51f;
    EXPECT_EQ(510U, v.run(5000));
    EXPECT_EQ(Source::FENCE, v.failsafe.take());

    // it cannot start in a movement
    Vehicle w;
    w.in.speed_ne_ms = 0.51f;
    w.touchdown();
    EXPECT_FALSE(w.request());

    // a speed that is not a number
    Vehicle n;
    n.in.speed_ne_ms = NAN;
    n.touchdown();
    EXPECT_FALSE(n.request());

    // dead reckoning: the speed is not known
    Vehicle d;
    d.in.speed_known = false;
    d.in.speed_ne_ms = 3.0f;
    d.touchdown();
    EXPECT_TRUE(d.request(Source::DEAD_RECKONING));
    EXPECT_EQ(13000U, d.run(20000));
}

TEST(LandingFailsafe, ThePilotClimbs)
{
    Vehicle v;
    v.touchdown();
    EXPECT_TRUE(v.request(Source::BATTERY));
    v.in.pilot_climbs = true;
    Step step;
    EXPECT_EQ(DT_MS, v.run(1000, step));
    EXPECT_EQ(Step::ACTION, step);
}

TEST(LandingFailsafe, TheFailureEnds)
{
    Vehicle v;
    v.touchdown();
    EXPECT_TRUE(v.request(Source::RADIO));
    EXPECT_TRUE(v.request(Source::STATION));
    v.failsafe.clear(Source::STATION);
    EXPECT_TRUE(v.failsafe.waits());
    v.failsafe.clear(Source::RADIO);
    EXPECT_FALSE(v.failsafe.waits());
    EXPECT_EQ(0U, v.run(20000));

    // the other failure continues to wait
    Vehicle w;
    w.touchdown();
    EXPECT_TRUE(w.request(Source::RADIO));
    EXPECT_TRUE(w.request(Source::STATION));
    w.failsafe.clear(Source::RADIO);
    EXPECT_EQ(13000U, w.run(20000));
    EXPECT_EQ(Source::STATION, w.failsafe.take());
}

TEST(LandingFailsafe, APersonSelectsAMode)
{
    Vehicle v;
    v.touchdown();
    EXPECT_TRUE(v.request());
    v.failsafe.cancel();
    EXPECT_FALSE(v.failsafe.waits());
    v.in.landed = true;
    EXPECT_EQ(0U, v.run(20000));
}

TEST(LandingFailsafe, ADisarmEndsTheWait)
{
    Vehicle v;
    v.touchdown();
    EXPECT_TRUE(v.request());
    v.in.armed = false;
    v.in.landed = true;
    EXPECT_EQ(0U, v.run(100));
    EXPECT_FALSE(v.failsafe.waits());
    // the next flight starts with no signs of the last one
    v.in.armed = true;
    v.in.landed = false;
    v.in.signs = false;
    v.run(DT_MS);
    EXPECT_FALSE(v.request());
}

TEST(LandingFailsafe, TheOrderOfTheFailures)
{
    for (uint8_t first = 0; first < Failsafe::SOURCES; first++) {
        SCOPED_TRACE(first);
        Vehicle v;
        v.touchdown();
        for (uint8_t i = first; i < Failsafe::SOURCES; i++) {
            EXPECT_TRUE(v.request(Source(i)));
        }
        EXPECT_EQ(Source(first), v.failsafe.take());
        EXPECT_FALSE(v.failsafe.waits());
    }
}

AP_GTEST_MAIN()
