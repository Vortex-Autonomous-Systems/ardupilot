/*
  The downward rangefinders and the ground, for the land detector.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_AttitudeControl/AC_GroundReading.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_GroundReading::Reading Reading;

static constexpr uint32_t DT_MS = 20;

// a vehicle with one downward sensor
class Vehicle {
public:
    AC_GroundReading rule;
    uint32_t now_ms = 5000;
    bool landed = true;
    Reading reading = Reading::VALID;
    float distance_m = 0.125f;
    float clearance_m = 0.125f;

    bool step()
    {
        now_ms += DT_MS;
        rule.start(landed, now_ms);
        rule.add(0, reading, distance_m, clearance_m);
        return rule.shows_ground();
    }

    // Returns true if the sensor shows the ground at the end
    bool run(uint32_t time_ms)
    {
        bool ret = false;
        for (uint32_t t = 0; t < time_ms; t += DT_MS) {
            ret = step();
        }
        return ret;
    }

    // to a new reading, 2 m/s
    bool move(float to_m)
    {
        while (fabsf(to_m - distance_m) > 0.05f) {
            distance_m += to_m > distance_m ? 0.04f : -0.04f;
            step();
        }
        distance_m = to_m;
        return step();
    }

    // a takeoff to 5 m
    void takeoff()
    {
        run(1000);
        landed = false;
        EXPECT_FALSE(step());
        EXPECT_FALSE(move(5.0f));
        EXPECT_FALSE(run(2000));
    }
};

TEST(GroundReading, AFlightAndALanding)
{
    Vehicle v;
    v.takeoff();
    EXPECT_FALSE(v.move(1.5f));
    EXPECT_FALSE(v.run(60000));
    EXPECT_TRUE(v.move(0.125f));
    EXPECT_TRUE(v.run(60000));
    // the vehicle landed
    v.landed = true;
    EXPECT_FALSE(v.run(1000));
}

TEST(GroundReading, TheMargin)
{
    Vehicle v;
    v.takeoff();
    EXPECT_FALSE(v.move(0.385f));
    EXPECT_FALSE(v.run(5000));
    EXPECT_TRUE(v.move(0.365f));
    EXPECT_TRUE(v.move(0.0f));
}

TEST(GroundReading, NoTakeoffNoGround)
{
    // the takeoff starts, but the vehicle does not lift
    Vehicle v;
    v.run(1000);
    v.landed = false;
    EXPECT_FALSE(v.run(60000));
}

TEST(GroundReading, AConstantReadingIsNotTheGround)
{
    // dirt, a cable or a part of the airframe
    Vehicle v;
    v.run(1000);
    v.landed = false;
    EXPECT_FALSE(v.run(60000));

    // its noise does not change this
    for (uint32_t i = 0; i < 3000; i++) {
        v.distance_m = i % 2 == 0 ? 0.125f : 0.3f;
        ASSERT_FALSE(v.step());
    }
}

TEST(GroundReading, ClearlyMoreThanOnTheGround)
{
    // 0.125 m + 0.25 m + 0.5 m
    Vehicle low;
    low.run(1000);
    low.landed = false;
    low.move(0.87f);
    low.run(5000);
    EXPECT_FALSE(low.move(0.125f));

    Vehicle high;
    high.run(1000);
    high.landed = false;
    high.move(0.88f);
    high.run(5000);
    EXPECT_TRUE(high.move(0.125f));
}

TEST(GroundReading, HighForOneSecond)
{
    for (const uint32_t time_ms : {960U, 1000U}) {
        Vehicle v;
        v.run(1000);
        v.landed = false;
        v.move(0.86f);
        v.distance_m = 0.9f;
        v.step();
        v.run(time_ms);
        EXPECT_EQ(time_ms >= 1000, v.move(0.125f)) << time_ms;
    }

    // two short periods are not one long period
    Vehicle v;
    v.run(1000);
    v.landed = false;
    v.move(0.86f);
    for (uint8_t i = 0; i < 4; i++) {
        v.distance_m = 0.9f;
        v.run(600);
        v.distance_m = 0.86f;
        v.run(600);
    }
    EXPECT_FALSE(v.move(0.125f));
}

TEST(GroundReading, AStepIsNotADescent)
{
    // a cable fault, or an object below the sensor
    Vehicle v;
    v.takeoff();
    v.distance_m = 0.125f;
    EXPECT_FALSE(v.run(60000));

    // the sensor operates again
    v.distance_m = 5.0f;
    EXPECT_FALSE(v.run(2000));
    EXPECT_TRUE(v.move(0.125f));

    // after a step it must show a height for the full time again
    Vehicle again;
    again.takeoff();
    again.distance_m = 1.0f;
    again.run(500);
    EXPECT_FALSE(again.move(0.125f));

    // also with no valid reading between the two
    Vehicle gap;
    gap.takeoff();
    gap.reading = Reading::NONE;
    gap.run(1000);
    gap.reading = Reading::VALID;
    gap.distance_m = 0.125f;
    EXPECT_FALSE(gap.run(60000));
}

TEST(GroundReading, TheSizeOfAStep)
{
    Vehicle small;
    small.takeoff();
    small.move(0.625f);
    small.distance_m = 0.135f;
    EXPECT_TRUE(small.step());

    Vehicle large;
    large.takeoff();
    large.move(0.625f);
    large.distance_m = 0.115f;
    EXPECT_FALSE(large.run(5000));
}

TEST(GroundReading, ReadingsThatAreNotValid)
{
    Vehicle v;
    v.takeoff();
    v.move(0.125f);
    v.reading = Reading::NONE;
    EXPECT_FALSE(v.step());
    v.reading = Reading::VALID;
    EXPECT_TRUE(v.step());
    v.reading = Reading::ABOVE_RANGE;
    EXPECT_FALSE(v.step());
    v.reading = Reading::VALID;
    EXPECT_TRUE(v.step());
    for (const float bad : {NAN, INFINITY}) {
        v.distance_m = bad;
        EXPECT_FALSE(v.step());
        v.distance_m = 0.125f;
        v.clearance_m = bad;
        EXPECT_FALSE(v.step());
        v.clearance_m = 0.125f;
        EXPECT_TRUE(v.step());
    }
}

TEST(GroundReading, FarInterruptsTheTime)
{
    // a sensor that is not stable does not prove a flight
    Vehicle v;
    v.run(1000);
    v.landed = false;
    v.move(0.86f);
    v.distance_m = 0.9f;
    for (uint8_t i = 0; i < 4; i++) {
        v.reading = Reading::VALID;
        v.run(600);
        v.reading = Reading::ABOVE_RANGE;
        v.run(100);
    }
    v.reading = Reading::VALID;
    v.distance_m = 0.86f;
    v.step();
    EXPECT_FALSE(v.move(0.125f));
}

TEST(GroundReading, AClearanceThatIsTooLow)
{
    // the default of 0.1 m, and a sensor with 0.4 m on the ground
    Vehicle v;
    v.clearance_m = 0.1f;
    v.distance_m = 0.4f;
    v.takeoff();
    EXPECT_FALSE(v.move(0.4f));
    EXPECT_FALSE(v.move(0.3f));
}

TEST(GroundReading, AClearanceThatIsTooHigh)
{
    // the limit comes from the reading before the takeoff
    Vehicle v;
    v.clearance_m = 1.5f;
    v.takeoff();
    EXPECT_FALSE(v.move(1.5f));
    EXPECT_FALSE(v.run(5000));
    EXPECT_FALSE(v.move(0.385f));
    EXPECT_TRUE(v.move(0.365f));
}

TEST(GroundReading, ATakeoffFromAHighPlace)
{
    // the vehicle stood on a frame: the reading was more than on the ground
    Vehicle v;
    v.distance_m = 0.365f;
    v.takeoff();
    EXPECT_FALSE(v.move(0.385f));
    EXPECT_TRUE(v.move(0.365f));

    Vehicle higher;
    higher.distance_m = 0.385f;
    higher.takeoff();
    EXPECT_FALSE(higher.move(0.125f));
}

TEST(GroundReading, NoReadingBeforeTheTakeoff)
{
    // the ground is below the range of the sensor
    Vehicle v;
    v.reading = Reading::NONE;
    v.run(1000);
    v.landed = false;
    v.run(100);
    v.reading = Reading::VALID;
    v.distance_m = 5.0f;
    v.run(5000);
    EXPECT_FALSE(v.move(0.125f));
}

TEST(GroundReading, EachFlightIsNew)
{
    Vehicle v;
    v.takeoff();
    EXPECT_TRUE(v.move(0.125f));
    v.landed = true;
    v.run(1000);
    v.landed = false;
    // the readings of the flight before have no effect
    EXPECT_FALSE(v.run(60000));

    // the reading on the ground before is also not valid now
    v.move(5.0f);
    v.run(2000);
    EXPECT_TRUE(v.move(0.125f));
    v.landed = true;
    v.reading = Reading::NONE;
    v.run(1000);
    v.landed = false;
    v.reading = Reading::VALID;
    v.distance_m = 5.0f;
    v.run(5000);
    EXPECT_FALSE(v.move(0.125f));
}

TEST(GroundReading, EachValidSensorMustShowTheGround)
{
    AC_GroundReading rule;
    uint32_t now_ms = 0;
    auto step = [&](bool landed, float a_m, Reading b, float b_m) {
        now_ms += DT_MS;
        rule.start(landed, now_ms);
        rule.add(0, Reading::VALID, a_m, 0.125f);
        rule.add(1, b, b_m, 0.125f);
        return rule.shows_ground();
    };
    step(true, 0.125f, Reading::VALID, 0.125f);
    for (uint8_t i = 0; i < 100; i++) {
        step(false, 1.0f, Reading::VALID, 1.0f);
    }
    step(false, 0.6f, Reading::VALID, 0.6f);
    EXPECT_TRUE(step(false, 0.125f, Reading::VALID, 0.125f));
    EXPECT_FALSE(step(false, 0.125f, Reading::VALID, 0.6f));
    EXPECT_FALSE(step(false, 0.6f, Reading::VALID, 0.125f));
    EXPECT_FALSE(step(false, 0.125f, Reading::ABOVE_RANGE, 0.125f));
    // a sensor with no reading has no effect
    EXPECT_TRUE(step(false, 0.125f, Reading::NONE, 0.0f));

    // the numbers of the sensors
    rule.start(false, now_ms);
    EXPECT_FALSE(rule.shows_ground());
    rule.add(AC_GroundReading::SENSORS, Reading::VALID, 0.125f, 0.125f);
    EXPECT_FALSE(rule.shows_ground());
    rule.add(0, Reading::VALID, 0.125f, 0.125f);
    rule.add(AC_GroundReading::SENSORS, Reading::VALID, 5.0f, 0.125f);
    EXPECT_TRUE(rule.shows_ground());
}

TEST(GroundReading, TheTimeCanStartAgainAtZero)
{
    Vehicle v;
    v.now_ms = UINT32_MAX - 1500;
    v.takeoff();
    EXPECT_TRUE(v.move(0.125f));
}

AP_GTEST_MAIN()
