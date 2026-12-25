/*
  Vortex: the texts about the position, and the bits of VX_POS. The numbers of the
  bits are the contract with the station and the companion
  (autopilot-mavlink-profile). They are here as values, and not as names of the
  header: a test must fail when somebody changes them.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Common/AP_Common.h>
#include <AP_Vehicle/AP_Vehicle_PositionWatch.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_Vehicle_PositionWatch Watch;

static const int32_t ESTIMATED = 1;
static const int32_t MOVED = 2;
static const int32_t NOT_EKF3 = 4;

// a vehicle with a watch at 10 Hz. It counts the texts
class Flight
{
public:
    Flight(uint32_t start_ms = 1000) : now_ms(start_ms)
    {
        in.ekf3 = true;
        in.measured = true;
        run(100);
        in.armed = true;
        run(100);
        clear();
    }

    void run(uint32_t time_ms)
    {
        for (uint32_t t = 0; t < time_ms; t += 100) {
            now_ms += 100;
            const Watch::Texts texts = watch.update(now_ms, in);
            if (texts.moved_m != 0) {
                moved++;
                moved_m = texts.moved_m;
            }
            estimated += texts.estimated;
            measured_again += texts.measured_again;
            backup += texts.backup;
            backup_end += texts.backup_end;
        }
    }

    // the estimator moves the position
    void step(float north_m, float east_m)
    {
        in.step_sum += Vector2f(north_m, east_m);
        in.step_count++;
        run(100);
    }

    void source(bool measured)
    {
        in.measured = measured;
        in.not_measured = !measured;
    }

    int texts() const { return moved + estimated + measured_again + backup + backup_end; }
    void clear()
    {
        moved = estimated = measured_again = backup = backup_end = 0;
        moved_m = 0;
    }

    Watch watch;
    Watch::Input in {};
    uint32_t now_ms;
    int moved = 0;
    int estimated = 0;
    int measured_again = 0;
    int backup = 0;
    int backup_end = 0;
    uint16_t moved_m = 0;
};

TEST(PositionWatch, UsualFlight)
{
    Flight f;
    EXPECT_EQ(f.watch.value(), 0);
    f.run(60000);
    EXPECT_EQ(f.texts(), 0);
    EXPECT_EQ(f.watch.value(), 0);
}

TEST(PositionWatch, OneStep)
{
    Flight f;
    f.step(120, -160);
    EXPECT_EQ(f.moved, 1);
    EXPECT_EQ(f.moved_m, 200);
    EXPECT_EQ(f.watch.value(), MOVED);

    // the bit stays for 10 s, and no second text comes
    f.run(9900);
    EXPECT_EQ(f.watch.value(), MOVED);
    f.run(100);
    EXPECT_EQ(f.watch.value(), 0);
    f.run(60000);
    EXPECT_EQ(f.texts(), 1);
}

// the limit is 10 m
TEST(PositionWatch, StepLimit)
{
    Flight small;
    small.step(9.9f, 0);
    small.run(20000);
    EXPECT_EQ(small.texts(), 0);
    EXPECT_EQ(small.watch.value(), 0);

    Flight large;
    large.step(0, -10.1f);
    EXPECT_EQ(large.moved, 1);
    EXPECT_EQ(large.moved_m, 10);

    // the text has the nearest metre
    Flight nearest;
    nearest.step(10.6f, 0);
    EXPECT_EQ(nearest.moved_m, 11);
}

TEST(PositionWatch, StepWithNoNumberLimit)
{
    Flight f;
    f.step(1.0e6f, 0);
    EXPECT_EQ(f.moved_m, 65535);
}

TEST(PositionWatch, SmallStepsCountTogether)
{
    Flight f;
    f.step(4, 0);
    f.run(9000);
    f.step(4, 0);
    f.run(9000);
    EXPECT_EQ(f.texts(), 0);
    EXPECT_EQ(f.watch.value(), 0);
    f.step(4, 0);
    EXPECT_EQ(f.moved, 1);
    EXPECT_EQ(f.moved_m, 12);
    EXPECT_EQ(f.watch.value(), MOVED);
}

TEST(PositionWatch, SmallStepsWithATimeBetween)
{
    Flight f;
    for (uint8_t i = 0; i < 20; i++) {
        f.step(6, 0);
        f.run(9900);
    }
    EXPECT_EQ(f.texts(), 0);
    EXPECT_EQ(f.watch.value(), 0);
}

// two receivers that take turns move the position to and fro
TEST(PositionWatch, OppositeStepsRemoveEachOther)
{
    Flight f;
    for (uint8_t i = 0; i < 50; i++) {
        f.step(7, 0);
        f.run(900);
        f.step(-7, 0);
        f.run(900);
    }
    EXPECT_EQ(f.texts(), 0);
}

// a flood of steps gives one text in 10 s, and no metre is lost
TEST(PositionWatch, SpacingOfTheTexts)
{
    Flight f;
    f.step(20, 0);
    EXPECT_EQ(f.moved, 1);
    EXPECT_EQ(f.moved_m, 20);
    for (uint8_t i = 0; i < 5; i++) {
        f.run(900);
        f.step(15, 0);
    }
    EXPECT_EQ(f.moved, 1);
    EXPECT_EQ(f.watch.value(), MOVED);
    f.run(4900);
    EXPECT_EQ(f.moved, 1);
    f.run(100);
    EXPECT_EQ(f.moved, 2);
    EXPECT_EQ(f.moved_m, 75);
    f.run(30000);
    EXPECT_EQ(f.texts(), 2);
}

// the bit starts with the step, and not with the text that must wait
TEST(PositionWatch, BitDoesNotWaitForTheText)
{
    Flight f;
    f.step(20, 0);
    f.run(9000);
    f.step(20, 0);
    EXPECT_EQ(f.moved, 1);
    f.run(9900);
    EXPECT_EQ(f.watch.value(), MOVED);
    f.run(100);
    EXPECT_EQ(f.watch.value(), 0);
    EXPECT_EQ(f.moved, 2);
}

TEST(PositionWatch, StepWhileDisarmed)
{
    Flight f;
    f.in.armed = false;
    f.step(500, 0);
    EXPECT_EQ(f.watch.value(), 0);
    // the arm does not tell an older step
    f.in.armed = true;
    f.run(20000);
    EXPECT_EQ(f.texts(), 0);
}

// a small step before a disarm does not count in the next flight. The spacing of
// the texts starts again
TEST(PositionWatch, NewFlight)
{
    Flight f;
    f.step(6, 0);
    f.in.armed = false;
    f.run(100);
    f.in.armed = true;
    f.step(6, 0);
    EXPECT_EQ(f.texts(), 0);

    f.step(20, 0);
    EXPECT_EQ(f.moved, 1);
    f.in.armed = false;
    f.run(100);
    f.in.armed = true;
    f.step(20, 0);
    EXPECT_EQ(f.moved, 2);
}

// The first measurement in flight is the start of the position, for example
// 3 km from a stored origin
TEST(PositionWatch, FirstMeasurementIsNoStep)
{
    Watch watch;
    Watch::Input in {};
    in.ekf3 = true;
    in.not_measured = true;
    in.armed = true;
    watch.update(1000, in);
    in.step_sum = Vector2f(3000, 0);
    in.step_count = 1;
    in.measured = true;
    in.not_measured = false;
    EXPECT_EQ(watch.update(1100, in).moved_m, 0);
    EXPECT_EQ(watch.value(), 0);

    // the next one is a step
    in.step_sum = Vector2f(3020, 0);
    in.step_count = 2;
    EXPECT_EQ(watch.update(1200, in).moved_m, 20);
}

// the watch starts later than the estimator
TEST(PositionWatch, FirstLookIsNoStep)
{
    Watch watch;
    Watch::Input in {};
    in.ekf3 = true;
    in.measured = true;
    in.armed = true;
    in.step_sum = Vector2f(3000, 0);
    in.step_count = 3;
    EXPECT_EQ(watch.update(1000, in).moved_m, 0);
    EXPECT_EQ(watch.update(1100, in).moved_m, 0);
}

// the position comes back after a long loss, at a different place
TEST(PositionWatch, StepAfterALoss)
{
    Flight f;
    f.source(false);
    f.run(20000);
    f.source(true);
    f.step(0, 40);
    EXPECT_EQ(f.moved, 1);
    EXPECT_EQ(f.moved_m, 40);
}

TEST(PositionWatch, OnlyEstimated)
{
    Flight f;
    f.source(false);
    f.run(100);
    EXPECT_EQ(f.estimated, 1);
    EXPECT_EQ(f.watch.value(), ESTIMATED);
    f.run(60000);
    EXPECT_EQ(f.texts(), 1);

    // the bit goes at once, and the text comes when the state is good for 2 s
    f.source(true);
    f.run(100);
    EXPECT_EQ(f.watch.value(), 0);
    f.run(1900);
    EXPECT_EQ(f.measured_again, 0);
    f.run(100);
    EXPECT_EQ(f.measured_again, 1);
    f.run(60000);
    EXPECT_EQ(f.texts(), 2);
}

// single measurements do not end the state, and they give no new text
TEST(PositionWatch, SingleMeasurements)
{
    Flight f;
    f.source(false);
    f.run(3000);
    for (uint8_t i = 0; i < 30; i++) {
        f.source(true);
        f.run(1500);
        EXPECT_EQ(f.watch.value(), 0);
        f.source(false);
        f.run(1500);
        EXPECT_EQ(f.watch.value(), ESTIMATED);
    }
    EXPECT_EQ(f.texts(), 1);
}

// a warning comes 30 s after the last one at the earliest. It is not lost
TEST(PositionWatch, SpacingOfTheWarnings)
{
    Flight f;
    f.source(false);
    f.run(100);
    f.source(true);
    f.run(3000);
    EXPECT_EQ(f.measured_again, 1);
    f.source(false);
    f.run(26900);
    EXPECT_EQ(f.estimated, 1);
    f.run(100);
    EXPECT_EQ(f.estimated, 2);

    // a second loss that ends in this time has no text at all
    f.source(true);
    f.run(3000);
    EXPECT_EQ(f.measured_again, 2);
    f.source(false);
    f.run(3000);
    f.source(true);
    f.run(60000);
    EXPECT_EQ(f.texts(), 4);
}

// a flight that never had a measured position, for example in a hall
TEST(PositionWatch, FlightWithNoPosition)
{
    Flight f;
    f.in.armed = false;
    f.source(false);
    f.run(100);
    EXPECT_EQ(f.watch.value(), ESTIMATED);
    f.in.armed = true;
    f.run(60000);
    EXPECT_EQ(f.texts(), 0);
    EXPECT_EQ(f.watch.value(), ESTIMATED);
}

// the estimator does not know if it uses measurements
TEST(PositionWatch, SourceNotKnown)
{
    Flight f;
    f.in.measured = false;
    f.run(60000);
    EXPECT_EQ(f.texts(), 0);
    EXPECT_EQ(f.watch.value(), 0);
}

TEST(PositionWatch, Backup)
{
    Flight f;
    f.in.backup = true;
    f.in.ekf3 = false;
    f.run(100);
    EXPECT_EQ(f.backup, 1);
    EXPECT_EQ(f.watch.value(), NOT_EKF3);
    f.run(60000);
    EXPECT_EQ(f.texts(), 1);
    f.in.backup = false;
    f.in.ekf3 = true;
    f.run(2000);
    EXPECT_EQ(f.watch.value(), 0);
    EXPECT_EQ(f.backup_end, 0);
    f.run(100);
    EXPECT_EQ(f.backup_end, 1);
    EXPECT_EQ(f.texts(), 2);
}

// a different estimator that the parameter selects is no backup
TEST(PositionWatch, OtherConfiguredEstimator)
{
    Flight f;
    f.in.ekf3 = false;
    f.run(60000);
    EXPECT_EQ(f.texts(), 0);
    EXPECT_EQ(f.watch.value(), NOT_EKF3);
}

// the start of a flight does not tell the state of the flight before
TEST(PositionWatch, DisarmEndsTheState)
{
    Flight f;
    f.source(false);
    f.in.backup = true;
    f.run(100);
    f.in.armed = false;
    f.run(100);
    f.source(true);
    f.in.backup = false;
    f.in.armed = true;
    f.run(60000);
    EXPECT_EQ(f.measured_again, 0);
    EXPECT_EQ(f.backup_end, 0);
    EXPECT_EQ(f.texts(), 2);
}

TEST(PositionWatch, AllBits)
{
    Flight f;
    f.source(false);
    f.in.backup = true;
    f.in.ekf3 = false;
    f.step(50, 0);
    EXPECT_EQ(f.watch.value(), 7);
}

// the counter of the milliseconds starts again at 0 in each of the times
TEST(PositionWatch, CounterWrap)
{
    for (uint32_t before_ms = 0; before_ms < 42000; before_ms += 700) {
        Flight f(0U - before_ms - 200U);
        f.step(30, 0);
        EXPECT_EQ(f.moved, 1);
        f.source(false);
        f.run(3000);
        EXPECT_EQ(f.estimated, 1);
        f.source(true);
        f.run(2100);
        EXPECT_EQ(f.measured_again, 1);
        f.run(4600);
        EXPECT_EQ(f.watch.value(), MOVED) << before_ms;
        f.run(300);
        EXPECT_EQ(f.watch.value(), 0) << before_ms;
        f.source(false);
        f.run(20000);
        EXPECT_EQ(f.estimated, 1) << before_ms;
        f.run(3000);
        EXPECT_EQ(f.estimated, 2) << before_ms;
    }
}

AP_GTEST_MAIN()
