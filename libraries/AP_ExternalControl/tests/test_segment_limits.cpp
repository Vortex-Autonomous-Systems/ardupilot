/*
  The limits of a companion segment of Plane (F-10, F-22).
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_ExternalControl/AP_ExternalControl_SegmentLimits.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using SegmentLimits = AP_ExternalControl_SegmentLimits;
using Trip = SegmentLimits::Trip;

// start times: a segment also crosses the overflow of millis()
static const uint32_t starts[] { 0, 1, 100000, UINT32_MAX - 1500, UINT32_MAX - 999, UINT32_MAX };

static const SegmentLimits::Limits no_limits { 0, 0.0f, 0.0f, 0.0f };
static const SegmentLimits::Limits all_limits { 600000, 20.0f, 100.0f, 50.0f };

static const SegmentLimits::Position inside { true, 50.0f, true, 10.0f };
static const SegmentLimits::Position no_data { false, 0.0f, false, 0.0f };
static const SegmentLimits::Position no_height { false, 0.0f, true, 10.0f };
static const SegmentLimits::Position no_distance { true, 50.0f, false, 0.0f };

TEST(SegmentLimits, EachSegmentHasATimeLimit)
{
    EXPECT_EQ(60000U, SegmentLimits::time_limit_ms(0));
    EXPECT_EQ(5000U, SegmentLimits::time_limit_ms(5000));
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        SegmentLimits a;
        EXPECT_EQ(Trip::NONE, a.check(no_limits, inside, start, start + 59999));
        EXPECT_EQ(Trip::TIME, a.check(no_limits, inside, start, start + 60000));
        // also with no position data
        SegmentLimits b;
        EXPECT_EQ(Trip::NONE, b.check(no_limits, no_data, start, start + 59999));
        EXPECT_EQ(Trip::TIME, b.check(no_limits, no_data, start, start + 60000));

        SegmentLimits::Limits limits = no_limits;
        limits.timeout_ms = 5000;
        SegmentLimits c;
        EXPECT_EQ(Trip::NONE, c.check(limits, inside, start, start + 4999));
        EXPECT_EQ(Trip::TIME, c.check(limits, inside, start, start + 5000));
    }
}

TEST(SegmentLimits, HeightAndDistance)
{
    SegmentLimits s;
    SegmentLimits::Position p = inside;
    EXPECT_EQ(Trip::NONE, s.check(all_limits, p, 0, 1000));
    p.height_m = 20.0f;
    EXPECT_EQ(Trip::NONE, s.check(all_limits, p, 0, 1000));
    p.height_m = 19.9f;
    EXPECT_EQ(Trip::LOWEST_HEIGHT, s.check(all_limits, p, 0, 1000));
    p.height_m = 100.0f;
    EXPECT_EQ(Trip::NONE, s.check(all_limits, p, 0, 1000));
    p.height_m = 100.1f;
    EXPECT_EQ(Trip::HIGHEST_HEIGHT, s.check(all_limits, p, 0, 1000));
    p.height_m = 50.0f;
    p.distance_m = 50.0f;
    EXPECT_EQ(Trip::NONE, s.check(all_limits, p, 0, 1000));
    p.distance_m = 50.1f;
    EXPECT_EQ(Trip::DISTANCE, s.check(all_limits, p, 0, 1000));
}

TEST(SegmentLimits, ZeroDisablesALimit)
{
    SegmentLimits s;
    SegmentLimits::Position p { true, -500.0f, true, 1.0e6f };
    EXPECT_EQ(Trip::NONE, s.check(no_limits, p, 0, 1000));
    p.height_m = 1.0e6f;
    EXPECT_EQ(Trip::NONE, s.check(no_limits, p, 0, 1000));
    // a limit that is not set needs no position data
    for (uint32_t t = 0; t < 59000; t += 500) {
        EXPECT_EQ(Trip::NONE, s.check(no_limits, no_data, 0, t));
    }
}

TEST(SegmentLimits, EachLimitAlone)
{
    const SegmentLimits::Position low { true, -500.0f, true, 1.0f };
    const SegmentLimits::Position high { true, 1.0e6f, true, 1.0f };
    const SegmentLimits::Position far_away { true, 50.0f, true, 1.0e6f };
    SegmentLimits s;

    SegmentLimits::Limits limits = no_limits;
    limits.alt_min_m = 20.0f;
    EXPECT_EQ(Trip::LOWEST_HEIGHT, s.check(limits, low, 0, 1000));
    EXPECT_EQ(Trip::NONE, s.check(limits, high, 0, 1000));
    EXPECT_EQ(Trip::NONE, s.check(limits, far_away, 0, 1000));

    limits = no_limits;
    limits.alt_max_m = 100.0f;
    EXPECT_EQ(Trip::NONE, s.check(limits, low, 0, 1000));
    EXPECT_EQ(Trip::HIGHEST_HEIGHT, s.check(limits, high, 0, 1000));
    EXPECT_EQ(Trip::NONE, s.check(limits, far_away, 0, 1000));

    limits = no_limits;
    limits.horiz_max_m = 50.0f;
    EXPECT_EQ(Trip::NONE, s.check(limits, low, 0, 1000));
    EXPECT_EQ(Trip::NONE, s.check(limits, high, 0, 1000));
    EXPECT_EQ(Trip::DISTANCE, s.check(limits, far_away, 0, 1000));
}

TEST(SegmentLimits, PositionLostAfter2Seconds)
{
    for (const auto &missing : {no_data, no_height, no_distance}) {
        for (const uint32_t start : starts) {
            SCOPED_TRACE(start);
            SegmentLimits s;
            // the first call without data starts the time
            EXPECT_EQ(Trip::NONE, s.check(all_limits, missing, start, start));
            EXPECT_EQ(Trip::NONE, s.check(all_limits, missing, start, start + 1999));
            EXPECT_EQ(Trip::POSITION_LOST, s.check(all_limits, missing, start, start + 2000));
        }
    }
}

TEST(SegmentLimits, DataBackInBetweenStartsTheTimeAgain)
{
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        SegmentLimits s;
        EXPECT_EQ(Trip::NONE, s.check(all_limits, no_data, start, start));
        EXPECT_EQ(Trip::NONE, s.check(all_limits, no_data, start, start + 1999));
        EXPECT_EQ(Trip::NONE, s.check(all_limits, inside, start, start + 2000));
        EXPECT_EQ(Trip::NONE, s.check(all_limits, no_data, start, start + 2010));
        EXPECT_EQ(Trip::NONE, s.check(all_limits, no_data, start, start + 4009));
        EXPECT_EQ(Trip::POSITION_LOST, s.check(all_limits, no_data, start, start + 4010));
    }
}

TEST(SegmentLimits, OneMissingSourceIsSufficient)
{
    // the height comes back but the distance is still lost: the time goes on
    SegmentLimits s;
    EXPECT_EQ(Trip::NONE, s.check(all_limits, no_height, 0, 1000));
    EXPECT_EQ(Trip::NONE, s.check(all_limits, no_distance, 0, 2000));
    EXPECT_EQ(Trip::POSITION_LOST, s.check(all_limits, no_distance, 0, 3000));
}

TEST(SegmentLimits, ALimitWithDataTripsAlsoWhenTheOtherIsLost)
{
    SegmentLimits s;
    const SegmentLimits::Position far_away { false, 0.0f, true, 60.0f };
    EXPECT_EQ(Trip::DISTANCE, s.check(all_limits, far_away, 0, 1000));
    const SegmentLimits::Position low { true, 5.0f, false, 0.0f };
    EXPECT_EQ(Trip::LOWEST_HEIGHT, s.check(all_limits, low, 0, 1000));
}

TEST(SegmentLimits, ANewSegmentStartsAgain)
{
    SegmentLimits s;
    EXPECT_EQ(Trip::NONE, s.check(all_limits, no_data, 0, 1000));
    s.start();
    EXPECT_EQ(Trip::NONE, s.check(all_limits, no_data, 10000, 10000));
    EXPECT_EQ(Trip::NONE, s.check(all_limits, no_data, 10000, 11999));
    EXPECT_EQ(Trip::POSITION_LOST, s.check(all_limits, no_data, 10000, 12000));
}

using SegmentRun = AP_ExternalControl_SegmentRun;

TEST(SegmentRun, SameItemContinuesUntilTheEnd)
{
    const SegmentRun::Item item { 4, 1, 1000 };
    SegmentRun run;
    // no segment started
    EXPECT_FALSE(run.continues(item, true));
    EXPECT_FALSE(run.continues(SegmentRun::Item {}, true));

    run.start(item);
    EXPECT_TRUE(run.continues(item, true));
    // a second resume
    run.start(item);
    EXPECT_TRUE(run.continues(item, true));

    // a limit tripped, or a different item started: the next start of the
    // same item is a new segment (a DO_JUMP)
    run.end();
    EXPECT_FALSE(run.continues(item, true));
    run.start(item);
    EXPECT_TRUE(run.continues(item, true));
}

// an item that the vehicle skips is not active: its verify function ends it
TEST(SegmentRun, ActiveFromTheStartToTheEnd)
{
    SegmentRun run;
    EXPECT_FALSE(run.active());
    run.start(SegmentRun::Item { 4, 1, 1000 });
    EXPECT_TRUE(run.active());
    run.end();
    EXPECT_FALSE(run.active());
}

TEST(SegmentRun, DifferentItemOrFlightIsANewSegment)
{
    const SegmentRun::Item item { 4, 1, 1000 };
    SegmentRun run;
    run.start(item);
    EXPECT_FALSE(run.continues(SegmentRun::Item { 5, 1, 1000 }, true));
    EXPECT_FALSE(run.continues(SegmentRun::Item { 4, 2, 1000 }, true));
    EXPECT_FALSE(run.continues(SegmentRun::Item { 4, 1, 1001 }, true));
    EXPECT_FALSE(run.continues(item, false));
    EXPECT_TRUE(run.continues(item, true));
}

AP_GTEST_MAIN()
