/*
  The limits of a companion segment of Plane (F-10, F-22), and the rule for a
  segment that continues (Copter, Plane and Rover).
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

// the item 4 of a mission that changed at 500 ms, in a flight from 1000 ms on
static const SegmentRun::Item segment { 4, 1, 1000, { 120000, 5.0f, 40.0f, 60.0f } };
static const uint32_t MISSION_MS = 500;

static SegmentRun running_segment()
{
    SegmentRun run;
    run.start(segment, MISSION_MS);
    return run;
}

TEST(SegmentRun, SameItemContinuesUntilTheEnd)
{
    SegmentRun run;
    // no segment started
    EXPECT_FALSE(run.continues(segment, true));
    EXPECT_FALSE(run.continues(SegmentRun::Item {}, true));

    run.start(segment, MISSION_MS);
    EXPECT_TRUE(run.continues(segment, true));
    // a second resume
    run.start(segment, MISSION_MS);
    EXPECT_TRUE(run.continues(segment, true));

    // a limit tripped, or a different item started: the next start of the
    // same item is a new segment (a DO_JUMP)
    run.end();
    EXPECT_FALSE(run.continues(segment, true));
    run.start(segment, MISSION_MS);
    EXPECT_TRUE(run.continues(segment, true));
}

// an item that the vehicle skips is not active: its verify function ends it
TEST(SegmentRun, ActiveFromTheStartToTheEnd)
{
    SegmentRun run;
    EXPECT_FALSE(run.active());
    run.start(segment, MISSION_MS);
    EXPECT_TRUE(run.active());
    run.end();
    EXPECT_FALSE(run.active());
}

TEST(SegmentRun, DifferentItemOrFlightIsANewSegment)
{
    const struct {
        const char *what;
        void (*change)(SegmentRun::Item &item);
    } rows[] = {
        { "index", [](SegmentRun::Item &item) { item.index = 5; } },
        { "parameter", [](SegmentRun::Item &item) { item.p1 = 2; } },
        { "arm", [](SegmentRun::Item &item) { item.arm_ms = 1001; } },
    };
    for (const auto &row : rows) {
        const SegmentRun run = running_segment();
        SegmentRun::Item item = segment;
        row.change(item);
        EXPECT_FALSE(run.continues(item, true)) << row.what;
        EXPECT_FALSE(run.new_limits(item, true)) << row.what;
        // also with different limits this is not the same item
        item.limits.timeout_ms = 8000;
        EXPECT_FALSE(run.continues(item, true)) << row.what;
        EXPECT_FALSE(run.new_limits(item, true)) << row.what;
    }
    const SegmentRun run = running_segment();
    EXPECT_FALSE(run.continues(segment, false));
    EXPECT_FALSE(run.new_limits(segment, false));
    EXPECT_TRUE(run.continues(segment, true));
}

// one changed limit makes a new segment. The new value can be smaller, larger
// or no limit
TEST(SegmentRun, DifferentLimitIsANewSegment)
{
    const struct {
        const char *what;
        SegmentRun::Limits limits;
    } rows[] = {
        { "shorter time", { 8000, 5.0f, 40.0f, 60.0f } },
        { "longer time", { 240000, 5.0f, 40.0f, 60.0f } },
        { "no time", { 0, 5.0f, 40.0f, 60.0f } },
        { "lowest height", { 120000, 6.0f, 40.0f, 60.0f } },
        { "highest height", { 120000, 5.0f, 39.0f, 60.0f } },
        { "distance", { 120000, 5.0f, 40.0f, 59.5f } },
        { "no item", {} },
    };
    for (const auto &row : rows) {
        SegmentRun run = running_segment();
        SegmentRun::Item item = segment;
        item.limits = row.limits;
        EXPECT_TRUE(run.differs(item.limits)) << row.what;
        EXPECT_FALSE(run.continues(item, true)) << row.what;
        EXPECT_TRUE(run.new_limits(item, true)) << row.what;
        EXPECT_FALSE(run.new_limits(item, false)) << row.what;
        // the new segment has the new limits
        run.start(item, MISSION_MS);
        EXPECT_FALSE(run.differs(item.limits)) << row.what;
        EXPECT_TRUE(run.continues(item, true)) << row.what;
        EXPECT_FALSE(run.continues(segment, true)) << row.what;
    }
    const SegmentRun run = running_segment();
    EXPECT_FALSE(run.differs(segment.limits));
    EXPECT_FALSE(run.new_limits(segment, true));
}

// a segment with no limits also continues. A segment that ended has no new
// limits: its next start is a usual start
TEST(SegmentRun, NoLimitsAndNoSegment)
{
    SegmentRun::Item item = segment;
    item.limits = {};
    SegmentRun run;
    EXPECT_FALSE(run.new_limits(segment, true));
    run.start(item, MISSION_MS);
    EXPECT_TRUE(run.continues(item, true));
    run.end();
    EXPECT_FALSE(run.new_limits(segment, true));
}

// the vehicle reads the limits one time after each change of the mission
TEST(SegmentRun, MissionChange)
{
    SegmentRun run = running_segment();
    EXPECT_FALSE(run.mission_changed(MISSION_MS));
    EXPECT_TRUE(run.mission_changed(MISSION_MS + 1));
    EXPECT_FALSE(run.mission_changed(MISSION_MS + 1));
    // the clock starts again at 0 after 49 days
    EXPECT_TRUE(run.mission_changed(3));

    // a start reads the limits
    SegmentRun restarted = running_segment();
    restarted.start(segment, 700);
    EXPECT_FALSE(restarted.mission_changed(700));
    EXPECT_TRUE(restarted.mission_changed(800));

    SegmentRun ended = running_segment();
    ended.end();
    EXPECT_FALSE(ended.mission_changed(700));
    SegmentRun never;
    EXPECT_FALSE(never.mission_changed(700));
}

TEST(SegmentRun, ValuesOfTheLimits)
{
    EXPECT_TRUE(SegmentRun::none(SegmentRun::Limits {}));
    EXPECT_FALSE(SegmentRun::none(SegmentRun::Limits { 1000, 0.0f, 0.0f, 0.0f }));
    EXPECT_FALSE(SegmentRun::none(SegmentRun::Limits { 0, -5.0f, 0.0f, 0.0f }));
    EXPECT_FALSE(SegmentRun::none(SegmentRun::Limits { 0, 0.0f, 5.0f, 0.0f }));
    EXPECT_FALSE(SegmentRun::none(SegmentRun::Limits { 0, 0.0f, 0.0f, 5.0f }));

    EXPECT_TRUE(SegmentRun::valid(SegmentRun::Limits {}));
    EXPECT_TRUE(SegmentRun::valid(segment.limits));
    for (const float value : { float(NAN), float(INFINITY), -float(INFINITY) }) {
        EXPECT_FALSE(SegmentRun::valid(SegmentRun::Limits { 1000, value, 0.0f, 0.0f }));
        EXPECT_FALSE(SegmentRun::valid(SegmentRun::Limits { 1000, 0.0f, value, 0.0f }));
        EXPECT_FALSE(SegmentRun::valid(SegmentRun::Limits { 1000, 0.0f, 0.0f, value }));
    }
}

AP_GTEST_MAIN()
