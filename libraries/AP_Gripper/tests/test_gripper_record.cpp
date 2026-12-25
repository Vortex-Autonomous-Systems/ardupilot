/*
  Vortex: the bits of VX_GRIP and its sends. The numbers are the contract with the
  station and the companion (autopilot-mavlink-profile). They are here as values,
  and not as names of the header: a test must fail when somebody changes them.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Gripper/AP_Gripper_Record.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using State = AP_Gripper_Record::State;
using Source = AP_Gripper_Record::Source;

TEST(GripperRecord, NoChange)
{
    AP_Gripper_Record r;
    EXPECT_EQ(r.change_number(), 0);
}

TEST(GripperRecord, EachStateAndSource)
{
    const State states[] { State::NOT_KNOWN, State::GRABBING, State::GRABBED, State::RELEASING, State::RELEASED };
    const Source sources[] { Source::NOT_KNOWN, Source::PILOT, Source::STATION, Source::COMPANION, Source::MISSION, Source::SCRIPT, Source::AUTOPILOT };
    for (uint8_t state = 0; state < 5; state++) {
        for (uint8_t source = 0; source < 7; source++) {
            AP_Gripper_Record r;
            r.change(1234, states[state], sources[source]);
            EXPECT_EQ(r.value(), 0x00010100 | source << 4 | state);
            EXPECT_EQ(r.change_time_ms(), 1234U);
        }
    }
}

// a release of the companion, and its end
TEST(GripperRecord, TheEndKeepsTheSource)
{
    AP_Gripper_Record r;
    r.change(1000, State::RELEASING, Source::COMPANION);
    EXPECT_EQ(r.value(), 0x00010133);
    r.follow(1500, State::RELEASED);
    EXPECT_EQ(r.value(), 0x00020134);
    EXPECT_EQ(r.change_time_ms(), 1500U);
    r.change(2000, State::GRABBING, Source::PILOT);
    EXPECT_EQ(r.value(), 0x00030111);
}

TEST(GripperRecord, NumberStartsAgainAtOne)
{
    AP_Gripper_Record r;
    for (uint32_t i = 1; i <= 0x7FFF; i++) {
        r.change(i, State::RELEASED, Source::STATION);
        ASSERT_EQ(r.change_number(), i);
        ASSERT_GT(r.value(), 0);
    }
    r.change(0, State::RELEASED, Source::STATION);
    EXPECT_EQ(r.change_number(), 1);
}

// the number of sends of one change from start_ms to end_ms
static uint32_t sends(AP_Gripper_Record::Repeat &r, uint16_t change, uint32_t start_ms, uint32_t time_ms)
{
    uint32_t count = 0;
    for (uint32_t t = 0; t < time_ms; t += 10) {
        if (r.due(start_ms + t, change)) {
            r.sent(start_ms + t, change);
            count++;
        }
    }
    return count;
}

TEST(GripperRecord, Repeat)
{
    for (const uint32_t start_ms : { 0U, 5000U, 0xFFFFFC00U }) {
        AP_Gripper_Record::Repeat r;
        EXPECT_EQ(sends(r, 0, start_ms - 60000U, 60000), 0U);
        // at once, then after 1 s and 2 s, then each 10 s
        EXPECT_TRUE(r.due(start_ms, 1));
        EXPECT_EQ(sends(r, 1, start_ms, 1000), 1U);
        EXPECT_EQ(sends(r, 1, start_ms + 1000, 1000), 1U);
        EXPECT_EQ(sends(r, 1, start_ms + 2000, 10000), 1U);
        EXPECT_EQ(sends(r, 1, start_ms + 12000, 10000), 1U);
        // a new change does not wait for this time
        EXPECT_TRUE(r.due(start_ms + 22000, 2));
        EXPECT_EQ(sends(r, 2, start_ms + 22000, 2500), 3U);
        // but two sends have 100 ms between them
        r.sent(start_ms + 30000, 3);
        EXPECT_FALSE(r.due(start_ms + 30090, 4));
        EXPECT_TRUE(r.due(start_ms + 30100, 4));
        // the number starts again
        r.sent(start_ms + 40000, 0x7FFF);
        EXPECT_TRUE(r.due(start_ms + 40100, 1));
    }
}

AP_GTEST_MAIN()
