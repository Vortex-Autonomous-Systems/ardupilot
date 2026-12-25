/*
  The texts of the mission item DO_GRIPPER.
 */
#include <AP_gtest.h>

#include <string.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Gripper/AP_Gripper_Mission.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_Gripper_Mission Mission;

TEST(GripperMission, TheStartOfAnItem)
{
    EXPECT_STREQ(Mission::start_text(true, Mission::Start::COMMANDED), "Gripper Released");
    EXPECT_STREQ(Mission::start_text(false, Mission::Start::COMMANDED), "Gripper Grabbed");
    EXPECT_STREQ(Mission::start_text(true, Mission::Start::SENT), "Gripper release sent");
    EXPECT_STREQ(Mission::start_text(false, Mission::Start::SENT), "Gripper grab sent");
    EXPECT_STREQ(Mission::start_text(true, Mission::Start::NOT_SENT), "Mission: load NOT released");
    EXPECT_STREQ(Mission::start_text(false, Mission::Start::NOT_SENT), "Mission: load NOT grabbed");
}

TEST(GripperMission, AConfirmedCommandHasNoWarning)
{
    for (const bool release : { false, true }) {
        Mission mission;
        mission.sent(release);
        EXPECT_EQ(mission.end_text(Mission::End::CONFIRMED), nullptr);
        // the next result is for a command of a different source
        EXPECT_EQ(mission.end_text(Mission::End::REFUSED), nullptr);
    }
}

TEST(GripperMission, AFailureHasOneWarning)
{
    struct Row {
        bool release;
        Mission::End end;
        const char *text;
    };
    const Row rows[] {
        { true, Mission::End::REFUSED, "Mission: load NOT released" },
        { false, Mission::End::REFUSED, "Mission: load NOT grabbed" },
        { true, Mission::End::UNKNOWN, "Mission: load release not confirmed" },
        { false, Mission::End::UNKNOWN, "Mission: load grab not confirmed" },
    };
    for (const Row &row : rows) {
        Mission mission;
        mission.sent(row.release);
        EXPECT_STREQ(mission.end_text(row.end), row.text);
        EXPECT_EQ(mission.end_text(row.end), nullptr);
    }
}

TEST(GripperMission, ACommandOfADifferentSource)
{
    Mission mission;
    for (const Mission::End end : { Mission::End::CONFIRMED, Mission::End::REFUSED, Mission::End::UNKNOWN }) {
        EXPECT_EQ(mission.end_text(end), nullptr);
    }
}

AP_GTEST_MAIN()
