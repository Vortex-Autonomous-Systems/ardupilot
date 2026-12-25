/*
  Vortex: the table of the auxiliary function 40 on Copter (rule of
  2026-12-24): the source, the state and the position.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_Avoidance/AC_Avoid_ReturnSwitch.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_Avoid_ReturnSwitch Switch;
typedef Switch::Answer Answer;
typedef Switch::Source Source;

TEST(ReturnSwitch, SwitchOfThePilotInEachState)
{
    for (const Source source : { Source::INIT, Source::RC, Source::BUTTON }) {
        for (uint8_t position = 0; position < 3; position++) {
            for (uint8_t i = 0; i < 4; i++) {
                EXPECT_EQ(Answer::SWITCH, Switch::answer(source, position, (i & 1) != 0, (i & 2) != 0))
                        << int(source) << " " << int(position) << " " << int(i);
            }
        }
    }
}

TEST(ReturnSwitch, CommandOutsideAReturnIsRefused)
{
    for (const Source source : { Source::MAVLINK, Source::MISSION, Source::SCRIPTING }) {
        for (uint16_t position = 0; position <= 255; position++) {
            EXPECT_EQ(Answer::REFUSED_NO_RETURN, Switch::answer(source, position, false, true)) << int(source) << " " << position;
            EXPECT_EQ(Answer::REFUSED_NO_RETURN, Switch::answer(source, position, false, false)) << int(source) << " " << position;
        }
    }
}

TEST(ReturnSwitch, CommandInAReturn)
{
    for (const Source source : { Source::MAVLINK, Source::MISSION, Source::SCRIPTING }) {
        EXPECT_EQ(Answer::STRAIGHT, Switch::answer(source, 0, true, true));
        EXPECT_EQ(Answer::STRAIGHT, Switch::answer(source, 0, true, false));
        EXPECT_EQ(Answer::AROUND, Switch::answer(source, 2, true, true));
        // the switch of the pilot is low: it wins
        EXPECT_EQ(Answer::REFUSED, Switch::answer(source, 2, true, false));
        for (uint16_t position = 0; position <= 255; position++) {
            if (position != 0 && position != 2) {
                EXPECT_EQ(Answer::REFUSED, Switch::answer(source, position, true, true)) << position;
                EXPECT_EQ(Answer::REFUSED, Switch::answer(source, position, true, false)) << position;
            }
        }
    }
}

AP_GTEST_MAIN()
