#pragma once

#include <RC_Channel/RC_Channel.h>

/*
  Vortex: who can switch the obstacle functions of Copter (auxiliary function
  40). Rule of 2026-12-24:
  - The switch of the pilot and a button have their effect in each mode.
  - A command of a link, a mission or a script can select only "straight home",
    and only in a Return around obstacles. A late or repeated command must not
    remove the stop in the other modes.

  The class uses only its arguments, so that a unit test can prove the table.
 */
class AC_Avoid_ReturnSwitch
{
public:
    typedef RC_Channel::AuxFuncTrigger::Source Source;

    enum class Answer : uint8_t {
        SWITCH,             // the switch of the pilot: the effect of ArduPilot
        STRAIGHT,           // this Return flies straight home
        AROUND,             // this Return flies around obstacles again
        REFUSED,
        REFUSED_NO_RETURN,  // refused, because there is no Return around obstacles
    };

    // position: 0 off, 1 middle, 2 on. in_return: a Return around obstacles is
    // active. switch_on: the switch of the pilot permits the obstacle functions
    static Answer answer(Source source, uint8_t position, bool in_return, bool switch_on)
    {
        switch (source) {
        case Source::INIT:
        case Source::RC:
        case Source::BUTTON:
            return Answer::SWITCH;
        case Source::MAVLINK:
        case Source::MISSION:
        case Source::SCRIPTING:
            break;
        }
        if (!in_return) {
            return Answer::REFUSED_NO_RETURN;
        }
        if (position == 0) {
            return Answer::STRAIGHT;
        }
        if (position == 2 && switch_on) {
            return Answer::AROUND;
        }
        return Answer::REFUSED;
    }
};
