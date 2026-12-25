/*
  Vortex: the last change of the gripper, and the source of its command. The
  station and the companion get it as VX_GRIP (NAMED_VALUE_INT,
  GCS_Companion.cpp), so that a program does not read a text.

  The numbers of the states and of the sources are a contract: the interface
  autopilot-mavlink-profile. Do not change a number, and do not use a number
  again.

  The class uses only its arguments, so that a unit test can prove it.
 */
#pragma once

#include <stdint.h>

class AP_Gripper_Record
{
public:
    enum class State : uint8_t {
        NOT_KNOWN = 0,
        GRABBING = 1,
        GRABBED = 2,
        RELEASING = 3,
        RELEASED = 4,
    };

    // who gave the last command that changed the state
    enum class Source : uint8_t {
        NOT_KNOWN = 0,
        PILOT = 1,
        STATION = 2,
        COMPANION = 3,
        MISSION = 4,
        SCRIPT = 5,
        AUTOPILOT = 6,      // the autopilot itself: a failsafe, a thrust loss, a grab by time
    };

    // the instance of the only gripper, as in MAV_CMD_DO_GRIPPER
    static constexpr uint8_t INSTANCE = 1;

    // The state of the gripper changed. A command that changes no state gives
    // no record
    void change(uint32_t now_ms, State new_state, Source new_source)
    {
        state = new_state;
        source = new_source;
        change_ms = now_ms;
        // 1 to 32767, then 1 again
        number = number >= 0x7FFFU ? 1 : number + 1;
    }

    // the state follows from the last command, for example the end of a movement
    void follow(uint32_t now_ms, State new_state) { change(now_ms, new_state, source); }

    // 0 before the first change after the boot
    uint16_t change_number() const { return number; }
    uint32_t change_time_ms() const { return change_ms; }

    // VX_GRIP. Bit 31 is 0
    int32_t value() const
    {
        return int32_t(uint32_t(state) |
                       (uint32_t(source) << 4) |
                       (uint32_t(INSTANCE) << 8) |
                       (uint32_t(number) << 16));
    }

    /*
      The sends of the record on one link: a new change at once, 3 times at
      1 Hz, then each 10 s until the next change. Two sends have 100 ms or more
      between them
     */
    class Repeat
    {
    public:
        bool due(uint32_t now_ms, uint16_t change) const
        {
            if (change == 0) {
                return false;
            }
            const uint32_t since_ms = now_ms - last_ms;
            if (change != last_change) {
                return last_change == 0 || since_ms >= 100;
            }
            return since_ms >= (sends < 3 ? 1000U : 10000U);
        }
        void sent(uint32_t now_ms, uint16_t change)
        {
            if (change != last_change) {
                last_change = change;
                sends = 0;
            }
            if (sends < 3) {
                sends++;
            }
            last_ms = now_ms;
        }

    private:
        uint32_t last_ms = 0;
        uint16_t last_change = 0;
        uint8_t sends = 0;
    };

private:
    State state = State::NOT_KNOWN;
    Source source = Source::NOT_KNOWN;
    uint32_t change_ms = 0;
    uint16_t number = 0;
};
