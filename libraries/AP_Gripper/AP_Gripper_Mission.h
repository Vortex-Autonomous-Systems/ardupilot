#pragma once

#include <stdint.h>

/*
  Vortex: the texts of the mission item DO_GRIPPER. The mission always
  continues (owner ruling of 2026-12-25), so the texts must say only what is
  true.

  - A gripper with no confirmation (servo, EPM): the text names the own
    command of the vehicle.
  - A payload board: the text says that the command is sent. The board
    confirms it later, with the texts of AP_Gripper_MAVLink. If the board
    refuses the command, the load is not released. If the result is not known
    (no answer, or a new command replaced it), the text says that.
  - No gripper, no output, no link, or a busy link: nothing was sent.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AP_Gripper_Mission
{
public:
    enum class Start : uint8_t {
        COMMANDED,  // the gripper moves, and it has no confirmation
        SENT,       // the command went to the payload board
        NOT_SENT,   // no gripper can do the command
    };

    enum class End : uint8_t {
        CONFIRMED,
        REFUSED,
        UNKNOWN,    // no answer, or a new command replaced this one
    };

    // the text at the start of the item
    static const char *start_text(bool release, Start start)
    {
        switch (start) {
        case Start::COMMANDED:
            return release ? "Gripper Released" : "Gripper Grabbed";
        case Start::SENT:
            return release ? "Gripper release sent" : "Gripper grab sent";
        case Start::NOT_SENT:
            break;
        }
        return failure_text(release);
    }

    // the command of an item went to the payload board
    void sent(bool release)
    {
        waits = true;
        waits_for_release = release;
    }

    // the last command to the payload board has its result. Returns the warning for the item, or nullptr
    const char *end_text(End end)
    {
        if (!waits) {
            // no item waits: the command came from a different source
            return nullptr;
        }
        waits = false;
        switch (end) {
        case End::CONFIRMED:
            break;
        case End::REFUSED:
            return failure_text(waits_for_release);
        case End::UNKNOWN:
            return waits_for_release ? "Mission: load release not confirmed" : "Mission: load grab not confirmed";
        }
        return nullptr;
    }

private:
    static const char *failure_text(bool release)
    {
        return release ? "Mission: load NOT released" : "Mission: load NOT grabbed";
    }

    bool waits = false;
    bool waits_for_release = false;
};
