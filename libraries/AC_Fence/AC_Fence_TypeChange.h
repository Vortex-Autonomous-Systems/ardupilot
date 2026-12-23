#pragma once

#include <stdint.h>

/*
  Vortex: the rules for a change of FENCE_TYPE while the vehicle operates.

  The class remembers two things: the types that AC_Fence applied before, and
  if the fence is on. "On" is about the fences other than the floor. The
  active fences alone do not give it: with no active fence, a person or the
  auto-disable switched the fence off, or FENCE_TYPE had no type that can be
  active.

  The minimum altitude fence (the floor) has its own logic in AC_Fence. A
  change of FENCE_TYPE never makes it active here.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AC_Fence_TypeChange
{
public:
    // AC_FENCE_TYPE_ALT_MIN and AC_FENCE_ARMING_FENCES. AC_Fence.cpp compares
    // the values
    static constexpr uint8_t FLOOR = 8;
    static constexpr uint8_t OTHERS = 7;

    // FENCE_ENABLE or FENCE_AUTOENABLE changed, or the boot: AC_Fence
    // applies FENCE_TYPE as a whole
    void reset(bool enable, uint8_t type)
    {
        on = enable;
        known = type;
        off_without_floor = false;
        off_by_person = false;
    }

    // a command, a switch, the arm, the takeoff or the landing sets the
    // fences in mask to value. active: the active fences before it.
    // by_person is false for the automatic functions
    void command(bool value, uint8_t mask, uint8_t type, uint8_t active, bool by_person)
    {
        if (value) {
            off_without_floor = false;
        }
        if ((mask & OTHERS) == 0) {
            // A command for the floor only does not start the other fences,
            // and it does not stop them. But a person can switch off the
            // last active fence with it
            if (value || !by_person || (known & OTHERS) == 0) {
                return;
            }
        }
        if (value) {
            if (!on) {
                // a change that came while the fence was off stays without
                // effect
                known |= type;
            }
            on = true;
            return;
        }
        // a type that is new, but that update() did not see, is off too
        known |= type & mask & OTHERS;
        if ((mask & OTHERS) == OTHERS || (active & ~mask) == 0) {
            // an automatic function does not change the "off" of a person
            off_by_person = by_person || (!on && off_by_person);
            on = false;
            off_without_floor = (type & FLOOR) == 0;
        }
    }

    // Returns the added types that become active. refused is true if a type
    // was added, but the fence is off
    uint8_t update(uint8_t type, bool &refused)
    {
        const uint8_t added = type & ~known & OTHERS;
        known = type;
        refused = added != 0 && !on;
        return on ? added : 0;
    }

    // FENCE_AUTOENABLE changed, and FENCE_ENABLE did not. True if AC_Fence
    // applies the parameters as a whole, with reset(): FENCE_ENABLE is 0, or
    // an automatic function (the disarm, the landing) switched the fence off.
    // Else the fences stay as a person set them
    bool auto_enable_applies(bool enable) const { return !enable || (!on && !off_by_person); }

    bool is_on() const { return on; }

    // The types that can stay active. While the fence is off, only the floor
    // can be active
    uint8_t can_be_active(uint8_t type) const { return on ? type : (type & FLOOR); }

    // true if the fence was switched off while FENCE_TYPE did not have the
    // floor. A floor that comes later must not start by itself
    bool floor_stays_off() const { return off_without_floor; }

private:
    uint8_t known = 0;      // the types of the last update
    bool on = false;        // the fences other than the floor are on
    bool off_without_floor = false;
    bool off_by_person = false;     // valid while on is false
};
