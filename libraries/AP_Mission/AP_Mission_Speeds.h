#pragma once

#include "AP_Mission.h"

/*
  Vortex: the speeds of the mission in a pause of AUTO.

  An item DO_CHANGE_SPEED, or a person in AUTO, sets a speed along the ground,
  a climb speed or a descent speed. A different flight mode then stops the
  mission. When AUTO starts again, the three speeds are active again only if
  each of these conditions is true:
  - The mission continues, and it does not start at its first item.
  - The navigation item is the item of the stop.
  - No upload came in the pause, also not the same mission again.
  - The mission had no reset. A disarm of a Copter has one, and so has a start
    at the first item.
  In all other cases the mission has no own speed, until an item sets one.

  A speed that a person sets in the pause replaces the speed of the mission,
  while the conditions are true.

  The class uses only the mission of its arguments, so that a unit test can
  prove it.
 */
class AP_Mission_Speeds
{
public:
    // in m/s, 0 if the mission has no own speed
    float xy = 0;
    float up = 0;
    float down = 0;

    enum class Axis : uint8_t {
        HORIZONTAL,
        CLIMB,
        DESCENT,
    };

    // true if the mission has an own speed
    bool any() const { return is_positive(xy) || is_positive(up) || is_positive(down); }

    // AUTO ended. The mission can continue later
    void pause(const AP_Mission &mission)
    {
        paused = true;
        nav_index = mission.get_current_nav_index();
        change_ms = mission.last_change_time_ms();
        resets = mission.num_resets();
    }

    // Call it before AUTO starts or resumes the mission. A second call in the same start has no effect
    void start_or_resume(const AP_Mission &mission)
    {
        if (paused && !continues(mission)) {
            xy = 0;
            up = 0;
            down = 0;
        }
        paused = false;
    }

    // A person sets a speed in a different flight mode. Returns false if the mission does not use it
    bool set_in_pause(const AP_Mission &mission, Axis axis, float speed_ms)
    {
        if (!paused || !continues(mission) || !is_positive(speed_ms)) {
            return false;
        }
        switch (axis) {
        case Axis::HORIZONTAL:
            xy = speed_ms;
            break;
        case Axis::CLIMB:
            up = speed_ms;
            break;
        case Axis::DESCENT:
            down = speed_ms;
            break;
        }
        return true;
    }

private:
    // the mission continues at the item of the stop, with no change since then
    bool continues(const AP_Mission &mission) const
    {
        return mission.continues_at_item() &&
               nav_index == mission.get_current_nav_index() &&
               change_ms == mission.last_change_time_ms() &&
               resets == mission.num_resets();
    }

    bool paused = false;        // AUTO ended, and it did not start again
    uint16_t nav_index = 0;     // the navigation item at the end of AUTO
    uint32_t change_ms = 0;     // the time of the last upload at the end of AUTO
    uint16_t resets = 0;        // the number of resets at the end of AUTO
};
