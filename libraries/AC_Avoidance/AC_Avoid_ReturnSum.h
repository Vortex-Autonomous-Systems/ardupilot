#pragma once

#include <AP_Math/AP_Math.h>

/*
  Vortex (owner ruling of 2026-12-25): the total limit of the ways around
  obstacles that the companion proposes in the Return.

  With no outer limit of the fence, a companion with a fault can report an
  obstacle that is not there, and propose one way after the other. Then all ways
  together have RTL_OBS_WAY at most. With an outer limit only each way has this
  limit. AP_ExternalControl_FenceRule tells if there is an outer limit.

  The sum counts in each case, because the fence can change in flight. It starts
  again only when the vehicle is disarmed. Thus no change of the mode, no
  failsafe and no companion starts it again: a companion cannot arm.

  A way counts with its full length when the vehicle starts to fly it, also if
  an obstacle ends it early. A way that the vehicle does not fly does not count.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AC_Avoid_ReturnSum
{
public:
    // the vehicle is disarmed
    void start() { *this = AC_Avoid_ReturnSum(); }

    // The largest length of the next way. way_max_m: RTL_OBS_WAY. A value that is not finite permits no way
    float limit_m(float way_max_m, bool outer_limit) const
    {
        if (!isfinite(way_max_m) || !is_positive(way_max_m)) {
            return 0.0f;
        }
        return outer_limit ? way_max_m : MAX(way_max_m - flown_m, 0.0f);
    }

    // a new way has correct checks. It does not count before flies()
    void accepted(float length_m)
    {
        way_m = length_m;
        counted = false;
    }

    // Can the vehicle fly the accepted way? The fence can go off between the checks and the flight. A way that the vehicle
    // flies now continues to its end
    bool permitted(float way_max_m, bool outer_limit) const
    {
        return counted || outer_limit || way_m <= limit_m(way_max_m, false);
    }

    // The vehicle starts a leg. The first leg counts the way. True one time: tell the pilot that no fence is on
    bool flies(bool outer_limit)
    {
        if (counted) {
            return false;
        }
        counted = true;
        // a length that is not finite uses all
        flown_m += isfinite(way_m) ? way_m : FLT_MAX;
        if (outer_limit || fence_text) {
            return false;
        }
        fence_text = true;
        return true;
    }

    // The length of a way was too large. True one time, if only the sum refused it: tell the pilot
    bool refused(float length_m, float way_max_m, bool outer_limit)
    {
        if (limit_text || outer_limit || !(length_m <= limit_m(way_max_m, true))) {
            return false;
        }
        limit_text = true;
        return true;
    }

private:
    float flown_m = 0.0f;       // the ways that the vehicle started to fly
    float way_m = 0.0f;         // the accepted way
    bool counted = true;        // no way waits for its flight
    bool fence_text = false;
    bool limit_text = false;
};
