#pragma once

#include <AP_Math/AP_Math.h>
#include <AC_PID/AC_P_1D.h>

/*
  Vortex: the limits of the position controller on the down axis
  (AC_PosControl::D_set_correction_speed_accel_m()).

  Down is positive. A target above the vehicle thus gives a negative error,
  and the lowest output of the controller is the climb. The highest output is
  the descent. The controller also limits its error: the largest error is the
  distance in which it stops from the largest speed. A vehicle that an updraft
  lifts more than this holds a new, larger height.

  The class uses only its arguments, so that a unit test can prove it.
 */
class AC_VerticalLimits
{
public:
    // the largest speeds of the correction (m/s) and its largest acceleration (m/s/s). Their signs have no effect
    static void set(AC_P_1D &p_pos_d, float descent_ms, float climb_ms, float accel_mss)
    {
        p_pos_d.set_limits(-fabsf(climb_ms), fabsf(descent_ms), fabsf(accel_mss), 0.0f);
    }
};
