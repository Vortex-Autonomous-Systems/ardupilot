/*
  Vortex: does the vehicle know its position and its velocity? The DDS client
  sends an estimate to the companion only if the answer is yes. No message
  tells the companion that the value is not known.

  A function of the AHRS that returns true is not sufficient. With no own
  estimate the EKF gives the raw position of the GPS and returns true, and
  its velocity has no validity at all. The flags of the filter have the
  answer. This class does not depend on DDS.
 */
#pragma once

#include <AP_NavEKF/AP_Nav_Common.h>

class AP_DDS_Estimate
{
public:
    struct Input {
        // the flags of the filter that the operator selected
        nav_filter_status filter;
        // that filter gives the values of the AHRS now. If not, they come
        // from DCM, which has only the raw position of the GPS
        bool inertial_nav;
        // the EKF check of the vehicle does not accept the estimate. It
        // includes the EKF failsafe
        bool ekf_bad;
    };

    // The position with its attitude, relative to home or on the earth. Home
    // is a place on the earth, so a position from optical flow or from dead
    // reckoning is not sufficient: its error has no limit. After the last GPS
    // data the filter keeps horiz_pos_abs for 7 s to 10 s. The vehicle flies
    // with this estimate, so it is a known position
    static bool position_known(const Input &in)
    {
        const auto &flags = in.filter.flags;
        return usable(in) && flags.attitude && flags.horiz_pos_abs && flags.vert_pos;
    }

    // The velocity over the ground. A filter that has only the airspeed or
    // the drag for its horizontal velocity is sufficient
    static bool velocity_known(const Input &in)
    {
        const auto &flags = in.filter.flags;
        return usable(in) && flags.horiz_vel && flags.vert_vel;
    }

private:
    // In the constant position mode the filter uses a velocity of zero and a
    // position that does not move, because it has no data
    static bool usable(const Input &in)
    {
        return in.inertial_nav && !in.ekf_bad && !in.filter.flags.const_pos_mode;
    }
};
