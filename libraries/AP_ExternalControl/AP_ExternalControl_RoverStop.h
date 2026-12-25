#pragma once

/*
  Vortex F-19 (S-125): the companion disarms a Rover only while it stands. A
  disarm stops the motors and the steering, so a vehicle that moves goes on
  with no control. A Rover has no landing detector: its speed gives the state.
  The class uses only its arguments, so that a unit test can prove it.
 */
class AP_ExternalControl_RoverStop
{
public:
    // the smallest limit, m/s. The speed estimate of a vehicle that stands is
    // not zero: the noise of the velocity of a GPS is 0.05 m/s to 0.1 m/s. With
    // no drive a vehicle goes on for 5 cm from this speed: v * v / (2 * a), with
    // a rolling resistance of 1 % of the weight (a = 0.1 m/s/s)
    static constexpr float SPEED_NOISE_MS = 0.1f;

    /*
      true when the vehicle stands:
      - speed_known: the vehicle has a velocity estimate
      - speed_ms: the horizontal speed in each direction, also to the side
      - stop_speed_ms: ATC_STOP_SPEED. Below it the speed controller of the
        vehicle also says "stopped" and stops the motors
      - motors_active: the vehicle drives its motors. This counts only with no
        velocity estimate
     */
    static constexpr bool stands(bool speed_known, float speed_ms, float stop_speed_ms, bool motors_active)
    {
        return speed_known ? (speed_ms <= SPEED_NOISE_MS || speed_ms <= stop_speed_ms) : !motors_active;
    }
};
