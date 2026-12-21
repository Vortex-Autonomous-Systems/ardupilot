/*
  external control library for copter
 */
#pragma once

#include <AP_ExternalControl/AP_ExternalControl.h>

#if AP_EXTERNAL_CONTROL_ENABLED

class AP_ExternalControl_Copter : public AP_ExternalControl
{
public:
    /*
      Set linear velocity and yaw rate. Pass NaN for yaw_rate_rads to not control yaw.
      Velocity is in earth frame, NED [m/s].
      Yaw is in earth frame, NED [rad/s].
     */
    bool set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity_ned_ms, float yaw_rate_rads) override WARN_IF_UNUSED;

    /*
      Sets the target global position for a loiter point.
    */
    bool set_global_position(const Location& loc) override WARN_IF_UNUSED;

    /*
      Trajectory setpoint: any combination of position, velocity and acceleration, NED.
    */
    bool set_trajectory(const TrajectorySetpoint &sp) override WARN_IF_UNUSED;

    /*
      Attitude or body-rate setpoint with thrust or climb rate.
    */
    bool set_attitude(const AttitudeSetpoint &sp) override WARN_IF_UNUSED;

    /*
      Stop and hold position, staying in guided mode.
    */
    bool hold() override WARN_IF_UNUSED;

    /*
      Land at the current position.
    */
    bool land(ModeReason reason) override WARN_IF_UNUSED;

    /*
      Return to launch, optionally retracing the path flown.
    */
    bool return_to_launch(bool smart, ModeReason reason) override WARN_IF_UNUSED;

    /*
      Return true in a mode the companion flies: Guided, GuidedNoGPS, or
      Auto handing control over. Not AVOID_ADSB, FOLLOW or scripted modes.
    */
    bool in_external_control_mode() const override WARN_IF_UNUSED;

protected:
    // Vortex F-19: the vehicle interface of the front door
    bool get_limits(Limits &limits) const override WARN_IF_UNUSED;
    bool companion_mode(uint8_t &mode) const override WARN_IF_UNUSED;
    bool landed() const override WARN_IF_UNUSED;
    bool start_takeoff(float alt_m) override WARN_IF_UNUSED;
    // Vortex F-19 (S-112 with S-106): a companion segment of a mission runs
    bool in_companion_segment() const override WARN_IF_UNUSED;

private:
    /*
      Return true if Copter is ready to handle external control data.
      Currently checks mode and arm states.
    */
    bool ready_for_external_control() WARN_IF_UNUSED;

    /*
      Return true in a mode that flies Guided's position controller:
      Guided, or Auto handing control over (NAV_GUIDED_ENABLE).
    */
    bool in_position_control_mode() const WARN_IF_UNUSED;
};

#endif // AP_EXTERNAL_CONTROL_ENABLED
