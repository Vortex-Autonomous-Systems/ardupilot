/*
  external control library for rover
 */
#pragma once

#include <AP_ExternalControl/AP_ExternalControl.h>

#if AP_EXTERNAL_CONTROL_ENABLED

class AP_ExternalControl_Rover : public AP_ExternalControl
{
public:
    /*
      Set linear velocity and yaw rate. Pass NaN for yaw_rate_rads to not control yaw.
      Velocity is in earth frame, NED [m/s].
      Yaw is in earth frame, NED [rad/s].
     */
    bool set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity_ned_ms, float yaw_rate_rads) override WARN_IF_UNUSED;

    /*
      Sets the global position for loiter point
    */
    bool set_global_position(const Location& loc) override WARN_IF_UNUSED;

    /*
      Trajectory setpoint.  Rover supports a position target, or a
      horizontal velocity with optional heading or turn rate.
    */
    bool set_trajectory(const TrajectorySetpoint &sp) override WARN_IF_UNUSED;

    /*
      Stop, staying in guided mode.
    */
    bool hold() override WARN_IF_UNUSED;

    /*
      Return to launch, optionally retracing the path driven.
    */
    bool return_to_launch(bool smart, ModeReason reason) override WARN_IF_UNUSED;

    /*
      Return true if Rover is in guided mode or guided within auto.
    */
    bool in_external_control_mode() const override WARN_IF_UNUSED;

protected:
    // Vortex F-19: the vehicle interface of the front door
    bool get_limits(Limits &limits) const override WARN_IF_UNUSED;
    bool companion_mode(uint8_t &mode) const override WARN_IF_UNUSED;
    // Vortex F-18, F-19 (S-124): HOLD, RTL, SMART_RTL
    bool companion_safety_mode(uint8_t mode) const override WARN_IF_UNUSED;
    // Vortex: HOLD. The sticks have no effect there
    bool companion_hold_mode(uint8_t mode) const override WARN_IF_UNUSED;
    // Vortex F-19 (S-112 with S-106): a companion segment of a mission runs
    bool in_companion_segment() const override WARN_IF_UNUSED;
    // Vortex F-19: the identity of the companion segment that runs now
    uint32_t companion_segment_id() const override WARN_IF_UNUSED;
    // Vortex F-19 (S-125): the vehicle stands. Only the disarm of the
    // companion uses it
    bool landed() const override WARN_IF_UNUSED;
    // Vortex: a Rover has no landing
    bool flies() const override
    {
        return true;
    }
    // Vortex: DO_GUIDED_LIMITS gave a time limit
    uint32_t segment_time_limit_ms() const override WARN_IF_UNUSED;
    // Vortex F-19: a Lua script drives a NAV_SCRIPT_TIME item of a mission
    bool in_script_control() const override WARN_IF_UNUSED;
    // Vortex F-18: AUTO, and each return that uses the mission
    bool flies_mission(bool &landing_sequence) const override WARN_IF_UNUSED;
    // Vortex: the FENCE_ACTION values of fence_check()
    bool fence_action_acts(int16_t action) const override WARN_IF_UNUSED
    {
        return AP_ExternalControl_FenceRule::action_acts(AP_ExternalControl_FenceRule::Vehicle::ROVER, action);
    }

private:
    /*
      Return true if Rover is ready to handle external control data.
      Currently checks mode and arm states.
    */
    bool ready_for_external_control() WARN_IF_UNUSED;
};

#endif // AP_EXTERNAL_CONTROL_ENABLED
