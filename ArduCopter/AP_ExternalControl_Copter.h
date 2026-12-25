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
      a companion segment of Auto. Not AVOID_ADSB, FOLLOW, scripted modes
      or a NAV_SCRIPT_TIME item.
    */
    bool in_external_control_mode() const override WARN_IF_UNUSED;

protected:
    // Vortex F-19: the vehicle interface of the front door
    bool get_limits(Limits &limits) const override WARN_IF_UNUSED;
    bool companion_mode(uint8_t &mode) const override WARN_IF_UNUSED;
    bool landed() const override WARN_IF_UNUSED;
    // Vortex F-18, F-19 (S-124): LAND, RTL, SMART_RTL, BRAKE, LOITER
    bool companion_safety_mode(uint8_t mode) const override WARN_IF_UNUSED;
    // Vortex: BRAKE, LOITER
    bool companion_hold_mode(uint8_t mode) const override WARN_IF_UNUSED;
    bool start_takeoff(float alt_m) override WARN_IF_UNUSED;
    // Vortex F-19 (EC-02): with a rangefinder the height is above the ground
    bool takeoff_target(float alt_m, Location &loc) const override WARN_IF_UNUSED;
    // Vortex F-19 (S-112 with S-106): a companion segment of a mission runs
    bool in_companion_segment() const override WARN_IF_UNUSED;
    // Vortex F-19: a Lua script flies a NAV_SCRIPT_TIME item of a mission
    bool in_script_control() const override WARN_IF_UNUSED;
    // Vortex F-19: the identity of the companion segment that runs now
    uint32_t companion_segment_id() const override WARN_IF_UNUSED;
    // Vortex: the yaw stick turns the vehicle in a guided mode. In BRAKE and
    // LOITER each stick counts
    bool pilot_moves_vehicle() const override WARN_IF_UNUSED;
    // Vortex: a critical battery demands a landing
    AP_ExternalControl_LossWait::Battery loss_wait_battery() const override WARN_IF_UNUSED;
    // Vortex: DO_GUIDED_LIMITS gave a time limit
    uint32_t segment_time_limit_ms() const override WARN_IF_UNUSED;
    // Vortex F-18: AUTO, and each return that uses the mission
    bool flies_mission(bool &landing_sequence) const override WARN_IF_UNUSED;
    // Vortex: the FENCE_ACTION values of fence_check()
    bool fence_action_acts(int16_t action) const override WARN_IF_UNUSED
    {
        return AP_ExternalControl_FenceRule::action_acts(AP_ExternalControl_FenceRule::Vehicle::COPTER, action);
    }

private:
    /*
      Return true if Copter is ready to handle external control data.
      Currently checks mode and arm states.
    */
    bool ready_for_external_control() WARN_IF_UNUSED;

    /*
      Return true in a mode that flies Guided's position controller:
      Guided, or a companion segment of Auto (NAV_GUIDED_ENABLE). Not a
      NAV_SCRIPT_TIME item.
    */
    bool in_position_control_mode() const WARN_IF_UNUSED;
};

#endif // AP_EXTERNAL_CONTROL_ENABLED
