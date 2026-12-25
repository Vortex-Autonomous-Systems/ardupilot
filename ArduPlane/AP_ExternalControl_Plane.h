
/*
  external control library for plane
 */
#pragma once

#include <AP_ExternalControl/AP_ExternalControl.h>

#if AP_EXTERNAL_CONTROL_ENABLED

#include <AP_Common/Location.h>

class AP_ExternalControl_Plane : public AP_ExternalControl {
public:
    /*
        Sets the target global position for a loiter point.
    */
    bool set_global_position(const Location& loc) override WARN_IF_UNUSED;

    /*
        Sets the target airspeed.
    */
    bool set_airspeed(const float airspeed) override WARN_IF_UNUSED;

    /*
        Trajectory setpoint.  Plane only supports a position target, which
        becomes the guided loiter point (or hover point for a QuadPlane in
        VTOL flight).
    */
    bool set_trajectory(const TrajectorySetpoint &sp) override WARN_IF_UNUSED;

    /*
        Loiter (or hover) at the current location, staying in guided mode.
    */
    bool hold() override WARN_IF_UNUSED;

    /*
        Land at the current position.  Only available on QuadPlanes.
    */
    bool land(ModeReason reason) override WARN_IF_UNUSED;

    /*
        Return to launch.
    */
    bool return_to_launch(bool smart, ModeReason reason) override WARN_IF_UNUSED;

    /*
        Return true if Plane is in guided mode.
    */
    bool in_external_control_mode() const override WARN_IF_UNUSED;

    /*
        Vortex F-19, F-22 (owner ruling S-106): end the active companion
        segment of the mission. The mission continues with its next item.
    */
    bool end_segment() override WARN_IF_UNUSED;

protected:
    // Vortex F-19: the vehicle interface of the front door
    bool companion_mode(uint8_t &mode) const override WARN_IF_UNUSED;
    bool landed() const override WARN_IF_UNUSED;
    // Vortex: also a QuadPlane with idle lift motors
    bool mission_on_ground() const override WARN_IF_UNUSED;
    // Vortex: the items after the companion segment
    bool segment_end_can_lift() const override WARN_IF_UNUSED;
    // Vortex F-19 (EC-02): the takeoff height of a QuadPlane is above the vehicle
    bool takeoff_target(float alt_m, Location &loc) const override WARN_IF_UNUSED;
    // Vortex F-18, F-19 (S-124): QLAND, QRTL, RTL, LOITER, QLOITER
    bool companion_safety_mode(uint8_t mode) const override WARN_IF_UNUSED;
    // Vortex: LOITER, QLOITER
    bool companion_hold_mode(uint8_t mode) const override WARN_IF_UNUSED;
    // Vortex F-19 (S-112 with S-106): a companion segment of a mission runs
    bool in_companion_segment() const override WARN_IF_UNUSED;
    // Vortex F-19: the identity of the companion segment that runs now
    uint32_t companion_segment_id() const override WARN_IF_UNUSED;
    // Vortex: the stick mixing moves the aircraft in a guided mode and in LOITER.
    // In QLOITER each stick counts
    bool pilot_moves_vehicle() const override WARN_IF_UNUSED;
    // Vortex: each segment of Plane has a time limit (S-106)
    uint32_t segment_time_limit_ms() const override WARN_IF_UNUSED;
    // Vortex F-19: a Lua script flies a NAV_SCRIPT_TIME item of a mission
    bool in_script_control() const override WARN_IF_UNUSED;
    // Vortex F-18: AUTO, and each return that uses the mission
    bool flies_mission(bool &landing_sequence) const override WARN_IF_UNUSED;
    // Vortex: the FENCE_ACTION values of fence_check()
    bool fence_action_acts(int16_t action) const override WARN_IF_UNUSED
    {
        return AP_ExternalControl_FenceRule::action_acts(AP_ExternalControl_FenceRule::Vehicle::PLANE, action);
    }

private:
    // Vortex: a take-off or a script comes after the present mission item
    bool takeoff_follows() const WARN_IF_UNUSED;
};

#endif // AP_EXTERNAL_CONTROL_ENABLED
