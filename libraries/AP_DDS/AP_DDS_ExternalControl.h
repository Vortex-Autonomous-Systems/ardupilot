#pragma once

#include "AP_DDS_config.h"

#if AP_DDS_ENABLED
#include "ardupilot_msgs/msg/GlobalPosition.h"
#include "geometry_msgs/msg/TwistStamped.h"
#if AP_DDS_COMPANION_CONTROL_ENABLED
#include "ardupilot_msgs/msg/AttitudeSetpoint.h"
#include "ardupilot_msgs/msg/TrajectorySetpoint.h"
#include "ardupilot_msgs/srv/ControlAuthority.h"
#include "ardupilot_msgs/srv/VehicleCommand.h"
#endif // AP_DDS_COMPANION_CONTROL_ENABLED
#include <AP_Arming/AP_Arming.h>
#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>

/*
  Bridge between DDS messages and AP_ExternalControl.

  Every handler here runs in the DDS thread.  Each one takes the scheduler
  semaphore before it touches the vehicle, checks that the companion holds
  control authority, and validates its input before anything reaches the
  flight code.
 */
class AP_DDS_External_Control
{
public:
    // REP-147 Goal Interface Global Position Control
    // https://ros.org/reps/rep-0147.html#goal-interface
    static bool handle_global_position_control(ardupilot_msgs_msg_GlobalPosition& cmd_pos);
    static bool handle_velocity_control(geometry_msgs_msg_TwistStamped& cmd_vel);
    static bool arm(AP_Arming::Method method, bool do_arming_checks);
    static bool disarm(AP_Arming::Method method, bool do_disarm_checks);

    // change the vehicle mode on behalf of the companion
    static bool set_mode(uint8_t mode);

    // start a takeoff on behalf of the companion
    static bool start_takeoff(float alt_m);

    // return true if the companion may command the vehicle.  A refusal is
    // counted and reported in the control status.  deliberate is true for a
    // service request and false for a streamed setpoint, see
    // AP_ExternalControl::check_authority().
    // The caller must hold the scheduler semaphore.
    static bool command_allowed(bool deliberate = true);

#if AP_DDS_COMPANION_CONTROL_ENABLED
    static bool handle_trajectory(const ardupilot_msgs_msg_TrajectorySetpoint& msg);
    static bool handle_attitude(const ardupilot_msgs_msg_AttitudeSetpoint& msg);
    static void handle_heartbeat();
    static void handle_control_authority(const ardupilot_msgs_srv_ControlAuthority_Request& request,
                                         ardupilot_msgs_srv_ControlAuthority_Response& response);
    // servo_mask is a bitmask of the output channels the companion may drive
    static void handle_vehicle_command(const ardupilot_msgs_srv_VehicleCommand_Request& request,
                                       ardupilot_msgs_srv_VehicleCommand_Response& response,
                                       uint32_t servo_mask);
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

    // Convert an attitude from ROS axes (earth frame ENU, body frame FLU)
    // to ArduPilot axes (earth frame NED, body frame FRD)
    static Quaternion attitude_enu_flu_to_ned_frd(const Quaternion& attitude_enu_flu);

    // Convert a heading measured counter-clockwise from east to one measured clockwise from north
    static float yaw_enu_to_ned(float yaw_enu_rad);

private:
    static bool convert_alt_frame(const uint8_t frame_in,  Location::AltFrame& frame_out);
};
#endif // AP_DDS_ENABLED
