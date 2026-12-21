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
  semaphore before it touches the vehicle.

  Vortex F-19 (S-80): a handler only converts the message. The front door
  of AP_ExternalControl (the companion_* functions) checks that the
  companion is in control (S-122), and it validates the input before
  anything reaches the flight code.
 */
class AP_DDS_External_Control
{
public:
    // REP-147 Goal Interface Global Position Control
    // https://ros.org/reps/rep-0147.html#goal-interface
    static bool handle_global_position_control(ardupilot_msgs_msg_GlobalPosition& cmd_pos);
    static bool handle_velocity_control(geometry_msgs_msg_TwistStamped& cmd_vel);
    // Vortex F-19 (S-125): the companion never arms: arm() gives false.
    // The disarm is accepted only when the vehicle is on the ground.
    static bool arm();
    static bool disarm();

    // change the vehicle mode on behalf of the companion
    static bool set_mode(uint8_t mode);

    // start a takeoff on behalf of the companion
    static bool start_takeoff(float alt_m);

#if AP_DDS_COMPANION_CONTROL_ENABLED
    static bool handle_trajectory(const ardupilot_msgs_msg_TrajectorySetpoint& msg);
    static bool handle_attitude(const ardupilot_msgs_msg_AttitudeSetpoint& msg);
    static void handle_heartbeat(uint32_t counter);
    // Vortex F-19 (S-126): the request for control. It changes no state
    static void handle_control_authority(const ardupilot_msgs_srv_ControlAuthority_Request& request,
                                         ardupilot_msgs_srv_ControlAuthority_Response& response);
    // servo_mask is a bitmask of the output channels the companion may drive
    static void handle_vehicle_command(const ardupilot_msgs_srv_VehicleCommand_Request& request,
                                       ardupilot_msgs_srv_VehicleCommand_Response& response,
                                       uint32_t servo_mask);
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

private:
    static bool convert_alt_frame(const uint8_t frame_in,  Location::AltFrame& frame_out);
};
#endif // AP_DDS_ENABLED
