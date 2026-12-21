#include "AP_DDS_config.h"

#if AP_DDS_ENABLED

#include "AP_DDS_ExternalControl.h"
#include "AP_DDS_Frames.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_Vehicle/AP_Vehicle.h>

#include <AP_ExternalControl/AP_ExternalControl.h>

#if AP_DDS_COMPANION_CONTROL_ENABLED
#include <AC_Fence/AC_Fence.h>
#include <AP_ServoRelayEvents/AP_ServoRelayEvents.h>
#include <SRV_Channel/SRV_Channel.h>
#include "ardupilot_msgs/msg/ControlStatus.h"
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

extern const AP_HAL::HAL& hal;

using Result = AP_ExternalControl::Result;
using Command = AP_ExternalControl::Command;

/*
  Vortex F-19 (S-80): this file only converts. It changes a DDS message
  into the frames and the units of AP_ExternalControl, and it calls the
  front door (the companion_* functions). The front door does the
  authority check, the value checks, the limits of the vehicle and the
  record of the result. A message that cannot be converted goes to
  companion_malformed(), so that it is also counted.
 */

// The largest altitude that the conversion to centimetres in an int32 can take
static constexpr double CONVERT_MAX_ALTITUDE_M = 1.0e6;

// return true if all three components are finite
static bool all_finite(const double x, const double y, const double z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

// A value larger than this is never valid, and a double as large as this
// can overflow when it is narrowed to single precision. The converters
// refuse it before they narrow it. NaN marks "not commanded": it passes
static constexpr double CONVERT_MAX_VALUE = 1.0e9;

static bool can_narrow(const double value)
{
    return isnan(value) || fabs(value) <= CONVERT_MAX_VALUE;
}

static bool can_narrow(const double x, const double y, const double z)
{
    return can_narrow(x) && can_narrow(y) && can_narrow(z);
}

#if AP_DDS_COMPANION_CONTROL_ENABLED
// return true if all three components are NaN, which marks a group as not commanded
static bool all_nan(const double x, const double y, const double z)
{
    return isnan(x) && isnan(y) && isnan(z);
}
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

bool AP_DDS_External_Control::command_allowed()
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }
    // Vortex F-19 (script item fault): the front door does the authority
    // step and the script item check, and it records a refusal
    return external_control->companion_command_authority() == Result::ACCEPTED;
}

bool AP_DDS_External_Control::handle_global_position_control(ardupilot_msgs_msg_GlobalPosition& cmd_pos)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (strcmp(cmd_pos.header.frame_id, MAP_FRAME) != 0) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    // Vortex F-19 (EC-17): a message that tells the autopilot to ignore the
    // latitude, the longitude or the altitude has no target. It is refused
    constexpr uint32_t MASK_POS_IGNORE =
        GlobalPosition::IGNORE_LATITUDE |
        GlobalPosition::IGNORE_LONGITUDE |
        GlobalPosition::IGNORE_ALTITUDE;
    if ((cmd_pos.type_mask & MASK_POS_IGNORE) != 0) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    // the range checks keep the conversions to integers below from overflowing
    if (!all_finite(cmd_pos.latitude, cmd_pos.longitude, cmd_pos.altitude) ||
        fabs(cmd_pos.latitude) > 90 || fabs(cmd_pos.longitude) > 180 ||
        fabs(cmd_pos.altitude) > CONVERT_MAX_ALTITUDE_M) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    Location::AltFrame alt_frame;
    if (!convert_alt_frame(cmd_pos.coordinate_frame, alt_frame)) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    // Narrow the altitude
    const int32_t alt_cm = static_cast<int32_t>(cmd_pos.altitude * 100);
    const Location loc(cmd_pos.latitude * 1E7, cmd_pos.longitude * 1E7, alt_cm, alt_frame);

    // TODO add velocity and accel handling

    return external_control->companion_global_position(loc) == Result::ACCEPTED;
}

bool AP_DDS_External_Control::handle_velocity_control(geometry_msgs_msg_TwistStamped& cmd_vel)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (!can_narrow(cmd_vel.twist.linear.x, cmd_vel.twist.linear.y, cmd_vel.twist.linear.z) ||
        !can_narrow(cmd_vel.twist.angular.z)) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    const float vx = float(cmd_vel.twist.linear.x);
    const float vy = float(cmd_vel.twist.linear.y);
    const float vz = float(cmd_vel.twist.linear.z);
    // NaN means "do not control yaw". The yaw rate of ROS is positive to
    // the left: the sign changes for the two frames
    const float yaw_rate = -float(cmd_vel.twist.angular.z);

    if (strcmp(cmd_vel.header.frame_id, BASE_LINK_FRAME_ID) == 0) {
        if (isfinite(vx) && isnan(vy) && isnan(vz)) {
            // Assume it's an airspeed command so ignore the angular data.
            // While MAV_CMD_GUIDED_CHANGE_SPEED supports commands of ground speed and airspeed,
            // ROS users likely care more about airspeed control for a low level velocity control interface like this.
            return external_control->companion_airspeed(vx) == Result::ACCEPTED;
        }

        // Convert commands from the ROS body frame (x-forward, y-left, z-up)
        // to the ArduPilot body frame (x-forward, y-right, z-down).
        // Vortex F-19 (EC-08): the front door turns this velocity by the
        // yaw angle of the vehicle only. A value that is not finite is
        // refused there.
        const Vector3f linear_velocity_frd { vx, -vy, -vz };
        return external_control->companion_body_velocity(linear_velocity_frd, yaw_rate) == Result::ACCEPTED;
    }

    if (strcmp(cmd_vel.header.frame_id, MAP_FRAME) == 0) {
        // Convert commands from ENU to NED frame
        const Vector3f linear_velocity { vy, vx, -vz };
        return external_control->companion_velocity(linear_velocity, yaw_rate) == Result::ACCEPTED;
    }

    UNUSED_RESULT(external_control->companion_malformed());
    return false;
}

/*
  Vortex F-19: the arm of the companion has all the arming checks and
  the method DDS. The caller cannot ask for a forced arm.
 */
bool AP_DDS_External_Control::arm()
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    {
        WITH_SEMAPHORE(AP::scheduler().get_semaphore());

        if (!command_allowed()) {
            return false;
        }
    }
    // the main thread does the arming; the scheduler semaphore must not be held while waiting for it
    return external_control->arm_from_thread(true);
}

// the disarm of the companion is accepted only when the vehicle is on the ground
bool AP_DDS_External_Control::disarm()
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    {
        WITH_SEMAPHORE(AP::scheduler().get_semaphore());

        if (!command_allowed()) {
            return false;
        }
    }
    // as for arming
    return external_control->arm_from_thread(false);
}

// Vortex F-19 (EC-01, S-88): only the guided mode of the vehicle is accepted
bool AP_DDS_External_Control::set_mode(uint8_t mode)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    return external_control->companion_set_mode(mode) == Result::ACCEPTED;
}

// Vortex F-19 (EC-02): the front door has the checks of the takeoff
bool AP_DDS_External_Control::start_takeoff(float alt_m)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    return external_control->companion_command(Command::TAKEOFF, alt_m) == Result::ACCEPTED;
}

#if AP_DDS_COMPANION_CONTROL_ENABLED
bool AP_DDS_External_Control::handle_trajectory(const ardupilot_msgs_msg_TrajectorySetpoint& msg)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    const bool enu = msg.frame == TrajectorySetpoint::FRAME_LOCAL_ENU;
    if (!enu && msg.frame != TrajectorySetpoint::FRAME_LOCAL_NED) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    if (!can_narrow(msg.position.x, msg.position.y, msg.position.z) ||
        !can_narrow(msg.velocity.x, msg.velocity.y, msg.velocity.z) ||
        !can_narrow(msg.acceleration.x, msg.acceleration.y, msg.acceleration.z)) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    // NaN in all three values marks a group as not commanded.
    // Vortex F-19 (EC-17): a group with some NaN values and some other
    // values is refused. It is not dropped without a result.
    AP_ExternalControl::TrajectorySetpoint sp {};
    sp.use_position = !all_nan(msg.position.x, msg.position.y, msg.position.z);
    sp.use_velocity = !all_nan(msg.velocity.x, msg.velocity.y, msg.velocity.z);
    sp.use_acceleration = !all_nan(msg.acceleration.x, msg.acceleration.y, msg.acceleration.z);
    sp.use_yaw = !isnan(msg.yaw);
    sp.use_yaw_rate = !isnan(msg.yaw_rate);

    // The front door refuses each value that is not finite. It gets the
    // yaw angle before the wrap, so that it can test the size.
    if (enu) {
        // east-north-up to north-east-down: swap x and y, negate z
        sp.position_ned_m = Vector3p(msg.position.y, msg.position.x, -msg.position.z);
        sp.velocity_ned_ms = Vector3f(msg.velocity.y, msg.velocity.x, -msg.velocity.z);
        sp.acceleration_ned_mss = Vector3f(msg.acceleration.y, msg.acceleration.x, -msg.acceleration.z);
        // the yaw angle is from east and positive to the left
        sp.yaw_rad = float(M_PI_2) - msg.yaw;
        sp.yaw_rate_rads = -msg.yaw_rate;
    } else {
        sp.position_ned_m = Vector3p(msg.position.x, msg.position.y, msg.position.z);
        sp.velocity_ned_ms = Vector3f(msg.velocity.x, msg.velocity.y, msg.velocity.z);
        sp.acceleration_ned_mss = Vector3f(msg.acceleration.x, msg.acceleration.y, msg.acceleration.z);
        sp.yaw_rad = msg.yaw;
        sp.yaw_rate_rads = msg.yaw_rate;
    }

    return external_control->companion_trajectory(sp) == Result::ACCEPTED;
}

bool AP_DDS_External_Control::handle_attitude(const ardupilot_msgs_msg_AttitudeSetpoint& msg)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    const bool flu = msg.frame == AttitudeSetpoint::FRAME_ENU_FLU;
    if (!flu && msg.frame != AttitudeSetpoint::FRAME_NED_FRD) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    if (!can_narrow(msg.body_rates.x, msg.body_rates.y, msg.body_rates.z) ||
        !can_narrow(msg.orientation.x, msg.orientation.y, msg.orientation.z) ||
        !can_narrow(msg.orientation.w)) {
        UNUSED_RESULT(external_control->companion_malformed());
        return false;
    }

    AP_ExternalControl::AttitudeSetpoint sp {};
    sp.use_body_rates = msg.use_body_rates;
    sp.use_thrust = msg.use_thrust;

    sp.body_rates_rads = Vector3f(msg.body_rates.x, msg.body_rates.y, msg.body_rates.z);
    if (flu) {
        // forward-left-up to forward-right-down: negate y and z
        sp.body_rates_rads.y = -sp.body_rates_rads.y;
        sp.body_rates_rads.z = -sp.body_rates_rads.z;
    }

    if (!sp.use_body_rates) {
        // The frame change keeps the length of the quaternion. The front
        // door refuses a quaternion that is not a rotation and it
        // normalises the rest
        const Quaternion attitude(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
        sp.attitude = flu ? AP_DDS_Frames::attitude_enu_flu_to_ned_frd(attitude) : attitude;
    }

    sp.thrust = msg.thrust;
    sp.climb_rate_ms = msg.climb_rate;

    return external_control->companion_attitude(sp) == Result::ACCEPTED;
}

// Vortex F-19 (EC-18): the heartbeat carries the session number and the counter
void AP_DDS_External_Control::handle_heartbeat(uint32_t session, uint32_t counter)
{
    auto *external_control = AP::externalcontrol();
    if (external_control != nullptr) {
        external_control->heartbeat(session, counter);
    }
}

void AP_DDS_External_Control::handle_control_authority(const ardupilot_msgs_srv_ControlAuthority_Request& request,
        ardupilot_msgs_srv_ControlAuthority_Response& response)
{
    response.granted = false;
    response.authority = ControlStatus::AUTHORITY_RELEASED;
    response.reason = ControlStatus::REASON_NONE;
    response.session = 0;

    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    uint32_t session = 0;
    if (request.acquire) {
        AP_ExternalControl::AuthorityReason deny_reason;
        if (!external_control->request_authority(deny_reason, session)) {
            response.reason = uint8_t(deny_reason);
            // Vortex F-19 (owner ruling S-112): a refusal for "pilot has
            // control" gives the session number of the waiting request.
            // Each other refusal gives 0
            if (deny_reason == AP_ExternalControl::AuthorityReason::PILOT_HAS_CONTROL) {
                response.session = session;
            }
            return;
        }
    } else {
        // always accepted. It also cancels a waiting request (S-112)
        external_control->release_authority(AP_ExternalControl::AuthorityReason::RELEASED_BY_COMPANION);
    }

    AP_ExternalControl::Status status;
    external_control->get_status(status);
    response.granted = status.state != AP_ExternalControl::AuthorityState::RELEASED;
    response.authority = uint8_t(status.state);
    response.reason = uint8_t(status.reason);
    // Vortex F-19: the session number of this grant. The companion puts
    // it in each heartbeat
    response.session = response.granted ? session : 0;
}

/*
  drive an auxiliary output for the companion.  The channel must be in
  the allowed mask and must not be assigned to a flight control function.
 */
static Result set_servo(const float channel_f, const float pwm_f, const uint32_t servo_mask)
{
#if AP_SERVORELAYEVENTS_ENABLED
    if (!isfinite(channel_f) || !isfinite(pwm_f) || channel_f < 1 || channel_f > NUM_SERVO_CHANNELS) {
        return Result::INVALID;
    }
    const uint8_t channel = uint8_t(channel_f);
    if ((servo_mask & (1U << (channel - 1))) == 0) {
        return Result::DENIED;
    }
    const SRV_Channel *c = SRV_Channels::srv_channel(channel - 1);
    AP_ServoRelayEvents *events = AP::servorelayevents();
    if (c == nullptr || events == nullptr) {
        return Result::UNSUPPORTED;
    }
    const uint16_t pwm = constrain_float(pwm_f, c->get_output_min(), c->get_output_max());
    // do_set_servo refuses channels that are assigned to a flight control function
    return events->do_set_servo(channel, pwm) ? Result::ACCEPTED : Result::DENIED;
#else
    return Result::UNSUPPORTED;
#endif
}

// true if a value is in the range -limit to limit. No fabs() on a double
static bool in_range(const double value, const double limit)
{
    return value <= limit && value >= -limit;
}

/*
  Vortex F-19 (implicit authority fault): the request check of a vehicle
  command. It comes before the authority step: the finite values, the
  ranges and a known command. INVALID or UNSUPPORTED if it refuses.
 */
static Result check_vehicle_command(const ardupilot_msgs_srv_VehicleCommand_Request& request)
{
    if (!isfinite(request.param1) || !isfinite(request.param2)) {
        return Result::INVALID;
    }
    switch (request.command) {
    case VehicleCommand::CMD_HOLD:
    case VehicleCommand::CMD_LAND:
    case VehicleCommand::CMD_RTL:
    case VehicleCommand::CMD_FENCE_ENABLE:
    case VehicleCommand::CMD_END_SEGMENT:
        return Result::ACCEPTED;

    case VehicleCommand::CMD_SET_HOME:
        if (request.param1 >= 0.5) {
            // the position of the vehicle: no location in the request
            return Result::ACCEPTED;
        }
        if (!all_finite(request.latitude, request.longitude, request.altitude) ||
            !in_range(request.latitude, 90) || !in_range(request.longitude, 180) ||
            !in_range(request.altitude, CONVERT_MAX_ALTITUDE_M)) {
            return Result::INVALID;
        }
        return Result::ACCEPTED;

    case VehicleCommand::CMD_SET_SERVO:
        if (request.param1 < 1 || request.param1 > NUM_SERVO_CHANNELS) {
            return Result::INVALID;
        }
        return Result::ACCEPTED;

    default:
        break;
    }
    return Result::UNSUPPORTED;
}

/*
  the commands of the companion that are not flight commands. The caller
  made the request check and the authority check.
 */
static Result other_command(const ardupilot_msgs_srv_VehicleCommand_Request& request, AP_Vehicle &vehicle, uint32_t servo_mask)
{
    const bool option = request.param1 >= 0.5;
    switch (request.command) {
    case VehicleCommand::CMD_SET_HOME:
        // Vortex F-19 (EC-03): home is the centre of the fences and the
        // return point. The companion cannot move it while the vehicle is armed
        if (hal.util->get_soft_armed()) {
            return Result::DENIED;
        }
        if (option) {
            return vehicle.set_home_to_current_location(false) ? Result::ACCEPTED : Result::DENIED;
        } else {
            // check_vehicle_command() made the range checks. They also
            // keep the altitude in cm within an int32
            const Location loc(request.latitude * 1E7, request.longitude * 1E7, request.altitude * 100, Location::AltFrame::ABSOLUTE);
            return vehicle.set_home(loc, false) ? Result::ACCEPTED : Result::DENIED;
        }

    case VehicleCommand::CMD_FENCE_ENABLE: {
#if AP_FENCE_ENABLED
        AC_Fence *fence = AP::fence();
        if (fence != nullptr) {
            if (!option) {
                // the fence is the operator's limit on where the
                // vehicle may go; the companion cannot lift it
                return Result::DENIED;
            }
            fence->enable_configured(true);
            return Result::ACCEPTED;
        }
#endif
        return Result::UNSUPPORTED;
    }

    case VehicleCommand::CMD_SET_SERVO:
        return set_servo(request.param1, request.param2, servo_mask);

    default:
        break;
    }
    return Result::UNSUPPORTED;
}

void AP_DDS_External_Control::handle_vehicle_command(const ardupilot_msgs_srv_VehicleCommand_Request& request,
        ardupilot_msgs_srv_VehicleCommand_Response& response,
        uint32_t servo_mask)
{
    response.accepted = false;
    response.result = uint8_t(Result::UNSUPPORTED);

    auto *external_control = AP::externalcontrol();
    AP_Vehicle *vehicle = AP::vehicle();
    if (external_control == nullptr || vehicle == nullptr) {
        return;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    // Vortex F-19 (implicit authority fault): the request check comes
    // first. A request that it refuses never takes authority and never
    // makes a waiting request
    Result result = check_vehicle_command(request);
    if (result != Result::ACCEPTED) {
        result = external_control->companion_malformed(result);
    } else {
        switch (request.command) {
        // Vortex F-19 (S-80, S-88): the flight commands go through the front door
        case VehicleCommand::CMD_HOLD:
            result = external_control->companion_command(Command::HOLD);
            break;

        case VehicleCommand::CMD_LAND:
            result = external_control->companion_command(Command::LAND);
            break;

        case VehicleCommand::CMD_RTL:
            // param1: 1 to retrace the path where the vehicle can do that
            result = external_control->companion_command(Command::RTL, request.param1);
            break;

        case VehicleCommand::CMD_END_SEGMENT:
            // Vortex F-19, F-22 (S-106): the early end of a companion
            // segment of a mission. NOT_READY when no segment is active
            result = external_control->companion_command(Command::END_SEGMENT);
            break;

        default:
            // Vortex F-19 (script item fault): the authority step of the
            // front door. It records its own refusal
            result = external_control->companion_command_authority();
            if (result == Result::ACCEPTED) {
                result = other_command(request, *vehicle, servo_mask);
                if (result != Result::ACCEPTED) {
                    external_control->note_rejected(result);
                }
            }
            break;
        }
    }

    response.accepted = result == Result::ACCEPTED;
    response.result = uint8_t(result);
}
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

bool AP_DDS_External_Control::convert_alt_frame(const uint8_t frame_in,  Location::AltFrame& frame_out)
{

    // Specified in ROS REP-147; only some are supported.
    switch (frame_in) {
    case 5: // FRAME_GLOBAL_INT
        frame_out = Location::AltFrame::ABSOLUTE;
        break;
    case 6: // FRAME_GLOBAL_REL_ALT
        frame_out = Location::AltFrame::ABOVE_HOME;
        break;
    case 11: // FRAME_GLOBAL_TERRAIN_ALT
        frame_out = Location::AltFrame::ABOVE_TERRAIN;
        break;
    default:
        return false;
    }
    return true;
}


#endif // AP_DDS_ENABLED
