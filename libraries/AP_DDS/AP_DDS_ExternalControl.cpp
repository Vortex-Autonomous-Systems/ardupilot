#include "AP_DDS_config.h"

#if AP_DDS_ENABLED

#include "AP_DDS_ExternalControl.h"
#include "AP_DDS_Frames.h"
#include <AP_AHRS/AP_AHRS.h>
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
using SetpointType = AP_ExternalControl::SetpointType;

// Largest magnitudes accepted in a setpoint.  They are far beyond what any
// vehicle can do: their job is to keep nonsense, and values that overflow
// when narrowed to single precision, away from the flight code.
static constexpr double SETPOINT_MAX_POSITION_M = 1.0e6;
static constexpr double SETPOINT_MAX_VELOCITY_MS = 1.0e3;
static constexpr double SETPOINT_MAX_ACCELERATION_MSS = 1.0e3;
static constexpr double SETPOINT_MAX_ANGLE_RAD = 1.0e3;
static constexpr double SETPOINT_MAX_RATE_RADS = 1.0e2;

// return true if a value is NaN, which marks it as not commanded, or is
// no larger than limit.  Infinity is never accepted.
static bool nan_or_within(const double value, const double limit)
{
    return isnan(value) || fabs(value) <= limit;
}

// return true if all three components are NaN or no larger than limit
static bool nan_or_within(const double x, const double y, const double z, const double limit)
{
    return nan_or_within(x, limit) && nan_or_within(y, limit) && nan_or_within(z, limit);
}

// return true if all three components are finite
static bool is_finite(const float x, const float y, const float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

/*
  work out why the vehicle refused a setpoint
 */
static Result refusal_reason(const AP_ExternalControl &external_control)
{
    if (!external_control.in_external_control_mode() || !hal.util->get_soft_armed()) {
        return Result::NOT_READY;
    }
    return Result::DENIED;
}

bool AP_DDS_External_Control::command_allowed(bool deliberate)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }
    const Result result = external_control->check_authority(deliberate);
    if (result != Result::ACCEPTED) {
        external_control->note_rejected(result);
        return false;
    }
    return true;
}

bool AP_DDS_External_Control::handle_global_position_control(ardupilot_msgs_msg_GlobalPosition& cmd_pos)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (!command_allowed(false)) {
        return false;
    }

    if (strcmp(cmd_pos.header.frame_id, MAP_FRAME) == 0) {
        // the range checks also keep the conversions to integers below from overflowing
        if (!isfinite(cmd_pos.latitude) || !isfinite(cmd_pos.longitude) || !isfinite(cmd_pos.altitude) ||
            fabs(cmd_pos.latitude) > 90 || fabs(cmd_pos.longitude) > 180 ||
            fabs(cmd_pos.altitude) > SETPOINT_MAX_POSITION_M) {
            external_control->note_rejected(Result::INVALID);
            return false;
        }

        // Narrow the altitude
        const int32_t alt_cm  = static_cast<int32_t>(cmd_pos.altitude * 100);

        Location::AltFrame alt_frame;
        if (!convert_alt_frame(cmd_pos.coordinate_frame, alt_frame)) {
            external_control->note_rejected(Result::INVALID);
            return false;
        }

        constexpr uint32_t MASK_POS_IGNORE =
            GlobalPosition::IGNORE_LATITUDE |
            GlobalPosition::IGNORE_LONGITUDE |
            GlobalPosition::IGNORE_ALTITUDE;

        if (!(cmd_pos.type_mask & MASK_POS_IGNORE)) {
            Location loc(cmd_pos.latitude * 1E7, cmd_pos.longitude * 1E7, alt_cm, alt_frame);
            if (!loc.check_latlng()) {
                external_control->note_rejected(Result::INVALID);
                return false;
            }
            if (!external_control->set_global_position(loc)) {
                external_control->note_rejected(refusal_reason(*external_control));
                return false; // Don't try sending other commands if this fails
            }
            external_control->note_setpoint(SetpointType::GLOBAL_POSITION, false);
        }

        // TODO add velocity and accel handling

        return true;
    }

    external_control->note_rejected(Result::INVALID);
    return false;
}

bool AP_DDS_External_Control::handle_velocity_control(geometry_msgs_msg_TwistStamped& cmd_vel)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (!command_allowed(false)) {
        return false;
    }

    // NaN has a meaning in some fields and is checked for below; here
    // infinities and absurd magnitudes are refused
    if (!nan_or_within(cmd_vel.twist.linear.x, cmd_vel.twist.linear.y, cmd_vel.twist.linear.z, SETPOINT_MAX_VELOCITY_MS) ||
        !nan_or_within(cmd_vel.twist.angular.z, SETPOINT_MAX_RATE_RADS)) {
        external_control->note_rejected(Result::INVALID);
        return false;
    }

    const float vx = float(cmd_vel.twist.linear.x);
    const float vy = float(cmd_vel.twist.linear.y);
    const float vz = float(cmd_vel.twist.linear.z);
    // NaN means "do not control yaw"
    const float yaw_rate_ros = float(cmd_vel.twist.angular.z);

    if (strcmp(cmd_vel.header.frame_id, BASE_LINK_FRAME_ID) == 0) {
        if (isfinite(vx) && isnan(vy) && isnan(vz)) {
            // Assume it's an airspeed command so ignore the angular data.
            // While MAV_CMD_GUIDED_CHANGE_SPEED supports commands of ground speed and airspeed,
            // ROS users likely care more about airspeed control for a low level velocity control interface like this.
            if (!external_control->set_airspeed(vx)) {
                external_control->note_rejected(refusal_reason(*external_control));
                return false;
            }
            external_control->note_setpoint(SetpointType::AIRSPEED, false);
            return true;
        }

        if (!is_finite(vx, vy, vz)) {
            external_control->note_rejected(Result::INVALID);
            return false;
        }

        // Convert commands from the ROS body frame (x-forward, y-left, z-up)
        // to the ArduPilot body frame (x-forward, y-right, z-down)
        const Vector3f linear_velocity_body { vx, -vy, -vz };
        const float yaw_rate = -yaw_rate_ros;

        auto &ahrs = AP::ahrs();
        const Vector3f linear_velocity = ahrs.body_to_earth(linear_velocity_body);
        if (!external_control->set_linear_velocity_and_yaw_rate(linear_velocity, yaw_rate)) {
            external_control->note_rejected(refusal_reason(*external_control));
            return false;
        }
        external_control->note_setpoint(SetpointType::VELOCITY, true);
        return true;
    }

    else if (strcmp(cmd_vel.header.frame_id, MAP_FRAME) == 0) {
        if (!is_finite(vx, vy, vz)) {
            external_control->note_rejected(Result::INVALID);
            return false;
        }

        // Convert commands from ENU to NED frame
        const Vector3f linear_velocity { vy, vx, -vz };
        const float yaw_rate = -yaw_rate_ros;
        if (!external_control->set_linear_velocity_and_yaw_rate(linear_velocity, yaw_rate)) {
            external_control->note_rejected(refusal_reason(*external_control));
            return false;
        }
        external_control->note_setpoint(SetpointType::VELOCITY, true);
        return true;
    }

    external_control->note_rejected(Result::INVALID);
    return false;
}

bool AP_DDS_External_Control::arm(AP_Arming::Method method, bool do_arming_checks)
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
    return external_control->arm_from_thread(true, method, do_arming_checks);
}

bool AP_DDS_External_Control::disarm(AP_Arming::Method method, bool do_disarm_checks)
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
    return external_control->arm_from_thread(false, method, do_disarm_checks);
}

bool AP_DDS_External_Control::set_mode(uint8_t mode)
{
    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (!command_allowed()) {
        return false;
    }
    const bool changed = AP::vehicle()->set_mode(mode, ModeReason::DDS_COMMAND);
    AP::externalcontrol()->companion_changed_mode();
    return changed;
}

bool AP_DDS_External_Control::start_takeoff(float alt_m)
{
    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (!command_allowed()) {
        return false;
    }
    auto *external_control = AP::externalcontrol();
    if (!isfinite(alt_m) || !is_positive(alt_m) || alt_m > SETPOINT_MAX_POSITION_M) {
        external_control->note_rejected(Result::INVALID);
        return false;
    }
    if (!AP::vehicle()->start_takeoff(alt_m)) {
        external_control->note_rejected(refusal_reason(*external_control));
        return false;
    }
    // the climb is the companion's doing, so it is stopped if authority is taken away
    external_control->note_setpoint(SetpointType::NONE, false);
    return true;
}

Quaternion AP_DDS_External_Control::attitude_enu_flu_to_ned_frd(const Quaternion& attitude_enu_flu)
{
    // v_ned = T * v_enu where T swaps x and y and negates z, which is a
    // rotation of 180 degrees about the (1,1,0) axis.
    // v_flu = S * v_frd where S negates y and z, which is a rotation of
    // 180 degrees about the x axis.
    // So R_ned_frd = T * R_enu_flu * S.
    const Quaternion enu_to_ned { 0, M_SQRT1_2, M_SQRT1_2, 0 };
    const Quaternion frd_to_flu { 0, 1, 0, 0 };
    return enu_to_ned * attitude_enu_flu * frd_to_flu;
}

float AP_DDS_External_Control::yaw_enu_to_ned(float yaw_enu_rad)
{
    return wrap_PI(M_PI_2 - yaw_enu_rad);
}

#if AP_DDS_COMPANION_CONTROL_ENABLED
bool AP_DDS_External_Control::handle_trajectory(const ardupilot_msgs_msg_TrajectorySetpoint& msg)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (!command_allowed(false)) {
        return false;
    }

    const bool enu = msg.frame == TrajectorySetpoint::FRAME_LOCAL_ENU;
    if (!enu && msg.frame != TrajectorySetpoint::FRAME_LOCAL_NED) {
        external_control->note_rejected(Result::INVALID);
        return false;
    }

    // NaN marks a field as not commanded.  Infinities and absurd
    // magnitudes are never valid.
    if (!nan_or_within(msg.position.x, msg.position.y, msg.position.z, SETPOINT_MAX_POSITION_M) ||
        !nan_or_within(msg.velocity.x, msg.velocity.y, msg.velocity.z, SETPOINT_MAX_VELOCITY_MS) ||
        !nan_or_within(msg.acceleration.x, msg.acceleration.y, msg.acceleration.z, SETPOINT_MAX_ACCELERATION_MSS) ||
        !nan_or_within(msg.yaw, SETPOINT_MAX_ANGLE_RAD) ||
        !nan_or_within(msg.yaw_rate, SETPOINT_MAX_RATE_RADS)) {
        external_control->note_rejected(Result::INVALID);
        return false;
    }

    AP_ExternalControl::TrajectorySetpoint sp {};
    sp.use_position = isfinite(msg.position.x) && isfinite(msg.position.y) && isfinite(msg.position.z);
    sp.use_velocity = isfinite(msg.velocity.x) && isfinite(msg.velocity.y) && isfinite(msg.velocity.z);
    sp.use_acceleration = isfinite(msg.acceleration.x) && isfinite(msg.acceleration.y) && isfinite(msg.acceleration.z);
    sp.use_yaw = isfinite(msg.yaw);
    sp.use_yaw_rate = isfinite(msg.yaw_rate);

    if (!sp.use_position && !sp.use_velocity && !sp.use_acceleration) {
        external_control->note_rejected(Result::INVALID);
        return false;
    }

    if (enu) {
        // east-north-up to north-east-down: swap x and y, negate z
        if (sp.use_position) {
            sp.position_ned_m = Vector3p(msg.position.y, msg.position.x, -msg.position.z);
        }
        if (sp.use_velocity) {
            sp.velocity_ned_ms = Vector3f(msg.velocity.y, msg.velocity.x, -msg.velocity.z);
        }
        if (sp.use_acceleration) {
            sp.acceleration_ned_mss = Vector3f(msg.acceleration.y, msg.acceleration.x, -msg.acceleration.z);
        }
        if (sp.use_yaw) {
            sp.yaw_rad = yaw_enu_to_ned(msg.yaw);
        }
        if (sp.use_yaw_rate) {
            sp.yaw_rate_rads = -msg.yaw_rate;
        }
    } else {
        if (sp.use_position) {
            sp.position_ned_m = Vector3p(msg.position.x, msg.position.y, msg.position.z);
        }
        if (sp.use_velocity) {
            sp.velocity_ned_ms = Vector3f(msg.velocity.x, msg.velocity.y, msg.velocity.z);
        }
        if (sp.use_acceleration) {
            sp.acceleration_ned_mss = Vector3f(msg.acceleration.x, msg.acceleration.y, msg.acceleration.z);
        }
        if (sp.use_yaw) {
            sp.yaw_rad = wrap_PI(msg.yaw);
        }
        if (sp.use_yaw_rate) {
            sp.yaw_rate_rads = msg.yaw_rate;
        }
    }

    if (!external_control->set_trajectory(sp)) {
        external_control->note_rejected(refusal_reason(*external_control));
        return false;
    }

    SetpointType type = SetpointType::TRAJECTORY;
    if (sp.use_position && !sp.use_velocity && !sp.use_acceleration) {
        type = SetpointType::LOCAL_POSITION;
    } else if (!sp.use_position && sp.use_velocity && !sp.use_acceleration) {
        type = SetpointType::VELOCITY;
    } else if (!sp.use_position && !sp.use_velocity) {
        type = SetpointType::ACCELERATION;
    }
    // a bare position is a go-to target, everything else must be refreshed
    external_control->note_setpoint(type, sp.use_velocity || sp.use_acceleration);
    return true;
}

bool AP_DDS_External_Control::handle_attitude(const ardupilot_msgs_msg_AttitudeSetpoint& msg)
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (!command_allowed(false)) {
        return false;
    }

    const bool flu = msg.frame == AttitudeSetpoint::FRAME_ENU_FLU;
    if (!flu && msg.frame != AttitudeSetpoint::FRAME_NED_FRD) {
        external_control->note_rejected(Result::INVALID);
        return false;
    }

    AP_ExternalControl::AttitudeSetpoint sp {};
    sp.use_body_rates = msg.use_body_rates;
    sp.use_thrust = msg.use_thrust;

    if (!is_finite(msg.body_rates.x, msg.body_rates.y, msg.body_rates.z) ||
        !nan_or_within(msg.body_rates.x, msg.body_rates.y, msg.body_rates.z, SETPOINT_MAX_RATE_RADS)) {
        external_control->note_rejected(Result::INVALID);
        return false;
    }
    sp.body_rates_rads = Vector3f(msg.body_rates.x, msg.body_rates.y, msg.body_rates.z);
    if (flu) {
        // forward-left-up to forward-right-down: negate y and z
        sp.body_rates_rads.y = -sp.body_rates_rads.y;
        sp.body_rates_rads.z = -sp.body_rates_rads.z;
    }

    if (!sp.use_body_rates) {
        if (!is_finite(msg.orientation.x, msg.orientation.y, msg.orientation.z) || !isfinite(msg.orientation.w)) {
            external_control->note_rejected(Result::INVALID);
            return false;
        }
        Quaternion attitude(msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z);
        // reject anything that is clearly not a rotation, tidy up the rest
        const float length = attitude.length();
        if (length < 0.9 || length > 1.1) {
            external_control->note_rejected(Result::INVALID);
            return false;
        }
        attitude.normalize();
        sp.attitude = flu ? attitude_enu_flu_to_ned_frd(attitude) : attitude;
    }

    if (sp.use_thrust) {
        if (!isfinite(msg.thrust) || msg.thrust < 0 || msg.thrust > 1) {
            external_control->note_rejected(Result::INVALID);
            return false;
        }
        sp.thrust = msg.thrust;
    } else {
        if (!isfinite(msg.climb_rate) || fabs(msg.climb_rate) > SETPOINT_MAX_VELOCITY_MS) {
            external_control->note_rejected(Result::INVALID);
            return false;
        }
        sp.climb_rate_ms = msg.climb_rate;
    }

    if (!external_control->set_attitude(sp)) {
        external_control->note_rejected(refusal_reason(*external_control));
        return false;
    }
    external_control->note_setpoint(sp.use_body_rates ? SetpointType::BODY_RATE : SetpointType::ATTITUDE, true);
    return true;
}

void AP_DDS_External_Control::handle_heartbeat()
{
    auto *external_control = AP::externalcontrol();
    if (external_control != nullptr) {
        external_control->heartbeat();
    }
}

void AP_DDS_External_Control::handle_control_authority(const ardupilot_msgs_srv_ControlAuthority_Request& request,
        ardupilot_msgs_srv_ControlAuthority_Response& response)
{
    response.granted = false;
    response.authority = ControlStatus::AUTHORITY_RELEASED;
    response.reason = ControlStatus::REASON_NONE;

    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return;
    }

    WITH_SEMAPHORE(AP::scheduler().get_semaphore());

    if (request.acquire) {
        AP_ExternalControl::AuthorityReason deny_reason;
        if (!external_control->request_authority(deny_reason)) {
            response.reason = uint8_t(deny_reason);
            return;
        }
    } else {
        external_control->release_authority(AP_ExternalControl::AuthorityReason::RELEASED_BY_COMPANION);
    }

    AP_ExternalControl::Status status;
    external_control->get_status(status);
    response.granted = status.state != AP_ExternalControl::AuthorityState::RELEASED;
    response.authority = uint8_t(status.state);
    response.reason = uint8_t(status.reason);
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

    Result result = external_control->check_authority();
    if (result == Result::ACCEPTED) {
        if (!isfinite(request.param1) || !isfinite(request.param2)) {
            result = Result::INVALID;
        } else {
            const bool option = request.param1 >= 0.5;
            switch (request.command) {
            case VehicleCommand::CMD_HOLD:
                if (!external_control->in_external_control_mode()) {
                    result = Result::NOT_READY;
                } else if (external_control->hold()) {
                    // holding is a state, not a setpoint that has to be refreshed
                    external_control->note_setpoint(SetpointType::NONE, false);
                } else {
                    result = Result::DENIED;
                }
                break;

            case VehicleCommand::CMD_LAND:
                result = external_control->land(ModeReason::DDS_COMMAND) ? Result::ACCEPTED : Result::DENIED;
                break;

            case VehicleCommand::CMD_RTL:
                result = external_control->return_to_launch(option, ModeReason::DDS_COMMAND) ? Result::ACCEPTED : Result::DENIED;
                break;

            case VehicleCommand::CMD_SET_HOME:
                if (option) {
                    result = vehicle->set_home_to_current_location(false) ? Result::ACCEPTED : Result::DENIED;
                } else if (!isfinite(request.latitude) || !isfinite(request.longitude) || !isfinite(request.altitude) ||
                           fabs(request.latitude) > 90 || fabs(request.longitude) > 180) {
                    result = Result::INVALID;
                } else {
                    const Location loc(request.latitude * 1E7, request.longitude * 1E7, request.altitude * 100, Location::AltFrame::ABSOLUTE);
                    result = vehicle->set_home(loc, false) ? Result::ACCEPTED : Result::DENIED;
                }
                break;

            case VehicleCommand::CMD_FENCE_ENABLE: {
#if AP_FENCE_ENABLED
                AC_Fence *fence = AP::fence();
                if (fence != nullptr) {
                    if (!option) {
                        // the fence is the operator's limit on where the
                        // vehicle may go; the companion cannot lift it
                        result = Result::DENIED;
                        break;
                    }
                    fence->enable_configured(true);
                    result = Result::ACCEPTED;
                    break;
                }
#endif
                result = Result::UNSUPPORTED;
                break;
            }

            case VehicleCommand::CMD_SET_SERVO:
                result = set_servo(request.param1, request.param2, servo_mask);
                break;

            default:
                result = Result::UNSUPPORTED;
                break;
            }
        }
    }

    // land and return to launch change the flight mode
    external_control->companion_changed_mode();

    if (result != Result::ACCEPTED) {
        external_control->note_rejected(result);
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
