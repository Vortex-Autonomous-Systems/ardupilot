#include <AP_HAL/AP_HAL_Boards.h>

#include "AP_DDS_config.h"
#if AP_DDS_ENABLED
#include <ctype.h>
#include <uxr/client/util/ping.h>

#if AP_DDS_NEEDS_GPS
#include <AP_GPS/AP_GPS.h>
#endif // AP_DDS_NEEDS_GPS
#include <AP_HAL/AP_HAL.h>
#include <RC_Channel/RC_Channel.h>
#include <AP_RTC/AP_RTC.h>
#include <AP_Math/AP_Math.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Notify/AP_Notify.h>
#if AP_DDS_ARM_SERVER_ENABLED
#include <AP_Arming/AP_Arming.h>
# endif // AP_DDS_ARM_SERVER_ENABLED
#include <AP_Stats/AP_Stats.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <AP_Common/AP_FWVersion.h>
#include <AP_ExternalControl/AP_ExternalControl_config.h>

#if AP_DDS_ARM_SERVER_ENABLED
#include "ardupilot_msgs/srv/ArmMotors.h"
#endif // AP_DDS_ARM_SERVER_ENABLED
#if AP_DDS_MODE_SWITCH_SERVER_ENABLED
#include "ardupilot_msgs/srv/ModeSwitch.h"
#endif // AP_DDS_MODE_SWITCH_SERVER_ENABLED
#if AP_DDS_ARM_CHECK_SERVER_ENABLED
#include "std_srvs/srv/Trigger.h"
#endif // AP_DDS_ARM_CHECK_SERVER_ENABLED
#if AP_DDS_VTOL_TAKEOFF_SERVER_ENABLED
#include "ardupilot_msgs/srv/Takeoff.h"
#endif // AP_DDS_VTOL_TAKEOFF_SERVER_ENABLED
#if AP_DDS_RC_PUB_ENABLED
#include "AP_RSSI/AP_RSSI.h"
#endif // AP_DDS_RC_PUB_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
#include "ardupilot_msgs/srv/ControlAuthority.h"
#include "ardupilot_msgs/srv/VehicleCommand.h"
#include <AP_ExternalControl/AP_ExternalControl.h>
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

#if AP_EXTERNAL_CONTROL_ENABLED
#include "AP_DDS_ExternalControl.h"
#endif // AP_EXTERNAL_CONTROL_ENABLED
#include "AP_DDS_Frames.h"
#include "AP_DDS_Message_Values.h"

#include "AP_DDS_Client.h"
#include "AP_DDS_Topic_Table.h"
#include "AP_DDS_Service_Table.h"
#include "AP_DDS_External_Odom.h"
#include "AP_DDS_Boot_Id.h"
#include "AP_DDS_Update_Lock.h"
#if AP_DDS_PARAMETER_SERVER_ENABLED
#include "AP_DDS_Param_Value.h"
#endif // AP_DDS_PARAMETER_SERVER_ENABLED

#define STRCPY(D,S) strncpy(D, S, ARRAY_SIZE(D))

// Enable DDS at runtime by default
static constexpr uint8_t ENABLED_BY_DEFAULT = 1;
#if AP_DDS_BATTERY_STATE_PUB_ENABLED
static constexpr uint16_t DELAY_BATTERY_STATE_TOPIC_MS = AP_DDS_DELAY_BATTERY_STATE_TOPIC_MS;
#endif // AP_DDS_BATTERY_STATE_PUB_ENABLED
#if AP_DDS_LOCAL_POSE_PUB_ENABLED
static constexpr uint16_t DELAY_LOCAL_POSE_TOPIC_MS = AP_DDS_DELAY_LOCAL_POSE_TOPIC_MS;
#endif // AP_DDS_LOCAL_POSE_PUB_ENABLED
#if AP_DDS_LOCAL_VEL_PUB_ENABLED
static constexpr uint16_t DELAY_LOCAL_VELOCITY_TOPIC_MS = AP_DDS_DELAY_LOCAL_VELOCITY_TOPIC_MS;
#endif // AP_DDS_LOCAL_VEL_PUB_ENABLED
#if AP_DDS_AIRSPEED_PUB_ENABLED
static constexpr uint16_t DELAY_AIRSPEED_TOPIC_MS = AP_DDS_DELAY_AIRSPEED_TOPIC_MS;
#endif // AP_DDS_AIRSPEED_PUB_ENABLED
#if AP_DDS_RC_PUB_ENABLED
static constexpr uint16_t DELAY_RC_TOPIC_MS = AP_DDS_DELAY_RC_TOPIC_MS;
#endif // AP_DDS_RC_PUB_ENABLED
#if AP_DDS_GEOPOSE_PUB_ENABLED
static constexpr uint16_t DELAY_GEO_POSE_TOPIC_MS = AP_DDS_DELAY_GEO_POSE_TOPIC_MS;
#endif // AP_DDS_GEOPOSE_PUB_ENABLED
#if AP_DDS_GOAL_PUB_ENABLED
static constexpr uint16_t DELAY_GOAL_TOPIC_MS = AP_DDS_DELAY_GOAL_TOPIC_MS ;
#endif // AP_DDS_GOAL_PUB_ENABLED
#if AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
static constexpr uint16_t DELAY_GPS_GLOBAL_ORIGIN_TOPIC_MS = AP_DDS_DELAY_GPS_GLOBAL_ORIGIN_TOPIC_MS;
#endif // AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
static constexpr uint16_t DELAY_PING_MS = 500;
#if AP_DDS_IMU_PUB_ENABLED || AP_DDS_TIME_PUB_ENABLED || AP_DDS_CLOCK_PUB_ENABLED
// Vortex (D-50): the IMU, time and clock topic periods are parameters, but
// never shorter than upstream ArduPilot's defaults, so no setting can make
// the DDS thread or the link carry more than upstream does.
#if AP_DDS_IMU_PUB_ENABLED
static constexpr int16_t FASTEST_IMU_TOPIC_MS = 5;
#endif
#if AP_DDS_TIME_PUB_ENABLED
static constexpr int16_t FASTEST_TIME_TOPIC_MS = 10;
#endif
#if AP_DDS_CLOCK_PUB_ENABLED
static constexpr int16_t FASTEST_CLOCK_TOPIC_MS = 10;
#endif
static uint32_t topic_period_ms(const AP_Int16 &period_ms, int16_t fastest_ms)
{
    return uint32_t(MAX(period_ms.get(), fastest_ms));
}
#endif
#if AP_DDS_STATUS_PUB_ENABLED
static constexpr uint16_t DELAY_STATUS_TOPIC_MS = AP_DDS_DELAY_STATUS_TOPIC_MS;
#endif // AP_DDS_STATUS_PUB_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
static constexpr uint16_t DELAY_CONTROL_STATUS_TOPIC_MS = AP_DDS_DELAY_CONTROL_STATUS_TOPIC_MS;
// how often the control status is looked at for a change that has to be published at once
static constexpr uint16_t DELAY_CONTROL_STATUS_CHECK_MS = 20;
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

// Define the subscriber data members, which are static class scope.
// If these are created on the stack in the subscriber,
// the AP_DDS_Client::on_topic frame size is exceeded.
#if AP_DDS_DYNAMIC_TF_SUB_ENABLED
tf2_msgs_msg_TFMessage AP_DDS_Client::rx_dynamic_transforms_topic {};
#endif // AP_DDS_DYNAMIC_TF_SUB_ENABLED
#if AP_DDS_VEL_CTRL_ENABLED
geometry_msgs_msg_TwistStamped AP_DDS_Client::rx_velocity_control_topic {};
#endif // AP_DDS_VEL_CTRL_ENABLED
#if AP_DDS_GLOBAL_POS_CTRL_ENABLED
ardupilot_msgs_msg_GlobalPosition AP_DDS_Client::rx_global_position_control_topic {};
#endif // AP_DDS_GLOBAL_POS_CTRL_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
ardupilot_msgs_msg_CompanionHeartbeat AP_DDS_Client::rx_companion_heartbeat_topic {};
ardupilot_msgs_msg_TrajectorySetpoint AP_DDS_Client::rx_trajectory_topic {};
ardupilot_msgs_msg_AttitudeSetpoint AP_DDS_Client::rx_attitude_topic {};
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

// Define the parameter server data members, which are static class scope.
// If these are created on the stack, then the AP_DDS_Client::on_request
// frame size is exceeded.
#if AP_DDS_PARAMETER_SERVER_ENABLED
rcl_interfaces_srv_SetParameters_Request AP_DDS_Client::set_parameter_request {};
rcl_interfaces_srv_SetParameters_Response AP_DDS_Client::set_parameter_response {};
rcl_interfaces_srv_GetParameters_Request AP_DDS_Client::get_parameters_request {};
rcl_interfaces_srv_GetParameters_Response AP_DDS_Client::get_parameters_response {};

// Vortex F-19: the places of the parameter save queue that the companion
// leaves free. When the queue is full, a save of the main thread is lost
// while the vehicle is armed
static constexpr uint16_t SAVE_QUEUE_RESERVE = 10;
#endif

// Vortex F-19 (M-5): the shortest time between two texts of one service
static constexpr uint32_t SERVICE_TEXT_MS = 5000;

const AP_Param::GroupInfo AP_DDS_Client::var_info[] {

    // @Param: _ENABLE
    // @DisplayName: DDS enable
    // @Description: Enable DDS subsystem
    // @Values: 0:Disabled,1:Enabled
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO_FLAGS("_ENABLE", 1, AP_DDS_Client, enabled, ENABLED_BY_DEFAULT, AP_PARAM_FLAG_ENABLE),

#if AP_DDS_UDP_ENABLED
    // @Param: _UDP_PORT
    // @DisplayName: DDS UDP port
    // @Description: UDP port number for DDS
    // @Range: 1 65535
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("_UDP_PORT", 2, AP_DDS_Client, udp.port, 2019),

    // @Group: _IP
    // @Path: ../AP_Networking/AP_Networking_address.cpp
    AP_SUBGROUPINFO(udp.ip, "_IP", 3,  AP_DDS_Client, AP_Networking_IPV4),

#endif

    // @Param: _DOMAIN_ID
    // @DisplayName: DDS DOMAIN ID
    // @Description: Set the ROS_DOMAIN_ID
    // @Range: 0 232
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("_DOMAIN_ID", 4, AP_DDS_Client, domain_id, 0),

    // @Param: _TIMEOUT_MS
    // @DisplayName: DDS ping timeout
    // @Description: The time in milliseconds the DDS client will wait for a response from the XRCE agent before reattempting.
    // @Units: ms
    // @Range: 1 10000
    // @RebootRequired: True
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("_TIMEOUT_MS", 5, AP_DDS_Client, ping_timeout_ms, 1000),

    // @Param: _MAX_RETRY
    // @DisplayName: DDS ping max attempts
    // @Description: The maximum number of times the DDS client will attempt to ping the XRCE agent before exiting. Set to 0 to allow unlimited retries.
    // @Range: 0 100
    // @RebootRequired: True
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("_MAX_RETRY", 6, AP_DDS_Client, ping_max_retry, 10),

    // index 7 is used by _USE_NS in later releases

#if AP_DDS_COMPANION_CONTROL_ENABLED
    // @Param: _OPTIONS
    // @DisplayName: DDS options
    // @Description: Options for the DDS companion interface. Bits 0 and 1 are reserved and have no effect: the flight mode is the authority of the companion (GUIDED or its mission segment), and the companion writes only the parameters of its permitted list. Set No RC by design only on an airframe that has no RC receiver: the vehicle then arms with DDS_RC_CUT_CH at 0, and the pilot has no cut-off switch. With External odometry set, the autopilot uses the odometry that the companion sends on the transform topic.
    // @Bitmask: 0:Reserved,1:Reserved,2:No RC by design,3:External odometry
    // @User: Advanced
    AP_GROUPINFO("_OPTIONS", 10, AP_DDS_Client, options, 0),

    // @Param: _SP_TIMEOUT
    // @DisplayName: DDS setpoint timeout
    // @Description: If the companion is streaming a velocity, acceleration, attitude or rate setpoint and stops for longer than this, the vehicle stops and holds position. The companion stays in control and resumes by sending setpoints again. The limit is never off: with companion control on the vehicle does not arm with a value that is not 1 to 1000. If such a value comes in flight, 500 ms operates.
    // @Units: ms
    // @Range: 1 1000
    // @Increment: 50
    // @User: Standard
    AP_GROUPINFO("_SP_TIMEOUT", 11, AP_DDS_Client, setpoint_timeout_ms, AP_ExternalControl_TimeLimit::SETPOINT_DEFAULT_MS),

    // @Param: _HB_TIMEOUT
    // @DisplayName: DDS companion heartbeat timeout
    // @Description: If the companion is in control (the vehicle is armed in GUIDED or in a companion segment of a mission) and its heartbeat stops for longer than this, the vehicle does the action selected by DDS_LOSS_ACT. The companion is then not in control until its next heartbeat, a disarm, or a new choice of GUIDED by the pilot or the station. The limit is never off: with companion control on the vehicle does not arm with a value that is not 1 to 10000. If such a value comes in flight, 5000 ms operates.
    // @Units: ms
    // @Range: 1 10000
    // @Increment: 100
    // @User: Standard
    AP_GROUPINFO("_HB_TIMEOUT", 12, AP_DDS_Client, heartbeat_timeout_ms, AP_ExternalControl_TimeLimit::HEARTBEAT_DEFAULT_MS),

    // @Param: _LOSS_ACT
    // @DisplayName: DDS companion loss action
    // @Description: Action taken when the companion heartbeat or the DDS link is lost while the companion is in control (armed, in GUIDED or in its mission segment). Hold stops the vehicle and waits for the pilot. In a mission segment with no time limit, RTL and Land also act when no fence that limits the distance is on for longer than DDS_HB_TIMEOUT. RTL falls back to Land and then Hold if it cannot be started.
    // @Values: 0:Hold,1:RTL,2:Land
    // @User: Standard
    AP_GROUPINFO("_LOSS_ACT", 13, AP_DDS_Client, loss_action, 0),

    // @Param: _RC_CUT_CH
    // @DisplayName: DDS companion RC cut-off channel
    // @Description: RC input channel used by the pilot to lock the companion out. While this channel is high (1700 or above) the companion is not in control, and its setpoints, its commands and its mode changes are refused, over DDS and over MAVLink. The lock-out ends when the channel stays at 1500 or below for 0.5 s with valid RC input. With DDS_ENABLE at 1 and this parameter not from 1 to 16 the vehicle does not arm, unless DDS_OPTIONS bit 2 (No RC by design) is set.
    // @Range: 0 16
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("_RC_CUT_CH", 14, AP_DDS_Client, rc_cutoff_channel, 0),

    // @Param: _SERVO_MASK
    // @DisplayName: DDS companion servo mask
    // @Description: Bitmask of servo output channels the companion may drive with the set servo command. Channels assigned to a flight control function are always refused.
    // @Bitmask: 0:Channel1,1:Channel2,2:Channel3,3:Channel4,4:Channel5,5:Channel6,6:Channel7,7:Channel8,8:Channel9,9:Channel10,10:Channel11,11:Channel12,12:Channel13,13:Channel14,14:Channel15,15:Channel16
    // @User: Standard
    AP_GROUPINFO("_SERVO_MASK", 15, AP_DDS_Client, servo_mask, 0),
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

#if AP_DDS_IMU_PUB_ENABLED
    // @Param: _IMU_MS
    // @DisplayName: DDS IMU topic period
    // @Description: Time between messages on the IMU topic (ap/imu/experimental/data). The default is the value of ArduPilot, 5 ms (200 Hz). It is also the shortest period. A serial link to the companion can not carry this rate: the setup of the model then sets a longer period, for example 100 ms (10 Hz).
    // @Units: ms
    // @Range: 5 1000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_IMU_MS", 16, AP_DDS_Client, imu_period_ms, AP_DDS_DELAY_IMU_TOPIC_MS),
#endif

#if AP_DDS_TIME_PUB_ENABLED
    // @Param: _TIME_MS
    // @DisplayName: DDS time topic period
    // @Description: Time between messages on the time topic (ap/time). The default is the value of ArduPilot, 10 ms (100 Hz). It is also the shortest period. A serial link to the companion can not carry this rate: the setup of the model then sets a longer period, for example 100 ms (10 Hz).
    // @Units: ms
    // @Range: 10 1000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_TIME_MS", 17, AP_DDS_Client, time_period_ms, AP_DDS_DELAY_TIME_TOPIC_MS),
#endif

#if AP_DDS_COMPANION_CONTROL_ENABLED
    // @Param: _ALT_MIN
    // @DisplayName: DDS companion altitude floor
    // @Description: The lowest height above home of a position target from the companion. A target below this height is refused. A velocity setpoint is not refused by this parameter, and the parameter does not limit the pilot or a mission. It is not a fence. A value of -1 switches the floor off. The floor does not apply to Rover.
    // @Units: m
    // @Range: -1 1000
    // @Increment: 0.5
    // @User: Standard
    AP_GROUPINFO("_ALT_MIN", 19, AP_DDS_Client, alt_min_m, 2.0f),

    // @Param: _IF_VER
    // @DisplayName: DDS companion interface version
    // @Description: The version of the companion interface of this firmware (DDS companion control and the MAVLink rules of the companion's link). The firmware sets it at each boot and no link can change it. The companion reads it and does not fly the vehicle with a value that it does not know.
    // @ReadOnly: True
    // @User: Advanced
    AP_GROUPINFO_FLAGS("_IF_VER", 40, AP_DDS_Client, interface_version, AP_DDS_COMPANION_INTERFACE_VERSION, AP_PARAM_FLAG_INTERNAL_USE_ONLY),

    // @Param: _UPD_LOCK
    // @DisplayName: Update lock
    // @Description: The lock of an update install (OTA). While the value is above 0, the vehicle does not arm, with each method of arming, the RC included. 30000 holds the lock until a write of 0, also after a restart or a power loss. A value from 1 to 1800 is a time in seconds: the vehicle counts it down by 1 each second and does not save each step. Each write starts the count again and saves the value, so the lock also holds after a reboot. Each other value above 1800 becomes 1800. At 0 the vehicle saves 0 and sends a text to the station. The companion sets the lock before an install and sets 0 after a complete update. The companion cannot replace 30000 by a time. The station can set 0 at all times. While the vehicle is armed only 0 is permitted. 0 is off.
    // @Units: s
    // @Range: 0 30000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_UPD_LOCK", AP_DDS_Update_Lock::PARAM_INDEX, AP_DDS_Client, update_lock_s, 0),

    // @Param: _LOSS_WAIT
    // @DisplayName: DDS companion loss wait
    // @Description: With DDS_LOSS_ACT 0 (Hold), the time that the vehicle holds after the companion was lost, before it returns as with DDS_LOSS_ACT 1. It also applies when the fence goes off in a mission segment with no time limit, when the fence goes off while the companion flies in GUIDED, and when the companion was lost in a hold mode that it selected itself (BRAKE, LOITER, QLOITER, HOLD). The return does not come if a person acts: a mode change, a new target, a takeoff or a pause of the station, or a stick that moves the vehicle. The heartbeat of the companion does not stop the time, but it ends the wait in a hold mode of the companion. A setpoint or a command of the companion that the vehicle accepts stops it. With a low battery the vehicle returns at once. A new value also applies to a wait that runs, from the start of that wait. The value 0 sets this function to off: the vehicle holds. Values from 1 to 9 give 10 s. A negative value gives 900 s.
    // @Units: s
    // @Range: 0 900
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("_LOSS_WAIT", 42, AP_DDS_Client, loss_wait_s, 0),
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

#if AP_DDS_CLOCK_PUB_ENABLED
    // @Param: _CLK_MS
    // @DisplayName: DDS clock topic period
    // @Description: Time between messages on the clock topic (ap/clock). The default is the value of ArduPilot, 10 ms (100 Hz). It is also the shortest period. A serial link to the companion can not carry this rate: the setup of the model then sets a longer period, for example 100 ms (10 Hz).
    // @Units: ms
    // @Range: 10 1000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_CLK_MS", 18, AP_DDS_Client, clock_period_ms, AP_DDS_DELAY_CLOCK_TOPIC_MS),
#endif

    AP_GROUPEND
};

#if AP_DDS_STATIC_TF_PUB_ENABLED
static void initialize(geometry_msgs_msg_Quaternion& q)
{
    q.x = 0.0;
    q.y = 0.0;
    q.z = 0.0;
    q.w = 1.0;
}
#endif // AP_DDS_STATIC_TF_PUB_ENABLED

AP_DDS_Client::~AP_DDS_Client()
{
    // close transport
    if (is_using_serial) {
        uxr_close_custom_transport(&serial.transport);
    } else {
#if AP_DDS_UDP_ENABLED
        uxr_close_custom_transport(&udp.transport);
#endif
    }
}

#if AP_DDS_TIME_PUB_ENABLED
void AP_DDS_Client::update_topic(builtin_interfaces_msg_Time& msg)
{
    uint64_t utc_usec;
    if (!AP::rtc().get_utc_usec(utc_usec)) {
        utc_usec = AP_HAL::micros64();
    }
    msg.sec = utc_usec / 1000000ULL;
    msg.nanosec = (utc_usec % 1000000ULL) * 1000UL;

}
#endif // AP_DDS_TIME_PUB_ENABLED

#if AP_DDS_NAVSATFIX_PUB_ENABLED
bool AP_DDS_Client::update_topic(sensor_msgs_msg_NavSatFix& msg, const uint8_t instance)
{
    // Add a lambda that takes in navsatfix msg and populates the cov
    // Make it constexpr if possible
    // https://www.fluentcpp.com/2021/12/13/the-evolutions-of-lambdas-in-c14-c17-and-c20/
    // constexpr auto times2 = [] (sensor_msgs_msg_NavSatFix* msg) { return n * 2; };

    auto &gps = AP::gps();
    WITH_SEMAPHORE(gps.get_semaphore());
    if (!gps.is_healthy(instance)) {
        msg.status.status = -1; // STATUS_NO_FIX
        msg.status.service = 0; // No services supported
        msg.position_covariance_type = 0; // COVARIANCE_TYPE_UNKNOWN
        return false;
    }

    // No update is needed
    const auto last_fix_time_ms = gps.last_fix_time_ms(instance);
    if (last_nav_sat_fix_time_ms[instance] == last_fix_time_ms) {
        return false;
    } else {
        last_nav_sat_fix_time_ms[instance] = last_fix_time_ms;
    }

    update_topic(msg.header.stamp);
    static_assert(GPS_MAX_RECEIVERS <= 9, "GPS_MAX_RECEIVERS is greater than 9");
    hal.util->snprintf(msg.header.frame_id, 2, "%u", instance);
    msg.status.service = 0; // SERVICE_GPS
    msg.status.status = -1; // STATUS_NO_FIX


    //! @todo What about glonass, compass, galileo?
    //! This will be properly designed and implemented to spec in #23277
    msg.status.service = 1; // SERVICE_GPS

    const auto status = gps.status(instance);
    switch (status) {
    case AP_GPS::NO_GPS:
    case AP_GPS::NO_FIX:
        msg.status.status = -1; // STATUS_NO_FIX
        msg.position_covariance_type = 0; // COVARIANCE_TYPE_UNKNOWN
        return true;
    case AP_GPS::GPS_OK_FIX_2D:
    case AP_GPS::GPS_OK_FIX_3D:
        msg.status.status = 0; // STATUS_FIX
        break;
    case AP_GPS::GPS_OK_FIX_3D_DGPS:
        msg.status.status = 1; // STATUS_SBAS_FIX
        break;
    case AP_GPS::GPS_OK_FIX_3D_RTK_FLOAT:
    case AP_GPS::GPS_OK_FIX_3D_RTK_FIXED:
        msg.status.status = 2; // STATUS_SBAS_FIX
        break;
    default:
        //! @todo Can we not just use an enum class and not worry about this condition?
        break;
    }
    const auto loc = gps.location(instance);
    msg.latitude = AP_DDS_Frames::degrees_from_1e7(loc.lat);
    msg.longitude = AP_DDS_Frames::degrees_from_1e7(loc.lng);

    int32_t alt_cm;
    if (!loc.get_alt_cm(Location::AltFrame::ABSOLUTE, alt_cm)) {
        // With absolute frame, this condition is unlikely
        msg.status.status = -1; // STATUS_NO_FIX
        msg.position_covariance_type = 0; // COVARIANCE_TYPE_UNKNOWN
        return true;
    }
    msg.altitude = alt_cm * 0.01;

    // ROS allows double precision, ArduPilot exposes float precision today
    Matrix3f cov;
    msg.position_covariance_type = (uint8_t)gps.position_covariance(instance, cov);
    msg.position_covariance[0] = cov[0][0];
    msg.position_covariance[1] = cov[0][1];
    msg.position_covariance[2] = cov[0][2];
    msg.position_covariance[3] = cov[1][0];
    msg.position_covariance[4] = cov[1][1];
    msg.position_covariance[5] = cov[1][2];
    msg.position_covariance[6] = cov[2][0];
    msg.position_covariance[7] = cov[2][1];
    msg.position_covariance[8] = cov[2][2];

    return true;
}
#endif // AP_DDS_NAVSATFIX_PUB_ENABLED

#if AP_DDS_STATIC_TF_PUB_ENABLED
void AP_DDS_Client::populate_static_transforms(tf2_msgs_msg_TFMessage& msg)
{
    msg.transforms_size = 0;

    auto &gps = AP::gps();
    for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
        const auto gps_type = gps.get_type(i);
        if (gps_type == AP_GPS::GPS_Type::GPS_TYPE_NONE) {
            continue;
        }
        update_topic(msg.transforms[i].header.stamp);
        char gps_frame_id[16];
        //! @todo should GPS frame ID's be 0 or 1 indexed in ROS?
        hal.util->snprintf(gps_frame_id, sizeof(gps_frame_id), "GPS_%u", i);
        STRCPY(msg.transforms[i].header.frame_id, BASE_LINK_FRAME_ID);
        STRCPY(msg.transforms[i].child_frame_id, gps_frame_id);
        // The body-frame offsets
        // X - Forward
        // Y - Right
        // Z - Down
        // https://ardupilot.org/copter/docs/common-sensor-offset-compensation.html#sensor-position-offset-compensation

        const auto offset = gps.get_antenna_offset(i);

        // In ROS REP 103, it follows this convention
        // X - Forward
        // Y - Left
        // Z - Up
        // https://www.ros.org/reps/rep-0103.html#axis-orientation

        msg.transforms[i].transform.translation.x = offset[0];
        msg.transforms[i].transform.translation.y = -1 * offset[1];
        msg.transforms[i].transform.translation.z = -1 * offset[2];

        // Ensure rotation is initialized.
        initialize(msg.transforms[i].transform.rotation);

        msg.transforms_size++;
    }

}
#endif // AP_DDS_STATIC_TF_PUB_ENABLED

#if AP_DDS_BATTERY_STATE_PUB_ENABLED
void AP_DDS_Client::update_topic(sensor_msgs_msg_BatteryState& msg, const uint8_t instance)
{
    if (instance >= AP_BATT_MONITOR_MAX_INSTANCES) {
        return;
    }
    static_assert(AP_BATT_MONITOR_MAX_INSTANCES <= 99, "AP_BATT_MONITOR_MAX_INSTANCES is greater than 99");

    update_topic(msg.header.stamp);
    hal.util->snprintf(msg.header.frame_id, 2, "%u", instance);

    auto &battery = AP::battery();

    if (!battery.healthy(instance)) {
        msg.power_supply_status = 3; //POWER_SUPPLY_HEALTH_DEAD
        msg.present = false;
        return;
    }
    msg.present = true;

    msg.voltage = battery.voltage(instance);

    float temperature;
    msg.temperature = (battery.get_temperature(temperature, instance)) ? temperature : NAN;

    float current;
    msg.current = (battery.current_amps(current, instance)) ? -1 * current : NAN;

    const float design_capacity = (float)battery.pack_capacity_mah(instance) * 0.001;
    msg.design_capacity = design_capacity;

    uint8_t percentage = 0;
    if (battery.capacity_remaining_pct(percentage, instance)) {
        msg.percentage = percentage * 0.01;
        msg.charge = (percentage * design_capacity) * 0.01;
    } else {
        msg.percentage = NAN;
        msg.charge = NAN;
    }

    msg.capacity = NAN;

    if (battery.current_amps(current, instance)) {
        if (percentage == 100) {
            msg.power_supply_status = 4;   //POWER_SUPPLY_STATUS_FULL
        } else if (is_negative(current)) {
            msg.power_supply_status = 1;   //POWER_SUPPLY_STATUS_CHARGING
        } else if (is_positive(current)) {
            msg.power_supply_status = 2;   //POWER_SUPPLY_STATUS_DISCHARGING
        } else {
            msg.power_supply_status = 3;   //POWER_SUPPLY_STATUS_NOT_CHARGING
        }
    } else {
        msg.power_supply_status = 0; //POWER_SUPPLY_STATUS_UNKNOWN
    }

    msg.power_supply_health = (battery.overpower_detected(instance)) ? 4 : 1; //POWER_SUPPLY_HEALTH_OVERVOLTAGE or POWER_SUPPLY_HEALTH_GOOD

    msg.power_supply_technology = 0; //POWER_SUPPLY_TECHNOLOGY_UNKNOWN

    // Vortex: a battery with no cell voltages gets zeros
    const auto &cells = battery.get_cell_voltages(instance);
    AP_DDS_Message_Values::copy_cell_voltages(cells.cells,
            battery.has_cell_voltages(instance) ? ARRAY_SIZE(cells.cells) : 0,
            msg.cell_voltage);
}
#endif // AP_DDS_BATTERY_STATE_PUB_ENABLED

/*
  Vortex: the state of the estimate, for AP_DDS_Estimate. The caller holds the
  semaphore of the AHRS: the flags and the values are then from the same update
 */
AP_DDS_Estimate::Input AP_DDS_Client::estimate_state()
{
    const auto &ahrs = AP::ahrs();
    AP_DDS_Estimate::Input in {};
    if (!ahrs.get_filter_status(in.filter)) {
        in.filter.value = 0;
    }
    in.inertial_nav = ahrs.have_inertial_nav();
    in.ekf_bad = AP_Notify::flags.ekf_bad;
    return in;
}

#if AP_DDS_LOCAL_POSE_PUB_ENABLED
bool AP_DDS_Client::update_topic(geometry_msgs_msg_PoseStamped& msg)
{
    auto &ahrs = AP::ahrs();
    WITH_SEMAPHORE(ahrs.get_semaphore());

    // no message while the position or the attitude is not known
    Vector3f position;
    Quaternion orientation;
    if (!AP_DDS_Estimate::position_known(estimate_state()) ||
        !ahrs.get_relative_position_NED_home(position) ||
        !ahrs.get_quaternion(orientation)) {
        return false;
    }

    update_topic(msg.header.stamp);
    STRCPY(msg.header.frame_id, BASE_LINK_FRAME_ID);

    // ROS REP 103 uses the ENU convention:
    // X - East
    // Y - North
    // Z - Up
    // https://www.ros.org/reps/rep-0103.html#axis-orientation
    // AP_AHRS uses the NED convention
    // X - North
    // Y - East
    // Z - Down
    // As a consequence, to follow ROS REP 103, it is necessary to switch X and Y,
    // as well as invert Z

    msg.pose.position.x = position[1];
    msg.pose.position.y = position[0];
    msg.pose.position.z = -position[2];

    // In ROS REP 103, axis orientation uses the following convention:
    // X - Forward
    // Y - Left
    // Z - Up
    // https://www.ros.org/reps/rep-0103.html#axis-orientation
    // As a consequence, to follow ROS REP 103, it is necessary to switch X and Y,
    // as well as invert Z (NED to ENU conversion) as well as a 90 degree rotation in the Z axis
    // for x to point forward
    orientation = AP_DDS_Frames::attitude_ned_frd_to_enu_flu(orientation);
    AP_DDS_Frames::copy_quaternion(orientation, msg.pose.orientation);
    return true;
}
#endif // AP_DDS_LOCAL_POSE_PUB_ENABLED

#if AP_DDS_LOCAL_VEL_PUB_ENABLED
bool AP_DDS_Client::update_topic(geometry_msgs_msg_TwistStamped& msg)
{
    auto &ahrs = AP::ahrs();
    WITH_SEMAPHORE(ahrs.get_semaphore());

    // no message while the velocity is not known. The IMU topic has the
    // rates of the body at all times
    Vector3f velocity;
    if (!AP_DDS_Estimate::velocity_known(estimate_state()) || !ahrs.get_velocity_NED(velocity)) {
        return false;
    }

    update_topic(msg.header.stamp);
    STRCPY(msg.header.frame_id, BASE_LINK_FRAME_ID);

    // ROS REP 103 uses the ENU convention:
    // X - East
    // Y - North
    // Z - Up
    // https://www.ros.org/reps/rep-0103.html#axis-orientation
    // AP_AHRS uses the NED convention
    // X - North
    // Y - East
    // Z - Down
    // As a consequence, to follow ROS REP 103, it is necessary to switch X and Y,
    // as well as invert Z
    msg.twist.linear.x = velocity[1];
    msg.twist.linear.y = velocity[0];
    msg.twist.linear.z = -velocity[2];

    // In ROS REP 103, axis orientation uses the following convention:
    // X - Forward
    // Y - Left
    // Z - Up
    // https://www.ros.org/reps/rep-0103.html#axis-orientation
    // The gyro data is received from AP_AHRS in body-frame
    // X - Forward
    // Y - Right
    // Z - Down
    // As a consequence, to follow ROS REP 103, it is necessary to invert Y and Z
    Vector3f angular_velocity = ahrs.get_gyro();
    msg.twist.angular.x = angular_velocity[0];
    msg.twist.angular.y = -angular_velocity[1];
    msg.twist.angular.z = -angular_velocity[2];
    return true;
}
#endif // AP_DDS_LOCAL_VEL_PUB_ENABLED
#if AP_DDS_AIRSPEED_PUB_ENABLED
bool AP_DDS_Client::update_topic(ardupilot_msgs_msg_Airspeed& msg)
{
    auto &ahrs = AP::ahrs();
    WITH_SEMAPHORE(ahrs.get_semaphore());
    // Vortex: the vector is the velocity of the filter minus its wind. So
    // there is no message while the velocity is not known
    if (!AP_DDS_Estimate::velocity_known(estimate_state())) {
        return false;
    }
    update_topic(msg.header.stamp);
    STRCPY(msg.header.frame_id, BASE_LINK_FRAME_ID);
    // In ROS REP 103, axis orientation uses the following convention:
    // X - Forward
    // Y - Left
    // Z - Up
    // https://www.ros.org/reps/rep-0103.html#axis-orientation
    // The true airspeed data is received from AP_AHRS in body-frame
    // X - Forward
    // Y - Right
    // Z - Down
    // As a consequence, to follow ROS REP 103, it is necessary to invert Y and Z
    Vector3f true_airspeed_vec_bf;
    bool is_airspeed_available {false};
    if (ahrs.airspeed_vector_TAS(true_airspeed_vec_bf)) {
        msg.true_airspeed.x = true_airspeed_vec_bf[0];
        msg.true_airspeed.y = -true_airspeed_vec_bf[1];
        msg.true_airspeed.z = -true_airspeed_vec_bf[2];
        msg.eas_2_tas = ahrs.get_EAS2TAS();
        is_airspeed_available = true;
    }
    return is_airspeed_available;
}
#endif // AP_DDS_AIRSPEED_PUB_ENABLED

#if AP_DDS_RC_PUB_ENABLED
bool AP_DDS_Client::update_topic(ardupilot_msgs_msg_Rc& msg)
{
    update_topic(msg.header.stamp);
    AP_RSSI *ap_rssi = AP_RSSI::get_singleton();
    auto rc = RC_Channels::get_singleton();
    static int16_t counter = 0;

    // Is connected if not in failsafe.
    // This is only valid if the RC has been connected at least once
    // Vortex: the main thread writes the time of the last frame, so read it
    // before the time now
    const uint32_t last_input_ms = rc->last_input_ms();
    msg.is_connected = AP_DDS_Message_Values::rc_connected(rc->in_rc_failsafe(), AP_HAL::millis(), last_input_ms,
                       rc->get_fs_timeout_ms());
    // Receiver RSSI is reported between 0.0 and 1.0.
    msg.receiver_rssi = static_cast<uint8_t>(ap_rssi->read_receiver_rssi()*100.f);

    // Limit the max number of available channels to 8
    msg.channels_size = MIN(static_cast<uint32_t>(rc->get_valid_channel_count()), 32U);
    msg.active_overrides_size = msg.channels_size;
    if (msg.channels_size) {
        for (uint8_t i = 0; i < static_cast<uint8_t>(msg.channels_size); i++) {
            msg.channels[i] = rc->rc_channel(i)->get_radio_in();
            msg.active_overrides[i] = rc->rc_channel(i)->has_override();
        }
    } else {
        // If no channels are available, the RC is disconnected.
        msg.is_connected = false;
    }

    // Return true if Radio is connected, or once every 10 steps to reduce useless traffic.
    return msg.is_connected ? true : (counter++ % 10 == 0);
}
#endif // AP_DDS_RC_PUB_ENABLED

#if AP_DDS_GEOPOSE_PUB_ENABLED
bool AP_DDS_Client::update_topic(geographic_msgs_msg_GeoPoseStamped& msg)
{
    auto &ahrs = AP::ahrs();
    WITH_SEMAPHORE(ahrs.get_semaphore());

    // no message while the position or the attitude is not known
    Location loc;
    Quaternion orientation;
    if (!AP_DDS_Estimate::position_known(estimate_state()) ||
        !ahrs.get_location(loc) ||
        !ahrs.get_quaternion(orientation)) {
        return false;
    }

    update_topic(msg.header.stamp);
    STRCPY(msg.header.frame_id, BASE_LINK_FRAME_ID);

    msg.pose.position.latitude = AP_DDS_Frames::degrees_from_1e7(loc.lat);
    msg.pose.position.longitude = AP_DDS_Frames::degrees_from_1e7(loc.lng);
    // TODO this is assumed to be absolute frame in WGS-84 as per the GeoPose message definition in ROS.
    // Use loc.get_alt_frame() to convert if necessary.
    msg.pose.position.altitude = loc.alt * 0.01; // Transform from cm to m

    // In ROS REP 103, axis orientation uses the following convention:
    // X - Forward
    // Y - Left
    // Z - Up
    // https://www.ros.org/reps/rep-0103.html#axis-orientation
    // As a consequence, to follow ROS REP 103, it is necessary to switch X and Y,
    // as well as invert Z (NED to ENU conversion) as well as a 90 degree rotation in the Z axis
    // for x to point forward
    orientation = AP_DDS_Frames::attitude_ned_frd_to_enu_flu(orientation);
    AP_DDS_Frames::copy_quaternion(orientation, msg.pose.orientation);
    return true;
}
#endif // AP_DDS_GEOPOSE_PUB_ENABLED

#if AP_DDS_GOAL_PUB_ENABLED
bool AP_DDS_Client::update_topic_goal(geographic_msgs_msg_GeoPointStamped& msg)
{
    const auto &vehicle = AP::vehicle();
    update_topic(msg.header.stamp);
    Location target_loc;
    // Exit if no target is available.
    if (!vehicle->get_target_location(target_loc)) {
        return false;
    }
    // Vortex: with no terrain data or no home the altitude is not known
    if (!target_loc.change_alt_frame(Location::AltFrame::ABSOLUTE)) {
        return false;
    }
    msg.position.latitude = AP_DDS_Frames::degrees_from_1e7(target_loc.lat);
    msg.position.longitude = AP_DDS_Frames::degrees_from_1e7(target_loc.lng);
    msg.position.altitude = target_loc.alt * 1e-2;

    // Check whether the goal has changed or if the topic has never been published.
    const double tolerance_lat_lon = 1e-8; // One order of magnitude smaller than the target's resolution.
    const double distance_alt = 1e-3;
    if (abs(msg.position.latitude - prev_goal_msg.position.latitude) >  tolerance_lat_lon ||
        abs(msg.position.longitude - prev_goal_msg.position.longitude) >  tolerance_lat_lon ||
        abs(msg.position.altitude - prev_goal_msg.position.altitude) > distance_alt ||
        prev_goal_msg.header.stamp.sec == 0 ) {
        update_topic(prev_goal_msg.header.stamp);
        prev_goal_msg.position.latitude = msg.position.latitude;
        prev_goal_msg.position.longitude = msg.position.longitude;
        prev_goal_msg.position.altitude = msg.position.altitude;
        return true;
    } else {
        return false;
    }
}
#endif // AP_DDS_GOAL_PUB_ENABLED

#if AP_DDS_IMU_PUB_ENABLED
void AP_DDS_Client::update_topic(sensor_msgs_msg_Imu& msg)
{
    update_topic(msg.header.stamp);
    STRCPY(msg.header.frame_id, BASE_LINK_NED_FRAME_ID);

    auto &imu = AP::ins();
    auto &ahrs = AP::ahrs();

    WITH_SEMAPHORE(ahrs.get_semaphore());

    Quaternion orientation;
    const bool orientation_known = ahrs.get_quaternion(orientation);
    AP_DDS_Message_Values::copy_orientation(orientation_known, orientation, msg);

    uint8_t accel_index = ahrs.get_primary_accel_index();
    uint8_t gyro_index = ahrs.get_primary_gyro_index();
    const Vector3f accel_data = imu.get_accel(accel_index);
    const Vector3f gyro_data = imu.get_gyro(gyro_index);

    // Populate the message fields
    msg.linear_acceleration.x = accel_data.x;
    msg.linear_acceleration.y = accel_data.y;
    msg.linear_acceleration.z = accel_data.z;

    msg.angular_velocity.x = gyro_data.x;
    msg.angular_velocity.y = gyro_data.y;
    msg.angular_velocity.z = gyro_data.z;
}
#endif // AP_DDS_IMU_PUB_ENABLED

#if AP_DDS_CLOCK_PUB_ENABLED
void AP_DDS_Client::update_topic(rosgraph_msgs_msg_Clock& msg)
{
    update_topic(msg.clock);
}
#endif // AP_DDS_CLOCK_PUB_ENABLED

#if AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
bool AP_DDS_Client::update_topic(geographic_msgs_msg_GeoPointStamped& msg)
{
    auto &ahrs = AP::ahrs();
    WITH_SEMAPHORE(ahrs.get_semaphore());

    // no message while there is no origin. The origin is the reference of the
    // local setpoints. It stays when the position is lost
    Location ekf_origin;
    if (!ahrs.get_origin(ekf_origin)) {
        return false;
    }

    update_topic(msg.header.stamp);
    STRCPY(msg.header.frame_id, BASE_LINK_FRAME_ID);

    // LLA is WGS-84 geodetic coordinate.
    // Altitude converted from cm to m.
    msg.position.latitude = AP_DDS_Frames::degrees_from_1e7(ekf_origin.lat);
    msg.position.longitude = AP_DDS_Frames::degrees_from_1e7(ekf_origin.lng);
    msg.position.altitude = ekf_origin.alt * 0.01;
    return true;
}
#endif // AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED

#if AP_DDS_STATUS_PUB_ENABLED
bool AP_DDS_Client::update_topic(ardupilot_msgs_msg_Status& msg)
{
    // Fill the new message.
    const auto &vehicle = AP::vehicle();
    const auto &battery = AP::battery();
    msg.vehicle_type = static_cast<uint8_t>(AP::fwversion().vehicle_type);
    msg.armed = hal.util->get_soft_armed();
    msg.mode = vehicle->get_mode();
    msg.flying = vehicle->get_likely_flying();
#if AP_EXTERNAL_CONTROL_ENABLED
    const auto *external_control = AP::externalcontrol();
    msg.external_control = external_control != nullptr && external_control->in_control();
#else
    msg.external_control = false;
#endif // AP_EXTERNAL_CONTROL_ENABLED
    uint8_t fs_iter = 0;
    msg.failsafe_size = 0;
    if (rc().in_rc_failsafe()) {
        msg.failsafe[fs_iter++] = Status::FS_RADIO;
    }
    if (battery.has_failsafed()) {
        msg.failsafe[fs_iter++] = Status::FS_BATTERY;
    }
    // TODO: replace flag with function.
    if (AP_Notify::flags.failsafe_gcs) {
        msg.failsafe[fs_iter++] = Status::FS_GCS;
    }
    // TODO: replace flag with function.
    if (AP_Notify::flags.failsafe_ekf) {
        msg.failsafe[fs_iter++] = Status::FS_EKF;
    }
    msg.failsafe_size = fs_iter;

    // Compare with the previous one.
    bool is_message_changed {false};
    is_message_changed |= (last_status_msg_.flying != msg.flying);
    is_message_changed |= (last_status_msg_.armed != msg.armed);
    is_message_changed |= (last_status_msg_.mode != msg.mode);
    is_message_changed |= (last_status_msg_.vehicle_type != msg.vehicle_type);
    is_message_changed |= (last_status_msg_.failsafe_size != msg.failsafe_size);
    is_message_changed |= (last_status_msg_.external_control != msg.external_control);

    const auto timestamp = AP_HAL::millis64();
    if ( is_message_changed ) {
        last_status_msg_.flying = msg.flying;
        last_status_msg_.armed  = msg.armed;
        last_status_msg_.mode  = msg.mode;
        last_status_msg_.vehicle_type = msg.vehicle_type;
        last_status_msg_.failsafe_size = msg.failsafe_size;
        last_status_msg_.external_control = msg.external_control;
        last_status_publish_time_ms = timestamp;
        update_topic(msg.header.stamp);
        return true;
    } else if (timestamp - last_status_publish_time_ms > DELAY_STATUS_TOPIC_MS * 5) {
        // Publish the status message at 2Hz even if no change is detected.
        last_status_publish_time_ms = timestamp;
        update_topic(msg.header.stamp);
        return true;
    } else {
        return false;
    }
}
#endif // AP_DDS_STATUS_PUB_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
// Vortex: the number of this boot. It does not wait for the random generator
uint32_t AP_DDS_Client::make_boot_id()
{
    // some generators write one byte more than the size: the second word
    uint32_t random[2] {};
    if (!hal.util->get_random_vals((uint8_t *)random, sizeof(random[0]))) {
        random[0] = 0;
    }
    uint32_t boot_count = 0;
#if AP_STATS_ENABLED
    // AP_Vehicle::setup() counted this boot before
    const AP_Stats *stats = AP::stats();
    if (stats != nullptr) {
        boot_count = stats->get_boot_count();
    }
#endif
    return AP_DDS_Boot_Id::make(random[0], AP_HAL::micros(), boot_count);
}
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

/*
  start the DDS thread
 */
bool AP_DDS_Client::start(void)
{
    AP_Param::setup_object_defaults(this, var_info);
    AP_Param::load_object_from_eeprom(this, var_info);
#if AP_DDS_COMPANION_CONTROL_ENABLED
    // Vortex S-120: the value of this build, also when a stored value is
    // different (not saved)
    interface_version.set(AP_DDS_COMPANION_INTERFACE_VERSION);
    boot_id = make_boot_id();
    // Vortex S-150: the update lock counts and stops the arm also when DDS
    // is off (DDS_ENABLE 0)
    AP_ExternalControl *external_control = AP::externalcontrol();
    if (external_control != nullptr) {
        external_control->set_update_lock_param(&update_lock_s);
    }
#endif

    if (enabled == 0) {
        return true;
    }

    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_DDS_Client::main_loop, void),
                                      "DDS",
                                      8192, AP_HAL::Scheduler::PRIORITY_IO, 1)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Thread create failed", msg_prefix);
        return false;
    }
#if AP_DDS_COMPANION_CONTROL_ENABLED
    thread_started = true;
#endif
    return true;
}

// read function triggered at every subscription callback
void AP_DDS_Client::on_topic_trampoline(uxrSession* uxr_session, uxrObjectId object_id, uint16_t request_id, uxrStreamId stream_id, struct ucdrBuffer* ub, uint16_t length,
                                        void* args)
{
    AP_DDS_Client *dds = (AP_DDS_Client *)args;
    dds->on_topic(uxr_session, object_id, request_id, stream_id, ub, length);
}

void AP_DDS_Client::on_topic(uxrSession* uxr_session, uxrObjectId object_id, uint16_t request_id, uxrStreamId stream_id, struct ucdrBuffer* ub, uint16_t length)
{
    /*
    TEMPLATE for reading to the subscribed topics
    1) Store the read contents into the ucdr buffer
    2) Deserialize the said contents into the topic instance
    */
    (void) uxr_session;
    (void) request_id;
    (void) stream_id;
    (void) length;
    // Vortex F-19 (old message fault): the agent keeps the readers of the
    // last session and their messages while the link is down. It sends them
    // in the new session, before create() makes the reader again
    if (!reader_gate.is_open(object_id.id)) {
        return;
    }
    switch (object_id.id) {
#if AP_DDS_DYNAMIC_TF_SUB_ENABLED
    case topics[to_underlying(TopicIndex::DYNAMIC_TRANSFORMS_SUB)].dr_id.id: {
        const bool success = tf2_msgs_msg_TFMessage_deserialize_topic(ub, &rx_dynamic_transforms_topic);
        if (success == false) {
            break;
        }

        if (rx_dynamic_transforms_topic.transforms_size > 0) {
#if AP_DDS_VISUALODOM_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
            // Vortex F-19 (decision Q-9): odometry from the companion goes
            // into the position estimate. It is off unless the operator
            // sets the option
            const bool odometry_enabled = (uint32_t(options.get()) & uint32_t(Option::EXTERNAL_ODOMETRY)) != 0;
#else
            const bool odometry_enabled = true;
#endif // AP_DDS_COMPANION_CONTROL_ENABLED
            if (odometry_enabled) {
                AP_DDS_External_Odom::handle_external_odom(rx_dynamic_transforms_topic);
            }
#endif // AP_DDS_VISUALODOM_ENABLED

        } else {
            const char *text_end = service_text_end(ServiceText::TRANSFORM);
            if (text_end != nullptr) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Received tf2_msgs/TFMessage: TF is empty%s", msg_prefix, text_end);
            }
        }
        break;
    }
#endif // AP_DDS_DYNAMIC_TF_SUB_ENABLED
#if AP_DDS_VEL_CTRL_ENABLED
    case topics[to_underlying(TopicIndex::VELOCITY_CONTROL_SUB)].dr_id.id: {
        const bool success = geometry_msgs_msg_TwistStamped_deserialize_topic(ub, &rx_velocity_control_topic);
        if (success == false) {
            break;
        }
#if AP_EXTERNAL_CONTROL_ENABLED
        if (!AP_DDS_External_Control::handle_velocity_control(rx_velocity_control_topic)) {
            // TODO #23430 handle velocity control failure through rosout, throttled.
        }
#endif // AP_EXTERNAL_CONTROL_ENABLED
        break;
    }
#endif // AP_DDS_VEL_CTRL_ENABLED
#if AP_DDS_GLOBAL_POS_CTRL_ENABLED
    case topics[to_underlying(TopicIndex::GLOBAL_POSITION_SUB)].dr_id.id: {
        const bool success = ardupilot_msgs_msg_GlobalPosition_deserialize_topic(ub, &rx_global_position_control_topic);
        if (success == false) {
            break;
        }

#if AP_EXTERNAL_CONTROL_ENABLED
        if (!AP_DDS_External_Control::handle_global_position_control(rx_global_position_control_topic)) {
            // TODO #23430 handle global position control failure through rosout, throttled.
        }
#endif // AP_EXTERNAL_CONTROL_ENABLED
        break;
    }
#endif // AP_DDS_GLOBAL_POS_CTRL_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
    case topics[to_underlying(TopicIndex::COMPANION_HEARTBEAT_SUB)].dr_id.id: {
        const bool success = ardupilot_msgs_msg_CompanionHeartbeat_deserialize_topic(ub, &rx_companion_heartbeat_topic);
        if (success == false) {
            break;
        }
        AP_DDS_External_Control::handle_heartbeat(rx_companion_heartbeat_topic.counter);
        break;
    }
    case topics[to_underlying(TopicIndex::TRAJECTORY_SUB)].dr_id.id: {
        const bool success = ardupilot_msgs_msg_TrajectorySetpoint_deserialize_topic(ub, &rx_trajectory_topic);
        if (success == false) {
            break;
        }
        // refusals are counted and reported in the control status topic
        UNUSED_RESULT(AP_DDS_External_Control::handle_trajectory(rx_trajectory_topic));
        break;
    }
    case topics[to_underlying(TopicIndex::ATTITUDE_SUB)].dr_id.id: {
        const bool success = ardupilot_msgs_msg_AttitudeSetpoint_deserialize_topic(ub, &rx_attitude_topic);
        if (success == false) {
            break;
        }
        // refusals are counted and reported in the control status topic
        UNUSED_RESULT(AP_DDS_External_Control::handle_attitude(rx_attitude_topic));
        break;
    }
#endif // AP_DDS_COMPANION_CONTROL_ENABLED
    }

}

/*
  callback on request completion
 */
void AP_DDS_Client::on_request_trampoline(uxrSession* uxr_session, uxrObjectId object_id, uint16_t request_id, SampleIdentity* sample_id, ucdrBuffer* ub, uint16_t length, void* args)
{
    AP_DDS_Client *dds = (AP_DDS_Client *)args;
    dds->on_request(uxr_session, object_id, request_id, sample_id, ub, length);
}

// how long a service reply is kept while the output stream has no room for it
static constexpr uint32_t REPLY_RETRY_TIMEOUT_MS = 2000;

void AP_DDS_Client::send_reply(uxrSession* uxr_session, uxrObjectId replier_id, SampleIdentity* sample_id, uint8_t* buffer, size_t length)
{
    if (uxr_buffer_reply(uxr_session, reliable_out, replier_id, sample_id, buffer, length) != UXR_INVALID_REQUEST_ID) {
        return;
    }

    // no room in the output stream: keep the reply and send it from update()
    if (length <= sizeof(pending_replies[0].data)) {
        for (auto &pending : pending_replies) {
            if (pending.waiting) {
                continue;
            }
            pending.waiting = true;
            pending.replier_id = replier_id;
            pending.sample_id = *sample_id;
            pending.length = length;
            pending.queued_ms = AP_HAL::millis();
            memcpy(pending.data, buffer, length);
            const char *text_end = service_text_end(ServiceText::REPLY_DELAYED);
            if (text_end != nullptr) {
                GCS_SEND_TEXT(MAV_SEVERITY_DEBUG, "%s service reply delayed%s", msg_prefix, text_end);
            }
            return;
        }
    }
    reply_dropped_text();
}

void AP_DDS_Client::reply_dropped_text()
{
    const char *text_end = service_text_end(ServiceText::REPLY_DROPPED);
    if (text_end != nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s service reply dropped%s", msg_prefix, text_end);
    }
}

void AP_DDS_Client::send_pending_replies()
{
    const uint32_t now_ms = AP_HAL::millis();
    for (auto &pending : pending_replies) {
        if (!pending.waiting) {
            continue;
        }
        if (uxr_buffer_reply(&session, reliable_out, pending.replier_id, &pending.sample_id, pending.data, pending.length) != UXR_INVALID_REQUEST_ID) {
            pending.waiting = false;
        } else if (now_ms - pending.queued_ms > REPLY_RETRY_TIMEOUT_MS) {
            pending.waiting = false;
            reply_dropped_text();
        }
    }
}

/*
  Vortex F-19 (M-5): the limit of the texts of a service. Returns nullptr
  if no text can go out now. Else it returns the end of the text: the
  number of the texts that did not go out, or an empty string.
 */
const char *AP_DDS_Client::service_text_end(ServiceText service)
{
    uint16_t not_sent;
    if (!service_text_limit[uint8_t(service)].allow(AP_HAL::millis(), SERVICE_TEXT_MS, not_sent)) {
        return nullptr;
    }
    service_text_count[0] = '\0';
    if (not_sent > 0) {
        hal.util->snprintf(service_text_count, sizeof(service_text_count), " (+%u)", unsigned(not_sent));
    }
    return service_text_count;
}

#if AP_DDS_PARAMETER_SERVER_ENABLED
/*
  Vortex F-19 (R1): write one parameter for the companion. The one list of
  the permitted parameters is in GCS_MAVLink, for DDS and MAVLink. The
  value goes into the parameter as with a PARAM_SET of MAVLink. This
  function never waits while it holds the scheduler semaphore: when the
  save queue has too few free places, it changes nothing and the companion
  tries again.
 */
bool AP_DDS_Client::set_parameter(const rcl_interfaces_msg_Parameter &request, const char *&reason)
{
    char param_key[AP_MAX_NAME_SIZE + 1];
    strncpy(param_key, (const char *)request.name, AP_MAX_NAME_SIZE);
    param_key[AP_MAX_NAME_SIZE] = 0;

    // Currently only integer and double value types can be set.
    // The following parameter value types are not handled:
    // bool, string, byte_array, bool_array, integer_array, double_array and string_array
    float value = 0.0f;
    bool value_valid = false;
    switch (request.value.type) {
    case ParameterType::PARAMETER_INTEGER:
        value_valid = AP_DDS_Param_Value::to_float(double(request.value.integer_value), value);
        break;
    case ParameterType::PARAMETER_DOUBLE:
        value_valid = AP_DDS_Param_Value::to_float(request.value.double_value, value);
        break;
    default:
        break;
    }

    float new_value;
    {
        WITH_SEMAPHORE(AP::scheduler().get_semaphore());

        enum ap_var_type var_type;
        uint16_t parameter_flags = 0;
        AP_Param *vp = AP_Param::find(param_key, &var_type, &parameter_flags);
#if HAL_GCS_ENABLED
        // a value that has no valid conversion is 0 here. It is refused below
        const float present = vp != nullptr ? vp->cast_to_float(var_type) : 0.0f;
        const bool permitted = GCS_MAVLINK::companion_parameter_permitted(param_key, value, hal.util->get_soft_armed(), present);
#else
        // the list is in GCS_MAVLink. With no list nothing is permitted
        const bool permitted = false;
#endif // HAL_GCS_ENABLED
        if (!permitted) {
            reason = "Parameter is operator-only";
            return false;
        }

        if (vp == nullptr || !value_valid || !AP_DDS_Param_Value::type_supported(var_type)) {
            reason = "Parameter not found";
            return false;
        }
        if (!vp->allow_set_via_mavlink(parameter_flags)) {
            reason = "Parameter is read only";
            return false;
        }
        if (AP_Param::save_queue_space() <= SAVE_QUEUE_RESERVE) {
            reason = "Busy, try again";
            return false;
        }
        if (!is_zero(value) && !vp->can_save(true)) {
            // the storage has no room for a new name. The value 0 of a
            // permitted parameter ends its effect, so it always operates
            reason = "Parameter storage is full";
            return false;
        }

        // Set and save the value if it changed
        const float old_value = vp->cast_to_float(var_type);
        AP_DDS_Param_Value::set(*vp, var_type, value);
        new_value = vp->cast_to_float(var_type);
        reason = "Parameter accepted";
        if (is_equal(new_value, old_value)) {
            return true;
        }
        vp->save(true);
        if (parameter_flags & AP_PARAM_FLAG_ENABLE) {
            AP_Param::invalidate_count();
        }
    }

#if HAL_LOGGING_ENABLED
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger != nullptr) {
        logger->Write_Parameter(param_key, new_value);
    }
#endif
    return true;
}
#endif // AP_DDS_PARAMETER_SERVER_ENABLED

void AP_DDS_Client::on_request(uxrSession* uxr_session, uxrObjectId object_id, uint16_t request_id, SampleIdentity* sample_id, ucdrBuffer* ub, uint16_t length)
{
    (void) request_id;
    (void) length;
    // Vortex F-19 (old message fault): a request from before a loss of the
    // link must not run after it. See on_topic()
    if (!replier_gate.is_open(object_id.id)) {
        return;
    }
    switch (object_id.id) {
#if AP_DDS_ARM_SERVER_ENABLED
    case services[to_underlying(ServiceIndex::ARMING_MOTORS)].rep_id: {
        ardupilot_msgs_srv_ArmMotors_Request arm_motors_request;
        ardupilot_msgs_srv_ArmMotors_Response arm_motors_response;
        const bool deserialize_success = ardupilot_msgs_srv_ArmMotors_Request_deserialize_topic(ub, &arm_motors_request);
        if (deserialize_success == false) {
            break;
        }

        // no external control: no companion disarm
        arm_motors_response.result = false;
#if AP_EXTERNAL_CONTROL_ENABLED
        // Vortex F-19 (S-125): the arm is always refused. The disarm is
        // accepted only when the vehicle is on the ground
        arm_motors_response.result = arm_motors_request.arm ? AP_DDS_External_Control::arm() : AP_DDS_External_Control::disarm();
        if (!arm_motors_response.result) {
            // TODO #23430 handle arm failure through rosout, throttled.
        }
#endif // AP_EXTERNAL_CONTROL_ENABLED

        const uxrObjectId replier_id = {
            .id = services[to_underlying(ServiceIndex::ARMING_MOTORS)].rep_id,
            .type = UXR_REPLIER_ID
        };

        uint8_t reply_buffer[8] {};
        ucdrBuffer reply_ub;

        ucdr_init_buffer(&reply_ub, reply_buffer, sizeof(reply_buffer));
        const bool serialize_success = ardupilot_msgs_srv_ArmMotors_Response_serialize_topic(&reply_ub, &arm_motors_response);
        if (serialize_success == false) {
            break;
        }

        send_reply(uxr_session, replier_id, sample_id, reply_buffer, ucdr_buffer_length(&reply_ub));
        const char *text_end = service_text_end(ServiceText::ARM);
        if (text_end != nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Request for %s : %s%s", msg_prefix, arm_motors_request.arm ? "Arming" : "Disarming",
                          arm_motors_response.result ? "SUCCESS" : "FAIL", text_end);
        }
        break;
    }
#endif // AP_DDS_ARM_SERVER_ENABLED
#if AP_DDS_MODE_SWITCH_SERVER_ENABLED
    case services[to_underlying(ServiceIndex::MODE_SWITCH)].rep_id: {
        ardupilot_msgs_srv_ModeSwitch_Request mode_switch_request;
        ardupilot_msgs_srv_ModeSwitch_Response mode_switch_response;
        const bool deserialize_success = ardupilot_msgs_srv_ModeSwitch_Request_deserialize_topic(ub, &mode_switch_request);
        if (deserialize_success == false) {
            break;
        }
#if AP_EXTERNAL_CONTROL_ENABLED
        mode_switch_response.status = AP_DDS_External_Control::set_mode(mode_switch_request.mode);
#else
        // Vortex F-19: the mode rule is in AP_ExternalControl. With no rule
        // the companion selects no mode
        mode_switch_response.status = false;
#endif // AP_EXTERNAL_CONTROL_ENABLED
        mode_switch_response.curr_mode = AP::vehicle()->get_mode();

        const uxrObjectId replier_id = {
            .id = services[to_underlying(ServiceIndex::MODE_SWITCH)].rep_id,
            .type = UXR_REPLIER_ID
        };

        uint8_t reply_buffer[8] {};
        ucdrBuffer reply_ub;

        ucdr_init_buffer(&reply_ub, reply_buffer, sizeof(reply_buffer));
        const bool serialize_success = ardupilot_msgs_srv_ModeSwitch_Response_serialize_topic(&reply_ub, &mode_switch_response);
        if (serialize_success == false) {
            break;
        }

        send_reply(uxr_session, replier_id, sample_id, reply_buffer, ucdr_buffer_length(&reply_ub));
        const char *text_end = service_text_end(ServiceText::MODE);
        if (text_end != nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Request for Mode Switch : %s%s", msg_prefix, mode_switch_response.status ? "SUCCESS" : "FAIL", text_end);
        }
        break;
    }
#endif // AP_DDS_MODE_SWITCH_SERVER_ENABLED
#if AP_DDS_VTOL_TAKEOFF_SERVER_ENABLED
    case services[to_underlying(ServiceIndex::TAKEOFF)].rep_id: {
        ardupilot_msgs_srv_Takeoff_Request takeoff_request;
        ardupilot_msgs_srv_Takeoff_Response takeoff_response;
        const bool deserialize_success = ardupilot_msgs_srv_Takeoff_Request_deserialize_topic(ub, &takeoff_request);
        if (deserialize_success == false) {
            break;
        }
#if AP_EXTERNAL_CONTROL_ENABLED
        takeoff_response.status = AP_DDS_External_Control::start_takeoff(takeoff_request.alt);
#else
        takeoff_response.status = AP::vehicle()->start_takeoff(takeoff_request.alt);
#endif // AP_EXTERNAL_CONTROL_ENABLED

        const uxrObjectId replier_id = {
            .id = services[to_underlying(ServiceIndex::TAKEOFF)].rep_id,
            .type = UXR_REPLIER_ID
        };

        uint8_t reply_buffer[8] {};
        ucdrBuffer reply_ub;

        ucdr_init_buffer(&reply_ub, reply_buffer, sizeof(reply_buffer));
        const bool serialize_success = ardupilot_msgs_srv_Takeoff_Response_serialize_topic(&reply_ub, &takeoff_response);
        if (serialize_success == false) {
            break;
        }

        send_reply(uxr_session, replier_id, sample_id, reply_buffer, ucdr_buffer_length(&reply_ub));
        const char *text_end = service_text_end(ServiceText::TAKEOFF);
        if (text_end != nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Request for Takeoff : %s%s", msg_prefix, takeoff_response.status ? "SUCCESS" : "FAIL", text_end);
        }
        break;
    }
#endif // AP_DDS_VTOL_TAKEOFF_SERVER_ENABLED
#if AP_DDS_ARM_CHECK_SERVER_ENABLED
    case services[to_underlying(ServiceIndex::PREARM_CHECK)].rep_id: {
        std_srvs_srv_Trigger_Request prearm_check_request;
        std_srvs_srv_Trigger_Response prearm_check_response;
        const bool deserialize_success = std_srvs_srv_Trigger_Request_deserialize_topic(ub, &prearm_check_request);
        if (deserialize_success == false) {
            break;
        }
        {
            // Vortex: the main thread runs the same checks and uses their results
            WITH_SEMAPHORE(AP::scheduler().get_semaphore());
            prearm_check_response.success = AP::arming().pre_arm_checks(false);
        }
        STRCPY(prearm_check_response.message, prearm_check_response.success ? "Vehicle is Armable" : "Vehicle is Not Armable");

        const uxrObjectId replier_id = {
            .id = services[to_underlying(ServiceIndex::PREARM_CHECK)].rep_id,
            .type = UXR_REPLIER_ID
        };

        uint8_t reply_buffer[sizeof(prearm_check_response.message) + 1] {};
        ucdrBuffer reply_ub;

        ucdr_init_buffer(&reply_ub, reply_buffer, sizeof(reply_buffer));
        const bool serialize_success = std_srvs_srv_Trigger_Response_serialize_topic(&reply_ub, &prearm_check_response);
        if (serialize_success == false) {
            break;
        }

        send_reply(uxr_session, replier_id, sample_id, reply_buffer, ucdr_buffer_length(&reply_ub));
        break;
    }
#endif //AP_DDS_ARM_CHECK_SERVER_ENABLED
#if AP_DDS_COMPANION_CONTROL_ENABLED
    case services[to_underlying(ServiceIndex::CONTROL_AUTHORITY)].rep_id: {
        ardupilot_msgs_srv_ControlAuthority_Request authority_request;
        ardupilot_msgs_srv_ControlAuthority_Response authority_response;
        const bool deserialize_success = ardupilot_msgs_srv_ControlAuthority_Request_deserialize_topic(ub, &authority_request);
        if (deserialize_success == false) {
            break;
        }
        AP_DDS_External_Control::handle_control_authority(authority_request, authority_response);

        const uxrObjectId replier_id = {
            .id = services[to_underlying(ServiceIndex::CONTROL_AUTHORITY)].rep_id,
            .type = UXR_REPLIER_ID
        };

        // the response has two bytes
        uint8_t reply_buffer[8] {};
        ucdrBuffer reply_ub;

        ucdr_init_buffer(&reply_ub, reply_buffer, sizeof(reply_buffer));
        const bool serialize_success = ardupilot_msgs_srv_ControlAuthority_Response_serialize_topic(&reply_ub, &authority_response);
        if (serialize_success == false) {
            break;
        }

        send_reply(uxr_session, replier_id, sample_id, reply_buffer, ucdr_buffer_length(&reply_ub));
        const char *text_end = service_text_end(ServiceText::CONTROL);
        if (text_end != nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Control request : %s%s", msg_prefix, authority_response.result == 0 ? "SENT" : "TOO SOON", text_end);
        }
        break;
    }
    case services[to_underlying(ServiceIndex::VEHICLE_COMMAND)].rep_id: {
        ardupilot_msgs_srv_VehicleCommand_Request command_request;
        ardupilot_msgs_srv_VehicleCommand_Response command_response;
        const bool deserialize_success = ardupilot_msgs_srv_VehicleCommand_Request_deserialize_topic(ub, &command_request);
        if (deserialize_success == false) {
            break;
        }
        AP_DDS_External_Control::handle_vehicle_command(command_request, command_response, uint32_t(servo_mask.get()));

        const uxrObjectId replier_id = {
            .id = services[to_underlying(ServiceIndex::VEHICLE_COMMAND)].rep_id,
            .type = UXR_REPLIER_ID
        };

        uint8_t reply_buffer[8] {};
        ucdrBuffer reply_ub;

        ucdr_init_buffer(&reply_ub, reply_buffer, sizeof(reply_buffer));
        const bool serialize_success = ardupilot_msgs_srv_VehicleCommand_Response_serialize_topic(&reply_ub, &command_response);
        if (serialize_success == false) {
            break;
        }

        send_reply(uxr_session, replier_id, sample_id, reply_buffer, ucdr_buffer_length(&reply_ub));
        const char *text_end = service_text_end(ServiceText::COMMAND);
        if (text_end != nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Command %u : %s (%u)%s", msg_prefix, unsigned(command_request.command), command_response.accepted ? "ACCEPTED" : "REFUSED", unsigned(command_response.result), text_end);
        }
        break;
    }
#endif // AP_DDS_COMPANION_CONTROL_ENABLED
#if AP_DDS_PARAMETER_SERVER_ENABLED
    case services[to_underlying(ServiceIndex::SET_PARAMETERS)].rep_id: {
        const bool deserialize_success = rcl_interfaces_srv_SetParameters_Request_deserialize_topic(ub, &set_parameter_request);
        if (deserialize_success == false) {
            const char *text_end = service_text_end(ServiceText::SET_PARAMETERS);
            if (text_end != nullptr) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Set Parameters Request : Failed to deserialize request.%s", msg_prefix, text_end);
            }
            break;
        }

        if (set_parameter_request.parameters_size > 8U) {
            break;
        }

        // Set parameters and responses for each one requested
        set_parameter_response.results_size = set_parameter_request.parameters_size;
        for (size_t i = 0; i < set_parameter_request.parameters_size; i++) {
            const char *reason;
            set_parameter_response.results[i].successful = set_parameter(set_parameter_request.parameters[i], reason);
            strncpy(set_parameter_response.results[i].reason, reason, sizeof(set_parameter_response.results[i].reason));
        }

        const uxrObjectId replier_id = {
            .id = services[to_underlying(ServiceIndex::SET_PARAMETERS)].rep_id,
            .type = UXR_REPLIER_ID
        };

        const uint32_t reply_size = rcl_interfaces_srv_SetParameters_Response_size_of_topic(&set_parameter_response, 0U);
        uint8_t reply_buffer[reply_size];
        memset(reply_buffer, 0, reply_size * sizeof(uint8_t));
        ucdrBuffer reply_ub;

        ucdr_init_buffer(&reply_ub, reply_buffer, reply_size);
        const bool serialize_success = rcl_interfaces_srv_SetParameters_Response_serialize_topic(&reply_ub, &set_parameter_response);
        if (serialize_success == false) {
            break;
        }

        send_reply(uxr_session, replier_id, sample_id, reply_buffer, ucdr_buffer_length(&reply_ub));
        bool successful_params = true;
        for (size_t i = 0; i < set_parameter_response.results_size; i++) {
            // Check that all the parameters were set successfully
            successful_params &= set_parameter_response.results[i].successful;
        }
        const char *text_end = service_text_end(ServiceText::SET_PARAMETERS);
        if (text_end != nullptr) {
            GCS_SEND_TEXT(successful_params ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, "%s Set Parameters Request : %s%s", msg_prefix, successful_params ? "SUCCESSFUL" : "ONE OR MORE PARAMS FAILED", text_end);
        }
        break;
    }
    case services[to_underlying(ServiceIndex::GET_PARAMETERS)].rep_id: {
        const bool deserialize_success = rcl_interfaces_srv_GetParameters_Request_deserialize_topic(ub, &get_parameters_request);
        if (deserialize_success == false) {
            const char *text_end = service_text_end(ServiceText::GET_PARAMETERS);
            if (text_end != nullptr) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Get Parameters Request : Failed to deserialize request.%s", msg_prefix, text_end);
            }
            break;
        }

        if (get_parameters_request.names_size > 8U) {
            break;
        }

        bool successful_read = true;
        get_parameters_response.values_size = get_parameters_request.names_size;
        for (size_t i = 0; i < get_parameters_request.names_size; i++) {
            enum ap_var_type var_type;

            AP_Param *vp;
            char param_key[AP_MAX_NAME_SIZE + 1];
            strncpy(param_key, (char *)get_parameters_request.names[i], AP_MAX_NAME_SIZE);
            param_key[AP_MAX_NAME_SIZE] = 0;

            // Vortex F-19 (EC-20): the main thread and a script can change
            // the parameter tables. The semaphore is held for one name
            WITH_SEMAPHORE(AP::scheduler().get_semaphore());

            vp = AP_Param::find(param_key, &var_type);
            if (vp == nullptr) {
                get_parameters_response.values[i].type = ParameterType::PARAMETER_NOT_SET;
                successful_read &= false;
                continue;
            }

            switch (var_type) {
            case AP_PARAM_INT8: {
                get_parameters_response.values[i].type = ParameterType::PARAMETER_INTEGER;
                get_parameters_response.values[i].integer_value = ((AP_Int8 *)vp)->get();
                successful_read &= true;
                break;
            }
            case AP_PARAM_INT16: {
                get_parameters_response.values[i].type = ParameterType::PARAMETER_INTEGER;
                get_parameters_response.values[i].integer_value = ((AP_Int16 *)vp)->get();
                successful_read &= true;
                break;
            }
            case AP_PARAM_INT32: {
                get_parameters_response.values[i].type = ParameterType::PARAMETER_INTEGER;
                get_parameters_response.values[i].integer_value = ((AP_Int32 *)vp)->get();
                successful_read &= true;
                break;
            }
            case AP_PARAM_FLOAT: {
                get_parameters_response.values[i].type = ParameterType::PARAMETER_DOUBLE;
                get_parameters_response.values[i].double_value = vp->cast_to_float(var_type);
                successful_read &= true;
                break;
            }
            default: {
                get_parameters_response.values[i].type = ParameterType::PARAMETER_NOT_SET;
                successful_read &= false;
                break;
            }
            }
        }

        const uxrObjectId replier_id = {
            .id = services[to_underlying(ServiceIndex::GET_PARAMETERS)].rep_id,
            .type = UXR_REPLIER_ID
        };

        const uint32_t reply_size = rcl_interfaces_srv_GetParameters_Response_size_of_topic(&get_parameters_response, 0U);
        uint8_t reply_buffer[reply_size];
        memset(reply_buffer, 0, reply_size * sizeof(uint8_t));
        ucdrBuffer reply_ub;

        ucdr_init_buffer(&reply_ub, reply_buffer, reply_size);
        const bool serialize_success = rcl_interfaces_srv_GetParameters_Response_serialize_topic(&reply_ub, &get_parameters_response);
        if (serialize_success == false) {
            break;
        }

        send_reply(uxr_session, replier_id, sample_id, reply_buffer, ucdr_buffer_length(&reply_ub));

        const char *text_end = service_text_end(ServiceText::GET_PARAMETERS);
        if (text_end != nullptr) {
            GCS_SEND_TEXT(successful_read ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, "%s Get Parameters Request : %s%s", msg_prefix, successful_read ? "SUCCESSFUL" : "ONE OR MORE PARAM NOT FOUND", text_end);
        }
        break;
    }
#endif // AP_DDS_PARAMETER_SERVER_ENABLED
    }
}

/*
  main loop for DDS thread
 */
void AP_DDS_Client::main_loop(void)
{
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s initializing...", msg_prefix);
#if AP_DDS_COMPANION_CONTROL_ENABLED
    update_control_config();
#endif // AP_DDS_COMPANION_CONTROL_ENABLED
    if (!init_transport()) {
        return;
    }

    //! @todo check for request to stop task
    while (true) {
        link_count.loop();
        if (comm == nullptr) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s transport invalid, exiting", msg_prefix);
            return;
        }
        // If using UDP, check if the network is active before proceeding
        // not applicable for SITL, which doesn't use AP_Networking
#if AP_DDS_UDP_ENABLED && !AP_NETWORKING_BACKEND_SITL
        if (!is_using_serial) {
            const auto &network = AP::network();
            if (network.get_ip_active() == 0) {
                hal.scheduler->delay(1000);
                continue;
            }

        }
#endif

        // check ping
        if (ping_max_retry == 0) {
            if (!uxr_ping_agent(comm, ping_timeout_ms)) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s No ping response, retrying", msg_prefix);
                continue;
            }
        } else {
            if (!uxr_ping_agent_attempts(comm, ping_timeout_ms, ping_max_retry)) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s No ping response, exiting", msg_prefix);
                continue;
            }
        }

        // create session
        if (!init_session() || !create()) {
            // A timeout while creating the entities must not end DDS for
            // the rest of the flight.  Drop the half open session and
            // start the connection sequence again.
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Creation Requests failed, retrying", msg_prefix);
            uxr_delete_session(&session);
            hal.scheduler->delay(1000);
            continue;
        }
        connected = true;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Initialization passed", msg_prefix);

#if AP_DDS_STATIC_TF_PUB_ENABLED
        populate_static_transforms(tx_static_transforms_topic);
        write_static_transforms();
#endif // AP_DDS_STATIC_TF_PUB_ENABLED

        uint64_t last_ping_ms{0};
        uint8_t num_pings_missed{0};
        bool had_ping_reply{false};
        while (connected) {
            link_count.loop();
            hal.scheduler->delay(1);

            // publish topics
            update();

            // check ping response
            if (session.on_pong_flag == PONG_IN_SESSION_STATUS) {
                had_ping_reply = true;
            }

            const auto cur_time_ms = AP_HAL::millis64();
            if (cur_time_ms - last_ping_ms > DELAY_PING_MS) {
                last_ping_ms = cur_time_ms;

                if (had_ping_reply) {
                    num_pings_missed = 0;

                } else {
                    ++num_pings_missed;
                }

                const int ping_agent_timeout_ms{0};
                const uint8_t ping_agent_attempts{1};
                uxr_ping_agent_session(&session, ping_agent_timeout_ms, ping_agent_attempts);

                had_ping_reply = false;
            }

            // Vortex F-19 (stopped stream fault): an agent that answers the
            // pings but not the stream is lost also. No data can go to it
            const bool no_ping = num_pings_missed > 2;
            if (no_ping || stream_watch.lost()) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR,
                              "%s %s, disconnecting", msg_prefix, no_ping ? "No ping response" : "No acknowledge");
                connected = false;
#if AP_DDS_COMPANION_CONTROL_ENABLED
                // Vortex F-19 (S-122): the link to the companion stopped.
                // This call only sets a flag. The main thread acts on it
                auto *external_control = AP::externalcontrol();
                if (external_control != nullptr) {
                    external_control->note_link_lost();
                }
#endif // AP_DDS_COMPANION_CONTROL_ENABLED
            }
        }

        // delete session if connected
        if (connected) {
            uxr_delete_session(&session);
        }
    }
}

bool AP_DDS_Client::init_transport()
{
    // serial init will fail if the SERIALn_PROTOCOL is not setup
    bool initTransportStatus = ddsSerialInit();
    is_using_serial = initTransportStatus;

    if (is_using_serial) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Using Serial", msg_prefix);
    }

#if AP_DDS_UDP_ENABLED
    // fallback to UDP if available
    if (!initTransportStatus) {
        initTransportStatus = ddsUdpInit();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Using UDP", msg_prefix);
    }
#endif

    if (!initTransportStatus) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Transport initialization failed", msg_prefix);
        return false;
    }

    return true;
}

bool AP_DDS_Client::init_session()
{
    // init session
    uxr_init_session(&session, comm, key);

    // replies kept from an earlier session have nobody left to go to
    for (auto &pending : pending_replies) {
        pending.waiting = false;
    }

    // Vortex F-19 (old message fault): this session has no reader and no
    // replier until create() makes them
    reader_gate.close_all();
    replier_gate.close_all();
    stream_watch.reset();

    // Register topic callbacks
    uxr_set_topic_callback(&session, AP_DDS_Client::on_topic_trampoline, this);

    // ROS-2 Service : Register service request callbacks
    uxr_set_request_callback(&session, AP_DDS_Client::on_request_trampoline, this);

    while (!uxr_create_session(&session)) {
        link_count.loop();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Initialization waiting...", msg_prefix);
        hal.scheduler->delay(1000);
    }

    // setup reliable stream buffers.  init_session() runs again on every
    // reconnection so the buffers are allocated once and then reused.
    if (input_reliable_stream == nullptr) {
        input_reliable_stream = NEW_NOTHROW uint8_t[DDS_BUFFER_SIZE];
    }
    if (output_reliable_stream == nullptr) {
        output_reliable_stream = NEW_NOTHROW uint8_t[DDS_BUFFER_SIZE];
    }
    if (input_reliable_stream == nullptr || output_reliable_stream == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Allocation failed", msg_prefix);
        return false;
    }

    reliable_in = uxr_create_input_reliable_stream(&session, input_reliable_stream, DDS_BUFFER_SIZE, DDS_STREAM_HISTORY);
    reliable_out = uxr_create_output_reliable_stream(&session, output_reliable_stream, DDS_BUFFER_SIZE, DDS_STREAM_HISTORY);

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Init complete", msg_prefix);

    return true;
}

bool AP_DDS_Client::create()
{
    static_assert(ARRAY_SIZE(topics) <= AP_DDS_Entity_Gate::MAX_ENTITIES, "too many topics for the entity gate");
    static_assert(ARRAY_SIZE(services) <= AP_DDS_Entity_Gate::MAX_ENTITIES, "too many services for the entity gate");

    WITH_SEMAPHORE(csem);

    // Participant
    const uxrObjectId participant_id = {
        .id = 0x01,
        .type = UXR_PARTICIPANT_ID
    };
    const char* participant_name = AP_DDS_PARTICIPANT_NAME;
    const auto participant_req_id = uxr_buffer_create_participant_bin(&session, reliable_out, participant_id,
                                    static_cast<uint16_t>(domain_id), participant_name, UXR_REPLACE);

    //Participant requests
    constexpr uint8_t nRequestsParticipant = 1;
    const uint16_t requestsParticipant[nRequestsParticipant] = {participant_req_id};

    constexpr uint16_t maxTimeMsPerRequestMs = 500;
    constexpr uint16_t requestTimeoutParticipantMs = (uint16_t) nRequestsParticipant * maxTimeMsPerRequestMs;
    uint8_t statusParticipant[nRequestsParticipant];
    if (!uxr_run_session_until_all_status(&session, requestTimeoutParticipantMs, requestsParticipant, statusParticipant, nRequestsParticipant)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Participant session request failure", msg_prefix);
        // TODO add a failure log message sharing the status results
        return false;
    }

    for (uint16_t i = 0 ; i < ARRAY_SIZE(topics); i++) {
        // Topic
        const uxrObjectId topic_id = {
            .id = topics[i].topic_id,
            .type = UXR_TOPIC_ID
        };
        const auto topic_req_id = uxr_buffer_create_topic_bin(&session, reliable_out, topic_id,
                                  participant_id, topics[i].topic_name, topics[i].type_name, UXR_REPLACE);

        // Status requests
        constexpr uint8_t nRequests = 3;
        uint16_t requests[nRequests];
        constexpr uint16_t requestTimeoutMs = nRequests * maxTimeMsPerRequestMs;
        uint8_t status[nRequests];

        if (topics[i].topic_rw == Topic_rw::DataWriter) {
            // Publisher
            const uxrObjectId pub_id = {
                .id = topics[i].pub_id,
                .type = UXR_PUBLISHER_ID
            };
            const auto pub_req_id = uxr_buffer_create_publisher_bin(&session, reliable_out, pub_id,
                                    participant_id, UXR_REPLACE);

            // Data Writer
            const auto dwriter_req_id = uxr_buffer_create_datawriter_bin(&session, reliable_out, topics[i].dw_id,
                                        pub_id, topic_id, topics[i].qos, UXR_REPLACE);

            // save the request statuses
            requests[0] = topic_req_id;
            requests[1] = pub_req_id;
            requests[2] = dwriter_req_id;

            bool success = false;
            for (uint8_t retry = 0; retry < 3; retry++) {
                success = uxr_run_session_until_all_status(&session, requestTimeoutMs * (retry + 1), requests, status, nRequests);
                if (success) {
                    break;
                }
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s Topic/Pub/Writer session request retry for index '%u'", msg_prefix, i);
            }
            if (!success) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Topic/Pub/Writer session request failure for index '%u'", msg_prefix, i);
                for (uint8_t s = 0 ; s < nRequests; s++) {
                    GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Status '%d' result '%u'", msg_prefix, s, status[s]);
                }
                // TODO add a failure log message sharing the status results
                return false;
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Topic/Pub/Writer session pass for index '%u'", msg_prefix, i);
            }
        } else if (topics[i].topic_rw == Topic_rw::DataReader) {
            // Subscriber
            const uxrObjectId sub_id = {
                .id = topics[i].sub_id,
                .type = UXR_SUBSCRIBER_ID
            };
            const auto sub_req_id = uxr_buffer_create_subscriber_bin(&session, reliable_out, sub_id,
                                    participant_id, UXR_REPLACE);

            // Data Reader
            const auto dreader_req_id = uxr_buffer_create_datareader_bin(&session, reliable_out, topics[i].dr_id,
                                        sub_id, topic_id, topics[i].qos, UXR_REPLACE);

            // save the request statuses
            requests[0] = topic_req_id;
            requests[1] = sub_req_id;
            requests[2] = dreader_req_id;

            bool success = false;
            for (uint8_t retry = 0; retry < 3; retry++) {
                success = uxr_run_session_until_all_status(&session, requestTimeoutMs * (retry + 1), requests, status, nRequests);
                if (success) {
                    break;
                }
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s Topic/Sub/Reader session request retry for index '%u'", msg_prefix, i);
            }
            if (!success) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Topic/Sub/Reader session request failure for index '%u'", msg_prefix, i);
                for (uint8_t s = 0 ; s < nRequests; s++) {
                    GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Status '%d' result '%u'", msg_prefix, s, status[s]);
                }
                // TODO add a failure log message sharing the status results
                return false;
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Topic/Sub/Reader session pass for index '%u'", msg_prefix, i);
                reader_gate.open(topics[i].dr_id.id);
                uxr_buffer_request_data(&session, reliable_out, topics[i].dr_id, reliable_in, &delivery_control);
            }
        }
    }

    // ROS-2 Service : else case for service requests

    for (uint16_t i = 0; i < ARRAY_SIZE(services); i++) {

        constexpr uint16_t requestTimeoutMs = maxTimeMsPerRequestMs;

        if (services[i].service_rr == Service_rr::Replier) {
            const uxrObjectId rep_id = {
                .id = services[i].rep_id,
                .type = UXR_REPLIER_ID
            };
            const auto replier_req_id = uxr_buffer_create_replier_bin(&session, reliable_out, rep_id,
                                        participant_id, services[i].service_name, services[i].request_type, services[i].reply_type,
                                        services[i].request_topic_name, services[i].reply_topic_name, services[i].qos, UXR_REPLACE);

            uint16_t request = replier_req_id;
            uint8_t status;

            bool success = false;
            for (uint8_t retry = 0; retry < 3; retry++) {
                success = uxr_run_session_until_all_status(&session, requestTimeoutMs * (retry + 1), &request, &status, 1);
                if (success) {
                    break;
                }
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s Service/Replier session request retry for index '%u'", msg_prefix, i);
            }
            if (!success) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Service/Replier session request failure for index '%u'", msg_prefix, i);
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "%s Status result '%u'", msg_prefix, status);
                // TODO add a failure log message sharing the status results
                return false;
            } else {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s Service/Replier session pass for index '%u'", msg_prefix, i);
                replier_gate.open(rep_id.id);
                uxr_buffer_request_data(&session, reliable_out, rep_id, reliable_in, &delivery_control);
            }

        } else if (services[i].service_rr == Service_rr::Requester) {
            // TODO : Add Similar Code for Requester Profile
        }
    }

    return true;
}

// Vortex: reserve the place of a topic message in the output stream. A stream
// with no place gives an error in ub: the serialization then fails, and this
// sample is lost. The log record DDSL has the number of these samples
void AP_DDS_Client::prepare_topic(const uxrObjectId &dw_id, ucdrBuffer &ub, uint32_t topic_size)
{
    link_count.prepared(uxr_prepare_output_stream(&session, reliable_out, dw_id, &ub, topic_size) != UXR_INVALID_REQUEST_ID);
}

void AP_DDS_Client::write_time_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = builtin_interfaces_msg_Time_size_of_topic(&time_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::TIME_PUB)].dw_id, ub, topic_size);
        const bool success = builtin_interfaces_msg_Time_serialize_topic(&ub, &time_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: XRCE_Client failed to serialize");
        }
    }
}

#if AP_DDS_NAVSATFIX_PUB_ENABLED
void AP_DDS_Client::write_nav_sat_fix_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = sensor_msgs_msg_NavSatFix_size_of_topic(&nav_sat_fix_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::NAV_SAT_FIX_PUB)].dw_id, ub, topic_size);
        const bool success = sensor_msgs_msg_NavSatFix_serialize_topic(&ub, &nav_sat_fix_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_NAVSATFIX_PUB_ENABLED

#if AP_DDS_STATIC_TF_PUB_ENABLED
void AP_DDS_Client::write_static_transforms()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = tf2_msgs_msg_TFMessage_size_of_topic(&tx_static_transforms_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::STATIC_TRANSFORMS_PUB)].dw_id, ub, topic_size);
        const bool success = tf2_msgs_msg_TFMessage_serialize_topic(&ub, &tx_static_transforms_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_STATIC_TF_PUB_ENABLED

#if AP_DDS_BATTERY_STATE_PUB_ENABLED
void AP_DDS_Client::write_battery_state_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = sensor_msgs_msg_BatteryState_size_of_topic(&battery_state_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::BATTERY_STATE_PUB)].dw_id, ub, topic_size);
        const bool success = sensor_msgs_msg_BatteryState_serialize_topic(&ub, &battery_state_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_BATTERY_STATE_PUB_ENABLED

#if AP_DDS_LOCAL_POSE_PUB_ENABLED
void AP_DDS_Client::write_local_pose_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = geometry_msgs_msg_PoseStamped_size_of_topic(&local_pose_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::LOCAL_POSE_PUB)].dw_id, ub, topic_size);
        const bool success = geometry_msgs_msg_PoseStamped_serialize_topic(&ub, &local_pose_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_LOCAL_POSE_PUB_ENABLED

#if AP_DDS_LOCAL_VEL_PUB_ENABLED
void AP_DDS_Client::write_tx_local_velocity_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = geometry_msgs_msg_TwistStamped_size_of_topic(&tx_local_velocity_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::LOCAL_VELOCITY_PUB)].dw_id, ub, topic_size);
        const bool success = geometry_msgs_msg_TwistStamped_serialize_topic(&ub, &tx_local_velocity_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_LOCAL_VEL_PUB_ENABLED
#if AP_DDS_AIRSPEED_PUB_ENABLED
void AP_DDS_Client::write_tx_local_airspeed_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = ardupilot_msgs_msg_Airspeed_size_of_topic(&tx_local_airspeed_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::LOCAL_AIRSPEED_PUB)].dw_id, ub, topic_size);
        const bool success = ardupilot_msgs_msg_Airspeed_serialize_topic(&ub, &tx_local_airspeed_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_AIRSPEED_PUB_ENABLED
#if AP_DDS_RC_PUB_ENABLED
void AP_DDS_Client::write_tx_local_rc_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = ardupilot_msgs_msg_Rc_size_of_topic(&tx_local_rc_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::LOCAL_RC_PUB)].dw_id, ub, topic_size);
        const bool success = ardupilot_msgs_msg_Rc_serialize_topic(&ub, &tx_local_rc_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize\n");
        }
    }
}
#endif // AP_DDS_RC_PUB_ENABLED
#if AP_DDS_IMU_PUB_ENABLED
void AP_DDS_Client::write_imu_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = sensor_msgs_msg_Imu_size_of_topic(&imu_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::IMU_PUB)].dw_id, ub, topic_size);
        const bool success = sensor_msgs_msg_Imu_serialize_topic(&ub, &imu_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_IMU_PUB_ENABLED

#if AP_DDS_GEOPOSE_PUB_ENABLED
void AP_DDS_Client::write_geo_pose_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = geographic_msgs_msg_GeoPoseStamped_size_of_topic(&geo_pose_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::GEOPOSE_PUB)].dw_id, ub, topic_size);
        const bool success = geographic_msgs_msg_GeoPoseStamped_serialize_topic(&ub, &geo_pose_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_GEOPOSE_PUB_ENABLED

#if AP_DDS_CLOCK_PUB_ENABLED
void AP_DDS_Client::write_clock_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = rosgraph_msgs_msg_Clock_size_of_topic(&clock_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::CLOCK_PUB)].dw_id, ub, topic_size);
        const bool success = rosgraph_msgs_msg_Clock_serialize_topic(&ub, &clock_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_CLOCK_PUB_ENABLED

#if AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
void AP_DDS_Client::write_gps_global_origin_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = geographic_msgs_msg_GeoPointStamped_size_of_topic(&gps_global_origin_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::GPS_GLOBAL_ORIGIN_PUB)].dw_id, ub, topic_size);
        const bool success = geographic_msgs_msg_GeoPointStamped_serialize_topic(&ub, &gps_global_origin_topic);
        if (!success) {
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED

#if AP_DDS_GOAL_PUB_ENABLED
void AP_DDS_Client::write_goal_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = geographic_msgs_msg_GeoPointStamped_size_of_topic(&goal_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::GOAL_PUB)].dw_id, ub, topic_size);
        const bool success = geographic_msgs_msg_GeoPointStamped_serialize_topic(&ub, &goal_topic);
        if (!success) {
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_GOAL_PUB_ENABLED

#if AP_DDS_STATUS_PUB_ENABLED
void AP_DDS_Client::write_status_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = ardupilot_msgs_msg_Status_size_of_topic(&status_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::STATUS_PUB)].dw_id, ub, topic_size);
        const bool success = ardupilot_msgs_msg_Status_serialize_topic(&ub, &status_topic);
        if (!success) {
            // TODO sometimes serialization fails on bootup. Determine why.
            // AP_HAL::panic("FATAL: DDS_Client failed to serialize");
        }
    }
}
#endif // AP_DDS_STATUS_PUB_ENABLED

#if AP_DDS_COMPANION_CONTROL_ENABLED
bool AP_DDS_Client::update_topic(ardupilot_msgs_msg_ControlStatus& msg)
{
    const auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return false;
    }

    AP_ExternalControl::Status status;
    external_control->get_status(status);

    update_topic(msg.header.stamp);
    msg.in_control = status.in_control;
    msg.mode = status.mode;
    msg.segment = status.segment;
    msg.reason = uint8_t(status.reason);
    msg.setpoint_type = uint8_t(status.setpoint_type);
    msg.last_result = uint8_t(status.last_result);
    msg.rc_cutoff = status.rc_cutoff;
    msg.heartbeat_seen = status.heartbeat_seen;
    msg.setpoint_age_ms = status.setpoint_age_ms;
    msg.heartbeat_age_ms = status.heartbeat_age_ms;
    msg.accepted_count = status.accepted_count;
    msg.rejected_count = status.rejected_count;
    msg.change_count = status.change_count;
    // Vortex: the limits that operate, also while a parameter is wrong
    msg.setpoint_timeout_ms = AP_ExternalControl_TimeLimit::setpoint_ms(setpoint_timeout_ms.get());
    msg.heartbeat_timeout_ms = AP_ExternalControl_TimeLimit::heartbeat_ms(heartbeat_timeout_ms.get());
    msg.loss_action = uint8_t(loss_action.get());
    msg.target_owner = uint8_t(status.target_owner);
    msg.segment_limit_ms = status.segment_limit_ms;
    msg.boot_id = boot_id;

    // publish straight away at each change of the control state
    const auto cur_time_ms = AP_HAL::millis64();
    const bool changed = !control_status_published || status.change_count != last_control_status_change_count;
    if (!changed && cur_time_ms - last_control_status_time_ms < DELAY_CONTROL_STATUS_TOPIC_MS) {
        return false;
    }
    last_control_status_time_ms = cur_time_ms;
    last_control_status_change_count = status.change_count;
    control_status_published = true;
    return true;
}

void AP_DDS_Client::write_control_status_topic()
{
    WITH_SEMAPHORE(csem);
    if (connected) {
        ucdrBuffer ub {};
        const uint32_t topic_size = ardupilot_msgs_msg_ControlStatus_size_of_topic(&control_status_topic, 0);
        prepare_topic(topics[to_underlying(TopicIndex::CONTROL_STATUS_PUB)].dw_id, ub, topic_size);
        const bool success = ardupilot_msgs_msg_ControlStatus_serialize_topic(&ub, &control_status_topic);
        if (!success) {
            // the output stream is full, the status is sent again on the next cycle
            control_status_published = false;
        }
    }
}

/*
  Vortex S-150: read the saved lease from storage. The DDS client does not
  exist yet at that time, so the parameter has no object: the key and the
  two index numbers find it, as for an old parameter in a conversion.
 */
int16_t AP_DDS_Update_Lock::saved_lease_s()
{
    uint16_t vehicle_key;
    if (!AP_Param::find_top_level_key_by_pointer(AP::vehicle(), vehicle_key)) {
        return 0;
    }
    const AP_Param::ConversionInfo info {
        vehicle_key, AP_GROUP_ELEM_IDX(DDS_GROUP_INDEX, PARAM_INDEX), AP_PARAM_INT16, nullptr
    };
    AP_Int16 lease_s;
    if (!AP_Param::find_old_parameter(&info, &lease_s)) {
        // not saved: the default is 0
        return 0;
    }
    return lease_s.get();
}

/*
  pass the watchdog parameters to external control so that parameter
  changes take effect without a reboot
 */
void AP_DDS_Client::update_control_config()
{
    auto *external_control = AP::externalcontrol();
    if (external_control == nullptr) {
        return;
    }

    AP_ExternalControl::LossAction action;
    switch (loss_action.get()) {
    case 1:
        action = AP_ExternalControl::LossAction::RTL;
        break;
    case 2:
        action = AP_ExternalControl::LossAction::LAND;
        break;
    default:
        action = AP_ExternalControl::LossAction::HOLD;
        break;
    }

    const AP_ExternalControl::Config config {
        .setpoint_timeout_ms = setpoint_timeout_ms.get(),
        .heartbeat_timeout_ms = heartbeat_timeout_ms.get(),
        .loss_action = action,
        .loss_wait_s = loss_wait_s.get(),
        // a number above 16 stays wrong, so that the pre-arm check finds it. A
        // negative one is 0: no channel
        .rc_cutoff_channel = uint8_t(MAX(rc_cutoff_channel.get(), 0)),
        // Vortex F-19 (S-90): companion control is on when the DDS thread
        // runs, and when DDS_ENABLE is set for the next boot
        .companion_enabled = thread_started || enabled.get() != 0,
        // Vortex F-19 (lock-out fault, S-101): the lock-out applies only
        // while the DDS thread runs
        .companion_running = thread_started,
        .no_rc_by_design = (uint32_t(options.get()) & uint32_t(Option::NO_RC_BY_DESIGN)) != 0,
        .alt_min_m = alt_min_m.get(),
    };
    external_control->set_config(config);
}
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

void AP_DDS_Client::update()
{
    WITH_SEMAPHORE(csem);
    const auto cur_time_ms = AP_HAL::millis64();

    // replies that were waiting for room go out before this cycle's telemetry can fill the stream again
    send_pending_replies();

#if AP_DDS_COMPANION_CONTROL_ENABLED
    if (cur_time_ms - last_control_status_check_time_ms >= DELAY_CONTROL_STATUS_CHECK_MS) {
        last_control_status_check_time_ms = cur_time_ms;
        if (update_topic(control_status_topic)) {
            write_control_status_topic();
        }
    }
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

#if AP_DDS_TIME_PUB_ENABLED
    if (cur_time_ms - last_time_time_ms > topic_period_ms(time_period_ms, FASTEST_TIME_TOPIC_MS)) {
        update_topic(time_topic);
        last_time_time_ms = cur_time_ms;
        write_time_topic();
    }
#endif // AP_DDS_TIME_PUB_ENABLED
#if AP_DDS_NAVSATFIX_PUB_ENABLED
    for (uint8_t gps_instance = 0; gps_instance < GPS_MAX_INSTANCES; gps_instance++) {
        if (update_topic(nav_sat_fix_topic, gps_instance)) {
            write_nav_sat_fix_topic();
        }
    }
#endif // AP_DDS_NAVSATFIX_PUB_ENABLED
#if AP_DDS_BATTERY_STATE_PUB_ENABLED
    if (cur_time_ms - last_battery_state_time_ms > DELAY_BATTERY_STATE_TOPIC_MS) {
        for (uint8_t battery_instance = 0; battery_instance < AP_BATT_MONITOR_MAX_INSTANCES; battery_instance++) {
            update_topic(battery_state_topic, battery_instance);
            if (battery_state_topic.present) {
                write_battery_state_topic();
            }
        }
        last_battery_state_time_ms = cur_time_ms;
    }
#endif // AP_DDS_BATTERY_STATE_PUB_ENABLED
#if AP_DDS_LOCAL_POSE_PUB_ENABLED
    if (cur_time_ms - last_local_pose_time_ms > DELAY_LOCAL_POSE_TOPIC_MS) {
        last_local_pose_time_ms = cur_time_ms;
        if (update_topic(local_pose_topic)) {
            write_local_pose_topic();
        }
    }
#endif // AP_DDS_LOCAL_POSE_PUB_ENABLED
#if AP_DDS_LOCAL_VEL_PUB_ENABLED
    if (cur_time_ms - last_local_velocity_time_ms > DELAY_LOCAL_VELOCITY_TOPIC_MS) {
        last_local_velocity_time_ms = cur_time_ms;
        if (update_topic(tx_local_velocity_topic)) {
            write_tx_local_velocity_topic();
        }
    }
#endif // AP_DDS_LOCAL_VEL_PUB_ENABLED
#if AP_DDS_AIRSPEED_PUB_ENABLED
    if (cur_time_ms - last_airspeed_time_ms > DELAY_AIRSPEED_TOPIC_MS) {
        last_airspeed_time_ms = cur_time_ms;
        if (update_topic(tx_local_airspeed_topic)) {
            write_tx_local_airspeed_topic();
        }
    }
#endif // AP_DDS_AIRSPEED_PUB_ENABLED
#if AP_DDS_RC_PUB_ENABLED
    if (cur_time_ms - last_rc_time_ms > DELAY_RC_TOPIC_MS) {
        last_rc_time_ms = cur_time_ms;
        if (update_topic(tx_local_rc_topic)) {
            write_tx_local_rc_topic();
        }
    }
#endif // AP_DDS_RC_PUB_ENABLED
#if AP_DDS_IMU_PUB_ENABLED
    if (cur_time_ms - last_imu_time_ms > topic_period_ms(imu_period_ms, FASTEST_IMU_TOPIC_MS)) {
        update_topic(imu_topic);
        last_imu_time_ms = cur_time_ms;
        write_imu_topic();
    }
#endif // AP_DDS_IMU_PUB_ENABLED
#if AP_DDS_GEOPOSE_PUB_ENABLED
    if (cur_time_ms - last_geo_pose_time_ms > DELAY_GEO_POSE_TOPIC_MS) {
        last_geo_pose_time_ms = cur_time_ms;
        if (update_topic(geo_pose_topic)) {
            write_geo_pose_topic();
        }
    }
#endif // AP_DDS_GEOPOSE_PUB_ENABLED
#if AP_DDS_CLOCK_PUB_ENABLED
    if (cur_time_ms - last_clock_time_ms > topic_period_ms(clock_period_ms, FASTEST_CLOCK_TOPIC_MS)) {
        update_topic(clock_topic);
        last_clock_time_ms = cur_time_ms;
        write_clock_topic();
    }
#endif // AP_DDS_CLOCK_PUB_ENABLED
#if AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
    if (cur_time_ms - last_gps_global_origin_time_ms > DELAY_GPS_GLOBAL_ORIGIN_TOPIC_MS) {
        last_gps_global_origin_time_ms = cur_time_ms;
        if (update_topic(gps_global_origin_topic)) {
            write_gps_global_origin_topic();
        }
    }
#endif // AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
#if AP_DDS_GOAL_PUB_ENABLED
    if (cur_time_ms - last_goal_time_ms > DELAY_GOAL_TOPIC_MS) {
        if (update_topic_goal(goal_topic)) {
            write_goal_topic();
        }
        last_goal_time_ms = cur_time_ms;
    }
#endif // AP_DDS_GOAL_PUB_ENABLED
#if AP_DDS_STATUS_PUB_ENABLED
    if (cur_time_ms - last_status_check_time_ms > DELAY_STATUS_TOPIC_MS) {
        if (update_topic(status_topic)) {
            write_status_topic();
        }
        last_status_check_time_ms = cur_time_ms;
    }
#endif // AP_DDS_STATUS_PUB_ENABLED

    check_output_stream();
    status_ok = uxr_run_session_time(&session, 1);
}

/*
  Vortex F-19 (stopped stream fault): ask the agent for an acknowledge. The
  library sends the heartbeat of a stream at next_heartbeat_timestamp. It
  moves that time 200 ms ahead in each call, and update() calls it each
  2 to 3 ms. So the heartbeat never goes out, and a stream whose messages are
  all lost stays stopped. A time in the past makes the next call send it.
  The agent then answers which messages are missing, and the library sends
  them again.
 */
void AP_DDS_Client::check_output_stream()
{
    uxrOutputReliableStream &stream = session.streams.output_reliable[reliable_out.index];
    link_count.stream(stream.last_sent, stream.last_acknown);
    if (!stream_watch.ask(AP_HAL::millis(), stream.last_sent, stream.last_acknown)) {
        return;
    }
    stream.next_heartbeat_tries = 1;
    stream.next_heartbeat_timestamp = 0;
}

#if HAL_LOGGING_ENABLED
/*
  Vortex: the log record of the DDS link. The main thread calls it at 1 Hz and
  waits for no DDS call, so the record continues when the DDS thread stops.
 */
void AP_DDS_Client::write_link_log() const
{
    AP_DDS_Link_Count::Values link;
    if (!link_count.get(link)) {
        // DDS does not run
        return;
    }
    uint32_t heartbeat_age_ms = UINT32_MAX;
    bool in_control = false;
#if AP_DDS_COMPANION_CONTROL_ENABLED
    const auto *external_control = AP::externalcontrol();
    if (external_control != nullptr) {
        AP_ExternalControl::Status status;
        external_control->get_status(status);
        heartbeat_age_ms = status.heartbeat_age_ms;
        in_control = status.in_control;
    }
#endif // AP_DDS_COMPANION_CONTROL_ENABLED

    // @LoggerMessage: DDSL
    // @Description: State of the DDS link to the companion, at 1 Hz while DDS runs
    // @Field: TimeUS: Time since system startup
    // @Field: Con: 1 while the DDS session is open
    // @Field: Loop: Loops of the DDS thread since the start. A number that stays is a thread that waits
    // @Field: PrF: Topic messages that found no place in the output stream since the start. Each one is lost
    // @Field: SnF: Writes of a packet that the transport did not take since the start
    // @Field: Snt: Sequence number of the last sent message of the reliable output stream
    // @Field: Ack: Sequence number of the last acknowledged message of that stream
    // @Field: HbA: Age of the last companion heartbeat. 4294967295 ms (0xFFFFFFFF) if no heartbeat came
    // @Field: Ctl: 1 while the companion is in control
    AP::logger().WriteStreaming("DDSL",
                                "TimeUS,Con,Loop,PrF,SnF,Snt,Ack,HbA,Ctl",
                                "s------s-",
                                "F------C-",
                                "QBIIIHHIB",
                                AP_HAL::micros64(),
                                uint8_t(connected),
                                link.loops,
                                link.failed_prepares,
                                link.failed_sends,
                                link.sent,
                                link.acknowledged,
                                heartbeat_age_ms,
                                uint8_t(in_control));
}
#endif // HAL_LOGGING_ENABLED

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
extern "C" {
    int clock_gettime(clockid_t clockid, struct timespec *ts);
}

int clock_gettime(clockid_t clockid, struct timespec *ts)
{
    //! @todo the value of clockid is ignored here.
    //! A fallback mechanism is employed against the caller's choice of clock.
    uint64_t utc_usec;
    if (!AP::rtc().get_utc_usec(utc_usec)) {
        utc_usec = AP_HAL::micros64();
    }
    ts->tv_sec = utc_usec / 1000000ULL;
    ts->tv_nsec = (utc_usec % 1000000ULL) * 1000UL;
    return 0;
}
#endif // CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS

#endif // AP_DDS_ENABLED
