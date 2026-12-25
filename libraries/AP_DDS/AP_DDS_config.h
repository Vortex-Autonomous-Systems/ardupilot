#pragma once

#include <AP_GPS/AP_GPS_config.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Networking/AP_Networking_Config.h>
#include <AP_VisualOdom/AP_VisualOdom_config.h>
#include <RC_Channel/RC_Channel_config.h>
#include <AP_RSSI/AP_RSSI_config.h>
#include <AP_ExternalControl/AP_ExternalControl_config.h>

#ifndef AP_DDS_ENABLED
#define AP_DDS_ENABLED 1
#endif

// UDP only on SITL for now
#ifndef AP_DDS_UDP_ENABLED
#define AP_DDS_UDP_ENABLED AP_DDS_ENABLED && AP_NETWORKING_ENABLED
#endif

#include <AP_VisualOdom/AP_VisualOdom_config.h>
#ifndef AP_DDS_VISUALODOM_ENABLED
#define AP_DDS_VISUALODOM_ENABLED HAL_VISUALODOM_ENABLED && AP_DDS_ENABLED
#endif

// Whether experimental interfaces are enabled.
#ifndef AP_DDS_EXPERIMENTAL_ENABLED
#define AP_DDS_EXPERIMENTAL_ENABLED 1
#endif

#ifndef AP_DDS_IMU_PUB_ENABLED
#define AP_DDS_IMU_PUB_ENABLED AP_DDS_EXPERIMENTAL_ENABLED
#endif

// Vortex: the defaults of DDS_IMU_MS, DDS_TIME_MS and DDS_CLK_MS, which set
// the periods at run time. They are the values of ArduPilot: 200, 100 and
// 100 Hz. The setup of a model with a serial link to the companion must set
// longer periods. At these rates DDS alone used 59 of the 92 KB/s that a
// 921600 baud PPP link carries; at 10 Hz the link ran at 21 %.
#ifndef AP_DDS_DELAY_IMU_TOPIC_MS
#define AP_DDS_DELAY_IMU_TOPIC_MS 5
#endif

#ifndef AP_DDS_TIME_PUB_ENABLED
#define AP_DDS_TIME_PUB_ENABLED 1
#endif

// Vortex: see AP_DDS_DELAY_IMU_TOPIC_MS
#ifndef AP_DDS_DELAY_TIME_TOPIC_MS
#define AP_DDS_DELAY_TIME_TOPIC_MS 10
#endif

#ifndef AP_DDS_NAVSATFIX_PUB_ENABLED
#define AP_DDS_NAVSATFIX_PUB_ENABLED AP_GPS_ENABLED
#endif

#ifndef AP_DDS_STATIC_TF_PUB_ENABLED
#define AP_DDS_STATIC_TF_PUB_ENABLED AP_GPS_ENABLED
#endif

#ifndef AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED
#define AP_DDS_GPS_GLOBAL_ORIGIN_PUB_ENABLED 1
#endif

#ifndef AP_DDS_DELAY_GPS_GLOBAL_ORIGIN_TOPIC_MS
#define AP_DDS_DELAY_GPS_GLOBAL_ORIGIN_TOPIC_MS 1000
#endif

#ifndef AP_DDS_GEOPOSE_PUB_ENABLED
#define AP_DDS_GEOPOSE_PUB_ENABLED 1
#endif

#ifndef AP_DDS_DELAY_GEO_POSE_TOPIC_MS
#define AP_DDS_DELAY_GEO_POSE_TOPIC_MS 33
#endif

#ifndef AP_DDS_LOCAL_POSE_PUB_ENABLED
#define AP_DDS_LOCAL_POSE_PUB_ENABLED 1
#endif

#ifndef AP_DDS_DELAY_LOCAL_POSE_TOPIC_MS
#define AP_DDS_DELAY_LOCAL_POSE_TOPIC_MS 33
#endif

#ifndef AP_DDS_LOCAL_VEL_PUB_ENABLED
#define AP_DDS_LOCAL_VEL_PUB_ENABLED 1
#endif

#ifndef AP_DDS_DELAY_LOCAL_VELOCITY_TOPIC_MS
#define AP_DDS_DELAY_LOCAL_VELOCITY_TOPIC_MS 33
#endif

#ifndef AP_DDS_AIRSPEED_PUB_ENABLED
#define AP_DDS_AIRSPEED_PUB_ENABLED 1
#endif

#ifndef AP_DDS_DELAY_AIRSPEED_TOPIC_MS
#define AP_DDS_DELAY_AIRSPEED_TOPIC_MS 33
#endif

#ifndef AP_DDS_RC_PUB_ENABLED
#define AP_DDS_RC_PUB_ENABLED (AP_RSSI_ENABLED && AP_RC_CHANNEL_ENABLED)
#endif

#ifndef AP_DDS_DELAY_RC_TOPIC_MS
#define AP_DDS_DELAY_RC_TOPIC_MS 100
#endif

#ifndef AP_DDS_BATTERY_STATE_PUB_ENABLED
#define AP_DDS_BATTERY_STATE_PUB_ENABLED 1
#endif

#ifndef AP_DDS_DELAY_BATTERY_STATE_TOPIC_MS
#define AP_DDS_DELAY_BATTERY_STATE_TOPIC_MS 1000
#endif

#ifndef AP_DDS_DELAY_STATUS_TOPIC_MS
#define AP_DDS_DELAY_STATUS_TOPIC_MS 100
#endif

#ifndef AP_DDS_CLOCK_PUB_ENABLED
#define AP_DDS_CLOCK_PUB_ENABLED 1
#endif

// Vortex: see AP_DDS_DELAY_IMU_TOPIC_MS
#ifndef AP_DDS_DELAY_CLOCK_TOPIC_MS
#define AP_DDS_DELAY_CLOCK_TOPIC_MS 10
#endif

#ifndef AP_DDS_GOAL_PUB_ENABLED
#define AP_DDS_GOAL_PUB_ENABLED 1
#endif

#ifndef AP_DDS_DELAY_GOAL_TOPIC_MS
#define AP_DDS_DELAY_GOAL_TOPIC_MS  200
#endif
#ifndef AP_DDS_STATUS_PUB_ENABLED
#define AP_DDS_STATUS_PUB_ENABLED 1
#endif

// Vortex: the companion computer controls the vehicle only through setpoints
// and guided commands, never as RC input (owner decision S-64). The
// /ap/joy RC-override subscription of upstream ArduPilot is removed from
// this tree (F-19, EC-22). No code reads AP_DDS_JOY_SUB_ENABLED: the
// value has no effect on the build.
#ifndef AP_DDS_JOY_SUB_ENABLED
#define AP_DDS_JOY_SUB_ENABLED 0
#endif

#ifndef AP_DDS_VEL_CTRL_ENABLED
#define AP_DDS_VEL_CTRL_ENABLED 1
#endif

#ifndef AP_DDS_GLOBAL_POS_CTRL_ENABLED
#define AP_DDS_GLOBAL_POS_CTRL_ENABLED 1
#endif

#ifndef AP_DDS_DYNAMIC_TF_SUB_ENABLED
#define AP_DDS_DYNAMIC_TF_SUB_ENABLED 1
#endif

#ifndef AP_DDS_ARM_SERVER_ENABLED
#define AP_DDS_ARM_SERVER_ENABLED 1
#endif

#ifndef AP_DDS_MODE_SWITCH_SERVER_ENABLED
#define AP_DDS_MODE_SWITCH_SERVER_ENABLED 1
#endif

#ifndef AP_DDS_VTOL_TAKEOFF_SERVER_ENABLED
#define AP_DDS_VTOL_TAKEOFF_SERVER_ENABLED 1
#endif

#ifndef AP_DDS_PARAMETER_SERVER_ENABLED
#define AP_DDS_PARAMETER_SERVER_ENABLED 1
#endif

#ifndef AP_DDS_ARM_CHECK_SERVER_ENABLED
#define AP_DDS_ARM_CHECK_SERVER_ENABLED 1
#endif

// Companion control: the control request, the companion heartbeat,
// trajectory and attitude setpoints, control status and vehicle commands
// Vortex S-120: the companion interface version, read-only parameter
// DDS_IF_VER. Raise it by one at each change of the contracts
// autopilot-companion-dds-control or autopilot-mavlink-profile. A companion
// does not fly the vehicle with a value that it does not know. A MINOR or
// MAJOR version of either contract raises it; a PATCH keeps it.
// 1: DDS control 0.1.x and MAVLink profile 0.4.x (vortex-contracts 55a535a,
// 74270a2). 2: DDS control 0.2.x and MAVLink profile 0.5.x (S-121 to S-129:
// the mode is the authority, the trusted companion link).
// 3: DDS control 0.3.x and MAVLink profile 0.6.x (owner rulings of
// 2026-12-23). For DDS:
// - a safety mode in flight needs control, or a present safety mode of the
//   companion itself. The present mode is refused
// - on the ground only the safety modes and GUIDED
// - in a GUIDED that the companion selected only the station arms
// - /ap/set_parameters writes only the parameters of the permitted list,
//   which has only DDS_UPD_LOCK (owner ruling 2026-12-24). A full save
//   queue gives "Busy, try again"
// - the RC cut-off ends after 0.5 s of low values
// 4: DDS control 0.4.x and MAVLink profile 0.7.x (CR-0023): the stamp in the
// header of each setpoint is the vehicle time or 0. A late setpoint is refused
// 5: DDS control 0.5.x and MAVLink profile 0.8.x (owner rulings of
// 2026-12-24):
// - LANDING_TARGET, OBSTACLE_DISTANCE and
//   TRAJECTORY_REPRESENTATION_WAYPOINTS from the companion, with the vehicle
//   time. VX_RETURN from the vehicle
// - DDS: the companion has control only while a fence limits the distance.
//   ControlStatus has the new reason REASON_FENCE_OFF. The format of the
//   messages did not change
// 6: owner rulings of 2026-12-25:
// - a guided target of the station or of a script ends the control of the
//   companion, with the new reason REASON_OTHER_TARGET. A person who selects
//   GUIDED gives the control back
// - ControlStatus has three new fields at its end: target_owner,
//   segment_limit_ms and boot_id. The format of the message changed
#ifndef AP_DDS_COMPANION_INTERFACE_VERSION
#define AP_DDS_COMPANION_INTERFACE_VERSION 6
#endif

#ifndef AP_DDS_COMPANION_CONTROL_ENABLED
#define AP_DDS_COMPANION_CONTROL_ENABLED AP_EXTERNAL_CONTROL_ENABLED
#endif

#if AP_DDS_ENABLED && AP_DDS_COMPANION_CONTROL_ENABLED && !AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED
#error "companion control needs AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED"
#endif

#ifndef AP_DDS_DELAY_CONTROL_STATUS_TOPIC_MS
#define AP_DDS_DELAY_CONTROL_STATUS_TOPIC_MS 200
#endif

// Whether to include Twist support
#define AP_DDS_NEEDS_TWIST AP_DDS_VEL_CTRL_ENABLED || AP_DDS_LOCAL_VEL_PUB_ENABLED

// Whether to include Transform support
#define AP_DDS_NEEDS_TRANSFORMS AP_DDS_DYNAMIC_TF_SUB_ENABLED || AP_DDS_STATIC_TF_PUB_ENABLED

// Whether DDS needs GPS
#define AP_DDS_NEEDS_GPS AP_DDS_NAVSATFIX_PUB_ENABLED || AP_DDS_STATIC_TF_PUB_ENABLED

#ifndef AP_DDS_DEFAULT_UDP_IP_ADDR
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
#define AP_DDS_DEFAULT_UDP_IP_ADDR "192.168.144.2"
#else
#define AP_DDS_DEFAULT_UDP_IP_ADDR "127.0.0.1"
#endif
#endif

#ifndef AP_DDS_PARTICIPANT_NAME
#define AP_DDS_PARTICIPANT_NAME "ap"
#endif
