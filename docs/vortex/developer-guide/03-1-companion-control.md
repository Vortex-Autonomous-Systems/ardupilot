# 3.1 Companion control over DDS

[Back to chapter 3](03-architecture.md)

The interface contract is
[libraries/AP_DDS/COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md).
Read it first. This section tells you how the code is arranged behind it.

## What it does

A companion computer (a Raspberry Pi 5 or a Jetson with ROS 2) flies the
vehicle over DDS. It must hold control authority before the vehicle accepts
a command from it. The pilot and the ground station outrank it. A two-stage
watchdog stops the vehicle when the companion goes silent. Telemetry is
always published, with or without authority.

## Why

The first commits (2026-11-15) added the interface: `c862dd5375` (authority,
watchdog and setpoints), `fe71417612`, `bb7ab9b1ef`, `01f0eef427` (Copter,
Plane and Rover backends), `2985cfb765` (the DDS interface) and
`8305c01dab` (the watchdog in the main loop). Later decisions changed it:

| Decision | Change | Commit |
|---|---|---|
| S-64 | The companion is never RC input. `/ap/joy` is not built | `2a583dac33` |
| D-50 | IMU, time and clock topics at 10 Hz, with periods as parameters | `aa352b4e3b` |
| Review | Fixes from the companion-control review | `0a98aa384b` |
| Ground station priority | A ground station guided command takes the vehicle from the companion | `b8220369de` |

D-50 is a deliberate change from upstream. At the upstream rates (200 Hz
IMU, 100 Hz time and clock), DDS alone used 59 of the 92 KB/s of a 921600
baud PPP link. At 10 Hz the whole link (DDS and MAVLink) used 21 %.

## Code map

| Layer | File | Main functions |
|---|---|---|
| Authority state machine and watchdog | `libraries/AP_ExternalControl/AP_ExternalControl.cpp` | `request_authority()`, `release_authority()`, `heartbeat()`, `check_authority()`, `note_setpoint()`, `gcs_override()`, `companion_changed_mode()`, `update()`, `do_loss_action()`, `arm_from_thread()` |
| Vehicle backends | `ArduCopter/AP_ExternalControl_Copter.cpp`, `ArduPlane/AP_ExternalControl_Plane.cpp`, `Rover/AP_ExternalControl_Rover.cpp` | `set_trajectory()`, `set_attitude()` (Copter only), `hold()`, `land()`, `return_to_launch()`, `in_external_control_mode()` |
| DDS handlers | `libraries/AP_DDS/AP_DDS_ExternalControl.cpp` | `command_allowed()`, `handle_trajectory()`, `handle_attitude()`, `handle_heartbeat()`, `handle_control_authority()`, `handle_vehicle_command()`, `arm()`, `set_mode()`, `start_takeoff()` |
| DDS client | `libraries/AP_DDS/AP_DDS_Client.cpp` | `update_control_config()`, `write_control_status_topic()`, the parameter service check |
| Axis conversions | `libraries/AP_DDS/AP_DDS_Frames.h` | ROS ENU/FLU to ArduPilot NED/FRD and back |
| Topic and service tables | `libraries/AP_DDS/AP_DDS_Topic_Table.h`, `libraries/AP_DDS/AP_DDS_Service_Table.h` | |
| Message definitions | `libraries/AP_DDS/Idl/ardupilot_msgs` and `Tools/ros2/ardupilot_msgs` | ControlStatus, CompanionHeartbeat, TrajectorySetpoint, AttitudeSetpoint, ControlAuthority, VehicleCommand |
| Scheduler hook | `libraries/AP_Vehicle/AP_Vehicle.cpp` | `update_external_control()` |

### Threads

The DDS client runs in its own thread. The DDS thread and the main thread
both use the authority state machine. A semaphore (`sem` in
`AP_ExternalControl`) protects its state. Note these points when you change
it:

- The watchdog runs in the main loop, not in the DDS thread.
  `AP_Vehicle::update_external_control()` is a scheduler task at 20 Hz. It
  calls `AP_DDS_Client::update_control_config()` and then
  `AP_ExternalControl::update()`. So the watchdog works and follows its
  parameters when the DDS link or the DDS thread stops.
- Arming from DDS uses `arm_from_thread()`. The DDS thread queues the
  request, and the main thread runs it in `update()`. The reason, from the
  header: arming can wait for the logger and runs the estimator, so it must
  not run in another thread or with the scheduler semaphore held. The main
  thread refuses the request if the companion lost authority before it ran.
- `set_config()` may be called from any thread.

### Authority states and reasons

The enums are in `libraries/AP_ExternalControl/AP_ExternalControl.h`. The
ControlStatus message carries the same values.

| AuthorityState | Value | Description |
|---|---|---|
| RELEASED | 0 | Companion commands are refused |
| ACTIVE | 1 | The companion has authority |
| HOLD | 2 | The companion has authority. A streaming setpoint went stale and the vehicle holds |

| AuthorityReason | Value |
|---|---|
| NONE | 0 |
| GRANTED | 1 |
| RELEASED_BY_COMPANION | 2 |
| PILOT_MODE_CHANGE | 3 |
| GCS_MODE_CHANGE | 4 |
| FAILSAFE_MODE_CHANGE | 5 |
| RC_CUTOFF | 6 |
| GCS_OVERRIDE | 7 |
| SETPOINT_TIMEOUT | 8 |
| SETPOINT_RESUMED | 9 |
| HEARTBEAT_TIMEOUT | 10 |
| PILOT_DISARM | 11 |
| GCS_DISARM | 12 |

The Result enum gives the answer to a command: ACCEPTED 0, NO_AUTHORITY 1,
NOT_READY 2, INVALID 3, UNSUPPORTED 4, DENIED 5.

Do not change or reuse a value. The companion software (vortex_device_side)
vendors these messages, and it reads the reason values PILOT_DISARM 11 and
GCS_DISARM 12.

## Topics and services

The full tables are in
[COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md#topics).
The Vortex additions are:

| Name | Direction | Notes |
|---|---|---|
| `/ap/control_status` | Published | 5 Hz (`AP_DDS_DELAY_CONTROL_STATUS_TOPIC_MS` 200), and at once on a change |
| `/ap/companion_heartbeat` | Subscribed | Proof of life. The companion publishes at 5 Hz or faster |
| `/ap/cmd_traj` | Subscribed | Position, velocity, acceleration, heading or yaw rate. NaN marks a group as not commanded |
| `/ap/cmd_attitude` | Subscribed | Attitude or body rates with thrust or climb rate. Copter only |
| `/ap/control_authority` | Service | Request or give up authority |
| `/ap/vehicle_command` | Service | Hold, land, return, set home, enable fences, set a servo |

The upstream services `/ap/arm_motors`, `/ap/mode_switch`,
`/ap/experimental/takeoff` and `/ap/set_parameters` need authority in the
Vortex build. `/ap/set_parameters` is off unless `DDS_OPTIONS` bit 1 is set.

### Protected parameters

The DDS parameter service and MAVLink PARAM_SET use the same list:
`GCS_MAVLINK::parameter_protected_from_companion()` in
`libraries/GCS_MAVLink/GCS_Companion.cpp`. The prefixes are DDS_, RC,
FLTMODE, MODE_CH, FS_, FENCE_, ARMING_, BRD_, SERIAL, NET_, MAV, BATT,
SERVO, SCR_, VDCA_, AHRS_, EK2_, EK3_, DISARM_ and GRIP_. A name that
contains "_FS_" or "FAILSAFE" is also protected. The test is not case
sensitive.

The DDS check is in `AP_DDS_Client.cpp` (search for
`parameter_protected_from_companion`). It refuses each protected parameter
with the reason "Parameter is protected". The fence parameters have no
exception: the station is the only fence writer (owner decision D-97).

History: before F-11, the check permitted the D-49 fence changes on the
ground. F-11 (`b4ead01af3`) removed that right and the function that gave
it ([chapter 8](08-open-work.md)).

## Parameters

| Parameter | Default | Description |
|---|---|---|
| `DDS_OPTIONS` | 0 | Bit 0: implicit authority, for older clients. Bit 1: the companion may change parameters that are not protected |
| `DDS_SP_TIMEOUT` | 500 ms | Stage 1: hold when no streaming setpoint arrives in this time. 0 disables. Limited to 0 to 10000 |
| `DDS_HB_TIMEOUT` | 5000 ms | Stage 2: remove authority when no heartbeat arrives in this time. 0 disables. Limited to 0 to 30000 |
| `DDS_LOSS_ACT` | 0 | Stage 2 action in guided mode: 0 Hold, 1 RTL (SmartRTL first on Copter and Rover), 2 Land |
| `DDS_RC_CUT_CH` | 0 | RC channel of the pilot's cut-off switch. Above 1700 the companion is locked out. 0 disables |
| `DDS_SERVO_MASK` | 0 | Output channels the companion may drive |
| `DDS_IMU_MS` | 100 | IMU topic period. Never shorter than 5 ms (upstream) |
| `DDS_TIME_MS` | 100 | `/ap/time` period. Never shorter than 10 ms |
| `DDS_CLK_MS` | 100 | `/ap/clock` period. Never shorter than 10 ms |

The limits on the watchdog values are in `update_control_config()`. The
lower limits on the topic periods are in `topic_period_ms()` in
`AP_DDS_Client.cpp`: no setting can make DDS send more than upstream does.

The SITL default parameter files for the upstream DDS examples
(`Tools/ros2/ardupilot_sitl/config/default_params/dds_udp.parm` and
`dds_serial.parm`) set `DDS_OPTIONS` 3. The upstream example tests were
written before the handshake. Never use that value on a vehicle that flies.

## Tests

| Test | Where | What it proves |
|---|---|---|
| `test_authority.cpp` | `libraries/AP_ExternalControl/tests` | The state machine and the watchdog, with a fake vehicle and a clock the test drives through `AP_ExternalControl::now_ms()` |
| `test_ap_dds_frames.cpp` | `libraries/AP_DDS/tests` | The axis conversions in both directions. It does not need DDS, so every board builds and runs it |
| Companion control flights | `Tools/ros2/companion_control_tests` | Copter, Rover and QuadPlane flights over UDP, serial and PPP ([chapter 4](04-tests.md)) |
| `VortexCompanionIsNeverRCInput` | `Tools/autotest/vehicle_test_suite.py` | RC_CHANNELS_OVERRIDE and MANUAL_CONTROL from the companion are refused |

The fake vehicle in `test_authority.cpp` is a temporary exception (S-57).
It goes away when the same cases run as SITL scenarios in CI.

## Cautions for a change

- Do not make the watchdog depend on the DDS thread.
- Do not let the companion obtain authority again automatically after any
  removal.
- Keep the input checks: a refused setpoint does not count as a refresh.
- A change to a message or service is a contract change. Update
  `Tools/ros2/ardupilot_msgs` and `libraries/AP_DDS/Idl` together, and tell
  the companion session.
- Run the companion flights on AWS (fw-e2e job) for every change here.
