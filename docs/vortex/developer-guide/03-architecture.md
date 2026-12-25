# 3. Architecture

[Back to the contents](README.md)

This chapter has one section for each Vortex subsystem. Each section tells
you what the subsystem does, why it is there (from the commit messages and
decisions), where the code is, and which parameters control it.

## 3.0 The trust model in one page

The Vortex changes put one model of trust into the firmware. Read it first,
because most subsystems apply a part of it.

| Source of control | Rank | How it reaches the vehicle | What limits it |
|---|---|---|---|
| The pilot's RC transmitter | 1 (highest) | The physical receiver | Nothing in the Vortex code. The pilot always outranks the others |
| The ground station | 2 | Signed MAVLink, or USB (channel 0) | MAVLink signing |
| The companion computer | 3 | DDS, and MAVLink on an unsigned port that is declared exempt | The flight mode (it flies only in GUIDED or its segment), the RC cut-off, the watchdog, the lists of permitted items |
| A payload board | none | MAVLink on an unsigned port in `MAV_PAY_PORTS` | It cannot command the vehicle. The vehicle reads only HEARTBEAT, COMMAND_ACK and STATUSTEXT from it |

Rules that follow from this model:

- The companion is never RC input (S-64). It flies the vehicle only through
  setpoints and guided commands.
- The flight mode is the authority (S-122). A higher source always takes
  the vehicle from a lower one with a mode change. Only the pilot or the
  station arms, and only they select GUIDED or AUTO in flight (S-123,
  S-125).
- The companion has lists of permitted items over MAVLink and DDS (R1).
  Each other item is refused. It sends no flight command and no setpoint
  over MAVLink (S-104). The station is the only fence writer (F-11, D-97).
  [Section 3.2](03-2-mavlink-rules.md#the-access-model) has the table of all
  sources and rights.
- An unsigned link that is not a declared port is restricted. It has an
  allow list (F-18). It cannot fly the vehicle, write a parameter,
  transfer a file, upload a mission or a fence, or change the signing
  key.
- USB (channel 0) is the recovery path. It always accepts unsigned messages.
- The firmware does not decide if a build is trusted. It reports its build
  identity, and Vortex staff admit it.

## 3.1 to 3.11: the sections

| Section | Subsystem | Main files |
|---|---|---|
| [3.1](03-1-companion-control.md) | Companion control over DDS | `libraries/AP_ExternalControl/AP_ExternalControl.cpp`, `libraries/AP_DDS/AP_DDS_ExternalControl.cpp`, `libraries/AP_DDS/AP_DDS_Client.cpp` |
| [3.2](03-2-mavlink-rules.md) | MAVLink rules | `libraries/GCS_MAVLink/GCS_Companion.cpp`, `libraries/GCS_MAVLink/GCS_Signing.cpp`, `libraries/GCS_MAVLink/GCS_Common.cpp` |
| [3.3](03-3-build-identity.md) | Build identity | `libraries/AP_BuildIdentity/AP_BuildIdentity.cpp` |
| [3.4](03-4-arming.md) | Arming: one normal arm and its rules | `libraries/AP_Arming/AP_Arming.cpp` |
| [3.5](03-5-payload-and-gripper.md) | Payload port and MAVLink gripper | `libraries/GCS_MAVLink/GCS_Payload.cpp`, `libraries/AP_Gripper/AP_Gripper_MAVLink.cpp` |
| [3.6](03-6-plane-nav-guided.md) | Plane companion segments in AUTO | `ArduPlane/commands_logic.cpp` |
| [3.7](03-7-other-changes.md) | Boot tune, SITL, F-14 fixes, F-12 Aeron frame checks, the limits of the landing pad, build system | `libraries/AP_Notify/ToneAlarm.cpp`, `libraries/SITL`, `libraries/AP_HAL_SITL`, `libraries/AP_ExternalAHRS/AP_ExternalAHRS_Aeron_plx.cpp`, `Tools/ardupilotwaf` |
| [3.8](03-8-ros2-packages.md) | ROS 2 packages | `Tools/ros2` |
| [3.9](03-9-companion-events.md) | Companion events (F-13) and the status values (CR-0022) | `libraries/GCS_MAVLink/GCS_Companion.cpp`, `libraries/AP_Vehicle/AP_Vehicle_ModeStatus.h`, `ArduCopter/crash_check.cpp`, `libraries/AP_Parachute/AP_Parachute.cpp` |
| [3.10](03-10-land-detector.md) | Land detector ground contact and the armed ground hold (F-16, F-20) | `ArduCopter/land_detector.cpp`, `ArduCopter/motors.cpp`, `libraries/AC_AttitudeControl/AC_PosControl.cpp` |
| [3.11](03-11-remote-id.md) | Remote ID: the setups, the data of the station, the texts, the arm after a restart in flight | `libraries/AP_OpenDroneID/AP_OpenDroneID.cpp`, `libraries/AP_OpenDroneID/AP_OpenDroneID_Rules.h` |

## Compile-time switches

Most Vortex features have a compile-time switch, as upstream features do.

| Define | Where | Vortex value |
|---|---|---|
| `AP_DDS_COMPANION_CONTROL_ENABLED` | `libraries/AP_DDS/AP_DDS_config.h` | Same as `AP_EXTERNAL_CONTROL_ENABLED` |
| `AP_EXTERNAL_CONTROL_WATCHDOG_ENABLED` | `libraries/AP_ExternalControl/AP_ExternalControl_config.h` | 1 with AP_DDS, and on each board with more than 1 MB of flash. 0 removes the watchdogs, the wait after a loss and the fence rule of the control. Only AP_DDS uses them. The rules for the MAVLink link stay. Copter also keeps `fence_limits_distance()`: the Return around obstacles and the landing on a pad that moves use it |
| `AP_DDS_JOY_SUB_ENABLED` | `libraries/AP_DDS/AP_DDS_config.h` | 0: `/ap/joy` is not built (S-64) |
| `AP_DDS_DELAY_IMU_TOPIC_MS`, `AP_DDS_DELAY_TIME_TOPIC_MS`, `AP_DDS_DELAY_CLOCK_TOPIC_MS` | `libraries/AP_DDS/AP_DDS_config.h` | 5, 10, 10 (ArduPilot). A model with a serial link sets the parameters to 100 (D-50) |
| `AP_MAVLINK_FAILURE_CREATION_ENABLED` | `libraries/GCS_MAVLink/GCS_config.h` | 0 on ChibiOS boards, 1 on others |
| `AP_BUILD_IDENTITY_ENABLED` | `libraries/AP_BuildIdentity/AP_BuildIdentity_config.h` | 1 on SITL, and on ChibiOS boards with more than 1 MB of flash and no external flash. 0 on AP_Periph and the bootloader |
| `AP_GRIPPER_MAVLINK_ENABLED` | `libraries/AP_Gripper/AP_Gripper_config.h` | 1 where the default gripper backends and MAVLink are built and the board has more than 1 MB of flash |
| `AP_MAVLINK_VORTEX_EVENTS_ENABLED` | `libraries/GCS_MAVLink/GCS_config.h` | 1 on a board with more than 1 MB of flash. 0 removes all VX_ values |
| `AP_VEHICLE_MODE_STATUS_ENABLED` | `libraries/AP_Vehicle/AP_Vehicle_config.h` | 1 on a board with more than 1 MB of flash. 0 removes VX_MODE, VX_FSAFE, VX_FWAIT and VX_RETURN |
| `AP_VEHICLE_POSITION_WATCH_ENABLED` | `libraries/AP_Vehicle/AP_Vehicle_config.h` | Same as `AP_VEHICLE_MODE_STATUS_ENABLED`. 0 removes VX_POS and the texts about the position |
| `AP_FENCE_SUM_ENABLED` | `libraries/AC_Fence/AC_Fence_config.h` | 1 on a board with more than 1 MB of flash. 0 removes VX_FSUM |
| `AP_GRIPPER_RECORD_ENABLED` | `libraries/AP_Gripper/AP_Gripper_config.h` | 1 on a board with more than 1 MB of flash. 0 removes VX_GRIP |
| `AP_FILESYSTEM_PARAM_UPLOAD_ENABLED` | `libraries/AP_Filesystem/AP_Filesystem_config.h` | 1 on a board with more than 1 MB of flash. 0 refuses a write of `@PARAM/param.pck` |
| `AP_FILESYSTEM_MISSION_ENABLED` | `libraries/AP_Filesystem/AP_Filesystem_config.h` | An option of ArduPilot. 1 on a board with more than 1 MB of flash. 0 removes `@MISSION` |
| `AP_FILESYSTEM_PARAM_STORED_ENABLED` | `libraries/AP_Filesystem/AP_Filesystem_config.h` | 1 on a board with more than 1 MB of flash. 0 refuses `@PARAM/param.pck?stored=1` |
| `AP_OPENDRONEID_ENABLED` | `libraries/AP_OpenDroneID/AP_OpenDroneID_config.h` | 0. The option `--enable-opendroneid` sets it to 1 for the aircraft image. 1 on SITL |

A board with 1 MB of flash does not have these functions:

- the VX_ values: VX_FENCE, VX_CRASH, VX_MODE, VX_FSAFE, VX_FWAIT, VX_RETURN, VX_POS,
  VX_FSUM and VX_GRIP;
- the texts about a position that is only estimated or that moved;
- the saved values of the parameters (`stored=1`);
- the upload of a parameter file. The station writes each parameter with PARAM_SET;
- `@MISSION`, the mission, the fence and the rally points as a file. The station uses the
  mission protocol;
- the build identity;
- the MAVLink gripper;
- DDS, and the control of the vehicle by a companion with its watchdogs and arming checks.
  Without DDS a companion cannot send a target or a heartbeat.

These rules for the flight stay on each board: the reader of the signed link, the rules of the
companion link, the fence, the rally points, the landing and the mission. A mission and a set
of rally points are all or nothing on each board. SITL and the Cube Orange+ have each
function, so the tests run there.

DDS and Remote ID are off by default in ArduPilot. The flown build enables them at
configure time: `./waf configure --board CubeOrangePlus --enable-DDS --enable-opendroneid`.
