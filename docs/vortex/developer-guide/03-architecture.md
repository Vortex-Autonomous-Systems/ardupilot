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
| The companion computer | 3 | DDS, and MAVLink on an unsigned port that is declared exempt | Control authority, the watchdog, the companion boundary, the protected parameters |
| A payload board | none | MAVLink on an unsigned port in `MAV_PAY_PORTS` | It cannot command the vehicle. The vehicle reads only HEARTBEAT, COMMAND_ACK and STATUSTEXT from it |

Rules that follow from this model:

- The companion is never RC input (S-64). It flies the vehicle only through
  setpoints and guided commands.
- A higher source always takes the vehicle from a lower one. The companion
  must ask again for authority. It never gets it back automatically.
- An unsigned link is restricted. It cannot change the signing key, the
  protected parameters or the files, and it cannot send the forced,
  developer or reset commands. It cannot write the fence: the station is
  the only fence writer (F-11, D-97).
- USB (channel 0) is the recovery path. It always accepts unsigned messages.
- The firmware does not decide if a build is trusted. It reports its build
  identity, and Vortex staff admit it.

## 3.1 to 3.10: the sections

| Section | Subsystem | Main files |
|---|---|---|
| [3.1](03-1-companion-control.md) | Companion control over DDS | `libraries/AP_ExternalControl/AP_ExternalControl.cpp`, `libraries/AP_DDS/AP_DDS_ExternalControl.cpp`, `libraries/AP_DDS/AP_DDS_Client.cpp` |
| [3.2](03-2-mavlink-rules.md) | MAVLink rules | `libraries/GCS_MAVLink/GCS_Companion.cpp`, `libraries/GCS_MAVLink/GCS_Signing.cpp`, `libraries/GCS_MAVLink/GCS_Common.cpp` |
| [3.3](03-3-build-identity.md) | Build identity | `libraries/AP_BuildIdentity/AP_BuildIdentity.cpp` |
| [3.4](03-4-cloud-arm-auth.md) | Cloud arming lock | `libraries/AP_Scripting/applets/vortex_cloud_arm_auth.lua`, `libraries/AP_Arming/AP_Arming.cpp` |
| [3.5](03-5-payload-and-gripper.md) | Payload port and MAVLink gripper | `libraries/GCS_MAVLink/GCS_Payload.cpp`, `libraries/AP_Gripper/AP_Gripper_MAVLink.cpp` |
| [3.6](03-6-plane-nav-guided.md) | Plane companion segments in AUTO | `ArduPlane/commands_logic.cpp` |
| [3.7](03-7-other-changes.md) | Boot tune, SITL, F-14 fixes, F-12 Aeron frame checks, build system | `libraries/AP_Notify/ToneAlarm.cpp`, `libraries/SITL`, `libraries/AP_HAL_SITL`, `libraries/AP_ExternalAHRS/AP_ExternalAHRS_Aeron_plx.cpp`, `Tools/ardupilotwaf` |
| [3.8](03-8-ros2-packages.md) | ROS 2 packages | `Tools/ros2` |
| [3.9](03-9-companion-events.md) | Companion events (F-13) | `libraries/GCS_MAVLink/GCS_Companion.cpp`, `ArduCopter/crash_check.cpp`, `libraries/AP_Parachute/AP_Parachute.cpp` |
| [3.10](03-10-land-detector.md) | Land detector ground contact (F-16) | `ArduCopter/land_detector.cpp`, `libraries/AC_AttitudeControl/AC_PosControl.cpp`, `libraries/AC_WPNav/AC_Loiter.cpp` |

## Compile-time switches

Most Vortex features have a compile-time switch, as upstream features do.

| Define | Where | Vortex value |
|---|---|---|
| `AP_DDS_COMPANION_CONTROL_ENABLED` | `libraries/AP_DDS/AP_DDS_config.h` | Same as `AP_EXTERNAL_CONTROL_ENABLED` |
| `AP_DDS_JOY_SUB_ENABLED` | `libraries/AP_DDS/AP_DDS_config.h` | 0: `/ap/joy` is not built (S-64) |
| `AP_DDS_DELAY_IMU_TOPIC_MS`, `AP_DDS_DELAY_TIME_TOPIC_MS`, `AP_DDS_DELAY_CLOCK_TOPIC_MS` | `libraries/AP_DDS/AP_DDS_config.h` | 100 (D-50) |
| `AP_MAVLINK_FAILURE_CREATION_ENABLED` | `libraries/GCS_MAVLink/GCS_config.h` | 0 on ChibiOS boards, 1 on others |
| `AP_BUILD_IDENTITY_ENABLED` | `libraries/AP_BuildIdentity/AP_BuildIdentity_config.h` | 1 on SITL, and on ChibiOS boards with more than 1 MB of flash and no external flash. 0 on AP_Periph and the bootloader |
| `AP_GRIPPER_MAVLINK_ENABLED` | `libraries/AP_Gripper/AP_Gripper_config.h` | 1 where the default gripper backends and MAVLink are built and the board has more than 1 MB of flash |

DDS itself is off by default in ArduPilot. The flown build enables it at
configure time: `./waf configure --board CubeOrangePlus --enable-DDS`.
