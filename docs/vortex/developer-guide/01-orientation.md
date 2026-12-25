# 1. Orientation

[Back to the contents](README.md)

## 1.1 What the repository is

The repository is upstream ArduPilot with the Vortex commits on top. The
upstream base is the tag `Copter-4.7.3` (commit `d9c5097c3d`, "Plane:
version to 4.7.3"). Everything that is not a Vortex commit is upstream code.
Treat upstream code as upstream: change it only for a Vortex reason, and
record that reason in the commit message.

The top-level layout is the upstream layout:

| Folder | Contents |
|---|---|
| `ArduCopter`, `ArduPlane`, `Rover`, `ArduSub`, `AntennaTracker`, `Blimp` | The vehicle code |
| `libraries` | The shared libraries. Most Vortex code is here |
| `Tools` | Build system (`Tools/ardupilotwaf`), autotests (`Tools/autotest`), ROS 2 packages (`Tools/ros2`), scripts (`Tools/scripts`) |
| `.github/workflows` | The GitHub CI workflows |
| `docs/vortex` | The two Vortex books (this one and the user guide) |
| `modules` | Git submodules (ChibiOS, MAVLink, DDS client and others) |

## 1.2 Where the Vortex changes are

Use git to see the Vortex changes. These commands are read-only, so you can
run them on a developer PC:

```bash
git diff --dirstat Copter-4.7.3 HEAD          # which folders changed, by size
git diff --stat Copter-4.7.3 HEAD             # which files changed
git log --no-merges Copter-4.7.3..HEAD        # every Vortex commit
git log --merges --first-parent Copter-4.7.3..HEAD   # the merges, with their evidence
```

On the fleet code head `9e8e22ea3a`,
`git diff --dirstat Copter-4.7.3 9e8e22ea3a` gives:

```text
  19.5% Tools/autotest/
  15.7% Tools/ros2/companion_control_tests/
   3.6% Tools/ros2/
   3.2% Tools/scripts/
  13.0% docs/vortex/developer-guide/
   8.5% docs/vortex/user-guide/
   3.6% libraries/AP_BuildIdentity/
   7.5% libraries/AP_DDS/
   3.7% libraries/AP_ExternalControl/tests/
   3.7% libraries/GCS_MAVLink/
  10.3% libraries/
```

The diff has 230 files, about 25600 added lines and 672 removed lines.
Fleet `9e8e22ea3a` has 178 commits that are not merges and 31 merge
commits after `Copter-4.7.3`. Before F-14, the fleet head `e6b86ec658` had
102 commits that are not merges. F-14, F-12, the items of the integration
branch, the test fixes and the docs books add the others
([chapter 8](08-open-work.md)). A later commit on fleet changes these
numbers. Step 1 (fleet `abf4282edf`) and the later fleet heads have more commits ([chapter 8](08-open-work.md)).

The books have about 5000 of the added lines. Of the other added lines, more
than half are tests: autotests, unit tests and the companion control
flights. The flight code changes are smaller.

### Flight code, by subsystem

| Subsystem | Files | Request or decision | Chapter |
|---|---|---|---|
| Companion control | `libraries/AP_ExternalControl`, `libraries/AP_DDS`, `ArduCopter/AP_ExternalControl_Copter.cpp`, `ArduPlane/AP_ExternalControl_Plane.cpp`, `Rover/AP_ExternalControl_Rover.cpp`, `libraries/AP_Vehicle/AP_Vehicle.cpp` | Companion control, S-64, D-50 | [3.1](03-1-companion-control.md) |
| MAVLink rules | `libraries/GCS_MAVLink/GCS_Companion.cpp`, `GCS_Signing.cpp`, `GCS_Common.cpp`, `GCS_FTP.cpp`, `GCS_Param.cpp`, `MAVLink_routing.cpp`, `GCS_config.h` | F-5, F-18 (replaces F-7 and F-11), S-64, D-97 | [3.2](03-2-mavlink-rules.md) |
| Build identity | `libraries/AP_BuildIdentity`, `libraries/AP_Logger/LogStructure.h`, `libraries/AP_Filesystem/AP_Filesystem_Sys.cpp`, `libraries/AP_HAL_ChibiOS/hwdef/common/common.ld` | F-3 | [3.3](03-3-build-identity.md) |
| Arming rules | `libraries/AP_Arming/AP_Arming.cpp`, `libraries/RC_Channel/RC_Channel.cpp` | F-5, F-19, S-93, S-114, S-150 | [3.4](03-4-arming.md) |
| Payload port and gripper | `libraries/GCS_MAVLink/GCS_Payload.cpp`, `libraries/GCS_MAVLink/MAVLink_routing.cpp`, `libraries/AP_Gripper` | F-9, D-135 | [3.5](03-5-payload-and-gripper.md) |
| Plane companion segments | `ArduPlane/commands_logic.cpp`, `ArduPlane/mode_auto.cpp`, `ArduPlane/quadplane.cpp`, `ArduPlane/Plane.h` | F-10, D-114 | [3.6](03-6-plane-nav-guided.md) |
| Boot tune | `libraries/AP_Notify` | none | [3.7](03-7-other-changes.md) |
| F-14 flight code fixes | `libraries/AC_AutoTune`, `libraries/AP_Baro`, `libraries/AP_ExternalAHRS/AP_ExternalAHRS_VectorNav.cpp`, `libraries/AP_Logger` | F-14 | [3.7](03-7-other-changes.md) |
| Aeron frame checks | `libraries/AP_ExternalAHRS/AP_ExternalAHRS_Aeron_plx.cpp` | F-12 | [3.7](03-7-other-changes.md) |
| The reason of the mode and the active failsafes | `libraries/AP_Vehicle/AP_Vehicle_ModeStatus.h`, `libraries/AP_Vehicle/AP_Vehicle.cpp`, `libraries/GCS_MAVLink/GCS_Companion.cpp` | CR-0022 | [3.9](03-9-companion-events.md) |
| Companion events | `libraries/GCS_MAVLink/GCS_Companion.cpp`, `libraries/GCS_MAVLink/GCS.h`, `ArduCopter/crash_check.cpp`, `libraries/AP_Parachute/AP_Parachute.cpp` | F-13, D-183, D-176 | [3.9](03-9-companion-events.md) |
| Land detector ground contact, armed ground hold | `ArduCopter/land_detector.cpp`, `ArduCopter/motors.cpp`, `libraries/AC_AttitudeControl/AC_PosControl.cpp` | F-16, F-20 | [3.10](03-10-land-detector.md) |
| Remote ID | `libraries/AP_OpenDroneID` | O6 | [3.11](03-11-remote-id.md) |
| The limits of the landing pad | `libraries/AC_PrecLand`, `ArduCopter/mode.cpp`, `ArduCopter/precision_landing.cpp`, `libraries/GCS_MAVLink/GCS_Companion.cpp` | O3, O4 | [3.7](03-7-other-changes.md) |
| MAVLink gripper answer pairing | `libraries/AP_Gripper/AP_Gripper_MAVLink.cpp` | F-9b | [3.5](03-5-payload-and-gripper.md) |

### Simulation, build and test code

| Area | Files | Chapter |
|---|---|---|
| SITL physics and sensors | `libraries/SITL`, `libraries/AP_InertialSensor/AP_InertialSensor_SITL.cpp` | [3.7](03-7-other-changes.md) |
| SITL HAL | `libraries/AP_HAL_SITL` | [3.7](03-7-other-changes.md) |
| Build system | `wscript`, `Tools/ardupilotwaf`, `Tools/scripts/build_ci.sh` | [3.7](03-7-other-changes.md) |
| ROS 2 packages | `Tools/ros2` | [3.8](03-8-ros2-packages.md) |
| Autotests | `Tools/autotest/arducopter.py`, `Tools/autotest/arduplane.py`, `Tools/autotest/quadplane.py`, `Tools/autotest/vehicle_test_suite.py` | [4](04-tests.md) |
| CI | `.github/workflows/vortex_docs.yml`, `.github/workflows/vortex_sim_only.yml`, `.github/workflows/test_dds.yml`, `.github/workflows/colcon.yml`, `.github/workflows/vortex_release_image.yml` | [4](04-tests.md) |
| Gate tools (F-23) | `Tools/scripts/vortex_fleet_gate.py`, `Tools/scripts/vortex_gate_workflows.json`, `Tools/scripts/vortex_gate_aws_record.example.json`, `Tools/scripts/vortex_gate_fixtures`, `.github/workflows/vortex_gate.yml`, `Tools/scripts/vortex_check_cube_image.sh`, `Tools/ros2/companion_control_tests/aws/fw_e2e_verdict.py` | [4](04-tests.md), [5](05-change-workflow.md) |

### How to find the Vortex lines in a file

Most Vortex code has a comment that starts with "Vortex", often with the
request number (for example "Vortex F-9"). Use git to find them:

```bash
git grep -n "Vortex" -- libraries/GCS_MAVLink
git log --oneline Copter-4.7.3..HEAD -- libraries/AP_Gripper
git blame -L 60,80 libraries/GCS_MAVLink/GCS_Companion.cpp
```

The comment is not a full index. Use `git diff Copter-4.7.3 HEAD -- <path>`
for the full change in a file.

## 1.3 The Vortex documents in the tree

| Document | Subject |
|---|---|
| [README.md](../../../README.md) | The fleet firmware: what it adds, how to obtain it, drone setup, Vortex parameters, tests |
| [VORTEX.md](../../../VORTEX.md) | Branches, tags, how fleet stays stable, the build-to-drone flow, a list of the Vortex changes |
| [libraries/AP_DDS/COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md) | The companion interface: the mode rule, the RC cut-off, the watchdog, topics, services, parameters, the companion's MAVLink link, companion segments in AUTO |
| [libraries/AP_BuildIdentity/README.md](../../../libraries/AP_BuildIdentity/README.md) | Build identity, its cost and the release record |
| [Tools/ros2/companion_setup/README.md](../../../Tools/ros2/companion_setup/README.md) | Wiring and setup of a Raspberry Pi 5 or Jetson companion |
| [Tools/ros2/companion_setup/radio_signing_bench.md](../../../Tools/ros2/companion_setup/radio_signing_bench.md) | The bench checklist for signed MAVLink through a telemetry radio |
| [Tools/ros2/companion_control_tests/README.md](../../../Tools/ros2/companion_control_tests/README.md) | The end-to-end companion flights |
| [libraries/SITL/examples/JSON/readme.md](../../../libraries/SITL/examples/JSON/readme.md) | The JSON physics keys, with the F-6 keys |
| [README.ArduPilot.md](../../../README.ArduPilot.md) | The upstream ArduPilot README |
| [AGENTS.md](../../../AGENTS.md) | Upstream rules for code style, tests and commit messages |

The docs check ([chapter 6](06-docs-check.md)) checks all of these
documents except `README.ArduPilot.md`, `AGENTS.md` and the JSON readme.

Upstream rules in `AGENTS.md` apply to code style and to the first line of
a commit message. Its rule "No merge commits" is for upstream pull requests.
It does not apply to fleet merges, which use merge commits ([chapter 5](05-change-workflow.md)).

## 1.4 Decision and request numbers

Commit messages and comments refer to numbers from the Vortex process:

| Form | Description | Example |
|---|---|---|
| F-n | A firmware request from the vortex-sim coordination session | F-9: the payload port |
| D-n | An owner decision recorded on the device side | D-135: the payload port design |
| S-n | A system decision of the coordination session | S-64: the companion is never RC input |

The coordination log (`COORDINATION.md` in the vortex-sim repository) holds
the text of each request, its item gate and its state. It is not in this
repository.
