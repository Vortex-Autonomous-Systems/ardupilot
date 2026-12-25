# Vortex fleet firmware: user guide

This book is for pilots, ground station operators and the staff who prepare
and admit an aircraft. It tells you how the Vortex fleet firmware is
different from stock ArduPilot. It also tells you what to do about each
Vortex check, message and limit.

The firmware team uses the [developer guide](../developer-guide/README.md).
The branch rules are in [VORTEX.md](../../../VORTEX.md).

WARNING: This firmware is not a released, flight-tested or certified
version. A fleet release has a tag `vortex-fleet-<version>-r<n>`. At the
date of this book, no release tag exists. Owner decisions S-74 and S-27a:
the firmware is released only as a part of a signed system version with
every gate green, and aircraft fly only a signed system version. The gate
record of this build is not in this book. The HIL, bench and
flight gates do not exist yet. Do not load this build on a real aircraft
without the approval of the owner.

## Contents

| Chapter | Subject |
|---|---|
| [1. Introduction](01-introduction.md) | What the fleet firmware is, the aircraft, the differences from stock ArduPilot, what is not in this build |
| [2. Versions and build identity](02-versions-and-build-identity.md) | Branches, tags, where the images come from, the boot message, `@SYS/build.json` and the `VBLD` log message |
| [3. From build to aircraft](03-from-build-to-aircraft.md) | Admission in the staff console, firmware load, the aircraft setup files, SENTINEL and Ranger |
| [4. Arming](04-arming.md) | Each Vortex pre-arm and arming check, its message and the remedy |
| [5. Companion computer control](05-companion-control.md) | When the companion flies, what it can and cannot do, the watchdog, how the pilot gets control again |
| [6. Payload, gripper and Plane guided segments](06-payload-and-plane-guided.md) | Payload boards, the MAVLink gripper, companion segments in AUTO for Plane and QuadPlane |
| [7. Safety and operating rules](07-safety-and-operating-rules.md) | Emergency stop, stick disarm, the land detector after a fast touchdown, the fence floor rule, failsafes |
| [8. Logs and troubleshooting](08-logs-and-troubleshooting.md) | Where the logs are, Vortex log messages, a table of Vortex messages and remedies |
| [9. Parameter reference](09-parameter-reference.md) | Each parameter that the Vortex commits add or change |
| [10. Limits and pending changes](10-limits-and-pending-changes.md) | Known problems, the status of the test evidence, the open items, the gated steps and the owner rulings for later builds |

## Scope of this book

- Firmware: the next version after fleet commit `f22d5ac267` of the branch
  `vortex/fleet-4.7`. Its new points are built, gate pending
  ([chapter 10](10-limits-and-pending-changes.md#new-in-this-build)).
- Fleet commit `0ecdbdd169` added steps 2 and 3: the items F-18 to F-22, F-26
  and the fault tests of F-24. Fleet commit `f22d5ac267` (gate GREEN,
  2026-12-24) is the present fleet head. `67859ab324` was the head before it.
- Step 1 (fleet commit abf4282edf) is fleet commit 810072ac39 plus F-17 (head
  9c6f2106b5), F-23 (head 296394c934), the test part of F-26 (head
  9a923eea1d), F-11 (head 26000a6071), F-29 and F-30.
- Fleet commit 810072ac39 is ArduPilot `Copter-4.7.3` plus approximately
  180 Vortex commits. It contains the items F-8, F-9, F-9b, F-10, F-12,
  F-13, F-14 and F-16, test fixes and these books.
- In this book, "this build" is the next version. The fleet branch takes it
  only after its gate record is GREEN and the owner approves.
- A book cannot name the commit that contains it. The gate record of the
  candidate names that commit. Refer to
  [chapter 10](10-limits-and-pending-changes.md).
- Of the step 1 items, only F-11 changes the flight code. The others change
  tests, tools, the SITL model and CI workflows.
- The items F-18 to F-22 and F-26 change the flight code. F-24 changes only
  tests.
- Aircraft: SENTINEL and Ranger. Both have a Cube Orange+ flight controller
  with a microSD card for the logs.
- Vehicle: Copter. The Plane and QuadPlane parts apply only to a later Plane
  airframe. At the date of this book, the fleet has no Plane airframe.
- Date: 2026-12-24.

Stock ArduPilot behaviour is not in this book. For it, refer to the
[Copter documentation](https://ardupilot.org/copter/) and to the
[Copter parameter list](https://ardupilot.org/copter/docs/parameters.html).

## How to read this book

- A WARNING tells you about a risk of injury or death. A CAUTION tells you
  about a risk of damage to the aircraft or its equipment. A warning or a
  caution comes before the step that it applies to.
- Text in `this font` is exact. It is a parameter name, a value, a command, a
  file path, or a message that the autopilot sends. Do not change it.
- `<n>` in a message or a name shows a number that changes. For example,
  `MAVn_OPTIONS` is `MAV1_OPTIONS`, `MAV2_OPTIONS` and so on.
- `MAV_CC_PORT`, `MAV_ADSB_PORT` and `MAV_PAY_PORTS` use port numbers.
  The port number is n for SERIALn, and 20 + n for the network port NET_Pn.
  For example, SERIAL2 is 2 and NET_P1 is 21.
- "The owner" is the person who approves the decisions for the Vortex fleet.
  Decision numbers (for example D-97, S-59 or F-16) refer to the owner
  decisions and work items of the Vortex project.

## Source documents

This book uses these documents and the code that they name. If this book and
the code do not agree, the code is correct. Tell the firmware team.

| Document | Subject |
|---|---|
| [VORTEX.md](../../../VORTEX.md) | Branches, tags, merge rules, build to aircraft |
| [README.md](../../../README.md) | The fleet firmware, the Vortex parameters, the tests |
| [COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md) | The companion interface |
| [AP_BuildIdentity README](../../../libraries/AP_BuildIdentity/README.md) | The build identity |
| [companion_setup README](../../../Tools/ros2/companion_setup/README.md) | Companion computer setup |
| [radio_signing_bench.md](../../../Tools/ros2/companion_setup/radio_signing_bench.md) | Signed MAVLink through a telemetry radio |

The aircraft setup files are not in this repository. They are in the
drone-setup repository, in the autopilot-setup folder. The drone-setup
repository is a private repository on GitLab only (owner rulings S-84 and
S-95). Before 2026-12-18 it was the firmware folder of the
vortex-ap-firmware project. [Chapter 3](03-from-build-to-aircraft.md)
describes the files.
