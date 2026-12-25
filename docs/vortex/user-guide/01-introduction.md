# 1. Introduction

[Contents](README.md) | Next: [2. Versions and build identity](02-versions-and-build-identity.md)

## What the fleet firmware is

The Vortex fleet firmware is the flight controller firmware of the Vortex
aircraft. It is ArduPilot `Copter-4.7.3` plus the Vortex commits. The branch
is `vortex/fleet-4.7`. GitHub and GitLab always show the same commit of this
branch.

This book describes the next version after fleet commit f22d5ac267 of the
branch `vortex/fleet-4.7`. The fleet has steps 2 and 3 since commit
0ecdbdd169: the items F-18 to F-22, F-26 and the fault tests of F-24. Step 1
(fleet commit abf4282edf) is fleet commit 810072ac39 plus F-17, F-23, F-11,
the test part of F-26, F-29 and F-30. Fleet commit 810072ac39 contains the
items F-8, F-9, F-9b, F-10, F-12, F-13, F-14 and F-16.

This build is not a release. The fleet branch takes it only after its gate
record is GREEN and the owner approves. Its gate record is not in this book.
Its new points are built, gate pending. Refer to
[chapter 10](10-limits-and-pending-changes.md#new-in-this-build).

Most aircraft models fly the same fleet build. The setup of each model goes
on the aircraft, not into the firmware. The setup is the parameters, the RC
switches and the Lua scripts on the microSD card. A model that needs a
firmware change gets its own branch `vortex/model/<name>`. At the date of
this book, no model branch exists.

The firmware does not decide if it is trusted. Vortex staff decide this in
the Vortex staff console. [Chapter 3](03-from-build-to-aircraft.md) gives the
admission steps.

## The aircraft

Two aircraft use the fleet firmware: SENTINEL and Ranger. Both are quad X
multicopters with a Cube Orange+ flight controller. The data in this table
comes from the parameter files and setup records in the drone-setup
repository ([chapter 3](03-from-build-to-aircraft.md)). Item F-25 corrects
some values of those files. This table shows the files before those
corrections.

| Item | SENTINEL | Ranger |
|---|---|---|
| Flight controller | Cube Orange+ on the ADS-B carrier board | Cube Orange+ on the CubePilot mini carrier board |
| Parameter file | sentinel-cube.parm | ranger-cube.parm |
| MAVLink system ID (`MAV_SYSID`) | 1 | 2 |
| Ground station system ID (`MAV_GCS_SYSID`) | not set in the file | 255 |
| RC and telemetry radio | Skydroid G20 (TELEM1) | SIYI MK15 (TELEM1) |
| Flight modes on the radio | LOITER in every switch position, with three speed profiles | LOITER, POSHOLD, AUTO, and buttons for RTL, LAND, BRAKE and SMART_RTL |
| Companion computer | Raspberry Pi 5 on TELEM2, PPP with DDS and MAVLink | None at this time (`DDS_ENABLE` 0) |
| Payload board | STM32 lights controller on GPS2 | Payload-drop board on TELEM2 |
| RC switch for motor emergency stop | None in the file | None (owner decision, S-59 policy "none") |
| Lua scripts on the microSD card | lights.lua, profiles.lua, endurance.lua | batt_soc.lua |
| Descent speed (`PILOT_SPD_DN`) | 1.5 m/s | 1.5 m/s (interim value, item F-16) |

[Chapter 3](03-from-build-to-aircraft.md#sentinel-and-ranger) gives more
differences.

## What the Vortex commits change

The Vortex commits add these functions to ArduPilot `Copter-4.7.3`:

- **Companion computer control over DDS.** A companion computer can fly the
  vehicle with setpoints and guided commands, only in GUIDED or in its
  mission segment. Only a person arms and selects GUIDED in flight.
  The pilot and the ground station always have priority. The companion is
  never RC input. Refer to [chapter 5](05-companion-control.md).
- **Signing exemptions only on declared ports.** With a MAVLink signing key,
  a port that accepts unsigned MAVLink must be a declared port. If not, the
  autopilot does not arm. Refer to [chapter 4](04-arming.md).
- **Remote ID.** The image can give its data to a separate module that sends the
  Remote ID signal. It is off by default. Refer to
  [chapter 3](03-from-build-to-aircraft.md#set-up-remote-id).
- **Rules for restricted MAVLink links** (item F-18). The companion has a
  list of permitted items. The autopilot refuses each other item. The
  companion cannot fly the vehicle over MAVLink. The signed ground station
  is the only fence writer (item F-11, owner decision D-97). An unsigned
  link that is not declared has a short list of the things that it can do.
  Refer to
  [chapter 3](03-from-build-to-aircraft.md#the-limits-of-a-restricted-link).
- **Payload boards on a restricted port.** A payload board (lights, drop
  release) gets a port with strict rules. A new gripper type sends
  `MAV_CMD_DO_GRIPPER` to the board. The autopilot pairs each answer of the
  board with its own command (item F-9b). Refer to
  [chapter 6](06-payload-and-plane-guided.md).
- **Companion events** (item F-13). The companion link gets the fence state
  and the crash events as two MAVLink messages. Refer to
  [chapter 5](05-companion-control.md#companion-events-f-13).
- **Land detector fix** (item F-16). After a fast touchdown, the land
  detector detects the landing. Then the automatic disarm and the stick
  disarm operate. Refer to
  [chapter 7](07-safety-and-operating-rules.md#the-land-detector-after-a-fast-touchdown-f-16).
- **One normal arm** (owner ruling of 2026-12-24). The pilot arms with the
  sticks or an RC switch. The ground station arms on its signed link, also
  for a cloud flight. The companion never arms. The cloud arming lock of
  earlier builds is gone. Refer to
  [chapter 4](04-arming.md#the-normal-arm).
- **Build identity.** The autopilot reports the full commit, a dirty flag and
  the SHA-256 of the image that runs. Refer to
  [chapter 2](02-versions-and-build-identity.md).
- **DDS topic rates for a serial link.** The IMU, time and clock topics run
  at 10 Hz, not at the upstream rates (owner decision D-50).
- **No developer failure creation on flight controllers.** The reboot
  command cannot stop the main loop, cause a panic or erase the
  parameters on a Cube.
- **Companion segments in AUTO for Plane and QuadPlane** (item F-10). Refer
  to [chapter 6](06-payload-and-plane-guided.md).
- **Vortex boot tune.** The buzzer plays the Vortex tune at boot
  (`NTF_BOOT_TUNE`).
- **Fixes for some upstream faults.** A barometer that gives no data at boot
  gets a late calibration. A VectorNav external AHRS ignores a bad position.
  An Aeron external AHRS drops a frame with a value that is not finite or
  is out of range (item F-12). The log list shows only the logs that exist.

The full list of commits of the fleet code is in the output of
`git log --first-parent Copter-4.7.3..9e8e22ea3a`. Step 1 adds F-17, F-23,
F-26, F-11, F-29 and F-30. Steps 2 and 3 add the merges of their items.

## What is not in this build

- **No ROS 2 joystick input.** The topic `/ap/joy` is not built. The
  companion cannot send RC input.
- **No developer failure creation.** The magic reboot sequences are not in
  the Cube image. SITL keeps them for tests.
- **No release signing.** Staff admit each build by hand in the staff
  console. Release signing comes later.
- **No scripts in the image.** The Cube Orange+ image has no Lua script and
  no Lua module. The scripts of the aircraft stay on the microSD card.
- **No later items.** The items F-27 (cancelled) and F-28 (closed) are not in
  this build. Refer to
  [chapter 10](10-limits-and-pending-changes.md).
- **No airframe models in simulation.** The simulator flies a generic quad,
  not a SENTINEL or a Ranger model.

## Status of the aircraft

These facts come from the records in the drone-setup repository, at the
date of this book:

- SENTINEL flies an earlier Vortex build from commit 410680d9, which has the
  tag flown/sentinel-410680d9. The SENTINEL record names a later reflash to
  `vortex/fleet-4.7`, with the companion-link parameters.
- Ranger flew stock ArduCopter 4.7.3. The owner decided (D-121) that Ranger
  flies the fleet firmware. The airframe gate test comes first, then the
  props-off bench on Ranger, then a flight card.

Thus the records show that no aircraft flies this build.
