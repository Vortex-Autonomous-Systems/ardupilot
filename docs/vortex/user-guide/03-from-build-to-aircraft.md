# 3. From build to aircraft

[Contents](README.md) | Previous: [2. Versions and build identity](02-versions-and-build-identity.md) |
Next: [4. Arming](04-arming.md)

This chapter is for the staff who prepare and admit an aircraft.

## Owner control of aircraft changes

WARNING: A firmware load, a parameter write or a script upload on a real
aircraft is a controlled step. Get the approval of the owner before each
step on a real aircraft. The setup records require this approval for each
step on the aircraft.

WARNING: Do the first power-up of a new setup on the bench, with the
propellers removed.

## Overview

[VORTEX.md](../../../VORTEX.md) gives the steps from a build to an
aircraft:

1. Build the firmware for the aircraft model. Use the fleet branch or the
   branch of the model.
2. Prepare the aircraft: parameters, behaviours, RC switches and scripts.
3. Record what the cloud needs to recognise the build: the build identity,
   the script checksums, the keys and the identity of the aircraft.
4. Admit the firmware for that model in the staff console.

Release signing is not in this process yet. It comes later.

## Get the firmware image

Use the Cube Orange+ image from a green run of the `vortex release image`
CI workflow, on the commit of the build. This is the configuration that
flies. [Chapter 2](02-versions-and-build-identity.md#release-images) tells
you how to get and check the image.

CAUTION: Do not use an image from the `cube` job of the `test dds` CI
workflow. That image was never the image of its commit.

## Load the firmware

The image file for a ground station is `arducopter.apj`. You can load it
with a ground station or with `Tools/scripts/uploader.py` over the USB port
of the Cube.

| Aircraft | How to get a USB connection |
|---|---|
| SENTINEL | With the canopy closed, the Cube USB port is not available. The SENTINEL record names the maintenance tools on the companion computer (from the companion project) for a firmware load through the Raspberry Pi |
| Ranger | Use the Cube's own USB port. The MK15 datalink carries only approximately 0.25 KB/s to the aircraft. A firmware load through it takes approximately 2 hours |

CAUTION: Use a USB cable with data lines. On Ranger, a cable without data
lines gave USB power to the Cube but no data connection.

The parameters stay in the Cube after a firmware load. After a load from
ArduPilot 4.6 to 4.7, ArduPilot converts the old parameter names and units.
The Ranger record shows that staff checked each converted value against
the backup.

## The aircraft setup files

The setup files are not in this repository. They are in the drone-setup
repository, in its folder autopilot-setup. The drone-setup repository is a
private repository on GitLab only (owner rulings S-84 and S-95). Before
2026-12-18 it was the folder firmware of the vortex-ap-firmware project.

CAUTION: Item F-25 corrects values of the setup files, in the drone-setup
repository (owner ruling S-94). The tables in this book show the files
before those corrections. Read the values from the files of the drone-setup
repository, not from this book.

| File or folder | Contents |
|---|---|
| params/sentinel-cube.parm | SENTINEL parameters, with the reason for each value |
| params/ranger-cube.parm | Ranger parameters, with the reason for each value |
| params/backups | Full parameter dumps of each Cube, before and after each setup step |
| scripts | The Lua scripts for the folder APM/scripts on the microSD card |
| tools/cube.py | Apply, dump, set, reset, reboot and script upload, over USB or a MAVLink link |
| tools/cube_raw.py | The same tasks over a raw Windows COM port, used for Ranger through the MK15 |
| docs/CUBE_SETUP.md | SENTINEL: setup decisions and the record of the work on its Cube |
| docs/RANGER_SETUP.md | Ranger: hardware, decisions, radio layout, failsafes, battery, setup procedure, status |

## Apply the setup to SENTINEL

CAUTION: The reset command sets all parameters to their default values.
After a reset, the calibrations are necessary again.

Do these steps from the autopilot-setup folder. COM9 is an example port.

1. Install the Python packages from tools/requirements.txt.
2. Reset the parameters to their defaults and reboot:
   `python tools/cube.py -p COM9 reset`.
3. Apply the file: `python tools/cube.py -p COM9 apply params/sentinel-cube.parm`.
4. Reboot: `python tools/cube.py -p COM9 reboot`.
5. Apply the file again. Some parameters appear only after a reboot.
6. Upload the scripts lights.lua, profiles.lua and endurance.lua with the
   `upload` command.
7. Reboot. This is necessary when a script adds parameters.
8. Dump the parameters into params/backups with the `dump` command.
9. Do the calibrations that the file cannot carry: accelerometer, compass,
   radio and ESCs. docs/CUBE_SETUP.md records how.

For the fleet firmware, SENTINEL also needs the companion-link parameters.
The file sets them: MAV5_OPTIONS 16385, `MAV_CC_PORT` 21 and
`MAV_ADSB_PORT` -1. On SENTINEL, MAV5 is the channel of the network port
NET_P1.

CAUTION: Write `MAV_CC_PORT` before or together with the pairing of the
signing key. If not, the pre-arm check fails, as designed.

## Apply the setup to Ranger

Do these steps from the autopilot-setup folder. Ranger connects through the
upgrade port of the MK15 handheld. COM11 is the port on the development PC.

1. Dump the Cube parameters into params/backups.
2. Upload batt_soc.lua to `/APM/scripts/batt_soc.lua` on the Cube.
3. Apply params/ranger-cube.parm.
4. Reboot.
5. Apply the file again. Some groups (FFT, battery script, gripper) appear
   only after a reboot.
6. Reboot.
7. Read the status. Make sure that no sensor is unhealthy.
8. Check each MK15 control, one at a time, with the RC snapshot command.
9. Do the calibrations if the hardware changed.
10. Dump the result into params/backups. Compare it with ranger-cube.parm.

docs/RANGER_SETUP.md section 8 gives the full procedure. It includes the
battery voltage calibration, the ESC calibration and the motor test.

CAUTION: The payload-drop board accepts messages from the Cube only if they
have its own system ID. Set the `MAV_SYSID` of the board to 2 in the same
step as the Cube. Then reboot the board. If not, the board ignores the Cube
and never becomes ready.

## MAVLink signing and declared ports

The ground station provisions the signing key. The radio bench checklist
provisions it over USB from the staff console, then reboots the aircraft.
After this, each MAVLink channel except channel 0 (USB) drops unsigned
messages, unless the channel accepts unsigned messages.

A channel accepts unsigned messages when bit 0 of its `MAVn_OPTIONS` is set.
With a signing key, such a channel must be on a declared port. If not, the
aircraft does not arm. [Chapter 4](04-arming.md#the-signing-exemption-check)
describes the check.

| Device | Declaration |
|---|---|
| Companion computer | `MAV_CC_PORT` = its port. Set bits 0 and 14 of its `MAVn_OPTIONS` (16385) |
| MAVLink 1 ADS-B receiver | `MAV_ADSB_PORT` = its port. Set bit 0 of its `MAVn_OPTIONS` |
| Payload board | Add its port to `MAV_PAY_PORTS`. Set bit 0 of its `MAVn_OPTIONS` |

CAUTION: A declared port accepts unsigned commands, within the limits of a
restricted link. Declare a port only for a device that is installed in the
airframe.

For a telemetry radio, do the
[radio signing bench checklist](../../../Tools/ros2/companion_setup/radio_signing_bench.md)
one time for each radio model and radio firmware version.

## The script checksum pin

`SCR_LD_CHECKSUM` pins the set of Lua scripts on the aircraft. Its value is
the XOR of the CRC32 of each loaded script, masked to 23 bits. The set
includes `vortex_cloud_arm_auth.lua` from the Cube image and the scripts on
the microSD card. Use `Tools/scripts/crc32.py` for the CRC32 values.

- If a script is added, changed or removed, the aircraft does not arm. The
  pre-arm message is `PreArm: Scripting: loaded CRC incorrect want: 0x<value>`.
- Calculate the pin again after each script change, in the image or on the
  card.
- Keep `SCR_RUN_CHECKSUM` at -1. Then a script that stops does not block
  arming.

For example, the Ranger file sets `SCR_LD_CHECKSUM` 837031. This is the
cloud arming lock script of the fleet image XOR batt_soc.lua.

## SENTINEL and Ranger

| Item | SENTINEL | Ranger |
|---|---|---|
| `MAV_SYSID` | 1 (the default; the file does not set it) | 2, unique beside SENTINEL on one station |
| `MAV_GCS_SYSID` | Not set in the file | 255 |
| TELEM1 | Skydroid G20 air unit, MAVLink 2 at 115200 | SIYI MK15 air unit, MAVLink 2 at 115200 |
| TELEM2 | Raspberry Pi 5, PPP at 921600 (DDS and MAVLink) | Payload-drop board, MAVLink 2 at 115200 |
| GPS2 port | STM32 lights controller, MAVLink 2 | Not used |
| SERIAL5 | ADS-B receiver, not exempt from signing | Not used |
| Signing exemption | `MAV_CC_PORT` 21 (NET_P1), MAV5_OPTIONS 16385 | None: `MAV_CC_PORT` -1, `MAV_ADSB_PORT` -1, MAV3_OPTIONS 0 |
| DDS | `DDS_ENABLE` 1, `DDS_RC_CUT_CH` 9, `DDS_LOSS_ACT` 0 (hold) | `DDS_ENABLE` 0 |
| Flight modes | LOITER in all six positions; profiles.lua sets Tripod, Normal or Sport speeds | LOITER, POSHOLD (wide middle band), AUTO |
| Buttons | Brake, Smart RTL, Land, lights | RTL, Land, Brake, Smart RTL (latched type) |
| Gripper | Not set in the file | `GRIP_TYPE` 1 (servo) on SERVO13, read by the drop board; RC7 switch |
| Stick arm and disarm | `ARMING_RUDDER` not set in the file (Copter default 2) | `ARMING_RUDDER` 2 |
| `SCR_LD_CHECKSUM` | Not set in the file | 837031 |
| `NTF_BOOT_TUNE` | 1 (Vortex tune) | 1 (Vortex tune) |
| Fence | `FENCE_ENABLE` 0, `FENCE_RADIUS` 300 | `FENCE_ENABLE` 0 |
| Camera and gimbal | The companion is the MAVLink camera and gimbal | `CAM1_TYPE` 0, `MNT1_TYPE` 0 |

The Ranger drop board gets the servo output from the `MAV3_RC_CHAN` stream.
Thus it operates also with signing on. The restricted payload port
(`MAV_PAY_PORTS`) is for a later step.

## The airframe gate test

Before the props-off bench, the fw-e2e airframe job runs the autotest
`VortexAirframeParameters` with the parameter file of the aircraft. The test
does these checks in SITL:

- The file loads two times, with a reboot between. No parameter is unknown
  and no value is refused.
- `MAV_GCS_SYSID` is 255, and `MAV_SYSID` is the value in the admission
  record.
- `SCR_LD_CHECKSUM` pins the script set of the aircraft, and
  `SCR_RUN_CHECKSUM` is -1.
- The RC emergency stop policy of the aircraft is correct (S-59). Policy
  "switch" needs an RC switch for the motor emergency stop. Policy "none"
  needs no RC switch that stops the motors or disarms, and `ARMING_RUDDER` 2.
- With a gripper: `GRIP_AUTOCLOSE` 0, `FS_OPTIONS` bit 5 clear, and
  `FLIGHT_OPTIONS` bit 2 clear. An RC gripper switch needs an owner decision.
- The pre-arm checks pass with the script set and a signing key.
- With the cloud lock on, the sticks arm and disarm under signing.
- With policy "none", the forced disarm from the signed station stops the
  motors.

Item F-26 changed this test for an airframe file with script parameters or
with a battery sensor that SITL cannot simulate, for example the SENTINEL
file. The test now reads a script parameter after the scripts loaded. It
replaces the battery monitor type in the simulated vehicle only. This
change has not run at the date of this book: the next fw-e2e airframe job
is its first run.

The test runs in SITL on a generic quad. It does not fly the vehicle. It
is not a bench test.

After the gate passes, the props-off bench on the aircraft comes next. The
owner approves it first. Then a flight card comes. The props-off bench gate
and the flight card do not exist yet as gates of the system
([chapter 10](10-limits-and-pending-changes.md)).

## Record and admit the build

In the staff console, record these items:

1. The build identity from `@SYS/build.json`. Refer to
   [chapter 2](02-versions-and-build-identity.md#the-build-identity).
2. The script checksums, for example the CRC of `vortex_cloud_arm_auth.lua`.
3. The keys.
4. The identity of the aircraft, with its `MAV_SYSID`.

Then admit the firmware for that model.
