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
| SENTINEL | With the canopy closed, the Cube USB port is not available. The companion computer loads the firmware through its MAVLink link (OTA, decision U-5). The companion link can reboot the Cube into the bootloader while the aircraft is disarmed. The tools come from the companion project |
| Ranger | Use the Cube's own USB port. The MK15 datalink carries only approximately 0.25 KB/s to the aircraft. A firmware load through it takes approximately 2 hours |

CAUTION: Use a USB cable with data lines. On Ranger, a cable without data
lines gave USB power to the Cube but no data connection.

CAUTION: Do not install the boot loader of CubeOrangePlus-ODID on a CubeOrangePlus:
it has the board id 11063 and refuses our image. The boot loader of our board has
the board id 1063.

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

## Set up Remote ID

Remote ID sends the identity and the position of the aircraft by radio. A
separate module on the CAN bus sends the signal. It is off by default.

CAUTION: This book does not give the law of a country. The owner names the
countries. Ask a person who knows the rules before you select a setup.

| Setup | `DID_ENABLE` | `DID_CANDRIVER` | `DID_OPTIONS` |
|---|---|---|---|
| Off | 0 | 0 | 0 |
| On, with a warning only | 1 | 1 | 0 |
| On, and a missing part refuses the arm | 1 | 1 | 1 |

CAUTION: Do not connect a Remote ID module to a serial port. On this aircraft the
autopilot refuses its messages.

To set it up, do these steps. Remove the propellers first.

1. Connect the DroneCAN module to the CAN bus of the aircraft.
2. Write the parameters of the setup from the ground station.
3. Reboot the aircraft.
4. Enter the ID of the aircraft in the ground station. The ground station sends it
   to the aircraft all the time, because the aircraft does not keep it.
5. Make sure that the text `ODID: all data OK` comes, or that no `ODID:` text
   comes for 1 minute.
6. With a receiver, make sure that the signal has the correct ID and position.
7. Disconnect the module. Make sure that the text `ODID: lost transmitter` comes.
8. Connect the module again.

Do not set bit 2 (value 4) of `DID_OPTIONS`. It has no effect in this firmware.

This setup did not operate with a real module yet. The bench test comes first
([chapter 10](10-limits-and-pending-changes.md#items-not-measured-on-hardware)).

## The limits of a restricted link

The autopilot gives each link a class. A link that does not check
signatures is a restricted link.

| Link | The autopilot accepts |
|---|---|
| The companion link (`MAV_CC_PORT`, or bit 14 of its `MAVn_OPTIONS`) | Only the items of its permitted list (below) |
| A link with bit 0 of its `MAVn_OPTIONS` that is not a declared port | Parameter read, message stream requests, mission download, fence download |
| A payload port | Refer to [chapter 6](06-payload-and-plane-guided.md#the-rules-of-a-payload-port) |
| The ADS-B port | ADS-B traffic only |

A sender with component ID 191 to 194 has the rules of the companion link
on each link, USB included.

The companion link has a list of permitted items (owner ruling R1 of
2026-12-23, in the fleet since `0ecdbdd169`). The autopilot refuses each other
item.
[Chapter 5](05-companion-control.md#the-companions-mavlink-link) gives the
list. The companion link cannot do these things:

- write a parameter that is not permitted, or write while armed (but the
  value 0 of `DDS_UPD_LOCK`);
- upload, change, clear or enable the fence;
- approve a script, or stop or restart the scripts;
- change the signing key;
- arm, force a disarm, take off, or send a flight command or a setpoint;
- replace a mode of the pilot, the ground station or a failsafe;
- start a motor, or use a switch function, the safety switch, flight
  termination or the parachute;
- give RC input.

The companion flies the aircraft through DDS only
([chapter 5](05-companion-control.md)). It gets control only while a fence
that limits the distance is on. A person sets the fence and switches it on
([chapter 5](05-companion-control.md#the-fence-that-the-companion-needs)).

Obey these rules:

- Do not set bit 0 of `MAVn_OPTIONS` on the link of the ground station. A
  link that had bit 0 stays restricted until the next reboot.
- Do not use component ID 191 to 194 for a ground station tool.
- Write parameters and the fence from the signed ground station or over
  USB.

When a restricted link sends a thing that it may not send, the autopilot
sends the message `MAV<n>: restricted source, <count> refused`. The
message comes at most one time in 5 seconds for each link.
[Chapter 8](08-logs-and-troubleshooting.md#restricted-links) gives the
remedy.

History: the maintenance window for the companion link (S-100, S-111,
S-118, S-119) was replaced by S-121 on 2026-12-21. The command
MAV_CMD_USER_5 and the log message VXMW are not in this build.

## The script checksum pin

`SCR_LD_CHECKSUM` pins the set of Lua scripts on the aircraft (owner ruling
R5, in the fleet since `0ecdbdd169`). Its value is the sum of (CRC32 + 1) of each loaded
script, modulo 2^32, then the lowest 23 bits. The set is the scripts on the
microSD card. The Cube image has no script since 2026-12-24.

Each value from before 2026-12-24 is wrong now, for one of these reasons:

- The oldest builds used an XOR.
- Later values included the script of the cloud arming lock, which was in
  the Cube image.

Calculate the value again from the scripts on the card. For an aircraft with
no script, the value is 0.

- With a value that does not agree, no script of the microSD card runs and
  the aircraft does not arm ([chapter 4](04-arming.md#the-script-checksum-pin)).
- With `SCR_LD_CHECKSUM` -1 there is no check. An aircraft with a companion
  link and with scripting on does not arm then (in this tree, gate pending).
  With no script on the card, set the value 0.
- With a pin, a script can load modules only from the firmware (ROMFS). The
  Cube image has no module. Thus a pinned script cannot use `require`.
- Keep `SCR_RUN_CHECKSUM` at -1. Then a script that stops does not block
  arming.

WARNING: With no pin, a script that the companion copies can run, and a
script has full vehicle rights. Set the pin before the first flight.

CAUTION: The pin has 23 bits. It finds faults. It is not a signature.
A signed script list is a later step.

The values 3762945 (SENTINEL) and 3877131 (Ranger) of an earlier edition
included the script of the lock. Do not use them. The drone-setup repository
gives the values of the aircraft.

CAUTION: Write the new value at the same time as you load this build. With
the old value no script of the microSD card runs, and the aircraft does not
arm.

### How to approve a script

Do these steps with the aircraft disarmed:

1. Get the script file. Read it and make sure that it is the admitted file.
2. Let the companion copy it into the folder /APM/scripts, or copy it from
   the ground station.
3. Read the file back from the aircraft.
4. Calculate the pin from the scripts of the set:

```bash
python3 - script1.lua script2.lua <<'END'
import sys, zlib
total = 0
for name in sys.argv[1:]:
    data = open(name, 'rb').read()
    total += (zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF) + 1
print(total & 0x007FFFFF)
END
```

5. Write the value to `SCR_LD_CHECKSUM` from the ground station or over USB.
   The companion cannot write it.
6. Reboot the autopilot.
7. Make sure that no `Lua: SD scripts refused` text comes and that the
   pre-arm checks pass.
8. Record the script checksums in the staff console.

Use files with the same line ends as on the aircraft. A change of the line
ends changes the value.

## After the first installation of this build

A copy of the storage now holds zeros in place of the MAVLink signing key.
Old flight logs, backups and crash dumps hold the old key. Do these steps
one time for each aircraft:

1. Set a new MAVLink signing key on the aircraft and on each ground station.
2. Make sure that the signed link operates.
3. Delete the old backup files APM/STRG_BAK/*.bak on the microSD card.
4. Delete APM/crash_dump.bin on the microSD card, if it is there.
5. Do not give old flight logs to other persons.

A backup file restores the parameters, not the key. A crash dump can hold
the key. Read it only over USB (`@SYS/crash_dump.bin`). The autopilot does
not copy it to the microSD card.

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
| `SCR_LD_CHECKSUM` | In the drone-setup repository | In the drone-setup repository |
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
- The sticks arm and disarm under signing.
- With policy "none", the forced disarm from the signed station stops the
  motors.

Item F-26 changed this test for an airframe file with script parameters or
with a battery sensor that SITL cannot simulate, for example the SENTINEL
file. The test now reads a script parameter after the scripts loaded. It
replaces the battery monitor type in the simulated vehicle only. At the
date of its commit, this change did not run. Its first run is the fw-e2e
airframe job.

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
2. The script checksums: the CRC32 of each script on the microSD card.
3. The keys.
4. The identity of the aircraft, with its `MAV_SYSID`.

Then admit the firmware for that model.
