# 8. Logs and troubleshooting

[Contents](README.md) | Previous: [7. Safety and operating rules](07-safety-and-operating-rules.md) |
Next: [9. Parameter reference](09-parameter-reference.md)

## Where the logs are

The Cube Orange+ writes its logs to the microSD card, in the folder
`/APM/LOGS`. The Lua scripts are in the folder `/APM/scripts` on the same
card.

- Both aircraft set `LOG_FILE_DSRMROT` 1. Thus each flight has its own log
  file.
- Both aircraft set batch IMU logging (`INS_LOG_BAT_MASK` 1) for the first
  flights. The data sets the harmonic notch filter.
- To log while the aircraft is disarmed, set `LOG_DISARMED` to 1.

To get the logs, use the log download function of the ground station. On
SENTINEL with the canopy closed, the SENTINEL record names a log tool on the
companion computer.

### A fix in the log list

In upstream ArduPilot 4.7.3, the log list can show logs that do not exist,
with size 0 and time 0. This occurs after the oldest logs were removed. In
this build, the log list starts at the oldest log that exists.

## Vortex log messages

| Message | Contents | More information |
|---|---|---|
| `VBLD` | The build identity: dirty flag, hash state, image size, full commit, image SHA-256 | [Chapter 2](02-versions-and-build-identity.md#the-vbld-log-message) |
| `LDET` | The upstream land detector message. This build adds the flag GROUND_CONTACT_MAYBE, bit 11 (2048) of the field `Flags`. It is set while the autopilot relaxes the horizontal controller after a ground contact | [Chapter 7](07-safety-and-operating-rules.md#the-land-detector-after-a-fast-touchdown-f-16) |

In upstream 4.7, bit 8 of `LDET` `Flags` has two uses: a large angle error
or a large lean demand. This build does not change bit 8.

History: the maintenance window (S-100, S-111, S-118, S-119), the parameter
write ban (S-89) and the DDS authority protocol (S-81, S-112: request,
grant, session, waiting request, trust latch) were replaced by S-121..S-126
on 2026-12-21. The log message VXMW and the texts of the window, the
authority and the lock-out are not in this build.

The MAVLink gripper writes the upstream gripper events (grab and release)
when it sends a command to the board.

When you give a log to the firmware team, also give the `VBLD` data. It
tells them which build made the log.

## Vortex messages and remedies

The autopilot sends these Vortex messages as STATUSTEXT. The table also has
some upstream messages that the Vortex setup makes important.

### Arming

| Message | Cause | Remedy |
|---|---|---|
| `PreArm: MAV<n> unsigned, SERIAL<p> not exempt port` | With a signing key, channel MAV<n> on port SERIAL<p> accepts unsigned messages, and the port is not declared | [Chapter 4](04-arming.md#what-to-do-when-the-check-fails) |
| `PreArm: MAV<n> unsigned, NET_P<p> not exempt port` | The same, for the network port NET_P<p> | [Chapter 4](04-arming.md#what-to-do-when-the-check-fails) |
| `PreArm: Cloud: launch not authorised` | `VDCA_ENABLE` is not 0 and no 3001 window is open | The station sends 3001. A pilot arms with the sticks. At take-back, the station writes `VDCA_ENABLE` 0 |
| `PreArm: Scripting: loaded CRC incorrect want: 0x<value>` | The scripts are not the pinned set | [Chapter 4](04-arming.md#the-script-checksum-pin) |
| `PreArm: Scripting: SD scripts refused, restart` | The pin is correct now, but it was wrong when the scripts started | Reboot |
| `Lua: SD scripts refused: <found> want <wanted>` | The scripts on the microSD card are not the pinned set. None of them runs | [Chapter 3](03-from-build-to-aircraft.md#how-to-approve-a-script) |
| `Arm: Companion selected GUIDED` | The companion selected GUIDED. The sticks and switches cannot arm in it | [Chapter 5](05-companion-control.md#companion-selected-guided) |
| `No MAVLink signing key: links are not protected` | A vehicle with a companion port has no signing key. It does not stop an arm | Set a key on the aircraft and on each station |
| `PreArm: Baro: not healthy` | A barometer gives no healthy data | Wait some seconds. If the message stays, do not fly. Examine the barometer |
| `Baro<n>: late calibration` | A barometer without data at boot got its calibration later | Nothing. The aircraft can arm when the other checks pass |
| `Disarm: rudder disarm disabled` | A stick disarm with `ARMING_RUDDER` not 2 | Set `ARMING_RUDDER` 2 on the ground. In flight, use the station |
| `PreArm: Mode requires mission` | Ranger: the SA switch is down (AUTO) and no mission is loaded | Put the SA switch up (LOITER) |

### Build identity

| Message | Cause | Remedy |
|---|---|---|
| `Build <commit> img <hash>` | The image hash is done | Compare with the admitted build |
| `Build <commit> dirty img <hash>` | The build came from a changed work tree | Do not fly. The staff console does not admit a dirty build |
| `Build <commit> img hash failed` | The image hash failed | Do not fly. Tell the firmware team |

### Cloud arming lock

| Message | Cause | Remedy |
|---|---|---|
| `Cloud arming authorisation loaded` | The script started | Nothing |
| `Cloud arming lock cleared at boot` | `VDCA_ENABLE` was not 0 at boot | The station applies the cloud session again |
| `Cloud: arming lock on` | `VDCA_ENABLE` changed to a value other than 0 | The station confirms `VDCA_STATE` 1 |
| `Cloud: arming lock off` | `VDCA_ENABLE` changed to 0 | Nothing |
| `Cloud: launch authorised` | A valid 3001 opened a 5-second window | Arm within 5 seconds |
| `VDCA not started: <error>` | The script could not start. Arming is not changed | Tell the firmware team. Cloud launches are not possible |
| `VDCA: arming unaffected, cloud launch refused` | Follows the message above | As above |
| `VDCA: <error>` | A Lua error. While `VDCA_ENABLE` is not 0, arms stop | Tell the firmware team |

If the station gets DENIED for a 3001, examine these items:

1. `VDCA_ENABLE` is not 0.
2. The station sends on a signed link, not on USB.
3. Bit 0 of the `MAVn_OPTIONS` of that link is clear.
4. The sender system ID is `MAV_GCS_SYSID`.
5. The target system and param1 are the `MAV_SYSID` of the aircraft.

If the station gets no answer, the script does not run. Make sure that
`SCR_ENABLE` is 1.

### Failsafes in a landing

| Message | Cause | Remedy |
|---|---|---|
| `Fence Failsafe - Continuing Landing` | A fence breach came in a landing, and `FS_OPTIONS` bit 3 is set. The aircraft continues to land | Examine the landing place. Take control if it is not safe |
| `Dead Reckoning Failsafe - Continuing Landing` | The aircraft has no GPS position in a landing. It continues to land in LAND | Take control. The aircraft can drift with the wind |
| `Terrain Failsafe - Continuing Landing` | Terrain data is missing in a landing. The aircraft continues to land in LAND | Monitor the landing |

### Restricted links

| Message | Cause | Remedy |
|---|---|---|
| `MAV<n>: restricted source, <count> refused` | A restricted source on link MAV<n> sent `<count>` messages or commands that it may not send, since the last message. The autopilot did not act on them. On the companion link these are, for example, an item that is not on its permitted list, a fence change, RC input, a setpoint or an arm | Find the program that sends them. Do the work from the signed station or USB. [Chapter 3](03-from-build-to-aircraft.md#the-limits-of-a-restricted-link) gives the lists |
| `Signing setup refused on MAV<n>` | A link that cannot change the signing key tried to set it. An example is the companion link | Set the key over USB or the signed station link. Find why the link tried it |

A program on the companion that writes a parameter that is not permitted, or
that sends RC input or a setpoint over MAVLink, causes the first message again
and again. Change the setup of that program.

### Companion control

| Message | Cause | Remedy |
|---|---|---|
| `Companion requests control` | The companion asks for control | To give control, select GUIDED. To refuse, do nothing |
| `ExtCtrl: setpoint timeout, holding` | Setpoints stopped. The vehicle holds. The companion stays in control | Monitor. Take control if necessary |
| `ExtCtrl: setpoint timeout, hold failed` | Setpoints stopped and the hold did not start | Take control at once |
| `ExtCtrl: companion lost, holding` | The heartbeat or the DDS link stopped. The vehicle holds | Take control |
| `ExtCtrl: companion lost, returning` | The heartbeat or the DDS link stopped. The vehicle returns | Monitor the return |
| `ExtCtrl: companion lost, landing` | The heartbeat or the DDS link stopped. The vehicle lands | Monitor the landing |
| `ExtCtrl: companion lost, hold failed` | The heartbeat or the DDS link stopped. No action started | Take control at once |
| `ExtCtrl: hold failed` | The cut-off switch ended the control and the vehicle could not hold | Take control at once |
| `PreArm: Companion cut-off not set (DDS_RC_CUT_CH)` | Companion control is on and no RC channel is the cut-off switch | Set `DDS_RC_CUT_CH` to the channel of the cut-off switch |
| `PreArm: Update in progress (<n> s)` | The companion installs an update (S-150). `DDS_UPD_LOCK` is above 0 | Wait for the end of the install. If no install runs, set `DDS_UPD_LOCK` to 0 |
| `Update lock expired` | The time of the update lock ended. The aircraft can arm | Make sure that the install is complete before the flight |
| `Update lock cleared` | A link wrote 0 to `DDS_UPD_LOCK`, or the autopilot cleared the lock after a watchdog reset in flight. The aircraft can arm | Nothing, but examine the log after a reset |
| `Guided segment: ended, failsafe` | A failsafe or the fence flies the mission. The companion segment ended, and the mission continues | Monitor the aircraft |
| `PreArm: Companion cut-off channel has no input` | The receiver gives no value on the cut-off channel | Examine the receiver and the channel number in `DDS_RC_CUT_CH` |
| `DDS: Control request : SENT` | The companion asked for control. The text went to the station | Select GUIDED to give control |
| `DDS: Control request : TOO SOON` | The companion asked again within 10 s | Nothing |
| `DDS: service reply dropped` | A DDS service answer was lost | The companion calls the service again |

If the companion gets topics but no service answers, its ROS 2 node does not
use Fast DDS. The node must use `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.

If the companion does not fly the aircraft, examine these items:

1. The aircraft is armed.
2. The aircraft is in GUIDED, or in a companion segment of a mission.
3. The RC cut-off switch is off.
4. The companion sends its heartbeat.

The field `reason` of the DDS topic `/ap/control_status` tells why the
control ended ([chapter 5](05-companion-control.md#what-ends-the-control)).

### Missions

| Message | Cause | Remedy |
|---|---|---|
| `Mission upload timeout, mission not changed` | An upload stopped | Upload again |
| `Mission item <n> refused, mission not changed` | An item was not accepted | Correct the item and upload again |
| `No memory for upload, mission not changed` | No memory for the new items | Upload a shorter mission |
| `Mission file refused, mission not changed` | A mission file over FTP was not complete or not correct | Upload again |
| `Auto mission changed, no item <n>, stop at target` | The new mission has no item with the present number | Select an item, or change the mode |

### Gripper

| Message | Cause | Remedy |
|---|---|---|
| `Gripper load releasing` or `Gripper load grabbing` | The command went to the board | Wait for the answer |
| `Gripper load released` or `Gripper load grabbed` | The board accepted, or the state was already correct | Nothing |
| `Gripper: payload board refused (<n>)` | The board did not accept | Examine the board. The state is unknown |
| `Gripper: no answer from payload board <n>` | No answer to the command in 3 seconds, or an earlier answer was lost. Refer to [chapter 6](06-payload-and-plane-guided.md#how-the-autopilot-pairs-the-answers-f-9b) | Examine the board and its link. Do not assume a release |
| `Gripper: no link to payload board <n>` | No heartbeat from the board since boot | Examine the wiring, `MAV_PAY_PORTS`, `GRIP_MAV_COMPID` and the board's system ID |
| `Gripper: payload board <n> link busy` | No space on the link | Send the command again |

### Plane and QuadPlane segments

Refer to [chapter 6](06-payload-and-plane-guided.md#segment-messages).

### Other

| Message | Cause | Remedy |
|---|---|---|
| `VectorNav: invalid position rejected` | A VectorNav external AHRS sent a bad position. The autopilot ignored it. The message comes at most one time in 5 seconds | Examine the VectorNav unit and its wiring |
| `Aeron: invalid data rejected` | An Aeron external AHRS sent a frame with a correct checksum and a value that is not finite or is out of range. The autopilot dropped the full frame. The message comes at most one time in 5 seconds | Examine the Aeron unit and its wiring |
| `Min Alt fence enabled (auto enable)` | A fence floor is set. The aircraft climbed above it | Do not descend below the floor by hand. Land with LAND or RTL. Then remove the floor. Refer to [chapter 7](07-safety-and-operating-rules.md#the-fence-floor-rule) |

## Common problems

### The aircraft does not arm

1. Read all `PreArm:` messages in the ground station.
2. Find each message in the tables above.
3. Do the remedy.
4. If the message is not in this book, refer to the ArduPilot documentation.

### The aircraft does not disarm after the landing

Refer to [chapter 7](07-safety-and-operating-rules.md#the-land-detector-after-a-fast-touchdown-f-16).
Give the log to the firmware team. In the `LDET` messages, look at bit 11
(the ground contact) and at bit 1 (a possible landing).

### The build identity is not the admitted build

Do not fly. Load the admitted image again. Refer to
[chapter 2](02-versions-and-build-identity.md#how-to-identify-the-build-on-an-aircraft).

### Ranger telemetry shows only heartbeats

The Ranger record shows that the TELEM1 stream rates were once 0 after a
reboot. To correct this, do these steps:

1. Apply ranger-cube.parm again.
2. Reboot. The stream rates apply at boot.
