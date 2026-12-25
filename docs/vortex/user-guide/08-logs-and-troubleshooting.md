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
| `LDET` | The upstream land detector message. This build adds the flag GROUND_CONTACT_MAYBE, bit 11 (2048) of the field `Flags`. It is set while the autopilot relaxes the horizontal controller after a ground contact. Bit 12 (4096): the descent demand permits a landing. Bit 13 (8192): the 10 s of a landing with no demand run. Bit 14 (16384): the downward rangefinders show the ground. Bit 15 (32768): a payload place stands on the ground (in this tree, gate pending). `HChg`: the change of height (m) in the landing time | [Chapter 7](07-safety-and-operating-rules.md#the-land-detector-after-a-fast-touchdown-f-16) |
| `DDSL` | The DDS link to the companion, each second while DDS runs (in this tree, gate pending). `Con`: the session is open. `Loop`: the loops of the DDS thread. `PrF`: lost topic messages. `SnF`: failed writes. `Snt` and `Ack`: the last sent and the last acknowledged message. `HbA`: the age of the heartbeat in ms (4294967295: none came). `Ctl`: the companion is in control | [COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md#the-log-record-of-the-link) |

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

### Messages of the old cloud arming lock

Owner ruling of 2026-12-24: this build has no cloud arming lock. A message
that starts with "Cloud:", "Cloud arming" or "VDCA" comes from an older
build. Read the build identity
([chapter 2](02-versions-and-build-identity.md#how-to-identify-the-build-on-an-aircraft)).

If a station reports these answers, it still has the steps of the old lock:

| Answer | Cause | Remedy |
|---|---|---|
| "Does not exist" for VDCA_ENABLE or VDCA_STATE | These parameters are not in this build | Update the station. It arms with `MAV_CMD_COMPONENT_ARM_DISARM` |
| UNSUPPORTED for the command 3001 | This build has no arm authorisation | The same |

### Failsafes in a landing

| Message | Cause | Remedy |
|---|---|---|
| `Fence Failsafe - Continuing Landing` | A fence breach came in a landing, and `FS_OPTIONS` bit 3 is set. The aircraft continues to land | Examine the landing place. Take control if it is not safe |
| `Dead Reckoning Failsafe - Continuing Landing` | The aircraft has no GPS position in a landing. It continues to land in LAND | Take control. The aircraft can drift with the wind |
| `Failsafe: landing first` | A failsafe came while the aircraft had the first signs of the ground. The aircraft finishes its landing, 13 s at most, and it does not climb in this time (in this tree, gate pending) | Stay away from the aircraft until it is disarmed |
| `Terrain Failsafe - Continuing Landing` | Terrain data is missing in a landing. The aircraft continues to land in LAND | Monitor the landing |

### The landing pad

These texts come only with `PLND_ENABLED` 1. After each text with "straight
down" the aircraft lands straight down, and it does not use the pad again in
this landing. In a payload place the texts end with "planned point": the
aircraft climbs, flies back to the planned drop point and releases there. Only
the text of the cut-off switch stays the same.
[Chapter 7](07-safety-and-operating-rules.md#the-landing-pad) gives the rule.

| Message | Cause | Remedy |
|---|---|---|
| `PrecLand: no downward rangefinder, pad not used` | It comes at the arm. The aircraft has no downward rangefinder, or it is switched off. Each landing goes straight down | Examine the rangefinder and its parameters before the flight |
| `PrecLand: pad cut off, straight down` | The cut-off switch is on | None. This is your choice |
| `PrecLand: pad too far, straight down` | The pad is farther than `PLND_LIM_DIST` (5 m by default) from the start of the landing | Start the landing nearer to the pad |
| `PrecLand: pad not in fence, straight down` | The pad, or the way to it, is outside the fence, or the pad is nearer to its edge than the margin of the fence (`FENCE_MARGIN`, 2 m by default) | Move the pad or the fence |
| `PrecLand: pad jumped, straight down` | The position of the pad changed by more than 1 m | Examine the detection of the companion. Look for a second pad |
| `PrecLand: pad time limit, straight down` | The pad stopped the descent for `PLND_LIM_TIME` (20 s by default) | Examine the wind and the pad data |
| `PrecLand: pad lost, straight down` | No pad data came for 2 s | Examine the camera and the companion link |
| `PrecLand: pad not reached, straight down` | The last part of the descent started farther than `PLND_LIM_ERR` (0.5 m by default) from the pad | Examine the landing place |
| `PrecLand: pad data not valid, straight down` | The calculated position is not a number | Tell the engineers |
| `PrecLand: no rangefinder, straight down` | The downward rangefinder operated in this landing, and then it gave no data for 1 s | Examine the rangefinder and its parameters |
| `PrecLand: stick moved, landing with no pad` | Only for a pad that moves (`PLND_OPTIONS` bit 0). The stick was moved in the landing. The aircraft goes straight down at the place that the stick selects | Over water, select a different mode at once |
| `PrecLand: no deck below, take control` | Only for a pad that moves. In the last part of the descent, the rangefinder shows 2 m more than `PLND_LIM_ALT` for 0.5 s. The aircraft continues to go down | Select a different mode at once and climb |
| `PrecLand: no touchdown, take control` | Only for a pad that moves. The last part takes too long: 1.5 times its usual time plus 5 s, 20 s or more. The aircraft misses the deck, or it is on a deck that moves too much | On the deck: disarm. In flight: select a different mode |
| `PayloadPlace: release failed, point not reached` | After a refused pad the aircraft did not reach its start height (20 s to 300 s) or the planned drop point (20 s to 60 s) in its time. It did not release the load | Examine the wind. Land with the load, or start the mission item again |
| `PayloadPlace: release failed, landed, not released` | The aircraft landed before the payload place started its release. The load is still on the aircraft. The mission stopped (in this tree, gate pending) | Disarm. Then examine the load and the gripper |

If the companion sends pad data and no text comes, but the aircraft does not
use the pad, look for `MAV<n>: restricted source, <count> refused`. The
autopilot then refuses the messages: the time is wrong, the values are wrong
or the cut-off switch is on.

### The wait at a fence

These texts come with `FENCE_ACTION` 4 only. [Chapter 7](07-safety-and-operating-rules.md#the-wait-in-brake-at-a-fence)
gives the rule.

| Message | Cause | Remedy |
|---|---|---|
| `Fence: select a mode, else return in <n> s` | The aircraft stopped at a fence and waits in BRAKE | Select a mode. The sticks do nothing in BRAKE |
| `Fence: select a mode, return in <n> s` | 60 s or 10 s are left | Select a mode, or let the aircraft return |
| `Fence: wait ended, stays in Brake, no return` | A person selected BRAKE again, or the rule was switched off in the wait | Select a mode before the battery is low |
| `Fence: no position, the return waits for it` | The position was lost in the wait. The aircraft is in ALT_HOLD and moves with the wind (in this tree, gate pending) | Fly the aircraft. If you do nothing, it waits again and returns when the position is good |
| `Fence: position good, home in <n> s, select mode` | The position is good again. The aircraft waits again in BRAKE | Select a mode, or let the aircraft return |
| `Fence: wait ended, no return` | A person moved a stick or selected a mode after the lost position, or the rule was switched off | Fly the aircraft |
| `No position: holds height, drifts. Take the stick` | The position was lost. The aircraft is in ALT_HOLD and moves with the wind (in this tree, gate pending) | Fly the aircraft |
| `No position: lands in <n> s. Take the stick` | The aircraft lands at the end of this time if no person acts | Fly the aircraft, or let it land |
| `No position for <n> s: lands here` | The landing starts, with no position | Keep persons away. A stick moves the aircraft in the landing |
| `No position: the landing continues here` | The position was lost in the last descent of a landing. The aircraft lands and moves with the wind (in this tree, gate pending) | Keep persons away. Move the aircraft with the sticks, or select ALT_HOLD |
| `Nav: position good, the landing continues` | The position is good again in the landing. The aircraft holds its place and lands | Let it land, or select a mode |
| `Nav: position good, home in <n> s, select mode` | The position is good again. The aircraft waits in BRAKE | Select a mode, or let the aircraft return |
| `Nav: position good, Brake. Select a mode` | The same, but `FENCE_BRK_WAIT` is 0: no return comes | Select a mode before the battery is low |
| `Nav: select a mode, return in <n> s` | 60 s or 10 s are left | Select a mode, or let the aircraft return |
| `Nav: return on the same way (SmartRTL)`, `Nav: straight return (RTL)` | The wait ended, and the aircraft returns | Look at the aircraft and the battery |
| `Nav: no return, landing` | A return is not possible | Keep persons away |
| `Nav: the pilot flies, no landing and no return` | A stick moved after the lost position | Fly the aircraft |
| `Nav: wait ended, stays in Brake, no return` | A stick moved in the wait, or `FENCE_BRK_WAIT` got the value 0 | Select a mode |
| `Fence: link lost, return in <n> s` | The RC link or the ground station was lost in the wait. The wait continues | Get the link back, or let the aircraft return |
| `Fence: link lost, the return continues` | A link was lost on the way back. The way does not change | Monitor the return |
| `Fence: return on the same way (SmartRTL)` | No person selected a mode in the wait | Monitor the return |
| `Fence: SmartRTL not possible` | There is no saved way: `SRTL_POINTS` is 0, the way was too long, or the position was lost before | The aircraft tries RTL. Make sure that the straight line is safe |
| `Fence: straight return (RTL)` | The battery is low, or SmartRTL is not possible | Make sure that the straight line is safe. If not, select a mode |
| `Fence: return continues, no stop` | The return met a fence. It does not stop there | Monitor the return |
| `Fence: no return, landing` | The aircraft lands: the return is not possible, or the battery needs a landing | Examine the landing place. Take control if it is not safe |

### Why the aircraft is in its mode

The aircraft sends the reason of its mode and its active failsafes as values,
each second and at each change. The ground station gets them only on a signed
link, and it can show them. No text comes with them.

| Reason (class) | What it tells | What you do |
|---|---|---|
| none (0) | The autopilot started | Nothing |
| battery_low (1), battery_critical (2) | The battery failsafe selected the mode | Monitor the return or the landing |
| fence (3) | The aircraft stopped at a fence, or it returns from a fence | [Chapter 7](07-safety-and-operating-rules.md#the-wait-in-brake-at-a-fence) |
| navigation (4) | The position estimate has a fault | Take control |
| rc_lost (5), station_link_lost (6) | A link is lost, or it was lost at the start of this mode | Monitor. Select a mode when the link is back |
| pilot_stick (7), pilot_switch (8) | The pilot changed the mode with the throttle stick or a switch | Nothing |
| station_command (9) | The ground station selected the mode | Nothing |
| companion (10) | The companion selected the mode, or the aircraft acts after the loss of the companion | Examine the message about the companion |
| mission (11), script (12) | The mission or a script changed the mode | Nothing |
| terrain (13) | Terrain data is missing | Monitor the return |
| other (14), unknown (255) | The autopilot changed the mode by itself | Read the messages |
| avoidance (15) | The ADS-B avoidance selected the mode | Monitor |

- The failsafe that changes the mode is the reason. If a second failsafe does
  not change the mode, the more serious one is the reason. For example, a low
  battery return that also loses the RC link shows battery_low.
- The reason stays while the mode stays, also after the end of the failsafe.
  The list of the active failsafes shows if the failsafe is active now.
- An active failsafe does not always change the mode. For example, `FS_OPTIONS`
  can continue a mission.
- After a fence stop, the ground station can also show the seconds to the
  return.
- If the ground station shows no reason, make sure that its link has the
  signing key.

### The position of the aircraft

These texts come only while the aircraft is armed. They are in this tree, gate
pending. The autopilot does not change the mode with these texts.

| Message | Cause | Remedy |
|---|---|---|
| `Position only estimated` | The autopilot has no good measurement of the position. An example is a lost GPS or a GPS position that it does not accept. The error of the position increases with time | Get ready to take control. Fly in ALT_HOLD if you see the aircraft. Do not start a mission or a landing at a place |
| `Position measured again` | The measurement is good for 2 s | Compare the position on the map with the place that you see. Then continue |
| `Position moved <n> m` | The autopilot changed its position by `<n>` m in one step. The aircraft did not fly this distance | Do not trust the map, the fence and RTL until you know the true place. Compare the map with the place that you see. If they are different, fly in ALT_HOLD and land |
| `Backup estimator active: <name>` | The usual estimator (EKF3) has a fault. The autopilot uses a simple one. Only Plane and Rover do this in a usual setup | End the mission. Return and land |
| `EKF3 active again` | The usual estimator operates again | Monitor. Examine the log after the flight |

A `Position moved` text can come a short time after `Position only estimated`:
the autopilot then accepted a measurement at a different place. A jammed or false
GPS signal can cause the two texts.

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
| `Companion: switch the fence on` | The companion has no control, because no fence limits the distance | To let the companion fly, set the fence to on ([chapter 5](05-companion-control.md#the-fence-that-the-companion-needs)) |
| `ExtCtrl: setpoint timeout, holding` | Setpoints stopped. The vehicle holds. The companion stays in control | Monitor. Take control if necessary |
| `ExtCtrl: setpoint timeout, hold failed` | Setpoints stopped and the hold did not start | Take control at once |
| `ExtCtrl: companion lost, holding` | The heartbeat or the DDS link stopped. The vehicle holds | Take control |
| `ExtCtrl: companion lost, holding, home in <n> s` | The heartbeat or the DDS link stopped, also in a hold that the companion selected itself. The vehicle holds, and it returns after this time (`DDS_LOSS_WAIT`) | Select a mode, or let the vehicle return |
| `ExtCtrl: fence off, holding, home in <n> s` | The same after the fence went off in a companion segment with no time limit, or in a flight of the companion in GUIDED | The same |
| `ExtCtrl: home in <n> s, select a mode` | The wait continues, and nobody acted | The same |
| `ExtCtrl: no position, the return waits for it` | The position was lost in the wait. The aircraft is in ALT_HOLD and moves with the wind (in this tree, gate pending) | Fly the aircraft. If you do nothing, it waits again and returns when the position is good |
| `ExtCtrl: position good, home in <n> s, select mode` | The position is good again. The aircraft waits again in BRAKE | Select a mode, or let the aircraft return |
| `ExtCtrl: wait ended, no return` | A person or the companion acted, `DDS_LOSS_WAIT` is 0 now, or the vehicle landed. No return comes | Monitor the vehicle |
| `ExtCtrl: battery low, returning` or `ExtCtrl: battery low, landing` | The battery failsafe came in the wait. The vehicle does not wait | Monitor the return or the landing |
| `ExtCtrl: companion lost, returning` | The heartbeat or the DDS link stopped. The vehicle returns | Monitor the return |
| `ExtCtrl: companion lost, landing` | The heartbeat or the DDS link stopped. The vehicle lands | Monitor the landing |
| `ExtCtrl: companion lost, hold failed` | The heartbeat or the DDS link stopped. No action started | Take control at once |
| `Guided segment: fence off, skipped` | The fence was off at the start of a companion segment. The mission continues with the next item | Monitor the aircraft |
| `ExtCtrl: fence off, returning` or `ExtCtrl: fence off, landing` | The fence went off in a companion segment with no time limit, or in GUIDED before the wait. The vehicle did `DDS_LOSS_ACT`, or the wait ended | Monitor the return or the landing |
| `ExtCtrl: fence off, holding` or `ExtCtrl: fence off, hold failed` | The same, but the return and the landing were not possible | Take control at once |
| `ExtCtrl: hold failed` | The cut-off switch or the fence ended the control and the vehicle could not hold | Take control at once |
| `Throttle ignored: move the stick to the middle` | The companion or the autopilot selected a mode with a throttle stick, and the stick was not in the middle since then. The aircraft holds its height (in this tree, gate pending) | Move the throttle stick to the middle. Then it acts |
| `ExtCtrl: no heartbeat from the companion` | The heartbeat stopped for `DDS_HB_TIMEOUT` while the companion did not fly the armed aircraft. The aircraft takes no action (in this tree, gate pending) | Continue in your mode. Do not give control to the companion. After the landing, examine the companion, its DDS agent and the log record `DDSL` |
| `ExtCtrl: companion heartbeat is back` | A heartbeat came after that warning | None. If the pair comes again and again, examine the link |
| `PreArm: Companion cut-off not set (DDS_RC_CUT_CH)` | Companion control is on and no RC channel is the cut-off switch | Set `DDS_RC_CUT_CH` to the channel of the cut-off switch |
| `PreArm: DDS_RC_CUT_CH is not a channel (1 to 16)` | The number of the cut-off channel is above 16 (in this tree, gate pending) | Set `DDS_RC_CUT_CH` to the channel of the cut-off switch |
| `PreArm: DDS_SP_TIMEOUT is not 1 to 1000 ms` or `PreArm: DDS_HB_TIMEOUT is not 1 to 10000 ms` | Companion control is on and this time limit is wrong (in this tree, gate pending) | Set the parameter to its default: 500 ms or 5000 ms |
| `PreArm: FENCE_BRK_WAIT is not set` | `FENCE_ACTION` is 4 and `FENCE_BRK_WAIT` is negative (in this tree, gate pending) | Load the setup file of the model |
| `PreArm: GRIP_MAV_COMPID is not 25 to 99` | `GRIP_TYPE` is 3 and the payload board has no correct id (in this tree, gate pending) | Load the setup file of the model |
| `PreArm: AVOID_OBS_DELAY is not set` | `AVOID_OBS_STOP` or `RTL_OBS_ENABLE` is 1 and the reaction time is not measured (in this tree, gate pending) | Switch the function off. Measure the time at the factory setup |
| `PreArm: Script pin not set (SCR_LD_CHECKSUM)` | The aircraft has a companion link, `SCR_ENABLE` is 1 and `SCR_LD_CHECKSUM` is -1 | Write the pin of the script set ([chapter 3](03-from-build-to-aircraft.md#the-script-checksum-pin)). With no script on the card, the value is 0 |
| `PreArm: Update in progress (<n> s)` | The companion installs an update (S-150). `DDS_UPD_LOCK` is above 0 | Wait for the end of the install. If no install runs, set `DDS_UPD_LOCK` to 0 |
| `PreArm: Update not complete (DDS_UPD_LOCK)` | An update started and is not complete. `DDS_UPD_LOCK` is 30000 (in this tree, gate pending) | Refer to [The update is not complete](#the-update-is-not-complete) |
| `Update lock refused: armed` | A link, a script or a file wrote `DDS_UPD_LOCK` while the aircraft was armed. The lock did not start (in this tree, gate pending) | Start an update only on the ground, with the aircraft disarmed |
| `Update lock expired` | The time of the update lock ended. The aircraft can arm | Make sure that the install is complete before the flight |
| `Update lock cleared` | A link wrote 0 to `DDS_UPD_LOCK`, or the autopilot cleared the lock after a watchdog reset in flight. The aircraft can arm | Nothing, but examine the log after a reset |
| `Guided segment: ended, failsafe` | A failsafe or the fence flies the mission. The companion segment ended, and the mission continues | Monitor the aircraft |
| `PreArm: Companion cut-off channel has no input` | The receiver gives no value on the cut-off channel | Examine the receiver and the channel number in `DDS_RC_CUT_CH` |
| `rejected_count` of `/ap/control_status` increases, `last_result` 5 (DENIED), directly after a short loss of the link | The aircraft refused late setpoints. This is correct | Nothing. If it occurs with no loss of the link, examine the link and the time that the companion writes |
| `rejected_count` increases with each setpoint, `last_result` 3 (INVALID) | The time in the setpoints is not the vehicle time, or a value is wrong | Examine the companion software. It must use `/ap/time`, not its own clock |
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
| `Failed to resume` | A Continue command came, but nothing is paused. The command is DENIED (in this tree, gate pending) | Examine the mode and the speed. To start the mission, select AUTO |

### Wind (Copter)

These texts are in this tree, gate pending.

| Message | Cause | Remedy |
|---|---|---|
| `Wind too strong, drifting at the lean limit` | For 5 s or more the aircraft needs more lean than its limit, and it is not at its place. The text comes at most one time in 30 s | Refer to [chapter 7](07-safety-and-operating-rules.md#a-wind-that-is-too-strong-copter) |
| `Drift ended, lean below its limit` | For 5 s the lean limit had no effect | Nothing. Monitor the wind |

### Gripper

| Message | Cause | Remedy |
|---|---|---|
| `Gripper load releasing` or `Gripper load grabbing` | The command went to the board | Wait for the answer |
| `Gripper load released` or `Gripper load grabbed` | The board accepted, or the state was already correct | Nothing |
| `Gripper: payload board refused (<n>)` | The board did not accept | Examine the board. The state is unknown |
| `Gripper: no answer from payload board <n>` | No answer to the command in 3 seconds, or an earlier answer was lost. Refer to [chapter 6](06-payload-and-plane-guided.md#how-the-autopilot-pairs-the-answers-f-9b) | Examine the board and its link. Do not assume a release |
| `Gripper: no link to payload board <n>` | No heartbeat from the board since boot | Examine the wiring, `MAV_PAY_PORTS`, `GRIP_MAV_COMPID` and the board's system ID |
| `Gripper: payload board <n> link busy` | No space on the link | Send the command again |
| `Gripper release sent` or `Gripper grab sent` | The mission sent the command to the board. In this tree, gate pending | Wait for the answer of the board |
| `Mission: load NOT released` or `Mission: load NOT grabbed` | The board refused the command of the mission, or no command was sent. The mission continues. In this tree, gate pending | Do not assume a delivery ([chapter 6](06-payload-and-plane-guided.md#the-mission-item-gripper)) |
| `Mission: load release not confirmed` or `Mission: load grab not confirmed` | The board did not answer the command of the mission, or a new command replaced it. The mission continues. In this tree, gate pending | The state of the load is not known. Do not assume a delivery |
| `PayloadPlace: not released, load on board` | The place ended in the air: the largest descent, or `PLDP_RNG_MAX` with no rangefinder. The mission continues. In this tree, gate pending | Examine param1 of the item and the rangefinder ([chapter 6](06-payload-and-plane-guided.md#a-payload-place-that-ends-in-the-air)) |
| `PayloadPlace: no climb, mission stopped, holding` | After a failed release the aircraft did not come 0.5 m higher in 60 s. The load can hang on something. In this tree, gate pending | Do not select RTL or a climb ([chapter 6](06-payload-and-plane-guided.md#a-payload-place-that-does-not-release-f-21)) |
| `PayloadPlace: not released, gripper is open` | The place item started with an open gripper. It delivered nothing, and the mission continues. In this tree, gate pending | Do not assume a delivery. Close the gripper before the next flight ([chapter 6](06-payload-and-plane-guided.md#close-the-gripper-before-each-payload-place)) |

### Plane and QuadPlane segments

Refer to [chapter 6](06-payload-and-plane-guided.md#segment-messages).

### Remote ID

These texts come only with `DID_ENABLE` 1. A fault of Remote ID in flight gives a
text only: the aircraft continues its flight. A fault that stays gives its text
again after 30 seconds. The rules of the country tell the pilot what to do then.

| Message | Cause | Remedy |
|---|---|---|
| `ODID: lost transmitter` | No status from the module for 5 seconds | After the flight, examine the module and the CAN bus |
| `ODID: transmitter: <text>` | The module reports an error | Refer to the manual of the module |
| `ODID: lost operator location` | No position from the ground station for 5 seconds | Examine the ground station and its link |
| `ODID: operator location is zero` | The ground station has no position | Give the ground station a position |
| `ODID: no aircraft ID` | The ground station did not send the ID | Enter the ID in the ground station |
| `ODID: no GPS position` | The aircraft has no good GPS position in flight | Refer to the GPS and EKF messages |
| `ODID: all data OK` | Each fault ended | Nothing |
| `ODID: reboot to start Remote ID` | `DID_ENABLE` changed after the boot | Reboot the aircraft on the ground |
| `ODID: DID_OPTIONS bit 2 has no effect` | A person set bit 2 | Clear bit 2 |

### Other

| Message | Cause | Remedy |
|---|---|---|
| `Disarm to allow command <number>` | The aircraft is armed. The write of the bootloader (42650), the reset of all parameters (245), the DFU mode (246), the compass calibration from a yaw (42006) and the bind of the RC receiver (500) are only for a disarmed aircraft | Land and disarm. Then send the command again |
| `Disarm to allow SERIAL_CONTROL with a wait` | The aircraft is armed. A tool of the ground station uses a serial port of the autopilot and waits for its data | Land and disarm. Then use the tool |
| `Disarm to allow the ESC test` | A person set `SERVO_BLH_TEST` while the aircraft is armed. The test does not start | Land and disarm. Then set the parameter again |
| `VectorNav: invalid position rejected` | A VectorNav external AHRS sent a bad position. The autopilot ignored it. The message comes at most one time in 5 seconds | Examine the VectorNav unit and its wiring |
| `Aeron: invalid data rejected` | An Aeron external AHRS sent a frame with a correct checksum and a value that is not finite or is out of range. The autopilot dropped the full frame. The message comes at most one time in 5 seconds | Examine the Aeron unit and its wiring |
| `Param <name> not saved: storage full` | The parameter storage has no room for a new name (in this tree, gate pending). The new value operates until the next restart. The text comes at most one time in 10 seconds | Refer to [A parameter is not saved](#a-parameter-is-not-saved) |
| `RTL: rally point outside fence, flies home` or `RTL: rally point outside fence, flies to next` | The best rally point for this return is outside the fence. The aircraft uses home or the next rally point in the fence. In this tree, gate pending | After the flight, correct the rally points or the fence |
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

### A parameter is not saved

State: in this tree, gate pending.

1. Read the text. If it is `Param <name> not saved: storage full`, the storage has
   no room for a new name.
2. Do not fly with a value that you need after a restart. The aircraft has its
   default after the restart.
3. Tell the workshop. The workshop saves the parameters in a file, resets all
   parameters, and loads the file again.

The storage always has room for a new value of a name that it has.

A ground station shows the value that operates now. A script can set a value that
is not saved. To see the saved values, get the file
`@PARAM/param.pck?stored=1` with MAVLink FTP and read it with
`Tools/scripts/param_unpack.py`. This file also has the saved parameters of a
function that is off.

### The update is not complete

State: in this tree, gate pending.

The message is `PreArm: Update not complete (DDS_UPD_LOCK)`. No source can arm the
aircraft. The lock stays after a restart and a power loss.

1. Let the companion complete or cancel the update. The companion then writes 0,
   and the aircraft can arm.
2. If the companion cannot do that, tell the workshop.

CAUTION: Do not remove the lock to fly. Parts of the update can be absent. Examine
the firmware, the scripts and the parameters first.

The workshop does these steps:

1. Read `@SYS/build.json`. Compare it with the admitted build.
2. If the firmware is not the admitted build, load the complete image over USB.
   Refer to [chapter 3](03-from-build-to-aircraft.md#load-the-firmware).
3. Compare the scripts and the parameters with the files of the aircraft.
4. Write 0 to `DDS_UPD_LOCK` with the signed ground station or over USB.
5. Make sure that the text `Update lock cleared` comes and that the aircraft arms.

A load of the firmware does not change the parameters, so the lock stays.

If the autopilot gives no MAVLink on each link, also over USB:

1. Load the complete image over USB with the boot loader. If the boot loader does not
   answer, remove the Cube from the aircraft and connect it on the bench.
2. Connect the ground station over USB. Do the steps 3 to 5 above.
3. If the aircraft still gives no MAVLink, load the firmware of a different vehicle
   type, for example Rover. Then load the correct image again. This resets each
   parameter.

CAUTION: A reset of the parameters also removes the lock, because its default is 0.
The aircraft then has no setup. Before the first arm, load the setup files of the
aircraft and examine the calibrations. Do not use a reset only to remove the lock.

CAUTION: Do not install the boot loader of CubeOrangePlus-ODID on a CubeOrangePlus:
it has the board id 11063 and refuses our image. The boot loader of our board has
the board id 1063.

### The build identity is not the admitted build

Do not fly. Load the admitted image again. Refer to
[chapter 2](02-versions-and-build-identity.md#how-to-identify-the-build-on-an-aircraft).

### Ranger telemetry shows only heartbeats

The Ranger record shows that the TELEM1 stream rates were once 0 after a
reboot. To correct this, do these steps:

1. Apply ranger-cube.parm again.
2. Reboot. The stream rates apply at boot.
