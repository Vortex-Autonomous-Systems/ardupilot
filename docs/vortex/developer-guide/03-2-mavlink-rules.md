# 3.2 MAVLink rules

[Back to chapter 3](03-architecture.md)

The Vortex MAVLink rules are in `libraries/GCS_MAVLink`. The main file is
`libraries/GCS_MAVLink/GCS_Companion.cpp`. Its header comment gives the
rules in short form. The permitted items are in the tables of
`libraries/GCS_MAVLink/GCS_Companion_Tables.h`.

> **CAUTION:** The owner rulings R1 to R7 of 2026-12-23 are in the fleet since
> `0ecdbdd169` (gate GREEN, 2026-12-24). A green gate is a proof in
> simulation. No aircraft flew this firmware.

| Request or decision | Rule | Main commits |
|---|---|---|
| S-64 | The companion is never RC input | `2a583dac33`, `6b0b9ef11f` |
| F-5 | With a signing key, only declared ports may accept unsigned MAVLink. A pre-arm check enforces it | `c0e9e881da`, `7beb2b94c1` |
| F-11 (D-97) | The station is the only fence writer | `b4ead01af3` |
| F-18 (S-79, S-114) | Each link has a class. The payload, ADS-B and unsigned classes have an allow list. The class comes from the settings at boot | branch `vortex/f18-boundary-allow-list`, `vortex/s2-fix-mav` |
| F-18 (R1) | The companion has lists of permitted items. An item with no row is refused. R1 replaces S-121 and S-128 for the companion | `cc083f9b58` |
| F-18 (R2) | The companion selects a mode only under the mode rule | `68937b2146`, `da88d7c435` |
| F-18 (R3) | The companion changes a mission in flight, but not with the cut-off on or while a failsafe flies the mission | `ac050184f6` |
| F-18 (S-101) | The companion does not command the gripper while the RC cut-off is on | the same |
| U-5 | OTA: the companion flashes the FC (U-5). It can reboot only while disarmed, and into the bootloader only with the update lock | `cc083f9b58` |
| U-19 | The companion does not write the DDS controls | `3603dd9615` |
| R5 | The companion copies a script only while disarmed. The station approves the script set | `7a0ac12ff9` |
| S-150 | The update lock `DDS_UPD_LOCK` stops each arm during an OTA install. The companion writes it | branch `vortex/s2-simple` |
| Owner ruling (F-7) | No developer failure creation on flight controllers | `5cf4cfcd49` |

History: the maintenance window (S-100, S-111, S-118, S-119), the parameter
write ban (S-89) and the DDS authority protocol (S-81, S-112: request,
grant, session, waiting request, trust latch) were replaced by S-121..S-126
on 2026-12-21. On 2026-12-23 the lists of permitted items (R1) replaced the
trust in the companion of S-121. The window command MAV_CMD_USER_5 is no longer special: a
companion gets the upstream answer for an unknown command
(MAV_RESULT_UNSUPPORTED). An unsigned link gets MAV_RESULT_DENIED from its
allow list, as before.

## The access model

This section is the one place for the rights of each source. The words in
the table are these:

- "Yes": the source has the right, with the upstream checks.
- "No": the firmware refuses it.
- A number: the note with that number gives the rule.

The station is a signed link of `MAV_GCS_SYSID`. The cloud has no link to
the vehicle: it acts only through the station. The station checks the signed
command of the cloud and does a normal arm ([section 3.4](03-4-arming.md)).

| Right | Pilot RC | Station | USB | Companion MAVLink | Companion DDS | Payload board | ADS-B | Unsigned link | Installed script | Cloud (by the station) |
|---|---|---|---|---|---|---|---|---|---|---|
| Arm | 1 | Yes | Yes | No | No | No | No | No | Yes | As the station (2) |
| Disarm | Yes | Yes | Yes | 3 | 4 | No | No | No | Yes | As the station |
| Mode | Yes | Yes | Yes | 5 | 5 | No | No | No | Yes | As the station |
| Flight control | Yes (sticks) | Yes | Yes | No | 6 | No | No | No | Yes | As the station |
| Mission and rally points | RC switch functions only | Yes | Yes | 7 | No service | No | No | Download mission only | Yes | As the station |
| Fence | RC switch functions only | Yes (only writer, D-97) | Yes | Download only | No | No | No | Download only | Yes | As the station |
| Parameter write | No | Yes | Yes | 8 | 8 | No | No | No | Yes | As the station |
| Files | No | Yes | Yes | 9 | No | No | No | No | Yes | As the station |
| Scripts: install, approve, stop | No | Yes | Yes | 10 | No | No | No | No | Yes | As the station |
| Signing key | No | Yes | Yes | No | No | No | No | No | No binding | As the station |
| Reboot | No | Yes | Yes | 11 | No | No | No | No | Yes | As the station |
| Firmware update | No | Yes | Yes | 11 | No | No | No | No | No | As the station |
| Gripper | Yes (RC switch) | Yes | Yes | 12 | No service | No | No | No | Yes | As the station |

Notes:

1. The sticks and RC switches arm, but not in a GUIDED that the companion
   selected (R2). The text is "Companion selected GUIDED". The same rule
   applies to each aux function, to toy mode and to the automatic arm of a
   Rover. It applies to a forced arm also.
2. The arm of a cloud flight is the normal arm of the station. The cloud
   arming lock was replaced on 2026-12-24 ([section 3.4](03-4-arming.md)).
3. A disarm that is not forced, with the upstream disarm checks, and not
   with the cut-off on. Only on the ground, or while a Rover stands
   ([The disarm of a Rover](#commands-of-the-companion-that-depend-on-the-vehicle)).
4. Only on the ground or while a Rover stands, never forced, and not while
   the RC cut-off is on.
5. The mode rule (R2), below. MISSION_START, DO_LAND_START and
   DO_RETURN_PATH_START are always refused.
6. Setpoints, take-off, hold, land, return and the servos of
   `DDS_SERVO_MASK`. A setpoint needs control ([section 3.1](03-1-companion-control.md)).
7. The mission rule (R3), below. Only the permitted mission items.
8. Only `DDS_UPD_LOCK`, and only while disarmed. While armed, only its
   value 0. A time does not replace its value 30000. No tuning parameter. Each parameter is readable.
9. Read: the file paths of the table. Write: the scripts folder, only while
   disarmed.
10. Copy a file into the scripts folder only while disarmed. The companion
    cannot approve it: `SCR_LD_CHECKSUM` is not writable. It cannot stop or
    restart the scripts.
11. Reboot only while disarmed, with param1 1 or 3 and each other field
    zero. Param1 3 (bootloader) only while the update lock is active, on a
    build with the lock.
12. Not while the RC cut-off is on and the DDS client runs (S-101). The
    answer is then MAV_RESULT_TEMPORARILY_REJECTED.

A script runs inside the firmware. The tables do not apply to it. The pin of
the script set is the control ([Scripts](#scripts-r5)).

### The place of each table

| Table or rule | Place | Name |
|---|---|---|
| Messages of the companion | `libraries/GCS_MAVLink/GCS_Companion_Tables.h` | `companion_messages` |
| Messages of a payload board, the ADS-B receiver, an unsigned link | the same | `payload_messages`, `adsb_messages`, `unsigned_messages` |
| Commands of the companion and of an unsigned link | the same | `companion_commands`, `unsigned_commands` |
| Mission items of the companion | the same | `companion_mission_items` |
| Parameters of the companion (MAVLink and DDS) | the same | `companion_parameters` |
| File requests and file paths of the companion | the same | `companion_file_requests`, `companion_file_paths` |
| Forward rules | `libraries/GCS_MAVLink/MAVLink_routing.cpp` | `GCS_MAVLINK::forward_allowed()` |
| Mode rule, mission rule, arm rule, RC cut-off | `libraries/AP_ExternalControl/AP_ExternalControl.cpp` | `companion_mode_rule()`, `companion_mission_rule()`, `arm_method_rule()`, `cutoff_filter()` |

The gate functions are in `libraries/GCS_MAVLink/GCS_Companion.cpp`:
`restricted_message_gate()`, `restricted_command_refused()`,
`companion_parameter_permitted()` and `companion_file_permitted()`. Each one
is a function of its inputs, so that a unit test gives each state.

### How to add a row

WARNING: A new row gives the companion a new right. Get an owner ruling
before you add it.

1. Add one row on one line, with its reason, between the lines
   VORTEX-TABLE-BEGIN and VORTEX-TABLE-END of the table. The row of a command
   also has the fields that must be a number (`CommandNumbers`).
2. Make the same change in `libraries/GCS_MAVLink/tests/test_access_model.cpp`.
   The test has its own copy of each table.
3. Add a positive case and a negative case (R7).
4. The mutation check removes each table row in turn. A row needs no entry
   in `Tools/scripts/vortex_mutants.json`.
5. For a rule that is not a table, add one mutant to
   `Tools/scripts/vortex_mutants.json`. Run
   `Tools/scripts/vortex_mutation_check.py --check`, which needs no build.
6. For a new table, add its name to `required_tables` in the same file.
7. Change this page, the user guide and, for DDS, the interface contract.
   Raise `DDS_IF_VER` if the contract changes.

## Refused RC input (S-64)

`GCS_MAVLINK::is_companion_rc_input()` returns true for a message that:

- comes from an onboard-computer component id (191 to 194), on any link;
- arrives on a restricted link: the companion's link, a payload board's
  link, the ADS-B receiver's link or an unsigned link.

`GCS_Common.cpp` refuses RC_CHANNELS_OVERRIDE and MANUAL_CONTROL from such
a message. RC input from the companion would hide the RC-loss failsafe and
replace the pilot's sticks. The DDS side does not build `/ap/joy`
(`AP_DDS_JOY_SUB_ENABLED` 0). The message gate (below) refuses these
messages first. This test is a second layer.

## Signing exemptions (F-5)

ArduPilot signs MAVLink per channel. `MAVn_OPTIONS` bit 0 makes a channel
accept unsigned MAVLink 2 messages. A Vortex aircraft with a signing key
permits it only on declared ports:

| Parameter | Default | Description |
|---|---|---|
| `MAV_CC_PORT` | -1 | The companion's port. 1 to 9: `SERIALn`. 21 to 24: `NET_Pn` |
| `MAV_ADSB_PORT` | -1 | The port of a MAVLink 1 ADS-B receiver |
| `MAV_PAY_PORTS` | 0 | Bitmask of payload board ports. Bit n: `SERIALn`. Bit 20+n: `NET_Pn` |

The check is `GCS::signing_exemption_prearm_check()` in
`libraries/GCS_MAVLink/GCS_Signing.cpp`. `AP_Arming::signing_exemption_checks()`
calls it from the pre-arm checks and from `mandatory_checks()`, so it also
applies to a forced arm.

1. If no signing key is stored, it passes.
2. It skips channel 0. Channel 0 (USB) always accepts unsigned messages.
3. A channel is exempt if bit 0 is set now, or if no key is loaded for it
   now.
4. An exempt channel must be on the port in `MAV_CC_PORT` or
   `MAV_ADSB_PORT`, or on a port in `MAV_PAY_PORTS`. If not, the check
   fails with a text such as "MAV2 unsigned, SERIAL1 not exempt port".

The check compares the port, not the channel number: the channel numbers
change when MAVLink is enabled on another port. To clear a failure,
connect over USB and correct the port parameter or bit 0, or remove the
key.

### The header check on a link with signatures

State: in this tree, gate pending. `GCS_MAVLINK::frame_char()` gives each
received byte to the reader of the MAVLink library. On a link that needs
signatures it also examines the length and the message id of each header. The
function `GCS_MAVLINK::link_needs_signature()` selects these links: a key is
loaded, and the channel is not channel 0 (USB).

| The header | The reader continues if |
|---|---|
| MAVLink 1 | the length is 9 and the message is RADIO_STATUS or RADIO |
| MAVLink 2, an id that the firmware knows | the message has a signature, or it is RADIO_STATUS or RADIO |
| MAVLink 2, an id that the firmware does not know | the id is 65535 or less: a script or the forward option can use it |

If not, the reader looks for the next message at once. The check needs no memory
and adds no delay to a message.

- The check removes no message that such a link accepted. A telemetry radio can
  send its link state with MAVLink 1 or MAVLink 2, with no signature.
- A message with no signature and an unknown id above 65535 does not go to a
  script on such a link.
- There is no change on USB, on a link with no key, and on a link with bit 0 of
  `MAVn_OPTIONS`: the companion, an ADS-B receiver and a payload board.

The calculation for regular traffic with 3 % lost pieces: the longest time with no
accepted message is 0.6 s at 11 messages each second, and 4 s with one heartbeat
each second.

## The boundary for restricted sources (F-18)

### Classes of source

`GCS_MAVLINK::link_class()` gives the class of each link from the link
parameters at boot. The first row that is true gives the class:

| Class | The link is in this class if |
|---|---|
| PAYLOAD | its port is in `MAV_PAY_PORTS` ([section 3.5](03-5-payload-and-gripper.md)) |
| ADSB | its port is `MAV_ADSB_PORT` |
| COMPANION | its port is `MAV_CC_PORT`, or its `MAVn_OPTIONS` has bit 14 |
| UNSIGNED | the link checks no signature: bit 0 at boot, or a key is stored but not loaded on this channel (a MAVLink1 port) |
| UNRESTRICTED | none of the rows above is true |

Channel 0 (USB) is a special case. Only bit 14 of its `MAVn_OPTIONS` makes
it a companion link. Thus a wrong port number cannot remove the recovery
path.

`GCS_MAVLINK::source_class()` gives the class of each message. On a
PAYLOAD, ADSB, UNSIGNED or COMPANION link it is the class of the link, for
each component id. On an UNRESTRICTED link, channel 0 included, a message
with component id 191 to 194 has the class COMPANION. A restricted source
is a source with a class that is not UNRESTRICTED.

### The class is set at boot (S-114)

The vehicle reads `MAVn_OPTIONS` bits 0 and 14, `MAV_CC_PORT`,
`MAV_ADSB_PORT` and `MAV_PAY_PORTS` one time at boot. A write of one of
these parameters does not change the class of a link that operates. The
new value acts after the next reboot. Until then the mandatory pre-arm
check `AP_Arming::port_settings_checks()` fails with:

```
MAVn: port settings changed, reboot
```

To clear the failure, write the old value back, or reboot. The reason
(review finding F3): before S-114 a signed station that wrote such a value
on its own link in flight made its own link restricted at once, and it
lost the link until the reboot.

SETUP_SIGNING at runtime runs `load_signing_key()` on each link. A link
whose `MAVn_OPTIONS` has bit 0 now then gets no key and is UNSIGNED at
once. If the station's own link becomes UNSIGNED this way, recover over
USB.

### The companion: lists of permitted items (R1)

The companion gets a right only from a table row. A new message, command,
parameter or file of a new ArduPilot version is thus refused until a person
adds a row. The same rows apply to `MAV_CC_PORT`, to a link with bit 14 and
to each onboard-computer component id (191 to 194).

**Messages** (`companion_messages`). These are permitted:

- HEARTBEAT, COMMAND_LONG, COMMAND_INT, COMMAND_ACK, TIMESYNC, STATUSTEXT,
  NAMED_VALUE_FLOAT and AUTOPILOT_VERSION_REQUEST;
- PARAM_REQUEST_READ, PARAM_REQUEST_LIST, PARAM_SET, REQUEST_DATA_STREAM;
- FILE_TRANSFER_PROTOCOL, the log download messages and
  REMOTE_LOG_BLOCK_STATUS;
- SET_MODE, under the mode rule, with a custom mode only;
- the mission protocol for the mission and the rally points. The fence is
  download only;
- OBSTACLE_DISTANCE, with correct values and a new time only (ruling of
  2026-12-24). While the cut-off is on, the vehicle drops it with no refusal
  count. It is not forwarded
  ([section 3.7](03-7-other-changes.md#the-data-of-the-companion));
- TRAJECTORY_REPRESENTATION_WAYPOINTS, with a new time only: a way for the Return
  around obstacles. The cut-off drops it in the same way. RTL examines each
  point ([section 3.7](03-7-other-changes.md#a-way-of-the-companion));
- CAMERA_INFORMATION and the GIMBAL_* messages. GIMBAL_MANAGER_INFORMATION,
  GIMBAL_MANAGER_STATUS and TUNNEL are forward only;
- LANDING_TARGET, with its own rule (O4, in the fleet since `ede993e815`). The vehicle
  limits its use (only Copter: `GCS::landing_target_limited()`). The cut-off is
  off, the frame is MAV_FRAME_BODY_FRD or MAV_FRAME_LOCAL_FRD, the values are
  correct, and `time_usec` is the time of the vehicle, at most 0.5 s old
  ([section 3.7](03-7-other-changes.md#the-limits-of-the-landing-pad-copter)).

Each other message is refused. The OPEN_DRONE_ID messages are also refused
([section 3.11](03-11-remote-id.md#which-source-can-send)). Thus RC input, setpoints, FENCE_POINT,
SETUP_SIGNING, raw serial, device and CAN access, GPS and vision input,
LOG_ERASE, SYSTEM_TIME and ADS-B data are refused. DISTANCE_SENSOR,
OBSTACLE_DISTANCE_3D, ODOMETRY, GLOBAL_POSITION_INT and Remote ID data (the
OPEN_DRONE_ID_* messages) are refused too. A mission item with
"current" 2 or 3 is a guided target, and it is refused (S-104).

**Commands** (`companion_commands`), COMMAND_LONG and COMMAND_INT. A command
with no row gets MAV_RESULT_DENIED. DO_AUX_FUNCTION has no row: the companion
cannot select "straight home".

Each field that a permitted command uses must be a number. NaN or infinity
there gives MAV_RESULT_DENIED (`command_values_usable()`). The row of the
command has these fields. NaN is permitted in
a field that the command does not use, in the angles and rates of
DO_GIMBAL_MANAGER_PITCHYAW, and in param2 of REQUEST_MESSAGE.

| Commands | Rule |
|---|---|
| SET_MESSAGE_INTERVAL, GET_MESSAGE_INTERVAL, REQUEST_MESSAGE, REQUEST_AUTOPILOT_CAPABILITIES, GET_HOME_POSITION, RUN_PREARM_CHECKS, DO_SEND_BANNER | Always |
| Camera commands, mount configure, gimbal manager commands, DO_SET_ROI_SYSID | Always |
| DO_MOUNT_CONTROL, DO_SET_ROI, DO_SET_ROI_LOCATION, DO_SET_ROI_NONE | Not with the RC cut-off on: they can turn the heading |
| DO_GRIPPER | Not with the RC cut-off on while the DDS client runs (S-101) |
| DO_SET_MODE, NAV_RETURN_TO_LAUNCH, NAV_LAND, NAV_VTOL_LAND | The mode rule (R2) |
| COMPONENT_ARM_DISARM | Only a disarm that is not forced, not with the cut-off on, and only on the ground or while a Rover stands (S-125) |
| DO_SET_MISSION_CURRENT, DO_JUMP_TAG | The mission rule (R3) |
| PREFLIGHT_REBOOT_SHUTDOWN | Note 11 of the access model |

**Mission items** (`companion_mission_items`). The companion can write:

- waypoint, spline, arc, loiter, take-off, land, VTOL take-off and land,
  return, delay and payload place items;
- the segment items NAV_GUIDED_ENABLE and DO_GUIDED_LIMITS;
- CONDITION_DELAY, CONDITION_DISTANCE and CONDITION_YAW;
- DO_JUMP, JUMP_TAG, DO_JUMP_TAG, DO_CHANGE_SPEED, DO_LAND_START,
  DO_RETURN_PATH_START, DO_VTOL_TRANSITION and DO_GRIPPER;
- the region of interest, camera and mount items.

Each other item is refused, for example a switch function, the parachute,
the fence, set home, a servo, a relay, an engine or a script item. The
answer is one MISSION_ACK with "denied". The vehicle stops the upload that
the item belongs to and sends "Mission item <n> refused, mission not
changed". An upload of a different link continues.

**The mode rule (R2).** `AP_ExternalControl::companion_mode_rule()` is the
one rule for MAVLink and DDS ([section 3.1](03-1-companion-control.md)).

| State | Modes that the companion can select |
|---|---|
| The RC cut-off is on | None |
| Disarmed | GUIDED and the safety modes |
| Armed, in control | The safety modes |
| Armed, in a safety mode that the companion selected after the arm, with no active radio, battery, station or EKF failsafe | The safety modes |
| Armed, each other state | None |

The present mode is also refused. The safety modes are: Copter LAND, RTL,
SMART_RTL, BRAKE, LOITER. Plane QLAND, QRTL, RTL, LOITER, QLOITER. Rover
HOLD, RTL, SMART_RTL. A vehicle with no companion control has no list of
modes: the companion selects no mode.

A mode that the companion selects over MAVLink has the mode reason
COMPANION_COMMAND (56). A mode of DDS has DDS_COMMAND.

FLTMODE_GCSBLOCK acts on the station and on the companion, over MAVLink
and over DDS. The rule is `mode_reason_obeys_gcs_block()` in
`libraries/AP_Vehicle/ModeReason.h`, for Copter, Plane and Rover. A blocked
mode gets DENIED over DDS and FAILED over MAVLink. The present mode and the
control stay. The pilot, each failsafe, the fence and the loss action of the
companion have a different mode reason. Thus the block never stops a safety
action. When `CMD_RTL` with param1 1 finds SMART_RTL blocked, Copter and
Rover try RTL.

**The mission rule (R3).** `AP_ExternalControl::companion_mission_rule()`
refuses a mission write, clear or item selection of the companion in these
cases:

1. The RC cut-off is on.
2. The vehicle is armed, flies the mission, and a safety action selected the
   mode.
3. The vehicle is armed, in a landing sequence or return path of the
   mission, and a failsafe is active or a restored mode continues it.
4. The vehicle is armed, in the mission after a restored mode, and a
   failsafe is active.
5. The vehicle is armed, flies the mission and is on the ground (owner
   decision of 2026-12-23: "Stay on the ground"). State: in this tree, gate pending.
6. The vehicle is armed and flies a target of the operator in the present companion
   segment (owner decision: "In a mission segment, the companion stays out until the
   segment ends."). State: in this tree, gate pending.

In each other case the change is permitted. Rally points are stopped only by
the cut-off. "Flies the mission" means: Copter AUTO and AUTO RTL, Rover
AUTO, Plane AUTO and an RTL that can go to AUTO (`RTL_AUTOLAND` 1, 2 or 4).

"On the ground" (`mission_on_ground()`) means: Copter, the land detector. Plane,
no flight (`is_flying()`). QuadPlane, also the lift motors in a VTOL state at
ground idle or stopped, because the landing detector does not show this. A
Rover has no landing, so the case 5 does not apply to it. The station and the
pilot start and change the mission as before. An upload that is open at the
touchdown stops: its next item gets "denied".

**A mission upload is all or nothing (R4).** This rule applies to each
source, the station also. The vehicle holds the new items in memory
(`libraries/AP_Mission/AP_Mission_ItemList.h`, 15 bytes for each item).
`AP_Mission::replace_items()` writes them in one step when the list is
complete. A stopped, refused or late upload leaves the old mission, with a
text that ends with "mission not changed". With no memory the answer is
NO_SPACE. A mission file over FTP has the same rule. The MAVLink protocol
did not change.

A jump must go to an item of the new mission. For DO_JUMP_TAG the new mission
needs a JUMP_TAG with the same tag. Else the answer is MAV_MISSION_ERROR, with
the text "Mission item <n>: no JUMP_TAG <tag>". State: in this tree, gate pending.

The rally points have the same rule (`AP_Rally_PointList.h`,
`AP_Rally::replace_points()`). The texts end with "rally points not changed". An
upload of 0 points clears them. State: in this tree, gate pending.

After a fence upload the vehicle counts the stored items at once, on each
board. It uses the old fence until it has loaded the new one, 0.1 s later at
most. `FENCE_TOTAL` is the number of the points + 2. State: in this tree, gate pending.

A companion source cannot restart or clear an upload that a different link
runs (M-19). The station has the higher rank: its upload or clear stops an
upload that the companion did not complete. The companion then gets
MISSION_ACK "operation cancelled" (`station_takes_upload()`). A download of the
station does the same (state: in this tree, gate pending). Thus the companion
must be ready to start its upload again.

**The text about a change of the companion.** When the companion changes the
mission, each link gets one text: "Companion changed the mission, <n> items" or
"Companion cleared the mission" (`mission_items_changed()`). Home is not in the
number. The station must then read the mission again. State: in this tree, gate pending.

MAV_CMD_DO_SET_MISSION_CURRENT with the restart value starts the item only in
a mode that flies the mission. In each other mode the mission waits at the
item. An upload of the same mission does not restart the present item.

**The RC cut-off with no DDS client.** The cut-off
(`AP_ExternalControl::companion_cut_off()`) stops the MAVLink link of the
companion also with `DDS_ENABLE` 0: no mode, no mission change, no disarm, no
landing target and no obstacle data. It needs a build with DDS and a channel in
`DDS_RC_CUT_CH`. With `DDS_ENABLE` 0 no arming check examines this channel.
State: in this tree, gate pending.

**The gripper (S-101).** MAV_CMD_DO_GRIPPER gets
MAV_RESULT_TEMPORARILY_REJECTED while the RC cut-off is on and the DDS client
runs (`AP_ExternalControl::companion_locked_out()`). Else the upstream rule
applies. The pilot's RC switch and the station can always release. While
the DDS client does not run, `companion_locked_out()` is false: the gripper is
the one exception.

### Commands of the companion that depend on the vehicle

**The disarm of a Rover (S-125).** A disarm of a Rover that moves stops its
motors and its steering. Thus the companion disarms a Rover only while it
stands, in each mode, over DDS and MAVLink. The answer is else DENIED. The rule
is `AP_ExternalControl_RoverStop`:

- The horizontal speed is at most `ATC_STOP_SPEED`, or 0.1 m/s if this is
  larger. Below `ATC_STOP_SPEED` the speed controller also says "stopped". The
  noise of the speed estimate of a vehicle that stands is up to 0.1 m/s.
- With no speed estimate, the motors are not active.

A boat that moves with the water above this speed gets no disarm from the
companion. The station disarms each vehicle, as before. State: in this tree, gate pending.

**The reboot (U-5).** MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN of the companion is
permitted only while disarmed, with param1 1 or 3, and with each other field
zero. Param1 3 keeps the vehicle in the bootloader. It is permitted only
while `DDS_UPD_LOCK` is above 0. A build with no update lock has no such
condition.

**The station heartbeat.** A HEARTBEAT of a restricted source gives a
route. It never gives credit to the station failsafe (`handle_heartbeat()`
uses the class of the link).

The station guided target override of the companion (`gcs_override()`)
is removed. The station takes control with a mode change.

### The permitted parameters (R1)

`GCS_MAVLINK::companion_parameter_permitted()` reads the table
`companion_parameters`. The MAVLink PARAM_SET (`GCS_Param.cpp`) and the DDS
parameter service (`AP_DDS_Client.cpp`) use it. The test ignores the letter
case, as `AP_Param::find()` does.

| Name | What it is |
|---|---|
| `DDS_UPD_LOCK` | The update lock (S-150). While armed, only the value 0. When the value is 30000, only 0 and 30000 |

While the vehicle is armed, the station also writes only 0 to `DDS_UPD_LOCK`
([section 3.1](03-1-companion-control.md#the-update-lock)).

Owner ruling of 2026-12-24: no tuning by the companion. Only the station and
USB write tuning values. The rows of the first list of R1 for the attitude,
rate, position, filter, autotune and thrust parameters are removed. The
companion reads each parameter, as before. The effects:

- A tool on the companion, for example `cube-params`, cannot write a tuning
  value.
- An OTA update cannot write `FFT_ENABLE` and `MOT_HOVER_LEARN`. The station
  writes them.

A row acts only while the vehicle is disarmed. Its value 0 is permitted at
each time, which ends the lock. Each row of this table gets this rule. Thus a
parameter that must not become 0 in flight needs more than a new row. A
refused PARAM_SET gets the permission error and PARAM_VALUE with the value
that did not change, and the refusal counts. A source on an UNSIGNED link
writes no parameter.

### Files (R1, R5)

`GCS_MAVLINK::companion_file_permitted()` reads `companion_file_requests` and
`companion_file_paths`. `GCS_FTP.cpp` makes the check when it does the
request. The answer of a refusal is a NAK with "file protected".

| Action | Permitted |
|---|---|
| List | Each folder |
| Read and CRC | The logs folder, the scripts folder, `@PARAM`, `@MISSION`, `@ROMFS`, and the `@SYS` reports of the table (build identity, threads, tasks, DMA, memory, UARTs, timers, CAN) |
| Write, create, truncate, remove, rename, make folder | Only inside the scripts folder, only while disarmed |

The companion reads no storage image, flash image, crash dump or saved
parameter file. A path with an empty part, a "." or ".." part, a tilde, a
backslash, a colon, or a part that ends with a dot or a space is refused.
The test ignores the letter case.

The companion can read the saved values of the parameters with an option of
`@PARAM`
([section 3.7](03-7-other-changes.md#the-saved-values-of-the-parameters)).

### Scripts (R5)

The companion can copy a file into the scripts folder while disarmed. The
station approves the script set with `SCR_LD_CHECKSUM`
([user guide](../user-guide/03-from-build-to-aircraft.md#the-script-checksum-pin)).

- The value is the sum of (CRC32 + 1) of each script in the microSD folder
  and in ROMFS, modulo 2^32, then the lowest 23 bits
  (`libraries/AP_Scripting/AP_Scripting_checksum.h`). The CRC32 starts at 0
  and has no final XOR, as `Tools/scripts/crc32.py` gives it.
- The scripts in ROMFS load before the scripts on the microSD.
- With a pin that does not agree, no script of the microSD runs. The ROMFS
  scripts run. The Cube Orange+ image has no script in ROMFS. The text is
  "Lua: SD scripts refused: <found> want <wanted>".
- A pin that is corrected while the scripting engine runs gives the pre-arm
  text "Scripting: SD scripts refused, restart".
- With a pin, a script loads modules only from ROMFS. The Cube Orange+ image
  has no module there. Thus a pinned script cannot use `require`.
- With `SCR_LD_CHECKSUM` -1 there is no check of the scripts. A vehicle with a
  link of the companion and with `SCR_ENABLE` 1 does not arm then: "Script pin
  not set (SCR_LD_CHECKSUM)". The value 0 is the pin of a set with no script.
  The check is mandatory: a forced arm does not pass it. State: in this tree,
  gate pending.

CAUTION: The pin has 23 bits of a CRC32. It finds faults. It is not a
signature. A signed script list is a
later step.

### The allow lists of the other classes

`GCS_MAVLINK::restricted_message_gate()` holds them.
`raw_packetReceived()` calls `handle_restricted()` for each message of a
restricted source. Nothing after that point sees a refused message: no
script, no follow code, no vehicle handler.

| Message | UNSIGNED link | PAYLOAD link | ADSB link |
|---|---|---|---|
| HEARTBEAT | Accepted | Accepted | Accepted |
| PARAM_REQUEST_READ, PARAM_REQUEST_LIST | Accepted | Refused | Refused |
| MISSION_REQUEST_LIST, MISSION_REQUEST_INT for the mission or the fence | Accepted | Refused | Refused |
| MISSION_ACK, RADIO, RADIO_STATUS | Accepted | Refused | Refused |
| COMMAND_LONG, COMMAND_INT | Only MAV_CMD_SET_MESSAGE_INTERVAL and MAV_CMD_REQUEST_MESSAGE | Only a stream request: dropped, no refusal count | Refused |
| COMMAND_ACK, STATUSTEXT | Refused | Accepted | Refused |
| NAMED_VALUE_INT, PARAM_VALUE, FILE_TRANSFER_PROTOCOL, AUTOPILOT_VERSION | Refused | Forward only | Refused |
| ADSB_VEHICLE, UAVIONIX_ADSB_TRANSCEIVER_HEALTH_REPORT | Refused | Refused | Accepted |
| PARAM_SET, MISSION_COUNT, MISSION_CLEAR_ALL, MISSION_WRITE_PARTIAL_LIST | Refused with an answer | Refused | Refused |
| Each other message | Refused | Refused | Refused |

- Accepted: the usual handler gets the message. A script gets it also, but
  not a command.
- Forward only: the vehicle does not use the message. The forward rules
  decide.
- Refused: the vehicle drops the message and counts it.
- Refused with an answer: the same, and the sender gets the negative
  answer of the protocol.

### The refusal text

Each link counts its refusals. `GCS_MAVLINK::restricted_refusal_text()`
sends one text for a link at most each 5 s:

```
MAV3: restricted source, 12 refused
```

The number after MAV is the channel number plus 1. The text does not name
the messages.

### The forward rules

`GCS_MAVLINK::forward_allowed()` in
`libraries/GCS_MAVLink/MAVLink_routing.cpp` holds the rules. SETUP_SIGNING
is never forwarded, from no source.

| Source class | Message | Out link | Condition |
|---|---|---|---|
| COMPANION | HEARTBEAT | Each link that is not the ADS-B link | Identity of the companion |
| COMPANION | STATUSTEXT, CAMERA_INFORMATION, GIMBAL_DEVICE_INFORMATION, GIMBAL_DEVICE_ATTITUDE_STATUS, GIMBAL_MANAGER_INFORMATION, GIMBAL_MANAGER_STATUS | UNRESTRICTED links only | Identity of the companion |
| COMPANION | COMMAND_ACK, TUNNEL | UNRESTRICTED links only | Identity of the companion. The target system is the station (`MAV_GCS_SYSID`) or 0 |
| COMPANION | COMMAND_LONG with MAV_CMD_USER_1, MAV_CMD_USER_2, MAV_CMD_USER_4 or MAV_CMD_REQUEST_MESSAGE; FILE_TRANSFER_PROTOCOL | A PAYLOAD link only | Component id 191 to 194. The target is a component on that link |
| PAYLOAD | HEARTBEAT, STATUSTEXT, COMMAND_ACK, NAMED_VALUE_INT, PARAM_VALUE, FILE_TRANSFER_PROTOCOL, AUTOPILOT_VERSION | UNRESTRICTED and COMPANION links | The target system is absent, 0, this vehicle or the station |
| ADSB | None | None | The vehicle sends the ADS-B traffic with its own stream |
| UNSIGNED | HEARTBEAT | Each link that is not a PAYLOAD link and not the ADS-B link | |

The identity of the companion: the system id of this vehicle, and the
component id 191 to 194, 100 (camera) or 154 (gimbal). A frame on the
companion's link with a different identity is not forwarded and gives no
route. The companion cannot pose as the station.

- Nothing is forwarded to the ADS-B link.
- A frame of a restricted source with a bad checksum is never forwarded.
- A frame of a restricted source for a different component is never
  processed by the vehicle.

`MAVLink_routing::restricted_route_allowed()` limits the routes of a
restricted link (the table has 20 routes): COMPANION only the identity of
the companion (6 at most), PAYLOAD 4, ADSB 1, UNSIGNED 2 for each link.

### The signing key

`GCS_MAVLINK::signing_setup_allowed()` refuses SETUP_SIGNING from a
restricted link and from a restricted source. A restricted link does not
check signatures, so a message marked signed proves nothing there. The
vehicle never forwards SETUP_SIGNING.

The key does not leave the vehicle in a copy. `@SYS/storage.bin`, the flight
logs and the files of the folder APM/STRG_BAK hold zeros in place of the
key. The crash dump is a copy of the memory: it can hold the key. It is not
in the log and not on the microSD card. A backup file restores the
parameters, not the key.

On a vehicle with `MAV_CC_PORT` set and no stored key, the vehicle sends "No
MAVLink signing key: links are not protected" one time after boot, when it
first sees the station. The text does not stop an arm.

### Fault classes

The audit of 2026-12-18 found these fault classes in the old deny list.
The "M" numbers are the audit items. The lists of permitted items (R1)
close the companion column of the items that S-121 accepted. Each row that
names R1 is in the fleet since `0ecdbdd169`.

| Item | Fault class | State | Test |
|---|---|---|---|
| M-01 | A parameter write and a reboot erased the stored data | Closed: R1 parameters and reboot rule. Other classes: no parameter write | `test_access_model.cpp`, `VortexUnsignedLinkRestricted` |
| M-02 | File read of the stored data | Closed: the file tables (R1). Other classes: no file transfer | `test_access_model.cpp`, `test_sys_storage.cpp` |
| M-03 | Switch functions and the parachute command were open | Closed: no row | `test_access_model.cpp` |
| M-04 | The safety switch through a mode message | Closed: SET_MODE needs a custom mode, and the mode rule applies | `test_access_model.cpp` |
| M-05, M-06 | Raw serial and bus access | Closed: no row | `test_access_model.cpp` |
| M-07 | A restricted source became the RC receiver | Closed: no RC input | `VortexRestrictedMessages` |
| M-08 | A fence upload from the ground completed in flight | Closed: no fence upload | `test_access_model.cpp` |
| M-09 | Flight commands on the companion's MAVLink link outside the DDS rules | Closed: no flight command and no setpoint (S-104), the mode rule | `test_access_model.cpp` |
| M-10, M-11 | Parameters outside the protected list | Closed: the permitted parameters (R1) | `test_access_model.cpp` |
| M-12 | The motor test | Closed: no row | `test_access_model.cpp` |
| M-13 | The home position in flight | Closed over MAVLink: no command, message or mission item sets home. DDS refuses it too (A-53) | `test_access_model.cpp`, `test_authority.cpp` |
| M-14, M-15 | The fence and its parameters | Closed: no fence write, no row for a fence parameter | `test_access_model.cpp` |
| M-16 | A mode change in a fence breach stopped the fence action | Closed for a mode of the companion (Copter, Plane, Rover) | `VortexFaultFenceRecovery` |
| M-17 | Station failsafe credit from a restricted link | Closed | `VortexCompanionPortWithoutBit14` |
| M-18 | `MAV_CC_PORT` did not make a link restricted | Closed: the port is sufficient | `test_access_model.cpp` |
| M-19 | A mission item from a different link went into the upload of the station | Closed: refused and counted. A companion source also cannot restart or clear that upload | `VortexRestrictedMessages` |
| M-20 | Frames to a payload board with a false identity | Closed: the forward list and the identity | `VortexPayloadPort`, `VortexCompanionForward` |
| M-21 | Board frames signed again for each target | Closed: the forward list and the target rule | `VortexPayloadSignedForward`, `VortexPayloadPort` |
| M-22 | Other open commands and messages | Closed: no row | `test_access_model.cpp` |
| M-23 | A restricted source could fill the route table | Closed: the route limits | `VortexRouteTableLimit` |
| M-24 | No rate limit on the refusal texts | Closed | `VortexRestrictedMessages` |
| M-25 | The class came from the option bit at that moment | Closed: the class from the boot | `VortexUnsignedLinkRestricted` |
| M-26 | The servo command | Closed over MAVLink: no row. DDS drives only `DDS_SERVO_MASK` | `test_access_model.cpp` |
| M-28 | The signed copy of a board frame had no lock | Closed: the lock of the out channel in `resend()` | None (code review) |
| F1 | On an UNSIGNED link, ids 191 to 194 got the companion rules | Closed: an UNSIGNED link gives its own class | `VortexCompanionGripper` |
| F3 | A link parameter write changed the class of a live link | Closed (S-114) | `VortexLinkClassAtBoot` |
| F4 | A MAVLink1 port with a stored key was UNRESTRICTED | Closed: UNSIGNED | `test_access_model.cpp` |
| F6 | Station credit from the companion's link | Closed: the class of the link decides | `VortexCompanionPortWithoutBit14` |

F2, F5, F7, F8 and F9 were faults of the maintenance window. S-121
removed the window. M-27 is not
closed. M-29 is not closed, by design: do not set bit 0 on the station's
link.

### What a correct operator loses

- A station on a link with `MAVn_OPTIONS` bit 0 gets the UNSIGNED list. A
  change of bit 0, bit 14 or a port parameter acts only after the next
  reboot, and the vehicle does not arm until then (S-114).
- A ground station that connects through the companion's link has the
  companion rules: only the permitted items, no fence write and no arm.
  Use the station's signed link or USB for other work.
- A tool with component id 191 to 194 has the companion rules on each
  link, USB also.
- A payload board cannot set a message interval on the autopilot. Set the
  stream rates of the board's port with the `MAVn` rate parameters.

### Recovery

Channel 0 (USB) is the recovery path for each component id that is not an
onboard computer. The station's signed link may rotate the key. On a
board whose SERIAL0 is not USB, channel 0 is an unsigned link with no
check ([VORTEX.md](../../../VORTEX.md#what-the-vortex-commits-change)).

## The companion's MAVLink link

- `MAV_CC_PORT` names its port. For `NET_P1` the value is 21.
- Its `MAVn_OPTIONS` has bit 0 and bit 14 (16385).

Write `MAV_CC_PORT` before the key, or together with it. If not, the
pre-arm check fails, as designed. Reboot after the change (S-114).

## Bit 14 of `MAVn_OPTIONS`

The Vortex code adds `COMPANION_LINK = (1U << 14)` to the option enum in
`libraries/GCS_MAVLink/GCS.h`. The parameter metadata says "14:Companion
computer link (companion rules)". A link with this bit has the class
COMPANION, whatever the system id of a message. The port in `MAV_CC_PORT`
has the same class with or without the bit.

## Commands only for a disarmed vehicle

These commands get MAV_RESULT_FAILED while the vehicle is armed, from each
source. The text is "Disarm to allow command <number>". The rule is
`GCS_MAVLINK::command_needs_disarm()` in `libraries/GCS_MAVLink/GCS_Common.cpp`.

| Command | Values |
|---|---|
| MAV_CMD_FLASH_BOOTLOADER (42650) | Each value |
| MAV_CMD_PREFLIGHT_STORAGE (245) | Param1 2, the reset of all parameters |
| MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN (246) | The four values of the DFU mode |
| MAV_CMD_FIXED_MAG_CAL_YAW (42006) | Each value |
| MAV_CMD_START_RX_PAIR (500) | Each value |

Two more items have the same rule:

| Item | While armed | Code |
|---|---|---|
| A SERIAL_CONTROL message with a time above 0, or with the blocking flag | It has no effect. The text is "Disarm to allow SERIAL_CONTROL with a wait", at most one each 5 s. A message with no wait operates, for a diagnosis | `libraries/GCS_MAVLink/GCS_serial_control.cpp`, `serial_control_waits()` |
| `SERVO_BLH_TEST`, the test of an ESC | The test does not start, and the value goes to 0. Thus it also does not start after the disarm. The text is "Disarm to allow the ESC test" | `libraries/AP_BLHeli/AP_BLHeli.cpp`, `update()` |

These items operate while armed: the commands of the safety switch, because they
can be an emergency stop, and the stop and the restart of the scripts.

The calibrations, the format of the microSD card, the log commands and the
usual reboot have a check in their own code.

## No developer failure creation on flight controllers

`AP_MAVLINK_FAILURE_CREATION_ENABLED` in
`libraries/GCS_MAVLink/GCS_config.h` is 0 on ChibiOS boards. The magic
sequences of the reboot command let any ground station lock the main loop,
cause a panic, wipe the parameter storage or create long loops, also in
flight. SITL keeps them for fault tests.

`Tools/scripts/vortex_check_cube_image.sh` proves it. It looks for each
failure-creation text in the Cube image and fails if it finds one. It also
looks for "Signing setup refused on MAV", a text the image must contain,
so the check cannot pass when it is broken. The same script makes sure that
Remote ID is in the image ([section 3.11](03-11-remote-id.md#in-the-image)). The `dds-cube` target in
`Tools/scripts/build_ci.sh` and the workflow `vortex release image` call
this script ([chapter 4](04-tests.md)).

## Tests

The unit tests prove each table and each rule with no vehicle:

| Test file | What it proves |
|---|---|
| `libraries/GCS_MAVLink/tests/test_access_model.cpp` | Each table and each row, each source class, the near misses of names and paths, the link class, the forward rules, the route limits, random inputs |
| `libraries/GCS_MAVLink/tests/test_signed_link_reader.cpp` | The header check: regular traffic with lost pieces, the link state of a radio, each signed message, and no change on the other links |
| `libraries/AP_ExternalControl/tests/test_authority.cpp` | The mode rule, the mission rule, the arm rule, the cut-off filter |
| `libraries/AP_Mission/tests/test_mission_upload.cpp` | An upload is all or nothing |
| `libraries/AP_Scripting/tests/test_script_checksum.cpp` | The script pin |
| `libraries/StorageManager/tests/test_key_area.cpp`, `libraries/AP_Filesystem/tests/test_sys_storage.cpp` | A copy of the storage has no key |

The SITL autotests use the vehicle. [Chapter 4](04-tests.md#tests-of-the-access-model-and-of-two-faults)
lists the tests of the access model, with their CI job and their limits. The
gate record of a commit gives their result. The rules are in the fleet since
`0ecdbdd169` (gate GREEN, 2026-12-24).

| Test | What it proves |
|---|---|
| `VortexCompanionIsNeverRCInput` | S-64 |
| `VortexAccessArmedCommands` | The commands that are only for a disarmed vehicle |
| `VortexAccessArmedSerialControl` | While armed, only a SERIAL_CONTROL message with no wait operates |
| `VortexSigningExemption` | F-5 |
| `VortexCompanionLinkRestricted` | S-125, S-127, R1, R3, R5: the permitted list on the companion's link and on each onboard-computer component id. The signed station writes the fence and changes the key |
| `VortexCompanionProtectedParameters` | R1 (Copter and Plane): a dangerous parameter and a tuning parameter are refused and stay, disarmed and armed |
| `VortexCompanionPortWithoutBit14` | The port in `MAV_CC_PORT` has the companion rules with no bit 14: no RC input, only the permitted parameters, no station failsafe credit |
| `VortexRestrictedMessages` | The messages that stay refused have no effect and get no answer. The refusal text counts them, one text each 5 s. A permitted message is processed |
| `VortexRestrictedFlightRefused` | S-104, S-123, S-125, R2: no flight command and no setpoint. No arm, forced disarm or take-off. The mode rule on the ground and in flight |
| `VortexUnsignedLinkRestricted` | A link with bit 0 has the UNSIGNED list, and keeps it after the bit is cleared until the next boot |
| `VortexLinkClassAtBoot` | S-114: a write of bit 0 or bit 14 on the live station link keeps its class and gives the pre-arm text. After a reboot with the key stored, the signed link is not restricted. After a reboot with a changed value the new class applies |
| `VortexAdsbPortRestricted` | The ADS-B link gives traffic only |
| `VortexRouteTableLimit` | A restricted link cannot fill the route table |
| `VortexCompanionForward` | The forward list, the identity rule and the target rule |
| `VortexCompanionGripper` | S-101: the companion's link operates the gripper. An unsigned link does not, also not with the ids 1/191 |
| `VortexSignedOverRadioBridge` | Signed MAVLink through a simulated radio at 57600 baud, with lost chunks, and regular reads |
| `VortexPayloadPortSigning` | F-9 with signing |

The cut-off belongs to DDS. Only the DDS build of `test dds` runs
`VortexAccessCutOff` and `VortexObstacleCutOff`. The fw-e2e flights also test the S-101 refusal ([chapter 4](04-tests.md)).

For a real telemetry radio, use the bench checklist
[radio_signing_bench.md](../../../Tools/ros2/companion_setup/radio_signing_bench.md).
