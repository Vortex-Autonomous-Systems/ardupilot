# 6. Payload, gripper and Plane guided segments

[Contents](README.md) | Previous: [5. Companion computer control](05-companion-control.md) |
Next: [7. Safety and operating rules](07-safety-and-operating-rules.md)

## Payload boards

A payload board is a small microcontroller on a serial port of the
autopilot. Examples are the lights controller of SENTINEL and the drop
release of Ranger. A payload board cannot sign MAVLink. Thus its port must
accept unsigned messages, and the autopilot gives that port strict rules.

### Declare a payload port

To declare a payload port, do these steps:

1. Find the port of the board. The value is n for SERIALn, and 20 + n for
   NET_Pn.
2. Set bit n (or bit 20 + n) in `MAV_PAY_PORTS`. For example, SERIAL2 is
   bit 2, which is the value 4.
3. Set bit 0 of the `MAVn_OPTIONS` of the channel of that port.
4. Reboot the autopilot.
5. Make sure that the signing exemption pre-arm check passes. Refer to
   [chapter 4](04-arming.md#the-signing-exemption-check).

SERIAL0 is never a payload port.

### The rules of a payload port

- A frame must carry the system ID of this aircraft and a component ID from
  25 to 99. The autopilot drops each other frame before it learns a route
  from it.
- The autopilot uses only `HEARTBEAT`, `COMMAND_ACK` and `STATUSTEXT` from
  the board.
- The autopilot forwards only these messages of the board to the ground
  station and the companion: `HEARTBEAT`, `STATUSTEXT`, `COMMAND_ACK`,
  NAMED_VALUE_INT, `PARAM_VALUE`, `FILE_TRANSFER_PROTOCOL` and
  `AUTOPILOT_VERSION`. It does not act on them.
- The autopilot refuses each other message of the board. It never forwards
  a board message to a different aircraft.
- Thus the board cannot arm, fly, change a mode, a mission, the fence or a
  parameter. It cannot write a file, reboot the aircraft or give RC input.
- To the board, the autopilot forwards only heartbeats and frames addressed
  to a component on that link.
- From the companion, the autopilot forwards only the heartbeat, the
  light, status and install commands and the file transfer of a board
  update to the board. The ground station can send each frame
  that is addressed to the board.
- The autopilot signs the forwarded frames of the board again for each
  output link that signs. Thus a signed ground station can read them.

These effects are usual and are not faults:

- A board that sends a command to the autopilot causes the message
  `MAV3: restricted source, <count> refused` (with the number of its
  link). An example is a board that requests a message stream. Set the
  stream rates of the port of the board with the autopilot parameters.
- A ground station gets a targeted answer of the board only if the system
  ID of the station is `MAV_GCS_SYSID`.
- The companion can send a firmware update to the board through the
  autopilot. The board installs only an image with a correct signature.

CAUTION: The payload board must use the same system ID as the aircraft. On
Ranger, the board's `MAV_SYSID` must be 2. If not, the board ignores the
Cube and never becomes ready.

## The MAVLink gripper (`GRIP_TYPE` 3)

With `GRIP_TYPE` 3, the gripper is a payload board on a MAVLink link. The
autopilot sends `MAV_CMD_DO_GRIPPER` to the board for each grab or release.

### Setup

| Parameter | Value |
|---|---|
| `GRIP_ENABLE` | 1, then reboot |
| `GRIP_TYPE` | 3 (MAVLink) |
| `GRIP_MAV_COMPID` | The component ID of the board, 25 to 99. The default 0 is "not set": the aircraft then does not arm with `GRIP_TYPE` 3 |
| `MAV_PAY_PORTS` | The port of the board |
| `GRIP_AUTOCLOSE` | 0. With `GRIP_TYPE` 3 it has no effect: the autopilot never grabs by itself |

WARNING: Keep the automatic releases off. Make sure that `FS_OPTIONS` bit 5
("Release Gripper") is clear. Make sure that `FLIGHT_OPTIONS` bit 2
("Release gripper on thrust loss") is clear. If not, a failsafe or a thrust
loss can drop the payload.

### How a release occurs

- A release or a grab can come from a mission item, the ground station, the
  companion, a script or the pilot's RC switch.
- The autopilot refuses a gripper command of the companion while the RC
  cut-off switch is on ([chapter 5](05-companion-control.md)). The
  pilot's RC switch and the ground station can always release.
- The autopilot sends one `MAV_CMD_DO_GRIPPER` to the board for each
  request. It sends it also when the gripper is already in the requested
  state, because the board can have restarted. The board decides: after a
  restart it refuses a release until it gets a grab.
- The autopilot never sends a command by itself. It sends nothing at boot,
  and nothing when the link of the board starts again. It never sends a
  command again.
- The answer of the board (`COMMAND_ACK`) sets the state: grabbed or
  released. The autopilot accepts the answer only on the link of the
  command.
- If the board does not answer in 3 seconds, the state becomes unknown. The
  autopilot does not send the command again.

### How the autopilot pairs the answers (F-9b)

The board answers each command at once, in the order that it gets them. Its
answer does not tell which action it answers. Thus the autopilot pairs each
answer with its command by the order of the commands:

- The autopilot keeps a list of the commands that it sent, the oldest first.
  The list has a maximum of 4 commands.
- An answer pairs with the oldest command in the list. The autopilot then
  removes that command from the list.
- Only the answer to the newest command, while it waits, sets the state and
  sends a text.
- An answer to a replaced command or to a command after its 3-second limit
  changes nothing. The autopilot sends no text for it.
- After 5 seconds, the autopilot removes a command from the list. Thus one
  lost answer does not move the pairs of the answers that follow.

The result: a "released" report always belongs to a release command.

If the board does not send an answer, the next answer can pair with the
older command. The autopilot then ignores it, and the newer command gets
`Gripper: no answer from payload board <n>`. The state is then unknown, not
a false success.

### The answers to a MAVLink requester

A ground station or a companion that sends `MAV_CMD_DO_GRIPPER` gets two
answers:

1. At once: `MAV_RESULT_IN_PROGRESS`.
2. Later: one final `COMMAND_ACK` with the answer of the board. If the board
   does not answer in 3 seconds, the final answer is `MAV_RESULT_FAILED`.

| First answer | Description |
|---|---|
| `MAV_RESULT_IN_PROGRESS` | The command went to the board. A final answer comes later |
| `MAV_RESULT_TEMPORARILY_REJECTED` | A command still waits for its answer, or the link of the board is busy, or the RC cut-off switch is on (a command of the companion). Nothing was sent |
| `MAV_RESULT_DENIED` | The sender is on a restricted link that cannot command the gripper (an unsigned link, a payload port or the ADS-B port). Nothing was sent |
| `MAV_RESULT_FAILED` | No link to the board. Nothing was sent |

The action must be exactly 0 (release) or 1 (grab), and the number of the gripper 0 or 1. All other
values get `MAV_RESULT_DENIED`, and nothing moves. A mission with such a value is
refused at its upload. This rule applies to each gripper type. It is in this tree, gate pending.

A new request from a source without a MAVLink requester (for example the RC
switch) can replace a request that waits. The requester of the replaced
request then gets the final answer `MAV_RESULT_FAILED` with
`result_param2` 2.

### Gripper messages

| Message | Description | What to do |
|---|---|---|
| `Gripper load releasing` | The release command went to the board | Wait for the answer |
| `Gripper load grabbing` | The grab command went to the board | Wait for the answer |
| `Gripper load released` | The board accepted the release | Nothing |
| `Gripper load grabbed` | The board accepted the grab | Nothing |
| `Gripper: payload board refused (<n>)` | The board did not accept the command. `<n>` is its result code | Examine the board. The state is unknown |
| `Gripper: no answer from payload board <n>` | No answer to the command in 3 seconds. This also occurs when an earlier answer was lost (refer to the pairs above). The state is unknown | Examine the board and its link. Do not assume a release |
| `Gripper: no link to payload board <n>` | No heartbeat from the board since boot | Examine the wiring, `MAV_PAY_PORTS` and the board's system ID |
| `Gripper: payload board <n> link busy` | The link had no space for the command | Send the command again |

A late answer to a replaced or timed-out command gives no message. At the
date of this book, no fielded aircraft uses `GRIP_TYPE` 3.

The ground station can also show who gave the last command to the gripper: the
pilot, the station, the companion, a mission or a script. It gets this as the
value VX_GRIP on a signed link. This part is in this tree, gate pending.

### The mission item "gripper"

This part is in this tree, gate pending. The mission always continues after this item, also
when the load is not released. The aircraft then flies on with the load, for example back
home.

| Message | Description | What to do |
|---|---|---|
| `Gripper Released` or `Gripper Grabbed` | A servo or EPM gripper got the command. It has no sensor that confirms the result | Examine the load, if you can see it |
| `Gripper release sent` or `Gripper grab sent` | The command went to the payload board | Wait for `Gripper load released` or `Gripper load grabbed` |
| `Mission: load NOT released` or `Mission: load NOT grabbed` | The board refused the command, or the command was not sent (no gripper, no servo output, no link or a busy link) | Decide if the aircraft continues the mission |
| `Mission: load release not confirmed` or `Mission: load grab not confirmed` | The board did not answer in 3 seconds, or a new command replaced this one | The state of the load is not known. Do not assume a release |

WARNING: After `Mission: load NOT released` or `Mission: load release not confirmed` the load
can still be on the aircraft. Keep persons away from the landing point.

### A payload place that does not release (F-21)

In AUTO, the mission item "payload place" lowers the aircraft and then
releases the load. With `GRIP_TYPE` 3 the board must confirm the release in
5 seconds. If the board refuses, does not answer, or has no link, the
aircraft sends the warning `PayloadPlace: release failed, ...`. Then the
rule depends on the place of the aircraft (owner ruling R6, in the fleet since
`0ecdbdd169`).

After a good release the mission continues: the aircraft climbs, also when it
waited on the ground for the answer of the board.

`PLDP_DELAY` (0 s to 120 s) is the wait on the ground before this climb. It starts
when the release is complete: with `GRIP_TYPE` 3 this is the answer of the board. So
the time on the ground is `PLDP_DELAY` plus the time of the release, 5 s at most.
State: in this tree, gate pending.

WARNING: The motors turn in this wait, and the aircraft then climbs. Do not go near
the aircraft.

The next two rules are for a release that failed.

**The aircraft landed.** It does not take off again. The motors stay at
ground idle. The mission stops with
`PayloadPlace: mission stopped, on the ground`. Disarm it as usual. The
companion cannot start the mission again or change it there. The ground station
can (in this tree, gate pending).

WARNING: The motors turn at ground idle. Do not go near the aircraft until it
is disarmed.

After a touch-down that the land detector did not confirm, the aircraft first
descends slowly (0.5 m/s or less) for 3 s or more. It does this to be sure. It climbs
only if its height falls in this time. State of this rule: in this tree, gate pending.

If the aircraft lands before the place starts its release, it sends
`PayloadPlace: release failed, landed, not released`. The load is still on the
aircraft. State: in this tree, gate pending.

**The aircraft is in the air.** It does these steps:

1. It climbs to the altitude where the descent started. Before this climb it
   can lose up to 1.5 m of height.
2. It stops the mission and sends `PayloadPlace: mission stopped, holding`.
   The aircraft holds its position in AUTO. The mission does not go to the
   next item.

The load can hang on something at the ground, and then the aircraft cannot climb. If it does
not come 0.5 m higher in 60 s, it stops the climb. It sends
`PayloadPlace: no climb, mission stopped, holding` and holds 0.3 m lower, so that it does
not pull. It does not land by itself. This part is in this tree, gate pending.

WARNING: After `no climb` the aircraft can be attached to the ground. Do not select RTL or a
climb. Select LAND only if the area below the aircraft is clear of the load and of persons.

WARNING: The load is still on the aircraft. Examine the board and its link
before you start the item again.

To end the hold, change the flight mode (for example to LOITER or RTL). A
return to AUTO starts the place item again, from the beginning of the item
(with `MIS_RESTART` 0). The ground station can also send the mission start
command. If you do not want a new try, do not return to AUTO.

### A payload place that ends in the air

The aircraft can end the descent before the load touches the ground. This occurs after the
largest descent of the item (param1), and with `PLDP_RNG_MAX` when no rangefinder operates.
The aircraft climbs, and the mission continues with the load. It gives the reason and then
the warning `PayloadPlace: not released, load on board`. This warning is in this tree, gate
pending.

### A payload place with a landing pad

This applies only with `PLND_ENABLED` 1
([chapter 7](07-safety-and-operating-rules.md#the-landing-pad)). The aircraft
releases the load at the pad that the companion sees. If it does not see a pad,
it releases at the planned drop point. If it cannot use the pad, it climbs to the
height where the descent started, flies back to the planned drop point and
releases there. If it does not reach that height or that point in its time, it
does not release: it climbs with the load and the mission stops.

### Close the gripper before each payload place

CAUTION: Close the gripper (LATCH or a grab command) after you attach the
load, and before the mission starts. If the last known state of the gripper
is "released", the place item sends `PayloadPlace: Abort: Gripper Open` and
`PayloadPlace: not released, gripper is open`. The aircraft then does not
descend and does not release. The mission goes to the next item. The second text
is in this tree, gate pending.

If you change the mode after a release and then select AUTO again, the same item can start
again. Its load is delivered, so only the first text comes.

## The Ranger drop release today

Ranger does not use `GRIP_TYPE` 3 at this time. Its parameter file sets the
servo gripper (`GRIP_TYPE` 1) on output 13. The drop board on TELEM2 reads
that output from the servo output stream, and moves the pin of the door
latch. The full description is in docs/RANGER_SETUP.md section 12, in the
autopilot-setup folder.

- The board is latched at power-up. It opens only on a release after it saw
  a grab (LATCH) since it or the Cube started.
- The pilot uses the SC slide switch (RC7, `RCn_OPTION` 19). The 1945 µs end
  is LATCH. The middle does nothing. The 1045 µs end is RELEASE.
- An RC gripper switch needs an owner decision. For Ranger, this is D-154.

WARNING: Before take-off, put the SC switch at the LATCH end. A switch at
RELEASE when the system starts cannot drop the payload. But the board then
does not become ready until the switch goes to LATCH.

## Companion segments in AUTO for Plane and QuadPlane

This part applies only to a Plane or QuadPlane airframe. At the date of this
book, the Vortex fleet has no Plane airframe. A release to a Plane airframe
needs that airframe with its measured model and a hardware-in-the-loop test.

A mission can give control to the companion for one part of the flight, then
take it back. Copter has this upstream. The Vortex commits add it to Plane
and QuadPlane (item F-10). Item F-22 corrects the limits of a segment on
Plane and QuadPlane.

### The mission items

- `MAV_CMD_DO_GUIDED_LIMITS` sets the limits of the segment that comes after it.
- `MAV_CMD_NAV_GUIDED_ENABLE` with param1 1 starts the segment.

| Limit of `MAV_CMD_DO_GUIDED_LIMITS` | Description |
|---|---|
| param1 | Time in seconds from the start of the segment. A zero gives the default time limit of 60 seconds |
| param2 | Lowest height in metres above the EKF origin |
| param3 | Highest height in metres above the EKF origin |
| param4 | Largest horizontal distance in metres from the start of the segment |

A zero disables a height limit or the distance limit. A zero does not
disable the time limit.

The limits belong to the segment (in this tree, gate pending). This applies to
Copter, Rover and Plane:

- At each start of a segment, the aircraft reads its limits item from the
  mission. A jump directly to the segment item, an upload and a new AUTO give the
  same limits.
- A segment does not use the limits of a different segment. With no limits item
  of its own it has no limits on Copter and Rover, and 60 seconds on Plane.
- If you upload a mission with different limits for the active segment, it
  starts again with the new limits.

### The time limit of a segment

Each segment has a time limit (owner ruling S-106).

- If the limits item gives a time, the segment ends after that time.
- If the limits item gives no time, the segment ends after 60 seconds.
- If the mission has no limits item, the segment also ends after 60
  seconds.
- When the 60-second default applies, the autopilot sends
  `Guided segment: default time limit 60 s` at the start of the segment.
- No parameter changes the default.

Thus a segment always ends, also when the companion does nothing.

### What occurs in a segment

- The aircraft stays in AUTO. It accepts the companion's setpoints as in
  GUIDED.
- It holds its position until the first setpoint comes.
- When AUTO continues at the same segment item with the same limits, the segment
  keeps its start time and its start position. This applies to Copter, Rover and
  Plane.
- When a limit trips, the segment ends. AUTO continues with the next item.
- A ground station can end the segment with
  `MAV_CMD_DO_SET_MISSION_CURRENT`.
- A segment keeps the flight type of its start. A plane in forward flight
  loiters at the companion's target. A QuadPlane that hovers stays a VTOL
  and flies to each target in VTOL flight.
- A VTOL transition in a segment is not possible. `Q_GUIDED_MODE` does not
  change a forward-flight segment into a VTOL loiter.
- A segment uses `WP_LOITER_RAD`, not the radius of a reposition.
- A jump to the item of the active segment does not start the segment
  again. The segment continues. It keeps its target, its start time and its
  start position. The autopilot sends `Guided segment continues (...)`.
- If a height limit or the distance limit is set and the autopilot has no
  position data for 2 seconds, the segment ends.

These commands operate only in GUIDED, not in a segment: the guided speed,
altitude and heading changes, the airspeed setpoint and
`SET_ATTITUDE_TARGET`. A station `MAV_CMD_DO_REPOSITION` operates in a
segment, and the aircraft stays in AUTO. After it the companion has no control
until the segment ends (in this tree, gate pending, refer to
[chapter 5](05-companion-control.md#the-operator-wins)).

### The early end of a segment

Owner ruling S-106 lets the companion end its own segment before a limit
trips. The rules are these:

- The companion can end only an active segment.
- The mission then continues with its next item. The companion cannot
  select a different item.
- The autopilot sends `Guided segment: ended by companion`.

The companion uses the DDS vehicle command `CMD_END_SEGMENT` (7) for the
early end (item F-19):

- The command needs control: the segment is active and the aircraft is
  armed. The companion is in control in its segment with no request.
- With no active segment the command is refused, and nothing changes.
- While the aircraft is on the ground, the command is refused if the mission
  can lift the aircraft after the segment. On a QuadPlane this is always so.
- The command changes no flight mode. The aircraft stays in AUTO.
- While the RC cut-off switch is on, the command is refused. Refer to
  [chapter 5](05-companion-control.md).

### Rules for a mission with a segment

1. Give each segment its own limits item.
2. Put a time limit in param1 of each limits item. Use a whole number from
   1 to 65535.
3. Put the limits item before the segment item, with no NAV item between.
4. Put a NAV item after each segment item. The aircraft flies that item
   when the segment ends.
5. Make the time limit longer than the task of the companion.
6. Do not use a jump to the segment item to get more time. The segment
   keeps its first start time.

CAUTION: Two segment items after one limits item are an error. The second
segment has no limits on Copter and Rover, and only 60 seconds on Plane.

### Segment messages

| Message | Description |
|---|---|
| `Guided segment started (fixed wing)` or `Guided segment started (VTOL)` | The segment started, with its flight type |
| `Guided segment continues (fixed wing)` or `Guided segment continues (VTOL)` | A jump started the item of the active segment again. The segment continues with its first start time and start position |
| `Guided segment: no position, skipped` | The aircraft had no position from the EKF origin. The segment did not start |
| `Guided segment: fence off, skipped` | No fence that limits the distance was on. The segment did not start. AUTO continues |
| `Guided segment: default time limit 60 s` | The mission gave no time limit. The segment ends after 60 seconds |
| `Guided segment: no limits` | Copter and Rover: the segment has no limits item, or a limits item with only zeros. It ends when a person acts |
| `Guided segment: new limits` | An upload changed the limits of this segment. The segment started again with the new limits |
| `Guided segment: limits not read, skipped` | The aircraft could not read the limits from its mission. The segment did not start. AUTO continues. Upload the mission again |
| `Guided segment: time limit` | The time limit tripped. AUTO continues |
| `Guided segment: ended, failsafe` | A failsafe or the fence flies the mission. The companion has no control. AUTO continues |
| `Guided segment: lowest height` | The lowest height limit tripped. AUTO continues |
| `Guided segment: highest height` | The highest height limit tripped. AUTO continues |
| `Guided segment: distance limit` | The distance limit tripped. AUTO continues |
| `Guided segment: position lost` | A height or distance limit had no position data for 2 seconds. The segment ended. AUTO continues |
| `Guided segment: ended by companion` | The companion ended its segment. AUTO continues |
| `VTOL transition refused in guided segment` | A VTOL transition command came in a segment. The command gets DENIED |

The autotests `VortexPlaneNavGuided` and `VortexQuadPlaneNavGuided` test
these segments in SITL. SITL flies a generic model. The tests are not
evidence for a Vortex airframe (owner decision S-77).
