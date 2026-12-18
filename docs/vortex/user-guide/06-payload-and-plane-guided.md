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
  the board. It forwards the other messages, for example to the ground
  station and the companion. It does not act on them.
- Thus the board cannot arm, fly, change a mode, a mission, the fence or a
  parameter. It cannot write a file, reboot the aircraft or give RC input.
- To the board, the autopilot forwards only heartbeats and frames addressed
  to a component on that link.
- The autopilot signs the forwarded frames of the board again for each
  output link that signs. Thus a signed ground station can read them.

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
| `GRIP_MAV_COMPID` | The component ID of the board, 25 to 99. Default 26 |
| `MAV_PAY_PORTS` | The port of the board |
| `GRIP_AUTOCLOSE` | 0 |

WARNING: Keep the automatic releases off. Make sure that `FS_OPTIONS` bit 5
("Release Gripper") is clear. Make sure that `FLIGHT_OPTIONS` bit 2
("Release gripper on thrust loss") is clear. If not, a failsafe or a thrust
loss can drop the payload.

### How a release occurs

- A release or a grab can come from a mission item, the ground station, the
  companion, a script or the pilot's RC switch.
- The autopilot sends one `MAV_CMD_DO_GRIPPER` to the board for each
  request.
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
| `MAV_RESULT_ACCEPTED` with `result_param2` 1 | The gripper is already in the requested state. Nothing was sent |
| `MAV_RESULT_TEMPORARILY_REJECTED` | A command still waits for its answer, or the link of the board is busy. Nothing was sent |
| `MAV_RESULT_FAILED` | No link to the board. Nothing was sent |

A new request from a source without a MAVLink requester (for example the RC
switch) can replace a request that waits. The requester of the replaced
request then gets the final answer `MAV_RESULT_FAILED` with
`result_param2` 2.

### Gripper messages

| Message | Description | What to do |
|---|---|---|
| `Gripper load releasing` | The release command went to the board | Wait for the answer |
| `Gripper load grabbing` | The grab command went to the board | Wait for the answer |
| `Gripper load released` | The board accepted the release, or the gripper was already released | Nothing |
| `Gripper load grabbed` | The board accepted the grab, or the gripper was already grabbed | Nothing |
| `Gripper: payload board refused (<n>)` | The board did not accept the command. `<n>` is its result code | Examine the board. The state is unknown |
| `Gripper: no answer from payload board <n>` | No answer to the command in 3 seconds. This also occurs when an earlier answer was lost (refer to the pairs above). The state is unknown | Examine the board and its link. Do not assume a release |
| `Gripper: no link to payload board <n>` | No heartbeat from the board since boot | Examine the wiring, `MAV_PAY_PORTS` and the board's system ID |
| `Gripper: payload board <n> link busy` | The link had no space for the command | Send the command again |

A late answer to a replaced or timed-out command gives no message. At the
date of this book, no fielded aircraft uses `GRIP_TYPE` 3.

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
and QuadPlane (item F-10).

### The mission items

- `MAV_CMD_DO_GUIDED_LIMITS` sets the limits of the next segment.
- `MAV_CMD_NAV_GUIDED_ENABLE` with param1 1 starts the segment.

| Limit of `MAV_CMD_DO_GUIDED_LIMITS` | Description |
|---|---|
| param1 | Time in seconds from the start of the segment |
| param2 | Lowest height in metres above the EKF origin |
| param3 | Highest height in metres above the EKF origin |
| param4 | Largest horizontal distance in metres from the start of the segment |

A zero disables a limit. AUTO clears the limits each time it starts.

### What occurs in a segment

- The aircraft stays in AUTO. It accepts the companion's setpoints as in
  GUIDED.
- It holds its position until the first setpoint comes.
- When a limit trips, the segment ends. AUTO continues with the next item.
- The companion can also end the segment with
  `MAV_CMD_DO_SET_MISSION_CURRENT`.
- A segment keeps the flight type of its start. A plane in forward flight
  loiters at the companion's target. A QuadPlane that hovers stays a VTOL
  and flies to each target in VTOL flight.
- A VTOL transition in a segment is not possible. `Q_GUIDED_MODE` does not
  change a forward-flight segment into a VTOL loiter.
- A segment uses `WP_LOITER_RAD`, not the radius of a reposition.
- When AUTO resumes a segment, for example after a fence return, the segment
  keeps its limits, its start time and its start position.

These commands operate only in GUIDED, not in a segment: the guided speed,
altitude and heading changes, the airspeed setpoint and
`SET_ATTITUDE_TARGET`. A station `MAV_CMD_DO_REPOSITION` operates in a
segment, and the aircraft stays in AUTO.

### Segment messages

| Message | Description |
|---|---|
| `Guided segment started (fixed wing)` or `Guided segment started (VTOL)` | The segment started, with its flight type |
| `Guided segment: no position, skipped` | The aircraft had no position from the EKF origin. The segment did not start |
| `Guided segment: time limit` | The time limit tripped. AUTO continues |
| `Guided segment: lowest height` | The lowest height limit tripped. AUTO continues |
| `Guided segment: highest height` | The highest height limit tripped. AUTO continues |
| `Guided segment: distance limit` | The distance limit tripped. AUTO continues |
| `VTOL transition refused in guided segment` | A VTOL transition command came in a segment. The command gets DENIED |

The autotests `VortexPlaneNavGuided` and `VortexQuadPlaneNavGuided` test
these segments in SITL.
