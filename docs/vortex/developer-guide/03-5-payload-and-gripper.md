# 3.5 Payload port and MAVLink gripper

[Back to chapter 3](03-architecture.md)

Request F-9 (owner decision D-135) added two parts:

- a restricted, signing-exempt port for payload boards (`MAV_PAY_PORTS`);
- a gripper backend that sends MAV_CMD_DO_GRIPPER to a payload board
  (`GRIP_TYPE` 3).

The interface contract is payload-mcu-mavlink in vortex-contracts. Its SPEC
sections 2.1 and 8.1 apply to this code.

## Why

A payload board is a small microcontroller on a serial port, for example
the lights controller of SENTINEL or the drop release of Ranger. It cannot
sign MAVLink. When a signing key is stored, the Cube drops unsigned frames
on every port that is not exempt. So the board needs an exempt port. An
unsigned link can carry any system id, so the vehicle trusts the port, not
the ids in the frames, and restricts the port more than the companion's
link.

## The payload port

| Rule | Code |
|---|---|
| A port is a payload port if its bit is set in `MAV_PAY_PORTS` (bit n: `SERIALn`, bit 20+n: `NET_Pn`). Channel 0 is never a payload port | `GCS_MAVLINK::is_payload_link()` in `libraries/GCS_MAVLink/GCS_Payload.cpp` |
| A frame must have this vehicle's system id and a component id from 25 to 99. Other frames are dropped before the vehicle learns a route from them | `GCS_MAVLINK::payload_source_valid()`, called in `GCS_Common.cpp` |
| The vehicle processes only HEARTBEAT, COMMAND_ACK and STATUSTEXT from the board. It only forwards the other messages | `GCS_MAVLINK::payload_message_processed_locally()` |
| To the board the vehicle forwards only heartbeats and frames addressed to a component on that link | `libraries/GCS_MAVLink/MAVLink_routing.cpp` |
| The vehicle signs the board's forwarded frames again for each out link that signs, so a signed station can read them. Frames from other links go out as received | `MAVLink_routing::resend()` |
| The board is never RC input and is restricted | `is_companion_rc_input()` in `GCS_Companion.cpp` |
| The port passes the signing pre-arm check | `GCS::signing_exemption_prearm_check()` in `GCS_Signing.cpp` |

So the board cannot arm, fly, change a mode, a mission, the fence or a
parameter, write a file, reboot the vehicle or give RC input.

## The MAVLink gripper (`GRIP_TYPE` 3)

| Parameter | Default | Description |
|---|---|---|
| `GRIP_ENABLE` | 0 | 1 enables the gripper |
| `GRIP_TYPE` | 0 | 3: MAVLink, a payload board |
| `GRIP_MAV_COMPID` | 26 | The component id of the board (25 to 99). The board has the vehicle's system id |

The backend is `libraries/AP_Gripper/AP_Gripper_MAVLink.cpp`. Its rules:

- It sends MAV_CMD_DO_GRIPPER to the board one time for each grab or
  release, from any source: a mission item, the station, the companion, a
  script or the pilot's RC switch.
- It never acts by itself. It sends nothing at boot, nothing when the
  board's link starts, stops or starts again, and it never sends a command
  again.
- The board's COMMAND_ACK sets the state. Only an answer on the channel of
  the command counts (`6bbbc08562`). The same ids on another link (for
  example the unsigned companion link) do not.
- Each answer pairs with its own command, by the order of the commands
  (F-9b). Refer to [Answer pairing (F-9b)](#answer-pairing-f-9b).
- With no answer in 3 s (the define GRIPPER_MAVLINK_ANSWER_TIMEOUT_MS), the state
  becomes not known. The command is not sent again.

### A request from a MAVLink requester

`AP_Gripper_MAVLink::command_from()` makes MAV_CMD_DO_GRIPPER a
long-running command (SPEC 8.1):

| Case | First COMMAND_ACK | Final COMMAND_ACK |
|---|---|---|
| Sent to the board | MAV_RESULT_IN_PROGRESS | The board's answer, or MAV_RESULT_FAILED after 3 s with no answer |
| The gripper is already in the asked state | MAV_RESULT_ACCEPTED with result_param2 1. Nothing is sent | none |
| Another request waits for its answer | MAV_RESULT_TEMPORARILY_REJECTED | none |
| A request with no MAVLink requester replaces the one that waits | | MAV_RESULT_FAILED with result_param2 2 (`b6fc08742e`) |

The contract deadline for the final COMMAND_ACK is 3.5 s after the IN_PROGRESS.

### The gripper report texts are a contract

The STATUSTEXT strings in `AP_Gripper_MAVLink.cpp` ("Gripper load
releasing", "Gripper load released" and the others) are the gripper report
of payload-mcu-mavlink. The station and the companion read a release
result only from them. A change to one of these strings is an incompatible
change of that interface (`1a74fb7988`).

### No Lua binding

There is no Lua binding for `AP_Gripper`. A script commands the gripper
through `gcs:run_command_int()` with MAV_CMD_DO_GRIPPER
(`VortexPayloadGripperLua`).

## Setup rules that tests enforce

`VortexAirframeParameters` ([chapter 4](04-tests.md)) fails an airframe file
with `GRIP_ENABLE` 1 if:

- `GRIP_AUTOCLOSE` is not 0 (the Cube would grab by itself);
- `FS_OPTIONS` bit 5 (32) is set (a failsafe would release the gripper);
- `FLIGHT_OPTIONS` bit 2 (4) is set (a thrust loss would release the gripper);
- an RC switch has the gripper function (19) and no owner ruling permits it.

## Answer pairing (F-9b)

### Why

The board answers each addressed MAV_CMD_DO_GRIPPER at once with one
COMMAND_ACK, in the order that it gets them. The ACK does not echo the
action. Before F-9b, the Cube applied any answer to the command that it sent
last. So a late answer to a replaced grab could report "Gripper load
released" and set RELEASED. The real answer to the release was then ignored
(`caaf734640`). Code review found this fault.

### The sent-command list

`AP_Gripper_MAVLink` keeps the commands that it sent, the oldest first, in
`sent_commands[]` (`libraries/AP_Gripper/AP_Gripper_MAVLink.h`):

| Item | Code |
|---|---|
| One entry | The struct `SentCommand`: `seq` (the number of the command) and `sent_ms` (its send time) |
| Size | At most 4 entries (SENT_MAX). When the list is full, `push_sent()` drops the oldest entry |
| Numbers | `command_seq` increases by one for each command sent. `current_seq` is the number of the command whose answer the backend waits for |
| Expiry | `expire_sent()` removes the entries older than 5 s from the front (the define GRIPPER_MAVLINK_STALE_MS) |

`send_command()` expires the old entries, then adds the new command with
`push_sent()` and sets `current_seq`.

### Pairs by order

`handle_command_ack()` does these steps for each final answer from the
board (not IN_PROGRESS) on the channel of the command:

1. Remove the expired entries (`expire_sent()`).
2. Take the oldest entry (`pop_sent()`). If the list is empty, the answer
   is for no command that the vehicle sent. Ignore it.
3. If the backend waits for no answer, or the entry is not `current_seq`,
   the answer belongs to a replaced or timed-out command. Ignore it: no
   state change and no text.
4. Otherwise the answer is for the current command. Set the state, send the
   text and send the final COMMAND_ACK to the requester.

A late answer also removes its own entry. Thus it cannot pair with a newer
command.

### Results of the design

- A "released" text always belongs to a release command.
- When the board loses an answer, the next answer pairs with the older
  entry and is ignored. The newer command then times out after 3 s: "no
  answer", the state is not known. The result is never a false success.
- The 5 s expiry stops one lost answer from a shift of all later pairs. The
  board answers at once, so an answer after 5 s is out of contract.
- The wire format does not change.

The `-Werror=shadow` fix `4f11aaa267` renamed the list from `sent` to
`sent_commands` ([chapter 7](07-debug-lessons.md)).

## Tests

| Test | What it proves |
|---|---|
| `VortexPayloadPort` | Source check, refused commands, forwarded frames in both directions |
| `VortexPayloadPortSigning` | The payload port is exempt and passes the pre-arm check. Every other port except USB drops unsigned frames. The S-59 emergency functions work |
| `VortexPayloadGripper` | One DO_GRIPPER for each command, from a signed station and a mission item. Nothing at a vehicle reboot, a board reboot, a lost board or noise on the port |
| `VortexPayloadGripperLua` | A script release through `gcs:run_command_int()` reaches the board one time |
| `VortexPayloadGripperAcks` | IN_PROGRESS, the final ACK, FAILED after 3 s, ACCEPTED with result_param2 1, TEMPORARILY_REJECTED |
| `VortexPayloadGripperResults` | F-9 results: no link (FAILED and the no-link text, nothing sent), link busy (TEMPORARILY_REJECTED and the link-busy text, with the board's link locked by SERIAL_CONTROL EXCLUSIVE), replaced (FAILED with result_param2 2 within 3.5 s). F-9b answer orders (a) to (e): a replaced grab with a late ACCEPTED and then DENIED or ACCEPTED for the release; a grab with no answer, so the release ends with "no answer"; a late answer after the 3 s timeout; an RC grab that replaces a release |
| `VortexPayloadSignedForward` | The vehicle signs again the board's frames for a signed station |

All are Copter tests in `Tools/autotest/vehicle_test_suite.py`, in the
`tests2b` group of `Tools/autotest/arducopter.py`.
