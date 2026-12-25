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
| The vehicle processes only HEARTBEAT, COMMAND_ACK and STATUSTEXT from the board (F-18) | `GCS_MAVLINK::restricted_message_gate()` in `GCS_Companion.cpp` |
| The vehicle forwards only 7 messages of the board, to the station and the companion (F-18, table below). It refuses each other message | `vortex_forward_allowed()` in `libraries/GCS_MAVLink/MAVLink_routing.cpp` |
| To the board the vehicle forwards only heartbeats and frames addressed to a component on that link | `libraries/GCS_MAVLink/MAVLink_routing.cpp` |
| From the companion the vehicle forwards only the heartbeat, four commands and FILE_TRANSFER_PROTOCOL to the board (F-18, CR-0007) | `vortex_forward_allowed()` |
| The board's link gives at most 4 routes (F-18) | `MAVLink_routing::restricted_route_allowed()` |
| The vehicle signs the board's forwarded frames again for each out link that signs, so a signed station can read them. Frames from other links go out as received | `MAVLink_routing::resend()` |
| The board is never RC input. Its link has the class PAYLOAD ([section 3.2](03-2-mavlink-rules.md)) | `is_companion_rc_input()` and `link_class()` in `GCS_Companion.cpp` |
| The port passes the signing pre-arm check | `GCS::signing_exemption_prearm_check()` in `GCS_Signing.cpp` |

So the board cannot arm, fly, change a mode, a mission, the fence or a
parameter, write a file, reboot the vehicle or give RC input.

### What goes through the payload port (F-18)

F-9 forwarded each message of the board that the vehicle did not process.
F-18 (owner ruling S-79) makes this an allow list:

| Direction | Messages | Condition |
|---|---|---|
| Board to vehicle | HEARTBEAT, COMMAND_ACK, STATUSTEXT | The vehicle processes them. It processes no other message of the board |
| Board to the station and the companion | HEARTBEAT, STATUSTEXT, COMMAND_ACK, NAMED_VALUE_INT, PARAM_VALUE, FILE_TRANSFER_PROTOCOL, AUTOPILOT_VERSION | The target system is absent, 0, this vehicle or the station (`MAV_GCS_SYSID`). The out link is an unrestricted link or the companion's link |
| Station to board | Each frame addressed to a component on the board's link | The D-135 rule. No broadcast |
| Companion to board | HEARTBEAT, FILE_TRANSFER_PROTOCOL, and COMMAND_LONG with MAV_CMD_USER_1, MAV_CMD_USER_2, MAV_CMD_USER_4 or MAV_CMD_REQUEST_MESSAGE | The frame has the system id of this vehicle and a component id from 191 to 194 |

The fault classes that these lists close:

- The vehicle signed again each known message of the board, for each
  target (audit item M-21). A board frame for a second vehicle thus got a
  correct signature on the station's link. Now the vehicle forwards only
  the 7 messages, and never to a different system.
- A restricted source sent frames through the vehicle to the board with a
  false identity (audit item M-20). The board cannot check a signature,
  so it trusted the ids in the frame. Now only a frame with the identity
  of the companion goes to the board, and only the messages of the table.

What a correct setup loses:

- A command of the board to the autopilot is refused and counted
  ("MAV3: restricted source, 12 refused"). An example is
  MAV_CMD_SET_MESSAGE_INTERVAL. Set the stream rates of the board's port
  with the `MAVn` rate parameters.
- The companion cannot send MAV_CMD_USER_3 or a parameter write to the
  board through the autopilot. The station can.

The companion can update the firmware of a board through the autopilot
(CR-0007). It sends the image with FILE_TRANSFER_PROTOCOL, installs it with
MAV_CMD_USER_4, and reads the status with MAV_CMD_USER_2 and
MAV_CMD_REQUEST_MESSAGE. The board installs only an image with a correct
signature.

One more fact for the station:

- The station gets a targeted answer of the board only if its system id
  is `MAV_GCS_SYSID`.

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
  again. `GRIP_AUTOCLOSE` has no effect with this type (F-21, GR-5): the
  backend returns false from `autoclose_allowed()`, so the autoclose of
  `AP_Gripper_Backend::update()` does not grab.
- A request goes to the board also when the state is already the asked one
  (F-21, GR-2). Refer to [A request in the asked state](#a-request-in-the-asked-state-f-21).
- A companion source can send MAV_CMD_DO_GRIPPER (F-18, R1). While
  the RC cut-off is on, its command gets MAV_RESULT_TEMPORARILY_REJECTED
  and nothing is sent (owner ruling S-101,
  [section 3.2](03-2-mavlink-rules.md#the-companion-lists-of-permitted-items-r1)).
  The pilot's RC switch and the station can always release.
- A link with the class UNSIGNED, PAYLOAD or ADSB cannot command the
  gripper.
- The board's COMMAND_ACK sets the state. Only an answer on the channel of
  the command counts (`6bbbc08562`). The same ids on another link (for
  example the unsigned companion link) do not.
- Each answer pairs with its own command, by the order of the commands
  (F-9b). Refer to [Answer pairing (F-9b)](#answer-pairing-f-9b).
- With no answer in 3 s (`ANSWER_TIMEOUT_MS` in
  `libraries/AP_Gripper/AP_Gripper_Confirm.h`), the state becomes not known.
  The command is not sent again.

### A request from a MAVLink requester

`AP_Gripper_MAVLink::command_from()` makes MAV_CMD_DO_GRIPPER a
long-running command (SPEC 8.1):

| Case | First COMMAND_ACK | Final COMMAND_ACK |
|---|---|---|
| Sent to the board (also when the state is already the asked one, F-21) | MAV_RESULT_IN_PROGRESS | The board's answer, or MAV_RESULT_FAILED after 3 s with no answer |
| Another request waits for its answer | MAV_RESULT_TEMPORARILY_REJECTED | none |
| A request with no MAVLink requester replaces the one that waits | | MAV_RESULT_FAILED with result_param2 2 (`b6fc08742e`) |

The contract deadline for the final COMMAND_ACK is 3.5 s after the IN_PROGRESS.

### A request in the asked state (F-21)

Before F-21, a release in the state RELEASED sent nothing. It gave
MAV_RESULT_ACCEPTED with `result_param2` 1 and the text "Gripper load
released". A grab in the state GRABBED did the same. The state is only what
the Cube believes. The board can have restarted: it is then not ready, and
a release needs a grab first. A person can have latched the pin again. So
the old state hid the truth, and a new release had no effect.

Now `AP_Gripper_MAVLink::request()` sends each request, also in the asked
state. The board decides (`drop.c` in the board code):

| The board | A second RELEASE | A second GRAB |
|---|---|---|
| Ready, pin open | MAV_RESULT_ACCEPTED. The pin does not move again | not used |
| Ready, pin latched | MAV_RESULT_ACCEPTED, the pin opens | not used |
| Not ready (restarted, or the Cube was lost) | MAV_RESULT_DENIED. The state becomes unknown | not used |
| Any | not used | MAV_RESULT_ACCEPTED. The board is ready and the pin is in |

What changes for the station and the companion, with GRIP_TYPE 3:

- A release or a grab in the asked state no longer gives MAV_RESULT_ACCEPTED
  with `result_param2` 1. It gives MAV_RESULT_IN_PROGRESS, then the board's
  final COMMAND_ACK.
- The text "Gripper load released" (or "Gripper load grabbed") with no
  "releasing" (or "grabbing") text before it does not occur. The report
  codes `already_released` and `already_grabbed` of the registry do not
  occur for this type. They stay for the servo type.
- The sequence is now "Gripper load releasing", then "Gripper load
  released", or the refusal or no-answer text.

The text strings do not change.

The pilot's manual release logic of `PayloadPlace` stays: a RELEASED state
in the state FlyToLocation or Descent_Start still gives "Abort: Gripper
Open". With the MAVLink type, an old RELEASED state that the board has
since lost (a board restart) gives this abort too, and the mission goes on
with no release. A grab before the flight makes the state known.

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

## Payload place with the MAVLink gripper (F-21)

`PayloadPlace::run()` in `ArduCopter/mode_auto.cpp` (the item
MAV_CMD_NAV_PAYLOAD_PLACE) stayed in the state Releasing with no end when
the board refused the release or did not answer (GR-1). With
`GRIP_TYPE` 3 it now ends:

| Step | Code |
|---|---|
| The state Release sends the release and stores the time in `release_start_ms`. With no link to the board (`valid()` false while `release_needs_confirmation()` is true), the release fails at once | `PayloadPlace::run()`, state Release |
| In the state Releasing, a release that the board has not confirmed (`released()` false) for 5 s fails. A link that is lost meanwhile is not a release | `AP_Gripper_Place::wait_for_release()`, from `PayloadPlace::run()` |
| A failed release sends the warning "PayloadPlace: release failed, <reason>", sets `release_failed` and goes to the state GroundCheck | `PayloadPlace::fail_release()` |
| On the ground the aircraft stays there (R6). After a touchdown with no detected landing, it first descends at 0.5 m/s or less for 3 s, longer only while the land detector sees first signs of a landing. In the air it then goes to Ascent_Start and climbs to `descent_start_altitude_m` | `AP_Gripper_Place::failed_release()` |
| On the ground the mission stops, the motors stay at ground idle until the normal disarm, and the vehicle sends "PayloadPlace: mission stopped, on the ground". The state is FailedLanded | `PayloadPlace::stay_on_ground()` |
| After the climb, the state Ascent at the start altitude goes to the new state Failed, stops the mission (`mission.stop()`) and sends "PayloadPlace: mission stopped, holding" | `PayloadPlace::run()`, state Ascent |
| In the state Failed, the aircraft holds the start altitude with `land_run_horizontal_control()` as in the state Done. `verify()` returns false, so the mission does not go to the next item | `PayloadPlace::run()`, `PayloadPlace::verify()` |

The question to the gripper is `AP_Gripper::release_needs_confirmation()`.
It is true only for GRIP_TYPE 3. The servo and EPM types keep the upstream
behaviour: they have no 5 s limit.

How the hold ends:

- The pilot or the station changes the mode. `ModeAuto::exit()` stops a
  running mission only. The mission is stopped already.
- A return to AUTO runs `ModeAuto::init()` and `mission.start_or_resume()`.
  With `MIS_RESTART` 0 the mission resumes at the place item, and
  `do_payload_place()` starts the item again. It clears `release_failed`.
  With `MIS_RESTART` 1 the mission starts at the first item, as for any
  return to AUTO.
- MAV_CMD_MISSION_START in the hold resumes the mission in the same way.
- MISSION_SET_CURRENT to a later item sets the item. The mission resumes
  there when the pilot or the station starts it again.

The ground station sees MISSION_CURRENT with the place item and the
mission state "not started" during the hold.

`PayloadPlace::run_landed()` acts while the land detector says landed. The
motors go to ground idle in each state. The wait for the board (state
Releasing with a confirming type) and the decision after a failure continue
there. An item that starts on the ground does not take off.

After a good release the mission continues with the climb, also when the
hold on the ground looks like a landing: while the place releases or climbs,
the descent demand does not select the ground contact rule. A manual release
in the descent also gets the ground check, if the release of the place then
fails.

The climb after a failed release can lose up to 1.5 m of height first. The
decisions are pure functions in `libraries/AP_Gripper/AP_Gripper_Place.h`,
with the test `libraries/AP_Gripper/tests/test_gripper_place.cpp`. This rule
is in the fleet since `0ecdbdd169` (gate GREEN, 2026-12-24).

The landing pad can move only the descent of a payload place (O4). The states
Descent_Start and Descent use LandingTarget::DESCENT_CONTINUES: the descent
does not stop or slow for the pad. After a refused pad the state Return first
climbs straight up to the start height, with LandingTarget::NOT_USED. Then it
flies back to the planned drop point, with LandingTarget::PLANNED_POINT. If the
aircraft does not reach the height (20 s to 300 s) or the point (20 s to 60 s)
in its time, `fail_release()` applies with the text "PayloadPlace: release failed, point not
reached". The motors are then in flight, so the aircraft climbs with the load
and the mission stops. Each other state uses LandingTarget::NOT_USED. So the pad
has no effect in the hold, the release, the confirmation and the climb. The
rules are in [section 3.7](03-7-other-changes.md#the-payload-place). This part
is built, gate pending.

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

The class `AP_Gripper_Confirm` keeps the commands that the vehicle sent, the
oldest first, in `sent_commands[]`
(`libraries/AP_Gripper/AP_Gripper_Confirm.h`). `AP_Gripper_MAVLink` uses it.
The class takes the time as an argument, so that a unit test
(`libraries/AP_Gripper/tests/test_gripper_confirm.cpp`) proves it.

| Item | Code |
|---|---|
| One entry | The struct `SentCommand`: `seq` (the number of the command), `sent_ms` (its send time) and `action` (what it asked, F-21) |
| Size | At most 4 entries (SENT_MAX). When the list is full, `push()` drops the oldest entry |
| Numbers | `command_seq` increases by one for each command sent. `current_seq` is the number of the command whose answer the backend waits for |
| Expiry | `expire()` removes the entries older than 5 s from the front (`STALE_MS`) |

`sent()` expires the old entries, then adds the new command with `push()`
and sets `current_seq`.

### Pairs by order

`answer()` does these steps for each final answer from the board (not
IN_PROGRESS) on the channel of the command:

1. Remove the expired entries (`expire()`). If `skipped_answers` is
   more than 0, this answer belongs to a command that the full list
   dropped: use one count up and stop (F-21, GR-4).
2. Take the oldest entry (`pop()`). If the list is empty, the answer
   is for no command that the vehicle sent. Ignore it.
3. If the backend waits for no answer, the answer belongs to a timed-out
   command. Ignore it: no state change and no text. If the entry is not
   `current_seq`, the answer belongs to a replaced command, or an older
   answer was lost. Ignore it, unless each entry asked the same action as
   the waiting command (refer to
   [One lost answer and the next command](#one-lost-answer-and-the-next-command-f-21-gr-3)).
4. Otherwise the answer is for the current command. Set the state, send the
   text and send the final COMMAND_ACK to the requester.

A late answer also removes its own entry. Thus it cannot pair with a newer
command.

### Results of the design

- A "released" text always belongs to a release command.
- When the board loses an answer, the next answer pairs with the older
  entry. With a different action in between, it is ignored. The newer
  command then times out after 3 s: "no answer", the state is not known.
  The result is never a false success.
- The 5 s expiry stops one lost answer from a shift of all later pairs. The
  board answers at once, so an answer after 5 s is out of contract.
- The wire format does not change.

### One lost answer and the next command (F-21, GR-3)

With the rules above, one lost answer made the retry fail: the retry's
answer paired with the old entry, was ignored, and the retry ended with "no
answer". F-21 changes step 3. The entry has the field `action`.

An answer that pairs with an older entry is a true answer for the waiting
command if the older entry and each entry up to the waiting command asked
the same action (`all_are()`). The board then did, or refused, that action,
whichever command the answer belongs to. The other entries stay until their
answers come or expire: this answer can also be a late one of the older
command. A release after a release is the same physical action, so a release
that is reported "released" is a real release.

| Orders | Result |
|---|---|
| Release, no answer; the same release again within 5 s | The answer of the retry counts: IN_PROGRESS, ACCEPTED. The other action in the next 5 s can end with "no answer" |
| Release, no answer; the retry after 5 s | The old entry is gone. The answer of the retry counts |
| Release, no answer; a grab within 5 s | The answer is unclear (a release or a grab). The grab ends with "no answer". No false state. The next grab within 5 s counts |
| A grab replaced by a release, with a late answer | As before F-21 |

The case with a different action in between cannot be solved with no wire
change: the one ACK can be the answer to the lost release or to the grab.
The smallest wire change is that the board echoes the action in
`result_param2` of its COMMAND_ACK (for example action plus 1). The vehicle
then pairs by the action and not by the order. This is not in F-21.

### Answers outside the contract (F-21, GR-4)

| Case | Behaviour |
|---|---|
| An answer with MAV_RESULT_IN_PROGRESS | Ignored with no pairing. The board does not send it |
| An answer after the 5 s expiry | The entry is gone. The answer can pair with a newer command. This is out of contract. The same action gives a true result. A different action can give a false result. Only the action echo above closes it |
| More than 4 commands in 5 s | `push()` drops the oldest entry and counts it in `skipped_answers`. The next answer is used up for it, so the answers keep their commands. The count ends after 5 s |

The `-Werror=shadow` fix `4f11aaa267` renamed the list from `sent` to
`sent_commands` ([chapter 7](07-debug-lessons.md)).

## Tests

| Test | What it proves |
|---|---|
| `VortexPayloadPort` | Source check, refused commands, the forward lists in each direction: board to station, board to companion, station to board, companion to board |
| `VortexPayloadPortSigning` | The payload port is exempt and passes the pre-arm check. Every other port except USB drops unsigned frames. The S-59 emergency functions work |
| `VortexPayloadGripper` | One DO_GRIPPER for each command, from a signed station and a mission item. Nothing at a vehicle reboot, a board reboot, a lost board or noise on the port |
| `VortexPayloadGripperLua` | A script release through `gcs:run_command_int()` reaches the board one time |
| `VortexPayloadGripperAcks` | IN_PROGRESS, the final ACK, FAILED after 3 s, TEMPORARILY_REJECTED. F-21: a release while released and a grab while grabbed go to the board |
| `VortexPayloadPlaceRelease` | F-21, R6: a confirmed release goes on. After a touchdown with a refused, missing or late answer, the aircraft stays on the ground and the mission stops. In the air it climbs and holds |
| `VortexFaultPlaceLink` | R6: no link to the board, or a link lost after the release: the aircraft stays on the ground |
| `VortexFaultPlaceHold` | R6: in the hold, an RC loss or a low battery gives RTL, a landing and a disarm |
| `VortexFaultPlaceDelay` | F-21: a release that ends some seconds after the touchdown, and the mission then continues |
| `VortexFaultPlaceManualRelease` | R6: a manual release before the touchdown detection, then a refused release: the aircraft stays on the ground |
| `VortexPayloadGripperLostAnswers` | F-21: a lost answer and the same release again (it counts), a lost release answer and then a grab (no answer, no false state, the next grab counts), a retry after 5 s, five commands in 4 s (each answer keeps its command) |
| `VortexPayloadGripperResults` | F-9 results: no link (FAILED and the no-link text, nothing sent), link busy (TEMPORARILY_REJECTED and the link-busy text, with the board's link locked by SERIAL_CONTROL EXCLUSIVE), replaced (FAILED with result_param2 2 within 3.5 s). F-9b answer orders (a) to (e): a replaced grab with a late ACCEPTED and then DENIED or ACCEPTED for the release; a grab with no answer, so the release ends with "no answer"; a late answer after the 3 s timeout; an RC grab that replaces a release |
| `VortexPayloadSignedForward` | The vehicle signs again the board's frames for a signed station. It does not forward a board command for a different system |
| `VortexCompanionGripper` | The companion's link operates a gripper. An unsigned link gets MAV_RESULT_DENIED |

All are Copter tests. The payload place tests are in
`Tools/autotest/vortex_fault_tests.py` (group `tests3a`). The others are in
`Tools/autotest/vehicle_test_suite.py` (group `tests2b`).
