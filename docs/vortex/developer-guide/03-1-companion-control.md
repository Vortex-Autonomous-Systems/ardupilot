# 3.1 Companion control over DDS

[Back to chapter 3](03-architecture.md)

The interface contract is
[libraries/AP_DDS/COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md).
Read it first. This section tells you how the code is arranged behind it.

> **CAUTION:** The owner rulings of 2026-12-23 (mode rule, mission rule, arm
> rule, permitted parameters) and the stamp check (CR-0023, `DDS_IF_VER` 4)
> are in the fleet since `67859ab324` (gate GREEN, 2026-12-24). A green gate
> is a proof in simulation. No aircraft flew this firmware.

History: the maintenance window (S-100, S-111, S-118, S-119), the parameter
write ban (S-89) and the DDS authority protocol (S-81, S-112: request,
grant, session, waiting request, trust latch) were replaced by S-121..S-126
on 2026-12-21.

## The model

The flight mode is the authority (S-122). The companion is in control
while the vehicle is armed, in GUIDED or in a companion segment of a
mission (S-116), the RC cut-off is off, a fence limits the distance, and
the companion is not "lost".
There is no request, grant, session or latch. The research for the owner
direction examined DJI OSDK and PSDK, PX4 offboard and external modes,
upstream ArduPilot, Auterion and VOXL. No system has a time window or a
long protected list. The pilot always wins, and the mode is the authority.

| Ruling | Rule |
|---|---|
| S-122 | The mode is the authority. Kept: the RC cut-off channel, the setpoint value checks, the setpoint timeout, one loss action |
| S-123 | The companion never selects GUIDED or AUTO in flight. Each takeover needs a mode choice of the station or the pilot |
| S-124 | In flight the companion selects only a safety mode of the vehicle |
| R2 (2026-12-23) | The companion selects a safety mode in flight only with control, or from a safety mode that it selected. It never replaces a mode of the pilot, the station or a failsafe |
| S-125 | Only the pilot or the station arms. On the ground the companion selects GUIDED or a safety mode (R2) |
| S-126 | One DDS call sends "Companion requests control" to the station, at most one time in 10 s, with no state |
| S-120 | `DDS_IF_VER` is the interface version. 3 since the rulings of 2026-12-23, 4 since the stamp check (CR-0023), 5 since the landing pad (O4) |

## Code map

| Layer | File | Main functions |
|---|---|---|
| Control model, watchdog and front door | `libraries/AP_ExternalControl/AP_ExternalControl.cpp` | `refresh_control()`, `update()`, `heartbeat()`, `request_control()`, `note_link_lost()`, `companion_mode_rule()`, `companion_mission_rule()`, `arm_method_rule()`, `cutoff_filter()`, `companion_locked_out()`, `update_lock_active()`, `prearm_check()`, and the front door: `companion_trajectory()`, `companion_attitude()`, `companion_velocity()`, `companion_body_velocity()`, `companion_global_position()`, `companion_airspeed()`, `companion_command()`, `companion_command_check()`, `companion_set_mode()`, `companion_arm()`, `companion_malformed()` |
| Vehicle backends | `ArduCopter/AP_ExternalControl_Copter.cpp`, `ArduPlane/AP_ExternalControl_Plane.cpp`, `Rover/AP_ExternalControl_Rover.cpp` | `set_trajectory()`, `set_attitude()` (Copter), `hold()`, `land()`, `return_to_launch()`, `in_external_control_mode()`, `in_companion_segment()`, `companion_segment_id()`, `in_script_control()`, `companion_safety_mode()`, `get_limits()`, `companion_mode()`, `landed()`, `end_segment()` (Plane) |
| DDS converters | `libraries/AP_DDS/AP_DDS_ExternalControl.cpp` | `handle_trajectory()`, `handle_attitude()`, `handle_heartbeat()`, `handle_control_authority()`, `handle_vehicle_command()`, `arm()`, `disarm()`, `set_mode()`, `start_takeoff()` |
| DDS client | `libraries/AP_DDS/AP_DDS_Client.cpp` | `update_control_config()`, the control status topic, the parameter service, the link loss report |
| Interface version | `libraries/AP_DDS/AP_DDS_config.h` | `AP_DDS_COMPANION_INTERFACE_VERSION` |
| Arming checks | `libraries/AP_Arming/AP_Arming.cpp` | `companion_cutoff_checks()`, `companion_mode_checks()`, `update_lock_active()` |
| Parameter values, text limit, update lock, entities of the session, acknowledges of the stream | `libraries/AP_DDS/AP_DDS_Param_Value.h`, `libraries/AP_DDS/AP_DDS_Text_Limit.h`, `libraries/AP_DDS/AP_DDS_Update_Lock.h`, `libraries/AP_DDS/AP_DDS_Entity_Gate.h`, `libraries/AP_DDS/AP_DDS_Stream_Watch.h` | `set_parameter()` of the DDS client, `service_text_end()`, `saved_lease_s()`, `on_topic()` and `on_request()`, `check_output_stream()` |
| Age of a setpoint | `libraries/AP_DDS/AP_DDS_Stamp_Check.h` | `stamp_refused()` of the DDS converters |
| Axis conversions | `libraries/AP_DDS/AP_DDS_Frames.h` | ROS ENU/FLU to ArduPilot NED/FRD and back |
| Message definitions | `libraries/AP_DDS/Idl/ardupilot_msgs` and `Tools/ros2/ardupilot_msgs` | ControlStatus, CompanionHeartbeat, TrajectorySetpoint, AttitudeSetpoint, ControlAuthority, VehicleCommand |
| Scheduler hook | `libraries/AP_Vehicle/AP_Vehicle.cpp` | `update_external_control()` |

The MAVLink side (`libraries/GCS_MAVLink/GCS_Companion.cpp`) uses
`companion_mode_class_allowed()`, `companion_mode_allowed()`,
`companion_mission_change_allowed()` and `companion_locked_out()`. Thus one
mode rule and one cut-off apply to the two links
([section 3.2](03-2-mavlink-rules.md)). FLTMODE_GCSBLOCK also applies to
the two links.

### `refresh_control()`

This function reads the vehicle and gives the control state. The main
loop, each front door function and each mode change of the companion call
it.

1. It reads the mode, the RC cut-off, the fence (`sample_fence()`), the armed
   state,
   `in_external_control_mode()`, `in_companion_segment()` and
   `companion_segment_id()`.
2. It ends the "lost" state at a disarm, at a new entry into GUIDED or a
   segment, or at a new segment id. Each `set_mode()` calls
   `note_mode_entry()` after the change, and `armed_change_ms()` shows each
   arm. The function thus uses each entry and each arm, and not only the
   state at its run. A new entry starts the watchdogs again and ends the wait
   after a loss. GUIDED again in GUIDED is not an entry.
3. In control = armed, in the mode, cut-off off, fence on, not lost, and no safety
   reason selected the mode or the mission (`mode_permits_control()`, R2).
   A GUIDED of a failsafe or the fence, and a mission that a failsafe flies,
   give no control. The reason is then FAILSAFE. A companion segment in such
   a mission ends with "Guided segment: ended, failsafe", and the mission
   continues.
4. At the end of control it sets the reason (`end_reason()`). When the
   cut-off or the fence ends control while the vehicle obeys the companion,
   it calls `hold()`. When only the fence refuses the control, the reason is
   FENCE_OFF, also if there was no control before.
5. At a start of control (also a new segment) the watchdog starts from
   now and forgets the old stream.

`end_reason()` uses the mode reason: a failsafe reason gives FAILSAFE; a
reason of the pilot or the station (RC_COMMAND, AUX_FUNCTION,
THROTTLE_LAND_ESCAPE, TOY_MODE, FRSKY_COMMAND, GCS_COMMAND) gives
PILOT_MODE_CHANGE; DDS_COMMAND and COMPANION_COMMAND give
COMPANION_MODE_CHANGE; each other
reason gives OTHER_MODE_CHANGE. A disarm and the cut-off come first. A
segment that ended in the same mode gives SEGMENT_END.

### The fence that control needs

Owner ruling of 2026-12-24: the companion has control only while a fence
limits the distance. It is a rule and not a setting: there is no parameter
for it. It changes no fence default, and it assumes no radius, no type and no
action. [COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md#the-fence-that-control-needs)
gives the rule for the user of the interface.

| Part | Where |
|---|---|
| The rule and the table of `FENCE_ACTION` for each vehicle | `libraries/AP_ExternalControl/AP_ExternalControl_FenceRule.h`: `limits_distance()`, `action_acts()` |
| The state of the fence | `AP_ExternalControl::get_fence()`. It uses `get_enabled_fences()`, `get_inclusion_polygon_count()` and `get_inclusion_circle_count()`. `AC_Fence::present()` alone is true for a polygon fence that has only exclusion zones |
| The filter: on at once, off after 0.5 s | `sample_fence()` with `cutoff_filter()` |
| The text for the station | `refresh_control()` and `note_fence_refusal()` |

Why the filter is necessary: a new `FENCE_TYPE` is active at the next run of
`AC_Fence::update()` (10 Hz). Such a gap must not end the control.

`AC_Fence` loads new zones in the main thread, in one call. The main thread
and the DDS thread with the scheduler semaphore never see a fence with a part
of its zones. The new zones are active 0.1 s or less after the upload.

These functions switch a fence off by themselves:

| Function | Effect on the control |
|---|---|
| The disarm with `FENCE_AUTOENABLE` 3 | The disarm ends the control first (reason DISARMED) |
| `FENCE_AUTOENABLE` 1 on the ground and in a landing | No control on the ground. The fence starts after a take-off |
| `FENCE_AUTOENABLE` 2 in a landing | It stops only the floor. The control does not change |
| The manual recovery after a breach (10 s) | The fence stays enabled and ignores a breach. The control does not change |
| The fence command, the RC switch, a parameter | The control ends after 0.5 s |

If `FENCE_ACTION` gets a new value, add it to `action_acts()`.

A segment of a mission with no fence must have an end, also with no person
and no radio link:

| Case | Where |
|---|---|
| The fence is off at the start of the item: skip the item | `companion_segment_skipped()`. `do_nav_guided_enable()` of each vehicle calls it, and `verify_nav_guided_enable()` then completes the item (`AP_ExternalControl_SegmentRun::active()`) |
| The fence goes off in the segment: hold. The limits of the segment continue | `refresh_control()`, and the limit check of the vehicle |
| No time limit: the loss action after `DDS_HB_TIMEOUT` | `segment_must_end()`, `segment_has_time_limit()`, `update()` |

`companion_segment_skipped()` reads the fence again. A mission can thus
switch the fence on (`MAV_CMD_DO_FENCE_ENABLE`) in the item before the
segment. A resume of AUTO at the segment item is a start of the item too.

LIMIT: with `DDS_LOSS_ACT` 0 (hold) and `DDS_LOSS_WAIT` 0, a segment of
Copter and Rover with no time limit has no end when the fence goes off in it.
The same applies to a lost companion. Set a wait, or give each segment a time
limit.

### The wait after a loss

Owner ruling of 2026-12-24: after a companion loss with the action "hold" the
vehicle waits for a person, and then it returns. The time is a setting of
each model (`DDS_LOSS_WAIT`), and it is off by default.

`AP_ExternalControl_LossWait` has the rules, with explicit arguments.
`start_loss_action()` starts the wait, and `update_loss_wait()` does its steps
in the main thread. The interface document
(`libraries/AP_DDS/COMPANION_CONTROL.md`, "The wait before the return") has
the table of the events.

- **The time belongs to the first loss.** A heartbeat ends the state "lost",
  but not the wait. Else a companion that starts again and again gives a hold
  with no end.
- **An act of the companion** is a setpoint or a command that the vehicle
  accepted (`note_setpoint()`).
- **An act of a person** in the same mode comes from `note_guided_target()`,
  `note_person()` and `note_same_mode()`. Each hold and each target of this
  class also calls `note_guided_target()`. `OwnCall` takes that back.
- A guided target of a script counts as an act of a person.
- **Sticks:** `pilot_moves_vehicle()` of each vehicle. Copter: the yaw stick,
  if `GUID_OPTIONS` does not ignore it. Plane: the stick mixing, and the yaw of
  a hovering QuadPlane. Rover: none. The stick must be out of its dead zone
  for 0.5 s.
- **The wait belongs to a mode** and to a segment item. A fence action or a
  failsafe with an action selects a mode, or it gives the mode a safety
  reason. The wait then ends, and it does not act on that flight.
- **Battery:** `loss_wait_battery()` reads the battery failsafe, also with no
  action. A monitor that gives no data counts as a low battery, as in the wait
  at a fence.
- **Ground:** `flies()` stops a return on the ground. The wait also runs when
  the loss comes before the vehicle finds its flight.

A new command of a person that flies the vehicle in GUIDED, with no call of
`note_guided_target()`, must call `note_person()`.

### The front door

The DDS handlers only convert. They change the frame and the types, and
they call one front door function. Each front door function does these
steps in this order:

1. the value checks and the limits of the vehicle (INVALID);
2. for a position target: the altitude floor (`check_altitude_floor()`);
3. the control check (`control_check()`: CUT_OFF or NOT_READY);
4. for a position target: the fence (`check_position_target()`);
5. the call of the vehicle;
6. the record of the result (`note_setpoint()` or `note_rejected()`).

A request that the value check refuses goes to `companion_malformed()`.
LAND and RTL use the mode rule, not the control check: they are safety
modes. Thus they need control, or a safety mode of the companion (R2). HOLD, TAKEOFF and END_SEGMENT need control.
A HOLD also operates when only the fence refuses the control (`only_fence_refuses()`). The other DDS commands
(home, fence, servo) use `companion_command_check()`: CUT_OFF, or
NOT_READY in a script item while armed.

A newer guided target of a different source, for example of the station,
stays when the stream of the companion ends. The vehicle does not replace it
with a hold (`note_guided_target()`). The next setpoint of the companion
takes the target again.

The take-off makes the fence check at its real end point
(`takeoff_target()`). The take-off height can be above home, above the ground
with a rangefinder, or above the vehicle.

A new source of companion commands must call the front door. It must not
call `set_trajectory()` or `set_attitude()` of a backend: they make no
check.

### Threads

| Function | Thread | Lock |
|---|---|---|
| `update()`, `do_loss_action()`, `start_loss_action()`, `update_loss_wait()`, `run_arm_request()`, `companion_arm()` | main | `sem` for each access to the state. No lock during a call of the vehicle |
| Front door functions | DDS, with the scheduler semaphore | `sem` for the state |
| `heartbeat()`, `request_control()`, `note_link_lost()`, `note_rejected()` | DDS | `sem`. They set values only |
| `arm_from_thread()` | DDS, with no scheduler semaphore | `sem` for the request record. The main thread does the disarm |
| `get_status()`, `in_control()`, `companion_locked_out()`, `prearm_check()`, `set_config()` | each thread | `sem` |

- `AP_Vehicle::update_external_control()` runs at 20 Hz. It calls
  `AP_DDS_Client::update_control_config()` and then
  `AP_ExternalControl::update()`. Thus the watchdog obeys its parameters
  when the DDS link stops.
- The disarm from DDS uses `arm_from_thread()`. Each request has a number:
  a result goes only to the request with the same number (EC-16).
- `Config::companion_enabled` is true when the DDS thread runs or
  `DDS_ENABLE` is set: the arming check uses it (S-90).
  `Config::companion_running` is true only when the DDS thread runs:
  `companion_locked_out()` uses it (S-101). Do not use one for the other.

### The mode rule, the arm rule and the cut-off

**Mode rule (R2).** The table is in
[section 3.2](03-2-mavlink-rules.md#the-companion-lists-of-permitted-items-r1).
A request for the present mode is refused. The commands LAND and RTL have no
mode number: a repeat of them is accepted.

**Arm rule (R2).** While the present mode is GUIDED and the companion
selected it, `arm_method_rule()` refuses the sticks, an RC switch, each aux
function, toy mode and the automatic arm of a Rover. The text is "Companion
selected GUIDED". The arm of the station works. It applies to a forced arm
also. A mode selection of the pilot or the station ends the rule, also a
selection of the same mode.

**RC cut-off.** The switch is on at once at 1700 or more. It goes off only
after 0.5 s of values from 800 to 1500 with valid input and no break.

### The stamp check (CR-0023)

In a loss of the link of less than 1.5 s to 2 s the session stays. The agent
then sends the messages of the loss, up to 2.4 s old. `DDS_SP_TIMEOUT` bounds
a stream, but not a position target. `stamp_refused()` compares the stamp of
the setpoint with the clocks of the vehicle, first of all checks. The
contract has [the rule and the limits](../../../libraries/AP_DDS/COMPANION_CONTROL.md#the-stamp-of-a-setpoint).

- **Clock.** `/ap/time` is `AP_RTC::get_utc_usec()`, or `micros64()` while
  the UTC time is not known. While the vehicle is armed, `AP_RTC` accepts
  only a better time source. With `BRD_RTC_TYPES` 1 (default) the only step in
  flight is thus the first GPS time. The check accepts a fresh stamp of the
  two clocks, so it needs no state and no time window for the step. The UTC
  time never goes back.
- **0.5 s.** This is the default of `DDS_SP_TIMEOUT`: a stream with a longer
  gap already holds. The calculated age of a normal message is less than
  0.05 s, and each lost frame adds 0.2 s. So two lost frames in a row are
  permitted. The delay of `/ap/time` has no effect, because the companion uses
  the best sample of 5 s. No test measured these delays on a real link.
- **DENIED, not INVALID.** INVALID is a program fault of the companion. A
  late message is not. NOT_READY tells the companion to wait for a change of
  the control status, and no change comes.
- **First check.** The check needs only the message and the clock. A late
  message thus gives DENIED also while the cut-off is on or with no control.
- **Service requests.** They have no stamp. The vehicle cannot know that a
  request is late.
- **LANDING_TARGET, OBSTACLE_DISTANCE and a way for the Return.** The message
  gate of the companion's MAVLink link uses the same class for `time_usec`
  (`time_usec_fresh()` in `GCS_Companion.cpp`,
  [section 3.7](03-7-other-changes.md#the-age-of-the-pad-data-cr-0023)). A
  time of 0 is refused there: it gives no age. A way can be 1 s old.

### Time limits

| Limit | Value | Where |
|---|---|---|
| Setpoint stream | `DDS_SP_TIMEOUT`, default 500 ms | `update()` |
| Heartbeat | `DDS_HB_TIMEOUT`, default 5000 ms, from the start of control, the first accepted setpoint or the last heartbeat. In GUIDED only if the companion showed itself (`ctrl.present`), in a segment always | `heartbeat_expired_locked()`, `update()` |
| Hold after a companion loss | `DDS_LOSS_WAIT`, default 0 (no return). 10 s to 900 s. Constants: a stick for 0.5 s, the ground for 2 s | `AP_ExternalControl_LossWait` |
| Age of a setpoint with a stamp | 500 ms. Ahead of the vehicle: 500 ms. Older than 10 s: not the vehicle time | `AP_DDS_Stamp_Check` |
| Link | 3 pings with no answer, one ping each 500 ms. Or 10 requests for an acknowledge with no answer, one each 200 ms (`AP_DDS_Stream_Watch`) | `AP_DDS_Client::main_loop()` |
| Text "Companion requests control" | At most one in 10 s | `request_control()` |
| Fence off | 0.5 s with no break (a constant, not a parameter) | `sample_fence()` |
| Text "Companion: switch the fence on" | One for each refusal state. Only if the companion flew, or its last heartbeat is 5 s old or less, or it sent a setpoint or a command | `refresh_control()`, `note_fence_refusal()` |
| Watchdog period | 50 ms (20 Hz) | `AP_Vehicle::update_external_control()` |
| Control status | 200 ms, and at a change | `AP_DDS_DELAY_CONTROL_STATUS_TOPIC_MS` |

## Fault classes

Owner ruling S-86 asks for the full detail of each closed fault class in
the books. The audit of 2026-12-18 found 26 faults in companion control
(EC-01 to EC-26). The table gives the class and the rule now. The unit
tests and the fw-e2e scenarios ([chapter 4](04-tests.md)) prove the rules.

| Finding | Fault class before F-19 | Rule now |
|---|---|---|
| EC-01 | The mode service accepted each mode in flight, also a mode with no position control | The mode rule (S-124, R2): in flight only a safety mode |
| EC-02 | The take-off had no check of the vehicle state | Take-off only in control (armed, GUIDED), on the ground, with the point inside the fence |
| EC-03 | The companion could move home in flight. Home is the centre of the fences and the return point | Set-home is always refused (owner ruling A-53, 2026-12-23) |
| EC-04, EC-10 | The list of protected parameters for a write over DDS had gaps | The companion writes only the parameters of the permitted list (R1), with `GCS_MAVLINK::companion_parameter_permitted()` on the two links. For each other name DDS gives "Parameter is operator-only", and MAVLink answers with the value that did not change. Tests: the GTests of `libraries/GCS_MAVLink/tests/test_access_model.cpp`, the companion flight `operator_only_parameters_are_refused` (DDS), and `VortexOperatorOnlyList` and `VortexCompanionLinkRestricted` (MAVLink) |
| EC-05 | The cut-off was off by default | The arming check of the cut-off channel (S-90, S-105) |
| EC-06 | The companion's MAVLink link was outside the DDS rules | The same mode rule and cut-off on the two links |
| EC-07 | Plane and Rover did not check a position target against the fence | Each vehicle checks the fence |
| EC-08 | A body-frame velocity used the full attitude: a forward speed gave a descent | Only the yaw angle turns the frame |
| EC-09 | The attitude setpoint had no envelope and could lift the vehicle | The lean, rate, thrust and climb limits. Refused on the ground |
| EC-12 | A mode change of the pilot into GUIDED did not end the old control | The mode is the authority: each mode choice of a person starts a new control |
| EC-13 | An autopilot disarm kept the old control | Control ends at each disarm |
| EC-14 | No vehicle limit on a velocity. No altitude floor | The vehicle limits. `DDS_ALT_MIN` (S-102) |
| EC-16 | The result of a request could go to the next request | Each request has a number |
| EC-17 | A group with some NaN values, and an ignore bit, removed data with no refusal | INVALID |
| EC-18 | The heartbeat counter was not used | A heartbeat counts only with a new counter |
| EC-22 | An RC override path was in the tree | Removed |
| EC-24 | The cut-off switch had no hysteresis | On at 1700. Off after 0.5 s at 1500 or less with valid RC. The state stays with no RC input |
| Pre-arm fault | A cut-off channel with no receiver input passed the arming check | "Companion cut-off channel has no input" |
| Target fault | A global position of 0, 0, 0 stopped SITL in the location code | INVALID before the target checks |
| Script item fault | Copter and Rover accepted companion setpoints in a `MAV_CMD_NAV_SCRIPT_TIME` item, where a Lua script flies | In AUTO the companion flies only a companion segment. In a script item each setpoint and command gets NOT_READY |
| Segment fault | With two segment items one after the other, the old control continued into the second item | Each segment start is a new start of control (`companion_segment_id()`) |
| Ground idle fault | A QuadPlane that hovers in GUIDED (`Q_GUIDED_MODE` 1) counted as flying 5 s after its motors idled on the ground. The take-off of the companion, and the normal disarm of the companion and the station, were refused | `QuadPlane::is_flying_vtol()` uses `AP_ExternalControl_VtolGround`: motors in ground idle with no throttle in GUIDED are not a VTOL flight. The speed checks of `Plane::is_flying()` stay |
| Fence mode fault | After a fence return in GUIDED, with the fence off, GUIDED of the station was accepted but gave no control. With `FENCE_ACTION` 7 the throttle stayed with the stick | `person_takes_mode_of_fence()` in `Plane::set_mode()`: a selection of the pilot or the station takes the mode (S-123). `Plane::fence_check()` ends the throttle passthrough |
| Old message fault | After a loss of the link the agent sent the setpoints of the last session in the new session. The vehicle accepted them | `AP_DDS_Entity_Gate`: a message counts only for a reader or a replier that this session made |
| Stopped stream fault | After a loss of the link of less than 2 s the session stayed, but no topic and no service answer came again. The client library never sent the heartbeat of its output stream | `AP_DDS_Stream_Watch`: the vehicle asks for an acknowledge after 200 ms with no progress ([lesson 7.23](07-debug-lessons.md#723-a-ping-does-not-prove-that-a-stream-operates)) |
| Late target fault (EC-18, CR-0023) | After a loss of the link of less than 2 s the session stayed, and the agent sent a position target from the loss. The vehicle flew to it | `AP_DDS_Stamp_Check`: a setpoint with a stamp older than 0.5 s is DENIED. A stamp of 0 has no check |
| Lock-out fault (S-101) | The cut-off acted on an airframe with DDS off | `companion_locked_out()` is false while the DDS client does not run |

Closed with the changes of 2026-12-23: EC-20 (the parameter read now holds
the scheduler semaphore for each name) and EC-21 (each service has at most
one text in 5 s).

Not changed, because no ruling asks for it: EC-19 (the priority of the
watchdog task) and EC-25 (the time source of the XRCE client).

Open points:

- A service request has no stamp. After a short loss of the link a take-off
  request can run up to 2.4 s late.
- A late setpoint of less than 0.5 s, or with the stamp 0, is accepted.
- The link time limit (about 2 s) does not change with `DDS_HB_TIMEOUT`.

## Parameters

| Parameter | Default | Index | Description |
|---|---|---|---|
| `DDS_OPTIONS` | 0 | 10 | Bits 0 and 1: reserved, no effect (bit 0 was implicit authority, bit 1 was the parameter write). Bit 2: no RC receiver by design (S-105). Bit 3: external odometry (Q-9) |
| `DDS_SP_TIMEOUT` | 500 ms | 11 | Setpoint timeout. 0 to 10000. 0 disables |
| `DDS_HB_TIMEOUT` | 5000 ms | 12 | Heartbeat time limit. 0 to 30000. 0 disables |
| `DDS_LOSS_ACT` | 0 | 13 | Loss action: 0 hold, 1 return, 2 land |
| `DDS_RC_CUT_CH` | 0 | 14 | RC channel of the cut-off switch, 0 to 16 |
| `DDS_SERVO_MASK` | 0 | 15 | Output channels that the companion can drive |
| `DDS_IMU_MS` | 100 | 16 | IMU topic period. Never shorter than 5 ms |
| `DDS_TIME_MS` | 100 | 17 | `/ap/time` period. Never shorter than 10 ms |
| `DDS_CLK_MS` | 100 | 18 | `/ap/clock` period. Never shorter than 10 ms |
| `DDS_ALT_MIN` | 2 m | 19 | Altitude floor of the companion's position targets (S-102) |
| `DDS_IF_VER` | 5 | 40 | Interface version (S-120), flag `AP_PARAM_FLAG_INTERNAL_USE_ONLY`. 5 = DDS control 0.5.x and MAVLink profile 0.8.x. 4 was 0.4.x and 0.7.x. 3 was 0.3.x and 0.6.x. 2 was 0.2.x and 0.5.x |
| `DDS_LOSS_WAIT` | 0 s | 42 | The hold before the return with `DDS_LOSS_ACT` 0. 0 to 900. 0: no return. 1 to 9 give 10 s, and a negative value gives 900 s |
| `DDS_UPD_LOCK` | 0 s | 41 | The update lock (S-150), 0 to 1800 s. Above 0, the mandatory pre-arm check fails with "Update in progress (<n> s)". The vehicle counts it down in RAM, 1 s at a time. A write starts the count again and saves the value. At 0 by time it saves 0 and sends "Update lock expired". A write of 0 sends "Update lock cleared". The companion writes a value above 0 only while the vehicle is disarmed, and it can write 0 at each time. After a watchdog reset in flight, the boot clears the lease, so that the station can arm (`update_lock_boot()`). The lease also stops the motor test, the motor compass calibration, the turtle mode and the ESC calibration at boot. `AP_ExternalControl::update_lock_update()` |

Do not move an index: the stored parameters use it. Raise `DDS_IF_VER` by
one in the same commit as each MINOR or MAJOR change of the DDS control
contract or the MAVLink profile.

The parameter service of `AP_DDS_Client.cpp` (`set_parameter()`) writes only
the permitted parameter `DDS_UPD_LOCK`
([section 3.2](03-2-mavlink-rules.md#the-permitted-parameters-r1)), with
`GCS_MAVLINK::companion_parameter_permitted()`. The service writes no tuning
parameter (owner ruling of 2026-12-24). The code of the types, the read-only
flag and the save queue stays general. The unit tests prove the other types.

| Reason text | Cause |
|---|---|
| "Parameter accepted" | The value is set and saved |
| "Parameter is operator-only" | No row in the table, or the vehicle is armed |
| "Parameter not found" | Unknown name, a value that is not finite or too large, or a wrong type |
| "Parameter is read only" | The parameter is read only |
| "Busy, try again" | The save queue has 10 free places or less. Nothing changed |

The SITL default parameter files of the upstream DDS examples
(`Tools/ros2/ardupilot_sitl/config/default_params`) set `DDS_OPTIONS` 5.
Bit 0 has no effect now. Bit 2 tells the arming check that the simulation
has no cut-off switch. Never use bit 2 on a vehicle with an RC receiver.
These files set no fence. The examples `copter_takeoff.py` and
`plane_waypoint_follower.py` fly only after a person switches a fence on.

## Cautions for a change

- Do not make the watchdog a function of the DDS thread.
- Do not add a path that gives control without a mode choice of the
  station or the pilot in flight (S-123).
- Do not add a mode to `companion_safety_mode()` without an owner ruling.
- Change a rule function only with its truth table test and its mutant
  ([section 3.2](03-2-mavlink-rules.md#how-to-add-a-row)).
- Do not call a backend function from a new source of companion commands.
  Call the front door.
- A change to a message or a service is a contract change. Change
  `Tools/ros2/ardupilot_msgs`, `libraries/AP_DDS/Idl` and the fw-e2e
  harness in one commit. Raise `DDS_IF_VER`.
- Do the companion flights on AWS (fw-e2e job) for each change here.
