# Companion control over DDS

This document is the interface contract between the autopilot and the
companion computer. It applies to Copter, Rover and Plane (QuadPlane
included). The companion can be any computer with ROS 2.
`Tools/ros2/companion_setup/README.md` tells you how to set up a Raspberry
Pi 5 or an NVIDIA Jetson.

The model is simple, as in upstream ArduPilot, PX4 and DJI: **the flight
mode is the authority.** There is no grant, session number, latch or
request state. The control request is only a text to the station (S-126).
The owner rulings are S-122 to S-129 and the rulings of 2026-12-23. The
interface version is `DDS_IF_VER` 5 (DDS control 0.5.x and MAVLink profile
0.8.x: the landing pad and the obstacle data over MAVLink, and the fence that
control needs. Built, gate pending). The rules of 2026-12-23 and the stamp check (CR-0023) are in the fleet
since `67859ab324` (gate GREEN, 2026-12-24).

History: the maintenance window (S-100, S-111, S-118, S-119), the parameter
write ban (S-89) and the DDS authority protocol (S-81, S-112: request,
grant, session, waiting request, trust latch) were replaced by S-121..S-126
on 2026-12-21.

## Who is in control

The pilot's RC transmitter has the highest rank. The ground station is
second. The companion is third. A ground station is the sender with the
system ID `MAV_GCS_SYSID`.

The companion flies the vehicle (it is **in control**) while all these
conditions are true:

- the vehicle is armed;
- the vehicle is in GUIDED, or in a companion segment of a mission
  (`MAV_CMD_NAV_GUIDED_ENABLE` in AUTO, S-116);
- no failsafe or fence action selected that mode, and no failsafe flies that
  mission (R2);
- the pilot's RC cut-off switch is off;
- a fence limits the distance (refer to
  [The fence that control needs](#the-fence-that-control-needs));
- the companion is not "lost" (refer to [The watchdog](#the-watchdog)).

On a Plane or a QuadPlane, `FENCE_ACTION` 6 or 7 returns the aircraft in
GUIDED. If the aircraft was in GUIDED before the breach, it stays in GUIDED
when the station sets the fence to off. The companion is not in control in
that GUIDED. It gets control when the pilot or the station selects GUIDED
again. While the fence is on and its return is active, that selection has no
effect: the pilot or the station must select a different mode first.

The autopilot publishes telemetry at all times. The field `in_control` of
`/ap/control_status` and the field `external_control` of `/ap/status` show
the state.

### How the companion gets control

| Case | What occurs |
|---|---|
| On the ground | The companion selects GUIDED itself (the mode service). The station arms the vehicle. The companion is then in control and takes off. The pilot cannot arm with the sticks or a switch in that GUIDED ("Arm: Companion selected GUIDED"). When the pilot or the station selects a mode, also GUIDED again, the pilot can arm |
| In flight, in a mode of the pilot or the station | The companion calls `/ap/control_authority` with `acquire: true`. The vehicle sends the text `Companion requests control` to the station, at most one time in 10 s (S-126). The pilot or the station selects GUIDED. The companion is then in control |
| In a mission | The station uploads a mission with a `MAV_CMD_NAV_GUIDED_ENABLE` item. The companion is in control in that item only. The companion can also upload that mission, also in flight (S-127), under the mission rule of its MAVLink link (below) |

The companion can never select GUIDED or AUTO in flight (S-123). Each
takeover in flight needs a mode choice of the station or the pilot.

### How control ends

Control ends when one condition above stops. The field `reason` of
`/ap/control_status` gives the cause:

| `reason` | Value | Cause |
|---|---|---|
| `REASON_NONE` | 0 | No change since the boot |
| `REASON_PILOT_MODE_CHANGE` | 1 | The pilot or the station selected a different mode |
| `REASON_CUT_OFF` | 2 | The pilot set the RC cut-off switch. The vehicle holds if it obeyed the companion |
| `REASON_LINK_LOST` | 3 | The DDS link stopped. The vehicle did `DDS_LOSS_ACT` |
| `REASON_HEARTBEAT_LOST` | 4 | The companion heartbeat stopped. The vehicle did `DDS_LOSS_ACT` |
| `REASON_SETPOINT_TIMEOUT` | 5 | A setpoint stream stopped. The vehicle holds. **The companion stays in control** |
| `REASON_DISARMED` | 6 | The vehicle disarmed |
| `REASON_FAILSAFE` | 7 | A failsafe of the vehicle selected a mode, or it took the GUIDED mode or the mission of the companion |
| `REASON_COMPANION_MODE_CHANGE` | 8 | The companion selected a different mode (land, return) |
| `REASON_SEGMENT_END` | 9 | The companion segment of the mission ended |
| `REASON_OTHER_MODE_CHANGE` | 10 | The autopilot or a script selected a different mode |
| `REASON_FENCE_OFF` | 11 | No fence that limits the distance is on. The status gives it also when only this condition refused the control. The vehicle holds if it obeyed the companion |

Control does not come back by itself after a mode change. The station or
the pilot selects GUIDED again. After `REASON_CUT_OFF` and
`REASON_FENCE_OFF` control comes back when the condition ends and the
vehicle is still in GUIDED or in the segment.

### The fence that control needs

Owner ruling of 2026-12-24: the companion gets control only while a fence
limits the distance. No parameter switches this rule off. The fence must
have these three properties:

1. It is enabled now, with the parameter `FENCE_ENABLE`, the fence command,
   an RC switch or `FENCE_AUTOENABLE`.
2. Its `FENCE_ACTION` acts on this vehicle:

   | Vehicle | Values that act | Values that do not act |
   |---|---|---|
   | Copter | Each value but 0 | 0 |
   | Plane, QuadPlane | 1, 6, 7, 8 | 0, 2, 3, 4, 5 and each unknown value |
   | Rover | 1 to 6 | 0, 7, 8 and each unknown value |

3. It has an outer limit: the circle fence with a radius above 0, or a
   polygon fence with an inclusion polygon or an inclusion circle. Its type
   is on in `FENCE_TYPE`. A ceiling, a floor or an exclusion zone alone is
   no outer limit.

What occurs with no such fence:

- The arm, the pilot, the station and the scripts do not change.
- The companion is not in control. Each setpoint, the take-off and
  `CMD_END_SEGMENT` get `RESULT_NOT_READY`.
- `CMD_HOLD`, `CMD_LAND`, `CMD_RTL` and the safety modes operate as with a
  fence.
- The station gets one text for each refusal state. With no companion there
  is no text.
- In GUIDED the watchdog does not act, because the companion is not in
  control. The vehicle holds until a person acts.
- A companion segment of a mission always has an end. Refer to the table.

| Companion segment with companion control on | Copter and Rover | Plane and QuadPlane |
|---|---|---|
| The fence is off at the start of the item, also when AUTO continues at this item | The vehicle skips the item: "Guided segment: fence off, skipped". The mission continues | The same |
| The fence goes off in the segment. The segment has a time limit | The vehicle holds. The limits end the segment, and the mission continues | The same. Each segment has a time limit: 60 s if the mission gives none |
| The fence goes off in the segment. The segment has no time limit | The vehicle holds. After `DDS_HB_TIMEOUT` it does `DDS_LOSS_ACT` one time, also when the companion sends its heartbeat | Not possible |
| The same, with `DDS_LOSS_ACT` 0 | The vehicle holds. With `DDS_LOSS_WAIT` not 0 it returns after this time. With 0 it holds until a person acts | Not possible |
| The same, with `DDS_HB_TIMEOUT` 0 | The vehicle holds until a person acts. Give each segment a time limit | Not possible |
| The fence is on again before the end | The companion is in control in the same segment | The same |

The text of a skip comes at most one time in 5 s. With companion control off
(`DDS_ENABLE` 0) a segment does not change.

When the fence goes off in flight, control ends after 0.5 s, and the
vehicle holds if it obeyed the companion. A shorter gap has no effect. When
the fence is on again, the companion is in control at once. The old target
does not start again: send a new setpoint.

An upload of a new polygon by the station replaces the zones in one step.
Control does not end. If the station first removes the polygon, and there is
no circle fence, control ends until the new polygon is loaded.

`FENCE_AUTOENABLE` 1 and 2 with `FENCE_ENABLE` 0 start the fence only after
a take-off, so a take-off of the companion is refused. With
`FENCE_AUTOENABLE` 3 the arm starts the fence, and the take-off is possible.

The companion is never RC input (owner decision S-64). The firmware has no
subscription to a joystick topic (`AP_DDS_JOY_SUB_ENABLED` is 0). The
RC-loss failsafe and the pilot's sticks always use the real receiver.

## The mode rule

One rule applies to each mode change of the companion, over DDS and over
MAVLink (owner ruling 2026-12-23). The function is
`AP_ExternalControl::companion_mode_rule()`.

| State | Modes that the companion can select |
|---|---|
| The RC cut-off switch is on | None (`RESULT_CUT_OFF`) |
| Disarmed (on the ground) | GUIDED and the safety modes below |
| Armed (in flight), in control | The safety modes |
| Armed, in a safety mode that the companion selected in this flight | The safety modes |
| Armed, each other state | None: the mode belongs to the pilot, the station or a failsafe |

Each other mode gives `RESULT_DENIED`. The present mode is also refused: a
repeat would change the owner of the mode. The commands `CMD_LAND` and
`CMD_RTL` have no mode number: a repeat of them is accepted.

FLTMODE_GCSBLOCK is a list of modes that the operator stops for the station
and for the companion, over DDS and over MAVLink. A mode in this list gives
`RESULT_DENIED`, and the present mode and the control stay. The list has no
effect on the pilot, a failsafe or the loss action.

A safety mode of the companion belongs to a failsafe when a radio, battery,
station or EKF failsafe is active. It belongs to the pilot or the station
when they select the same mode again. The companion cannot leave it then.

| Vehicle | Safety modes |
|---|---|
| Copter | LAND, RTL, SMART_RTL, BRAKE, LOITER |
| Plane and QuadPlane | QLAND, QRTL, RTL, LOITER, QLOITER |
| Rover | HOLD, RTL, SMART_RTL |

GUIDED and AUTO are never safety modes.

## The RC cut-off switch

`DDS_RC_CUT_CH` gives the RC channel of the pilot's cut-off switch.

- The switch is on at once at 1700 or more. It goes off only after 0.5 s of
  800 to 1500 with valid RC input and no break. Between 1500 and 1700 the
  state does not change, and the 0.5 s starts again.
- When the RC input stops, the state stays. A switch that was on stays on.
- The autopilot reads the raw receiver input. No override can hide the
  switch.
- While the switch is on, the autopilot refuses each setpoint, command and
  mode change of the companion, over DDS and over MAVLink. The gripper
  command of the companion gets `MAV_RESULT_TEMPORARILY_REJECTED` (S-101).
- When the switch goes off and the vehicle is still armed in GUIDED or in
  a companion segment, the companion is in control again.
- The vehicle does not arm with companion control on and `DDS_RC_CUT_CH`
  0: "Companion cut-off not set (DDS_RC_CUT_CH)". It also does not arm
  when the receiver gives no value on the channel: "Companion cut-off
  channel has no input". This check applies to each arm method (S-90,
  S-105). An airframe with no RC receiver by design sets `DDS_OPTIONS`
  bit 2.

While the DDS client does not run (`DDS_ENABLE` 0, or the client did not
start), the cut-off has no effect.

## The watchdog

The watchdog acts only while the companion is in control. It operates in
the main loop, not in the DDS thread. Thus it also operates when the DDS
link or the DDS thread stops.

**Setpoint timeout.** Velocity, acceleration, attitude and body-rate
setpoints are streams: send them again and again. If a stream stops for
longer than `DDS_SP_TIMEOUT`, the vehicle holds. The companion stays in
control. It continues when it sends setpoints again. A position target is
not a stream. When the station or a script gives a newer guided target, the
stream has ended: the vehicle keeps the newer target and does not hold. The
next setpoint of the companion takes the target again. The RC cut-off also
does not stop a newer target of the station.

**Companion lost.** The companion publishes `/ap/companion_heartbeat`
more often than `DDS_HB_TIMEOUT`. The vehicle counts a heartbeat only when
its `counter` is different from the last counted one. The time limit
starts at the start of control, at the first accepted setpoint of a
companion with no heartbeat, or at the last heartbeat. The DDS link is
lost after three pings with no answer (about 2 s). This time does not
change with `DDS_HB_TIMEOUT`. The link is also lost when the agent answers
the pings but acknowledges no message for 2.2 s. The vehicle then sends
"DDS: No acknowledge, disconnecting". After a shorter loss the session
stays, and the topics and the service answers come again.

In GUIDED, a companion that did not show itself cannot be lost. It shows
itself with a heartbeat, or with a setpoint or a command that the vehicle
accepts. Thus the loss action does not stop a target of the station when
there is no companion. In a companion segment only the companion flies: the
loss action also occurs when the companion never came.

When the heartbeat or the link stops, the vehicle does the loss action one
time:

| `DDS_LOSS_ACT` | Action |
|---|---|
| 0 (default) | Hold the position and wait for the pilot. With `DDS_LOSS_WAIT` not 0, return after this time |
| 1 | Return to launch (SmartRTL first where the vehicle has it). If that fails: land. If that fails: hold |
| 2 | Land. If that fails: hold |

The companion is then "lost": it is not in control. The lost state ends at
the next heartbeat, at a disarm, or at a new entry into GUIDED or into a
companion segment. Thus the next heartbeat gives the control back, if the
vehicle is still in GUIDED or in its segment.

**The wait before the return.** With `DDS_LOSS_ACT` 0 and `DDS_LOSS_WAIT` not
0, the vehicle holds for this time. A Plane in forward flight circles, and a
Rover stops. Then the vehicle returns as with `DDS_LOSS_ACT` 1.

| Event in the wait | Effect |
|---|---|
| The heartbeat comes back | The companion has control. **The time continues** |
| The vehicle accepts a setpoint, a hold or a take-off of the companion in control | The wait ends with no return |
| The companion is lost again | The vehicle holds again. The time does not start again |
| A person acts: a different mode, GUIDED again, a new target, a take-off or a pause of the station, or a stick that turns or moves the vehicle | The wait ends with no return |
| A fence action, or a failsafe that selects a mode | That action flies the vehicle, and the wait ends. After a fence stop in BRAKE, only the wait of the fence applies (`FENCE_BRK_WAIT`) |
| A failsafe with no change of the mode | The time continues |
| A battery failsafe, also with no action | The vehicle returns at once on the straight line. After a critical battery with the action land it lands |
| The segment ends at a limit | The mission continues, and the wait ends. In the next segment a companion that stays lost gives a new wait with its full time |
| The vehicle lands or disarms | The wait ends. No return starts on the ground |
| `DDS_LOSS_WAIT` changes | The new value applies to this wait, from its start. If this time is over, the return comes at once. 0 ends the wait with no return |
| `DDS_LOSS_ACT` changes | The new value applies to the next loss |

A companion that comes back must send a setpoint or a command. With its
heartbeat only, the vehicle returns at the end of the time.

**Messages from before a loss of the link.** After a loss of the DDS link the
vehicle makes a new session. A topic message or a service request that the
agent kept from the session before it has no effect: the vehicle does not
count it and gives no result. Thus an old setpoint does not fly the vehicle
when the link comes back. Send the setpoint again.

**Late messages after a short loss.** A loss of less than 1.5 s to 2 s does
not end the session. The agent then sends the messages that it kept, up to
2.4 s old. The stamp of a setpoint tells the vehicle its age: refer to
[The stamp of a setpoint](#the-stamp-of-a-setpoint). A service request has
no stamp. The vehicle cannot know its age, so a late take-off request can
still run.

**Script items.** A `MAV_CMD_NAV_SCRIPT_TIME` item of a mission is not a
companion segment: a Lua script flies the vehicle there. While the vehicle
is armed in such an item, each setpoint and each command of the companion
gets `RESULT_NOT_READY`, and the watchdog does not act.

The autopilot sends these texts:

```
ExtCtrl: setpoint timeout, holding
ExtCtrl: setpoint timeout, hold failed
ExtCtrl: companion lost, holding
ExtCtrl: companion lost, holding, home in <n> s
ExtCtrl: companion lost, returning
ExtCtrl: companion lost, landing
ExtCtrl: companion lost, hold failed
ExtCtrl: hold failed
Companion requests control
Companion: switch the fence on
Guided segment: fence off, skipped
ExtCtrl: fence off, returning
ExtCtrl: fence off, landing
ExtCtrl: fence off, holding
ExtCtrl: fence off, hold failed
ExtCtrl: fence off, holding, home in <n> s
ExtCtrl: home in <n> s, select a mode
ExtCtrl: wait ended, no return
ExtCtrl: battery low, returning
ExtCtrl: battery low, landing
```

`ExtCtrl: hold failed` comes when the RC cut-off or the fence ended control
and the hold did not start. The texts `ExtCtrl: fence off, ...` tell the
result of `DDS_LOSS_ACT` in a segment with no time limit. "holding" comes
when the return and the landing are not possible. The texts with
"home in" come with `DDS_LOSS_WAIT`: at the start of the wait, at each full
minute before the return, and 10 s before it.

## Topics

The names are as ROS 2 shows them.

### Published by the autopilot

| Topic | Type | Notes |
|---|---|---|
| `/ap/control_status` | `ardupilot_msgs/msg/ControlStatus` | The control state, the mode, the reason of the last change, the watchdog ages, the counts and the last result. 5 Hz, and at once at a change |
| `/ap/status` | `ardupilot_msgs/msg/Status` | `external_control` is true while the companion is in control |

### Subscribed by the autopilot

| Topic | Type | Notes |
|---|---|---|
| `/ap/companion_heartbeat` | `ardupilot_msgs/msg/CompanionHeartbeat` | Proof of life. Publish at 5 Hz or faster, with a new `counter` in each message |
| `/ap/cmd_traj` | `ardupilot_msgs/msg/TrajectorySetpoint` | Position, velocity and acceleration in each combination, with an optional heading or yaw rate. NED or ENU. NaN in all three values of a group means "not commanded" |
| `/ap/cmd_attitude` | `ardupilot_msgs/msg/AttitudeSetpoint` | Attitude or body rates, with thrust or climb rate. NED/FRD or ENU/FLU. Copter only |
| `/ap/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Velocity in `map` (ENU) or `base_link` (forward, left, up) |
| `/ap/cmd_gps_pose` | `ardupilot_msgs/msg/GlobalPosition` | Global position target |
| `/ap/tf` | `tf2_msgs/msg/TFMessage` | External odometry. Used only with `DDS_OPTIONS` bit 3 (default: off) |

What each vehicle accepts on `/ap/cmd_traj`:

| Setpoint | Copter | Rover | Plane / QuadPlane |
|---|---|---|---|
| Position | yes | yes (horizontal) | yes, refer to [QuadPlane](#quadplane) |
| Velocity | yes | yes (horizontal, with heading or turn rate) | no |
| Position with velocity and acceleration | yes | no | no |
| Acceleration | yes | no | no |

### Input checks

The autopilot makes the checks in this sequence. The first check that
fails gives the result.

0. **Stamp.** `RESULT_DENIED` for a late setpoint. `RESULT_INVALID` for a
   stamp that is not the vehicle time. A stamp of 0 has no check. Refer to
   the next section.
1. **Values.** `RESULT_INVALID` if a value is not finite or very large
   (more than 1000 km, 1000 m/s, 1000 m/s/s or 100 rad/s), if a group has
   one or two NaN values, if the frame is not known, if the message
   commands nothing, if the thrust is not in 0 to 1, if the attitude is not
   a rotation, or if a global position is 0, 0, 0.
2. **Limits of the vehicle.** `RESULT_INVALID` more than 2 % above a limit:
   Copter `WP_SPD`, `WP_SPD_UP`, `WP_SPD_DN`, `WP_ACC`, `WP_ACC_Z`, the lean
   angle limit `ATC_ANGLE_MAX`, the rate limits `ATC_RATE_R_MAX`,
   `ATC_RATE_P_MAX` and `ATC_RATE_Y_MAX` (180, 180 and 90 deg/s at 0), a
   thrust between half of the hover thrust and 0.8. Rover `WP_SPEED`.
3. **Altitude floor.** `RESULT_INVALID` for a position target below
   `DDS_ALT_MIN` above home (S-102). Not on Rover. It is not a fence. If
   home is not known, the result is `RESULT_NOT_READY`.
4. **Control.** `RESULT_CUT_OFF` while the RC cut-off is on.
   `RESULT_NOT_READY` while the companion is not in control.
5. **Position target.** `RESULT_DENIED` for a target outside a fence that
   is on, and for a local target with no EKF origin.
6. **The vehicle.** `RESULT_NOT_READY` for an attitude setpoint while the
   Copter is on the ground. `RESULT_DENIED` if the vehicle refuses.

More rules:

- A `base_link` velocity turns to the earth frame with the yaw angle only.
  Thus a forward speed gives no climb and no descent.
- A quaternion with a length from 0.9 to 1.1 is made a unit quaternion.
- A refused setpoint is not a refresh of the stream.
- With a body-rate setpoint the Copter goes level when its lean angle is
  more than the lean angle limit.

### The stamp of a setpoint

`header.stamp` of `/ap/cmd_traj`, `/ap/cmd_attitude`, `/ap/cmd_vel` (also an
airspeed) and `/ap/cmd_gps_pose` is the vehicle time at which the companion
made the setpoint (CR-0023). The vehicle compares it with its clock:

| Stamp | Result |
|---|---|
| 0 (`sec` 0 and `nanosec` 0) | No check |
| At most 0.5 s old, or at most 0.5 s ahead | The other checks follow |
| More than 0.5 s old, at most 10 s old | `RESULT_DENIED`: the setpoint is late |
| More than 10 s old, more than 0.5 s ahead, or `nanosec` 1000000000 or more | `RESULT_INVALID`: this is not the vehicle time |

A refusal counts in `rejected_count`. It does not refresh the stream, and it
does not change the target. The limits are constants
(`AP_DDS_Stamp_Check.h`), not parameters.

How to make the stamp:

1. For each `/ap/time` message, calculate the vehicle time minus the
   monotonic clock of the companion.
2. Keep the largest value of the last 5 s. A message can only be late, so
   the largest value is the best one.
3. Stamp each setpoint with the monotonic clock plus this value.
4. If the value falls by more than 5 s, the autopilot started again. Remove
   all values from before.
5. With no `/ap/time` message from this session, send 0.

- Do not use the wall time of the companion. The two clocks are not
  synchronised.
- `/ap/time` is the time since the boot until the first GPS time. Then it
  is the UTC time. This step can occur in flight. The vehicle accepts a fresh
  stamp of each of the two clocks, so no setpoint is lost at the step.
- After `RESULT_DENIED` for a setpoint near a gap of the link, read the
  control status. If the setpoint is still correct, send it one time with a
  new stamp. A second `RESULT_DENIED` has a different cause, for example the
  fence.
- `BRD_RTC_TYPES` must stay 1 (GPS only). With a different source, the UTC
  time can step when the GPS time comes in flight. The stamps are then wrong
  until the next `/ap/time` message.

### QuadPlane

The guided mode of Plane accepts position targets and an airspeed command
(`/ap/cmd_vel` in `base_link` with only `linear.x` set).

- **Position target.** With `Q_GUIDED_MODE` 0 (default) the aircraft flies
  to the target as a fixed wing and circles it. With 1 it hovers at the
  target.
- **Hold.** An aircraft that hovers stays where it is. An aircraft in forward
  flight circles where it is. A hold never starts a transition.
- **Return.** QRTL in VTOL flight. RTL in forward flight (`Q_RTL_MODE`
  applies).
- **Land.** QLAND where the aircraft is.

## Companion segments in AUTO

A mission can give control to the companion for one part of the flight.
The item `MAV_CMD_DO_GUIDED_LIMITS` sets the limits. The item
`MAV_CMD_NAV_GUIDED_ENABLE` (param1 1) after it starts the segment. The
vehicle stays in AUTO and accepts the setpoints of the companion. It holds
until the first setpoint. When a limit trips, the segment ends and AUTO
continues with the next item.

| Limit (`DO_GUIDED_LIMITS`) | Description |
|---|---|
| param1 | Time in seconds from the start of the segment |
| param2, param3 | Lowest and highest height in metres above the EKF origin |
| param4 | Largest horizontal distance in metres from the start of the segment |

- A zero disables a height limit or the distance limit.
- On Plane and QuadPlane a time limit of zero gives 60 s (S-106), with the
  text "Guided segment: default time limit 60 s". On Copter a zero
  disables the time limit (upstream).
- Each segment item is a new start of control: the watchdog starts again.
- When AUTO continues at the same item after a different mode, the segment
  keeps its limits, its start time and its start position.
- When a failsafe flies the mission, the companion gets no control. The
  vehicle then ends the segment ("Guided segment: ended, failsafe") and the
  mission continues.
- The companion ends its segment early with `CMD_END_SEGMENT` (7) on Plane
  and QuadPlane. The mission continues with its next item. The text is
  "Guided segment: ended by companion". With no active segment, and on
  Copter and Rover, the result is `RESULT_NOT_READY`.
- In a segment the companion can select a safety mode (the mode rule).

Plane and QuadPlane (F-10, F-22): a segment keeps the flight type of its
start. `MAV_CMD_DO_VTOL_TRANSITION` is refused in a segment. Position
targets, hold, a station `MAV_CMD_DO_REPOSITION` and the altitude of
`SET_POSITION_TARGET_GLOBAL_INT` operate in a segment. The guided slews,
the airspeed setpoint and `SET_ATTITUDE_TARGET` operate only in GUIDED. A
segment uses `WP_LOITER_RAD`.

## Services

| Service | Type | Notes |
|---|---|---|
| `/ap/control_authority` | `ardupilot_msgs/srv/ControlAuthority` | Ask the station for control (S-126). It changes no state |
| `/ap/vehicle_command` | `ardupilot_msgs/srv/VehicleCommand` | Hold, land, return, set a servo, end a segment. The response gives a result code |
| `/ap/mode_switch` | `ardupilot_msgs/srv/ModeSwitch` | Select a mode, with the mode rule |
| `/ap/experimental/takeoff` | `ardupilot_msgs/srv/Takeoff` | Take off. Needs control |
| `/ap/arm_motors` | `ardupilot_msgs/srv/ArmMotors` | The arm always fails (S-125). The disarm operates on the ground only |
| `/ap/set_parameters` | `rcl_interfaces/srv/SetParameters` | Write the update lease `DDS_UPD_LOCK`. No other parameter |
| `/ap/get_parameters` | `rcl_interfaces/srv/GetParameters` | Upstream: read parameters |
| `/ap/prearm_check` | `std_srvs/srv/Trigger` | Upstream: the result of the pre-arm checks |

The result codes (field `result` of the vehicle command response, and
`last_result` of `/ap/control_status`):

| Code | Value | Description |
|---|---|---|
| `RESULT_ACCEPTED` | 0 | Done |
| `RESULT_CUT_OFF` | 1 | The pilot's RC cut-off switch is on |
| `RESULT_NOT_READY` | 2 | Not in control now: not armed, not in GUIDED or its segment, a script item, no fence that limits the distance, or the companion was lost. Try again when the state changes |
| `RESULT_INVALID` | 3 | A value is not finite, out of range, above a limit of the vehicle or below the altitude floor. Or the stamp is not the vehicle time |
| `RESULT_UNSUPPORTED` | 4 | This vehicle or this firmware does not have the function |
| `RESULT_DENIED` | 5 | The vehicle refused: the arm, a mode that the mode rule refuses, a fence, a late setpoint, or a rule of the vehicle |

The services `/ap/arm_motors`, `/ap/mode_switch` and
`/ap/experimental/takeoff` give only true or false. The result code is
then in `last_result` of `/ap/control_status`.

### The control request

With `acquire: true` the vehicle sends `Companion requests control` to each
station, at most one time in 10 s. The response is `RESULT_ACCEPTED` (0)
when the text went out, and `RESULT_TEMPORARILY_REJECTED` (1) inside the
10 s. With `acquire: false` the call has no effect. `in_control` in the
response gives the state now.

The companion gives control back with a safety mode (RTL, LAND, LOITER and
the others), or it stops its setpoints.

### Arm and disarm

- **Arm.** Always false (`RESULT_DENIED`). Only the pilot or the station
  arms (S-125).
- **Disarm.** Only when the vehicle is on the ground, with the disarm
  checks. Never forced. In flight: `RESULT_DENIED`. With the RC cut-off on:
  `RESULT_CUT_OFF`.

### Take-off

`/ap/experimental/takeoff` needs control: the vehicle is armed in GUIDED
and on the ground.

| State | Result |
|---|---|
| The height is not a positive number | `RESULT_INVALID` |
| Not in control | `RESULT_NOT_READY` (or `RESULT_CUT_OFF`) |
| The vehicle flies | `RESULT_DENIED` |
| The end point of the take-off is outside a fence that is on | `RESULT_DENIED` |

The height is above home. On a Copter that uses a rangefinder for the
terrain, it is above the ground if the rangefinder can measure that height.
On a QuadPlane it is above the vehicle. The fence check uses the real end
point in each case.

### Vehicle commands

| Command | Value | Rules |
|---|---|---|
| `CMD_HOLD` | 1 | Stop and hold. Needs control |
| `CMD_LAND` | 2 | Land. The mode rule (a safety mode) |
| `CMD_RTL` | 3 | Return to launch. param1 1: go back along the path where the vehicle can. The mode rule |
| `CMD_SET_HOME` | 4 | Refused in each state (`RESULT_DENIED`): only the station and the pilot set home. A location out of range gives `RESULT_INVALID` |
| `CMD_FENCE_ENABLE` | 5 | Refused for each value (`RESULT_DENIED`): only the station writes the fence |
| `CMD_SET_SERVO` | 6 | param1: output channel from 1. param2: PWM. Only a channel in `DDS_SERVO_MASK`, never a motor, a control surface or the steering |
| `CMD_END_SEGMENT` | 7 | End the active companion segment (Plane and QuadPlane). Needs control |

A command number that is not in this table gives `RESULT_UNSUPPORTED`. A
parameter that is not finite gives `RESULT_INVALID`. The checks of the
request come before the checks of the state.

### A landing in GUIDED

Copter detects a usual landing only while the vehicle has a real demand to go
down. Three demands of the companion operate:

- `CMD_LAND`
- A velocity target that goes down, until the vehicle detects the landing
- A position target 2 m or more below the ground

With a position target nearer to the ground, the vehicle can detect the landing
late or not at all. The rules are in
[section 3.10](../../docs/vortex/developer-guide/03-10-land-detector.md).

### Parameters over DDS

The companion writes only the update lease `DDS_UPD_LOCK`, and only while the
vehicle is disarmed. Its value 0 is permitted at all times. The list is
`GCS_MAVLINK::companion_parameter_permitted()`, for DDS and MAVLink. The
companion reads each parameter.

The companion writes no tuning parameter (owner ruling 2026-12-24). A tool on
the companion, for example `cube-params`, cannot write a tuning value. An OTA
update cannot write `FFT_ENABLE` and `MOT_HOVER_LEARN`. The station writes
them.

| `reason` | Description |
|---|---|
| `Parameter accepted` | The value is set and saved |
| `Parameter is operator-only` | The parameter is not on the permitted list, or the vehicle is armed |
| `Parameter not found` | An unknown name, a value that is not finite or too large for a float, or a type that is not integer or double |
| `Parameter is read only` | The parameter is read only |
| `Busy, try again` | The save queue of the autopilot is almost full. Nothing changed. Send the item again |

A value outside the range of an integer parameter becomes the limit of its
range, as with a PARAM_SET of MAVLink.

### Texts of the services

The autopilot sends a text to the stations for the result of a service. Each
service has at most one text in 5 s. The end of the next text, for example
`(+12)`, gives the number of the texts that did not go out.

### Notes for the client

**A ROS 2 node that calls the services must use `rmw_fastrtps_cpp`.** With
`rmw_cyclonedds_cpp` the topics arrive, but the service calls get no
answer. Start the node with `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.

You can call each service again. If a call gets no answer, call again.
Make one call at a time on each service.

## Message definitions

These are the definitions in `Tools/ros2/ardupilot_msgs`. The IDL files in
`libraries/AP_DDS/Idl/ardupilot_msgs` have the same fields in the same
sequence. DDS control 0.2.x is a MAJOR change: ControlStatus has new
fields and new reason values. Update the companion and the firmware
together.

```
# ardupilot_msgs/msg/ControlStatus
std_msgs/Header header
bool in_control
bool rc_cutoff
uint8 mode
bool segment
uint8 REASON_NONE = 0
uint8 REASON_PILOT_MODE_CHANGE = 1
uint8 REASON_CUT_OFF = 2
uint8 REASON_LINK_LOST = 3
uint8 REASON_HEARTBEAT_LOST = 4
uint8 REASON_SETPOINT_TIMEOUT = 5
uint8 REASON_DISARMED = 6
uint8 REASON_FAILSAFE = 7
uint8 REASON_COMPANION_MODE_CHANGE = 8
uint8 REASON_SEGMENT_END = 9
uint8 REASON_OTHER_MODE_CHANGE = 10
uint8 REASON_FENCE_OFF = 11
uint8 reason
uint8 SETPOINT_NONE = 0
uint8 SETPOINT_VELOCITY = 1
uint8 SETPOINT_GLOBAL_POSITION = 2
uint8 SETPOINT_LOCAL_POSITION = 3
uint8 SETPOINT_TRAJECTORY = 4
uint8 SETPOINT_ACCELERATION = 5
uint8 SETPOINT_ATTITUDE = 6
uint8 SETPOINT_BODY_RATE = 7
uint8 SETPOINT_AIRSPEED = 8
uint8 setpoint_type
uint8 RESULT_ACCEPTED = 0
uint8 RESULT_CUT_OFF = 1
uint8 RESULT_NOT_READY = 2
uint8 RESULT_INVALID = 3
uint8 RESULT_UNSUPPORTED = 4
uint8 RESULT_DENIED = 5
uint8 last_result
bool heartbeat_seen
uint32 AGE_NONE = 4294967295
uint32 setpoint_age_ms
uint32 heartbeat_age_ms
uint32 accepted_count
uint32 rejected_count
uint16 change_count
uint16 setpoint_timeout_ms
uint16 heartbeat_timeout_ms
uint8 loss_action

# ardupilot_msgs/msg/CompanionHeartbeat
uint32 counter

# ardupilot_msgs/srv/ControlAuthority
bool acquire
---
uint8 RESULT_ACCEPTED = 0
uint8 RESULT_TEMPORARILY_REJECTED = 1
uint8 result
bool in_control

# ardupilot_msgs/srv/VehicleCommand
uint8 CMD_HOLD = 1
uint8 CMD_LAND = 2
uint8 CMD_RTL = 3
uint8 CMD_SET_HOME = 4
uint8 CMD_FENCE_ENABLE = 5
uint8 CMD_SET_SERVO = 6
uint8 CMD_END_SEGMENT = 7
uint8 command
float32 param1
float32 param2
float64 latitude
float64 longitude
float32 altitude
---
bool accepted
uint8 result
```

Notes on the fields:

- `mode` is the flight mode number of the vehicle. `segment` is true while
  a companion segment runs.
- `reason` is the cause of the last end of control, or the last setpoint
  timeout.
- `rejected_count` counts each refused setpoint and command since the
  boot. `accepted_count` counts each accepted setpoint.
- `change_count` increases at each change of `in_control`, `rc_cutoff`,
  `mode`, `segment` or `reason`.

## Parameters

| Parameter | Default | Range | Description |
|---|---|---|---|
| `DDS_OPTIONS` | 0 | bit mask | Bits 0 and 1: reserved, no effect. Bit 2: this airframe has no RC receiver by design (the cut-off arming check does not apply). Bit 3: use external odometry from `/ap/tf` |
| `DDS_SP_TIMEOUT` | 500 ms | 0 to 10000 | Setpoint timeout. 0 disables it |
| `DDS_HB_TIMEOUT` | 5000 ms | 0 to 30000 | Heartbeat time limit. 0 disables it |
| `DDS_LOSS_ACT` | 0 | 0 to 2 | Loss action: 0 hold, 1 return, 2 land |
| `DDS_LOSS_WAIT` | 0 s | 0 to 900 | The hold before the return with `DDS_LOSS_ACT` 0. 0: no return. Values from 1 to 9 give 10 s. A negative value gives 900 s |
| `DDS_RC_CUT_CH` | 0 | 0 to 16 | RC channel of the pilot's cut-off switch. 0: no switch, and the vehicle does not arm while companion control is on |
| `DDS_ALT_MIN` | 2 m | -1 to 1000 | Altitude floor of the companion's position targets, above home. A negative value disables it |
| `DDS_SERVO_MASK` | 0 | bit mask | Output channels that the companion can drive |
| `DDS_IF_VER` | 5 | read only | The companion interface version (S-120). 5 = DDS control 0.5.x and MAVLink profile 0.8.x. The firmware sets it at each boot. The companion does not fly the vehicle with a value that it does not know |
| `DDS_UPD_LOCK` | 0 s | 0 to 1800 | The update lock (S-150): the lease of an update install. Above 0, the vehicle does not arm, with each method of arming, the RC included. Refer to "The update lock" below |
| `DDS_IMU_MS` | 100 ms | | Period of `/ap/imu/experimental/data` (upstream 5 ms). Never shorter than 5 ms |
| `DDS_TIME_MS` | 100 ms | | Period of `/ap/time` (upstream 10 ms). Never shorter than 10 ms |
| `DDS_CLK_MS` | 100 ms | | Period of `/ap/clock` (upstream 10 ms). Never shorter than 10 ms |

These parameters have an effect at once, with no boot. The topic periods
are from owner decision D-50: at the upstream rates DDS used 59 of the
92 KB/s of a 921600 baud PPP link.

### The update lock (S-150)

The companion installs an update (OTA) only with a lease. Before the
install, it writes the time of the install in seconds to `DDS_UPD_LOCK`,
over DDS or MAVLink. After the install, it writes 0. The companion starts a
lease only while the vehicle is disarmed. It can write 0 at all times. The
station can also write it, for example 0.

- While the value is above 0, the pre-arm check fails with
  "Update in progress (<n> s)". This is a mandatory check: it applies to
  each method of arming (RC, station, forced arm) and also with DDS off.
- The turtle mode, the motor test, the motor compass calibration and the ESC
  calibration at the boot do not start. A test that runs stops.
- The vehicle counts the value down by 1 each second, in RAM. It does not
  save each step.
- Each write starts the count again from the value written, and saves it.
  After a reboot, the saved value thus stops the arm from the boot, and the
  count starts again from it.
- At 0 by time, the vehicle saves 0 and sends "Update lock expired". A
  write of 0 sends "Update lock cleared".
- A watchdog reset in flight clears the lease at the boot ("Update lock
  cleared"). The motors stay stopped until the station arms the vehicle
  again, and the lease must not refuse that arm.
- The longest lease is 1800 s. A larger value is 1800.

The logic is in `AP_ExternalControl` (`update_lock_update()`,
`prearm_check()`). The parameter is in `AP_DDS_Client`.
`AP_DDS_Update_Lock.h` reads the saved value before the DDS client starts.

## A minimal session

```bash
# the companion heartbeat: a real client increases the counter in each
# message. This line sends the same counter, so only the first one counts
ros2 topic pub -r 10 /ap/companion_heartbeat ardupilot_msgs/msg/CompanionHeartbeat "{counter: 1}" &

# on the ground: select GUIDED (4 on Copter)
ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch "{mode: 4}"

# the pilot or the station arms the vehicle. Then take off to 10 m
ros2 service call /ap/experimental/takeoff ardupilot_msgs/srv/Takeoff "{alt: 10.0}"

# fly east at 2 m/s. Stop the publisher, and the vehicle holds
ros2 topic pub -r 20 /ap/cmd_traj ardupilot_msgs/msg/TrajectorySetpoint \
  "{frame: 2, position: {x: .nan, y: .nan, z: .nan}, velocity: {x: 2.0, y: 0.0, z: 0.0}, acceleration: {x: .nan, y: .nan, z: .nan}, yaw: .nan, yaw_rate: .nan}"

# give control back: return to launch
ros2 service call /ap/vehicle_command ardupilot_msgs/srv/VehicleCommand "{command: 3}"

# in flight, ask the station for control
ros2 service call /ap/control_authority ardupilot_msgs/srv/ControlAuthority "{acquire: true}"

# see the state
ros2 topic echo /ap/control_status
```

## The link to the companion

| Link | Autopilot | Companion |
|---|---|---|
| PPP on a serial port | `SERIALn_PROTOCOL 48`, `NET_ENABLE 1`, `DDS_IP0..3` | `pppd`, agent on UDP |
| Serial | `SERIALn_PROTOCOL 45` | agent on the serial device |
| Ethernet | `NET_ENABLE 1`, `DDS_IP0..3` | agent on UDP |

**Use PPP when there is one cable.** MAVLink then uses the same link, on
UDP port 14550 of the companion. DDS must be enabled when the firmware is
built (`./waf configure --board CubeOrangePlus --enable-DDS`).
`Tools/ros2/companion_setup` sets up `pppd` and the DDS agent as services.
Its file `cube_orange_plus_ppp.parm` has `DDS_RC_CUT_CH` 0: set the channel
of the cut-off switch, or the vehicle does not arm.

In simulation the PPP link carries a full Copter flight with MAVLink. Do a
bench test with a real cable on a Cube Orange+, with the propellers off,
before a flight.

### The companion's MAVLink link

Give its port in `MAV_CC_PORT`, and set bits 0 and 14 of its
`MAVn_OPTIONS` (16385; `NET_P1` is port 21). The link stays unsigned when
the links of the station are signed.

The companion has a list of permitted items (owner ruling 2026-12-23).
Each other parameter, command, message, mission item and file operation is
refused. The lists are tables in `libraries/GCS_MAVLink` (`GCS_Companion`).
The parameter list is the same for `/ap/set_parameters`.

| Item | Rule |
|---|---|
| Parameters | Write: only `DDS_UPD_LOCK`, and only while disarmed. Its value 0 at all times. No tuning parameter. Read: each parameter |
| Missions | The companion makes and changes missions, also in flight. Not while the RC cut-off is on, and not while a failsafe flies the mission (AUTO or AUTO RTL of a failsafe, RTL_AUTOLAND, a landing sequence that a failsafe continues). Some items are refused. No fence |
| Arm | No arm and no forced disarm (S-125). A normal disarm has the upstream checks |
| Mode | The mode rule (SET_MODE and MAV_CMD_DO_SET_MODE). NAV_RETURN_TO_LAUNCH, NAV_LAND and NAV_VTOL_LAND count as safety modes. MISSION_START, DO_LAND_START and DO_RETURN_PATH_START are always refused |
| Flight | The companion flies through DDS only (S-104): no RC input, no setpoint message and no flight command over MAVLink |
| Station heartbeat | A heartbeat on the companion's link gives no credit to the station failsafe |

The vehicle answers a refused command with `MAV_RESULT_DENIED`. A refused
parameter write gets the permission error and the value that did not
change. For each link the vehicle sends one text each 5 s at most, with
the number of refusals: `MAV<n>: restricted source, <count> refused`.

A script runs with full vehicle rights. The companion copies a script only
while disarmed. The station approves the script set with `SCR_LD_CHECKSUM`,
which the companion cannot write.

The full rules are in the
[developer guide, chapter 3.2](../../docs/vortex/developer-guide/03-2-mavlink-rules.md#the-access-model).

## Tests

- `libraries/AP_ExternalControl/tests/test_authority.cpp`: the control
  model, the watchdog, the mode rule, the input checks and the update lock,
  with a fake vehicle and a clock that the test drives.
- `libraries/AP_DDS/tests/test_ap_dds_frames.cpp`: the axis conversions.
- `libraries/AP_DDS/tests/test_ap_dds_params.cpp`: the value of a parameter
  write, the limit of the texts and the stamp check.
- `libraries/AP_DDS/tests/test_ap_dds_external_control.cpp`: each setpoint
  message, from the DDS message to a fake vehicle.
- `Tools/ros2/companion_control_tests`: simulated flights of Copter, Rover
  and QuadPlane through DDS, over UDP, serial and PPP.
- The SITL autotests of the companion's MAVLink link (developer guide,
  chapter 4).
