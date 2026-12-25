# 5. Companion computer control

[Contents](README.md) | Previous: [4. Arming](04-arming.md) |
Next: [6. Payload, gripper and Plane guided segments](06-payload-and-plane-guided.md)

A companion computer can fly the aircraft through DDS (ROS 2). This chapter
tells the pilot and the operator when the companion flies, how to take
control from it, and what it can and cannot do. The full interface is in
[COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md).

> **CAUTION:** The rules of 2026-12-23 in this chapter are in the fleet since
> `0ecdbdd169` (gate GREEN, 2026-12-24). A green gate is a proof in
> simulation. No aircraft flew this firmware.

At the date of this book, only SENTINEL has a companion computer: a
Raspberry Pi 5 on TELEM2. Ranger has no companion (`DDS_ENABLE` 0).

The rules are simple, as in upstream ArduPilot, PX4 and DJI: **the flight
mode decides who flies.**

History: the maintenance window (S-100, S-111, S-118, S-119), the parameter
write ban (S-89) and the DDS authority protocol (S-81, S-112: request,
grant, session, waiting request, trust latch) were replaced by S-121..S-126
on 2026-12-21.

## Who controls the aircraft

1. The pilot's RC transmitter. The physical sticks and switches always have
   priority.
2. The ground station, through signed MAVLink. The ground station is the
   sender with the system ID `MAV_GCS_SYSID`.
3. The companion computer, through DDS.

## When the companion flies the aircraft

The companion flies the aircraft only while all these conditions are true:

- the aircraft is armed;
- the aircraft is in GUIDED, or in a companion segment of a mission
  ([chapter 6](06-payload-and-plane-guided.md));
- the RC cut-off switch is off;
- a fence that limits the distance is on (refer to
  [The fence that the companion needs](#the-fence-that-the-companion-needs));
- the companion is not lost (refer to [The watchdog](#the-watchdog)).

In each other mode, the companion does not fly the aircraft. It also does
not fly it in a GUIDED that a failsafe or the fence selected, or in a mission
that a failsafe flies. A companion segment there ends with
`Guided segment: ended, failsafe`, and the mission continues.

### How the companion gets control

| Case | What to do |
|---|---|
| Take-off by the companion | On the ground, the companion selects GUIDED. The ground station arms the aircraft. The companion takes off |
| In flight | The companion asks for control. The ground station shows `Companion requests control` (at most one time in 10 s). To give control, select GUIDED on the ground station or with the mode switch |
| A mission | Put a companion segment in the mission. The companion flies in that segment only |

The companion can never arm the aircraft. In flight, it can never select
GUIDED or AUTO itself. A person always gives control.

### The fence that the companion needs

The companion gets no control while no fence limits the distance. The pilot
and the ground station arm and fly as before with the fence off. The
companion can still hold, land, return and select a safety mode.

Do these steps before the companion flies:

1. Set the outer limit of the fence. Use a circle (`FENCE_TYPE` bit 1 and
   `FENCE_RADIUS`), or an inclusion polygon (`FENCE_TYPE` bit 2).
2. Set `FENCE_ACTION` to an action. The value 0 only reports, and the
   companion gets no control with it.
3. Set the fence to on, with the fence command of the ground station, the RC
   switch or `FENCE_ENABLE` 1. As an alternative, set `FENCE_AUTOENABLE` to
   3: the arm then sets the fence to on.
4. Make sure that the ground station shows the fence as enabled.

A maximum altitude, or an exclusion zone, is not sufficient alone.

In a mission, the aircraft skips a companion segment if the fence is off at
the start of the segment. The ground station shows
`Guided segment: fence off, skipped`, and the mission continues. If the fence
goes off in the segment, the aircraft holds. The time limit then ends the
segment. With no time limit, the aircraft does `DDS_LOSS_ACT` after
`DDS_HB_TIMEOUT`.

CAUTION: On a Copter and a Rover, give each companion segment a time limit
(`MAV_CMD_DO_GUIDED_LIMITS`). With `DDS_LOSS_ACT` 0 and `DDS_LOSS_WAIT` 0, a
segment with no time limit holds until a person acts.

If the fence is off, the ground station shows
`Companion: switch the fence on`. If the fence goes off in flight, the
companion loses control after 0.5 s, and the aircraft holds its position.

CAUTION: If the aircraft is still in GUIDED when you set the fence to on,
the companion has control again. To keep the companion out, first select a
mode that is not GUIDED.

CAUTION: If you remove a polygon in flight and then load a new one, the
companion has no control between the two steps. Load the new polygon without
a removal.

### "Companion selected GUIDED"

When the companion selects GUIDED on the ground, an arm gives the aircraft
to the companion. Thus the pilot cannot arm in this GUIDED. The sticks, the
RC switches and buttons, and each arm with no person get
`Arm: Companion selected GUIDED`. The ground station can arm.

The pilot does one of these steps:

- To fly the aircraft, move the flight mode switch to a flight mode that is
  not GUIDED. Then arm with the sticks.
- To let the companion fly, ask the station operator to arm. Stand clear of
  the aircraft first.

A mode selection of the pilot or the station ends this rule, also a new
selection of GUIDED.

## How the pilot gets control

To get control from the companion, do one of these steps:

- Move the flight mode switch to a different position. On SENTINEL, each
  position selects LOITER.
- Set the RC cut-off switch. On SENTINEL, this is the G20 button B1 on the
  back (`DDS_RC_CUT_CH` 9).
- Select a different mode on the ground station.

The cut-off switch is on at once when the channel is at 1700 or more. It
goes off after 0.5 s with the channel at 1500 or less with valid RC input.
If the RC input stops while the switch is on, the switch stays on. When the cut-off switch
ends the control, the aircraft stays in GUIDED and holds its position. To
fly the aircraft, also move the flight mode switch.

While the cut-off switch is on, the autopilot refuses each command and
each mode change of the companion, over DDS and over MAVLink. To keep the
companion out, keep the cut-off switch on.

CAUTION: Before you set the cut-off switch to off, select a mode that is
not GUIDED. If the aircraft is still in GUIDED when the switch goes off,
the companion flies the aircraft again.

WARNING: The cut-off switch is the one control of the pilot that the
companion cannot go around. The aircraft does not arm when companion
control is on and `DDS_RC_CUT_CH` is 0. Refer to
[chapter 4](04-arming.md#the-companion-cut-off-check).

### What ends the control

The DDS topic `/ap/control_status` gives the reason in the field `reason`:

| Reason | Value | Event |
|---|---|---|
| Pilot mode change | 1 | The pilot or the ground station selected a different mode |
| Cut-off | 2 | The pilot set the RC cut-off switch |
| Link lost | 3 | The DDS link stopped. `DDS_LOSS_ACT` occurred |
| Heartbeat lost | 4 | The companion heartbeat stopped. `DDS_LOSS_ACT` occurred |
| Setpoint timeout | 5 | The setpoints stopped. The aircraft holds. The companion stays in control |
| Disarmed | 6 | The aircraft disarmed |
| Failsafe | 7 | A failsafe of the aircraft selected a mode |
| Companion mode change | 8 | The companion selected a safety mode (land, return, hold) |
| Segment end | 9 | The companion segment of the mission ended |
| Other mode change | 10 | The autopilot or a script selected a different mode |
| Fence off | 11 | No fence that limits the distance is on |

Control does not come back by itself after a mode change. A person selects
GUIDED again. After "Cut-off" and "Fence off" it comes back when the cause
ends and the aircraft is still in GUIDED.

## The safety modes of the companion

The companion selects a mode under one rule, over DDS and over MAVLink:

| State of the aircraft | What the companion can select |
|---|---|
| The cut-off switch is on | No mode |
| On the ground, disarmed | GUIDED and the safety modes |
| In flight, the companion has control | A safety mode |
| In flight, in a safety mode that the companion selected, with no failsafe | A safety mode |
| In flight, each other state | No mode |

Thus the companion never replaces a mode that the pilot, the ground station
or a failsafe selected.

FLTMODE_GCSBLOCK stops the modes in its list for the ground station and
for the companion, over DDS and over MAVLink. It does not stop the pilot, a
failsafe or the action of the watchdog.

| Aircraft | Safety modes |
|---|---|
| Copter (SENTINEL, Ranger) | LAND, RTL, SMART_RTL, BRAKE, LOITER |
| Plane and QuadPlane | QLAND, QRTL, RTL, LOITER, QLOITER |
| Rover | HOLD, RTL, SMART_RTL |

## The watchdog

The watchdog protects the aircraft from a companion that stops. It acts
only while the companion flies the aircraft. It operates in the main loop
of the autopilot, so it operates also when the DDS link stops.

**Setpoint timeout.** Velocity, acceleration, attitude and body-rate
setpoints must come again and again. If they stop for `DDS_SP_TIMEOUT`, the
aircraft stops and holds its position. The companion stays in control.
When setpoints come again, the aircraft obeys them. A position target is
not a stream: the aircraft flies to it.

When the ground station gives a new target after the last setpoint of the
companion, the aircraft keeps that target. It does not replace it with a
hold.

**Late setpoints.** After a short loss of the link (less than 2 s), old
messages of the companion can arrive. The aircraft refuses a setpoint that is
more than 0.5 s old, if the companion wrote the vehicle time into it. It
does not refuse an old setpoint with no time.

CAUTION: The aircraft cannot refuse an old take-off command of the companion.
After a link loss on the ground, an armed aircraft can take off up to
2.4 s after the command. Stay clear of an armed aircraft.

**Companion lost.** If the companion heartbeat stops for `DDS_HB_TIMEOUT`,
or the DDS link stops for about 2 s, the aircraft does `DDS_LOSS_ACT` one
time:

| `DDS_LOSS_ACT` | Action |
|---|---|
| 0 (default) | Hold the position and wait for the pilot. With `DDS_LOSS_WAIT` not 0, return after this time |
| 1 | Return to launch: SMART_RTL first, then RTL. If not possible, land. If not possible, hold |
| 2 | Land. If not possible, hold |

In GUIDED, a companion that did not show itself cannot be lost. It shows
itself with a heartbeat, or with a setpoint or a command that the vehicle
accepts. Thus the loss action does not stop a target of the station when
there is no companion. In a companion segment only the companion flies: the
loss action also occurs when the companion never came.

On SENTINEL, `DDS_LOSS_ACT` is 0 (hold). After the loss action the
companion does not fly the aircraft. It flies again after its next
heartbeat, if the aircraft is still in GUIDED or in its segment. A disarm,
or a new selection of GUIDED, also ends the lost state.

**The wait before the return.** `DDS_LOSS_WAIT` gives the time of the hold in
seconds. The setup of each model gives the value. With 0 (the default) the
aircraft holds until a person acts, or until a failsafe acts.

1. The companion stops. The ground station shows
   `ExtCtrl: companion lost, holding, home in <n> s`.
2. The aircraft holds. At each full minute before the return, and 10 s before
   it, the ground station shows `ExtCtrl: home in <n> s, select a mode`.
3. To keep the aircraft, select a mode. You can also send a new target or a
   pause in GUIDED, or move the yaw stick. The ground station then shows
   `ExtCtrl: wait ended, no return`, or the new mode.
4. If you do nothing, the aircraft returns: SMART_RTL first, then RTL. If not
   possible, it lands.

CAUTION: After you send a new target or a pause, the aircraft does not return
by itself. It holds at its target until you act.

- With a low battery the aircraft does not wait. It returns at once.
- The heartbeat of the companion does not stop the time. Only a setpoint or a
  command that the aircraft accepts from the companion stops it.
- If the fence stops the aircraft in this time, the wait of the fence starts
  ([chapter 7](07-safety-and-operating-rules.md)).
- In a mission, a time limit of the segment can end the segment first. The
  mission then continues.

### Watchdog messages

| Message | Description | Pilot action |
|---|---|---|
| `ExtCtrl: setpoint timeout, holding` | The aircraft holds its position in GUIDED | Monitor. Take control if the hold continues |
| `ExtCtrl: setpoint timeout, hold failed` | The hold did not start | Take control immediately |
| `ExtCtrl: companion lost, holding` | Heartbeat or link loss. The aircraft holds its position | Take control |
| `ExtCtrl: companion lost, holding, home in <n> s` | Heartbeat or link loss. The aircraft holds, and it returns after this time | Select a mode, or let the aircraft return |
| `ExtCtrl: companion lost, returning` | Heartbeat or link loss. The aircraft returns to launch | Monitor the return. Take control if necessary |
| `ExtCtrl: companion lost, landing` | Heartbeat or link loss. The aircraft lands | Monitor the landing. Take control if necessary |
| `ExtCtrl: companion lost, hold failed` | No action started | Take control immediately |
| `ExtCtrl: hold failed` | The cut-off switch ended the control and the hold did not start | Take control immediately |

## What the companion can do

While it flies the aircraft, the companion can:

- send position, velocity, acceleration and attitude setpoints;
- take off, only when the aircraft is armed, on the ground and in GUIDED;
- command a hold;
- end its segment of a mission before a limit trips
  ([chapter 6](06-payload-and-plane-guided.md)).

While the cut-off switch is off, the companion can also:

- select a safety mode, under the rule above;
- disarm, only on the ground;
- drive a servo output in `DDS_SERVO_MASK`. It cannot drive a motor, a
  control surface or the steering;
- start the update lock `DDS_UPD_LOCK`, only while the aircraft is disarmed.
  It writes no other parameter ([Permitted parameters](#permitted-parameters));
- make and change missions and rally points, also in flight. Refer to
  [How to change a mission in flight](07-safety-and-operating-rules.md#how-to-change-a-mission-in-flight);
- send the position of a landing pad. The aircraft uses it only in a landing
  that a different source started, and only if `PLND_ENABLED` is 1
  ([chapter 7](07-safety-and-operating-rules.md#the-landing-pad)).

The autopilot checks each setpoint before use. It does not accept:

- a setpoint that is late, or that has a wrong time;
- a value that is not a number, or a value that is very large;
- a group of values where only some are given;
- a velocity or an acceleration above the limits of the aircraft (`WP_SPD`,
  `WP_SPD_UP`, `WP_SPD_DN`, `WP_ACC` and `WP_ACC_Z` on Copter);
- an attitude setpoint above the lean angle limit, the rate limits or the
  thrust limits of the aircraft, or while the aircraft is on the ground;
- a position target below the altitude floor `DDS_ALT_MIN` (default 2 m
  above home);
- a position target outside a fence that is on;
- a take-off with an end point outside a fence that is on.

The altitude floor applies only to the position targets of the companion.
It is not a fence. It does not act on the pilot or on the ground station.

## What the companion can never do

- Arm the aircraft, or force a disarm (S-125).
- Set the home position, on each link (owner ruling, 2026-12-23).
- Select GUIDED or AUTO in flight (S-123), or replace a mode of the pilot.
- Give RC input (S-64).
- Change the fence, the failsafes, the arming checks, the links or the
  signing key.
- Approve a script.
- Change a tuning parameter (owner ruling of 2026-12-24).

### Never RC input

The RC-loss failsafe and the pilot's sticks always use the real RC
receiver.

- The DDS joystick topic `/ap/joy` is not in the build.
- The autopilot ignores `RC_CHANNELS_OVERRIDE` and `MANUAL_CONTROL` from an
  onboard-computer component ID (191 to 194).
- It ignores them also on the companion link (bit 14 of `MAVn_OPTIONS`)
  and on the link of a payload board.

### The companion's MAVLink link

The companion has a list of permitted items (R1). Each item that is not on
the list is refused. With this list the companion can:

- read each parameter, and write `DDS_UPD_LOCK` while disarmed;
- upload and clear missions and rally points, and select a mission item,
  under the mission rule;
- download logs;
- read the logs, the scripts folder and public files. Copy a script into the
  scripts folder while disarmed. The station approves it
  ([chapter 3](03-from-build-to-aircraft.md#the-script-checksum-pin));
- operate the camera and the gimbal, and the gripper;
- send the position of a landing pad, with the time of the autopilot;
- disarm with no force, under the upstream checks;
- select a mode under the rule above;
- reboot the autopilot while it is disarmed. It can start the bootloader for
  a firmware update only while the update lock is active (U-5, S-150).

It cannot arm, take off, send a setpoint or give RC input. It cannot use the
parachute, a motor test, a switch function, a servo or a relay over MAVLink.
While the cut-off switch is on, it cannot change a mission, operate the
gripper or turn the aircraft with a region of interest (S-101).

The autopilot does not send one text for each refused message. For each
link it sends one text each 5 s at most:
`MAV<n>: restricted source, <count> refused`.

CAUTION: A Lua script has full vehicle rights. The script can set each
parameter, arm and change the mode. The list does not apply to it. Set
`SCR_LD_CHECKSUM`, or a script that the companion copies can run.

### Permitted parameters

The companion writes one parameter, and only while the aircraft is disarmed
(R1). The ground station and USB write all parameters.

| Parameter | What it sets |
|---|---|
| `DDS_UPD_LOCK` | The update lock. While armed, only the value 0 |

The companion writes no tuning parameter (owner ruling of 2026-12-24). Thus:

- A tool on the companion, for example `cube-params`, cannot write a tuning
  value. The autopilot refuses the write, and the value stays.
- An OTA update cannot write `FFT_ENABLE` and `MOT_HOVER_LEARN`. Write them
  from the ground station or over USB.
- The companion can read each parameter.

### The fence

The fence is the limit of the operator. The signed ground station is the
only fence writer (owner decision D-97, item F-11).

- The companion can set a fence neither to on nor to off.
- The companion cannot upload, change or clear the fence, and it cannot
  change a fence parameter.
- The autopilot refuses a position target of the companion that is outside
  a fence that is on, on Copter, Plane and Rover.
- When a fence action selects a mode, the companion does not fly the
  aircraft.

The companion can read the fence.

CAUTION: A build without item F-11, for example fleet commit 810072ac39,
has one more right for the companion on the ground (owner decision D-49).
While the aircraft is disarmed, a restricted message can then tighten the
fence, and add the minimum altitude fence (`FENCE_TYPE` bit 3). The owner
rules that no fence floor is used. Refer to
[chapter 7](07-safety-and-operating-rules.md#the-fence-floor-rule).

## Companion events (F-13)

The autopilot tells the companion the fence state and each crash event.
Thus the companion does not have to read the text messages. The autopilot
sends two NAMED_VALUE_INT messages, with the names VX_FENCE and VX_CRASH.

### Which link gets the events

Only the companion link gets the crash events. The fence state also goes to
the ground station, but only on a signed link. The companion link is one of
these:

- the link on the port in `MAV_CC_PORT`;
- a link with bit 14 of `MAVn_OPTIONS` set.

A payload board's link is never the companion link. USB and the other links do
not get the events.

### VX_FENCE

| Item | Description |
|---|---|
| Value, bits 0 to 7 | The fences that are enabled |
| Value, bits 8 to 15 | The fences that are present |
| Bit values | The `FENCE_TYPE` bits: 1 maximum altitude, 2 circle, 4 polygon, 8 minimum altitude |
| Value 0 | The aircraft has no fence |
| Rate | 1 Hz at all times. Also at once when the value changes, but the time between two messages is minimum 100 ms |

For example, the value 0x0707 tells the companion that the maximum altitude,
circle and polygon fences are present and enabled.

### VX_CRASH

| Item | Description |
|---|---|
| Value, bits 24 to 30 | The cause: 1 is a disarm by the crash check (Copter) or a crash that the crash detection found (Plane), 2 is a parachute release, 3 is reserved (no source sends it) |
| Value, bits 0 to 23 | The count of crash events since boot. The first event has the count 1 |
| `time_boot_ms` | The time of the event, not the time of the message |
| Rate | Three times at 1 Hz. Then the last event again every 10 seconds until the next boot |

- Each message of one event has the same value and the same `time_boot_ms`.
  Thus the companion can find a repeated event.
- A newer event replaces the older event.
- A companion that starts after the event still gets it from the 10-second
  messages.
- With `FS_CRASH_CHECK` 0, the crash check does not operate. Thus there is
  no crash-check event. On a Plane, `CRASH_DETECT` 0 has the same effect.
- Each parachute release gives one event. A new release after the first one
  ended gives a new event with the next count.
- The text `Crash: Disarming` to the ground station does not change.

### The reason of the mode and the active failsafes (CR-0022)

The companion link and a signed link of the ground station also get these
values:

| Name | What it tells |
|---|---|
| VX_MODE | Why the aircraft is in its mode, the mode before and the mode now |
| VX_FSAFE | Each failsafe that is active now |
| VX_FWAIT | After a fence stop, the seconds to the return |

[Chapter 8](08-logs-and-troubleshooting.md#why-the-aircraft-is-in-its-mode)
has the list of the reasons.

## What the pilot sees

| Message | Description |
|---|---|
| `Companion requests control` | The companion asks for control. To give it, select GUIDED. To refuse, do nothing |
| `DDS: Control request : SENT` | The companion called the request service. The text went out |
| `DDS: Control request : TOO SOON` | The companion called the request service again within 10 s. No new text |
| `DDS: Command <n> : ACCEPTED (<r>)` or `DDS: Command <n> : REFUSED (<r>)` | The result of a DDS vehicle command |
| `DDS: service reply dropped` | A DDS service answer was lost. The companion can call the service again |
| `Arm: Companion selected GUIDED` | Refer to ["Companion selected GUIDED"](#companion-selected-guided) |

Each DDS service sends at most one text in 5 s. The end of the next text,
for example `(+12)`, gives the number of texts that did not go out.

The watchdog messages are in [The watchdog](#the-watchdog).

## DDS topic rates

The IMU, time and clock topics run at 10 Hz (owner decision D-50).
Upstream ArduPilot uses 200, 100 and 100 Hz. At the upstream rates, DDS
alone used 59 of the 92 KB/s of a 921600 baud PPP link. At 10 Hz, the full
link ran at 21 %. `DDS_IMU_MS`, `DDS_TIME_MS` and `DDS_CLK_MS` set the
periods. The autopilot never uses a period shorter than the upstream one.

## The companion link

On SENTINEL, one serial cable on TELEM2 carries PPP at 921600 baud. DDS and
MAVLink both use it. The companion setup scripts are in
`Tools/ros2/companion_setup`. Read the
[companion setup README](../../../Tools/ros2/companion_setup/README.md).

To check the link, run `check_companion_link.sh` on the companion. It tests
the link one layer at a time and tells you what to examine when a layer
fails.
