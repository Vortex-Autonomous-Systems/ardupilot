# 3.6 Plane companion segments in AUTO (F-10, F-22)

[Back to chapter 3](03-architecture.md)

Request F-10 (owner decision D-114) gives Plane and QuadPlane the companion
segments in AUTO that Copter has upstream. The user-level description is in
[COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md#companion-segments-in-auto).

Item F-22 (owner rulings S-92 and S-106) corrects the segment code of F-10.
It changes Plane and QuadPlane only. Copter keeps the upstream behaviour.

## What it does

A mission gives control to the companion for one part of the flight:

1. The item MAV_CMD_DO_GUIDED_LIMITS sets the limits.
2. The item MAV_CMD_NAV_GUIDED_ENABLE (param1 1) starts the segment.
3. The vehicle stays in AUTO. It holds its position until the first
   companion target arrives.
4. When a limit trips, the segment ends and AUTO continues with the next
   item.
5. A station can end a segment with MAV_CMD_DO_SET_MISSION_CURRENT.

The height and distance limits have the Copter meanings. A value of 0
disables a height limit or the distance limit. The time limit is different
on Plane since F-22: a value of 0 gives the default time limit.

| DO_GUIDED_LIMITS | Limit |
|---|---|
| param1 | Time in seconds from the start of the segment. 0 gives the default of 60 s (F-22) |
| param2, param3 | Lowest and highest height in metres above the EKF origin |
| param4 | Largest horizontal distance in metres from the start of the segment |

## The time limit (F-22, S-106)

Each segment has a time limit.

- `Plane::nav_guided_time_limit_ms()` gives the time limit of a segment.
  It gives the mission value if that value is not 0. If not, it gives the
  constant `DEFAULT_TIMEOUT_MS` of the class
  `AP_ExternalControl_SegmentLimits`, which is 60000 ms.
- The default applies to a limits item with param1 0. It also applies to a
  segment with no limits item since the start of AUTO.
- The value 60 s comes from owner ruling S-106. It is a constant in
  `libraries/AP_ExternalControl/AP_ExternalControl_SegmentLimits.h`. No
  parameter changes it. The test is
  `libraries/AP_ExternalControl/tests/test_segment_limits.cpp`.
- When the default applies, the station gets the text
  `Guided segment: default time limit 60 s` one time.
- `Plane::verify_nav_guided_enable()` sends that text, not
  `Plane::do_nav_guided_enable()`. The reason: `ModeAuto::_enter()` puts
  the limits of a resumed segment back after the start of the item.
- If the time limit changes after the start, the station gets
  `Guided segment: new time limit <n> s` or the default text. This occurs
  when a limits item starts after its segment item. Refer to the rules for
  a mission planner below.
- The trip text is the same for each time limit:
  `Guided segment: time limit`.

The height limits and the distance limit did not change. A mission with
only a time limit is permitted.

## A restart of the segment item (F-22, S-92)

A restart is a new start of the mission item of the segment while that
segment is active. For example, a station sends MISSION_SET_CURRENT or
MAV_CMD_DO_SET_MISSION_CURRENT with the index of the segment item, or with
the index of its limits item.

- `Plane::start_command()` clears `nav_guided.started` for each new NAV
  item. It does not clear it when the item is MAV_CMD_NAV_GUIDED_ENABLE
  with the index of the active segment.
- `Plane::do_nav_guided_enable()` then continues the segment. The segment
  keeps its flight type, its target, its start time, its start position
  and a request to end it.
- The function sets the same target again, because `start_command()`
  cleared the VTOL loiter flag.
- The station gets `Guided segment continues (fixed wing)` or
  `Guided segment continues (VTOL)`.
- A limits item that starts again writes the same limits again. If the
  mission changed, it writes the new limits.

A jump to a different NAV item ends the segment. A later start of the same
segment item is then a new segment, with a new start time and a new start
position. A DO_JUMP loop in a mission thus gives a new segment for each
turn, because the turn starts after the segment ended.

`ModeAuto::_enter()` has the same rule for a segment that AUTO resumes
(F-10). It did not change.

## A resumed segment on Copter and Rover (F-22)

When AUTO continues at the same segment item, for example after a LOITER of
the pilot, the segment keeps its limits, its start time and its start
position, as on Plane. A limit that trips, a different navigation item, a
change of the item and a new arm end the segment. The test is
`VortexFaultSegmentResume` (Copter).

## A segment in a safety mission (R2)

On Copter, Rover and Plane, the companion has no control in a mission that a
safety reason flies. A segment there ends with
`Guided segment: ended, failsafe`, and the mission continues.

With no fence that limits the distance, the vehicle skips a segment at its
start ([section 3.1](03-1-companion-control.md#the-fence-that-control-needs)).

## A limit without position data (F-22, S-92)

`Plane::nav_guided_limit_tripped()` reads the height and the horizontal
position from the AHRS.

- If a height limit is set and the AHRS gives no height, the limit has no
  data.
- If the distance limit is set and the AHRS gives no horizontal position,
  the limit has no data.
- `nav_guided.limit_check` holds the time of the first loop without data. A
  loop with data clears it.
- After `NO_POSITION_MS` (2000 ms) without data, the limit trips.
  The station gets `Guided segment: position lost`. AUTO continues with
  the next item.
- A limit that is not set needs no data.

The start check of F-10 did not change: a segment does not start without a
horizontal position (`Guided segment: no position, skipped`).

## The early end by the companion (F-22, S-106)

Owner ruling S-106: the companion can end its own segment early, only to
the next mission item, and only while its segment is active. Decision Q-10:
this is a DDS vehicle command, not a MAVLink command.

`bool Plane::nav_guided_end_segment(void)` is the vehicle side:

- It returns false and does nothing if `Plane::nav_guided_active()` is
  false.
- If a segment is active, it sets `nav_guided.end_requested` and returns
  true.
- At the next mission update, `Plane::verify_nav_guided_enable()` sends
  `Guided segment: ended by companion`, ends the segment and completes the
  item. AP_Mission then starts the next item, as after a limit trip.
- The function does not select a mission index and does not change the
  flight mode. Thus the companion cannot go to a different item.
- A new segment clears an old request. A restart of the active segment
  keeps the request.
- The caller must hold the scheduler semaphore.
  `AP_DDS_External_Control::handle_vehicle_command()` holds it.

Item F-19 added the caller. The path of the command is:

1. The companion calls the DDS service `/ap/vehicle_command` with the
   command `CMD_END_SEGMENT` (7).
2. `AP_DDS_External_Control::handle_vehicle_command()` calls the front door
   function `AP_ExternalControl::companion_command()` with the command
   END_SEGMENT. The scheduler semaphore is held.
3. The front door makes the control check first (S-122): CUT_OFF while
   the RC cut-off is on, NOT_READY while the companion is not in control.
   If the check fails, the front door does not call the vehicle function.
4. The front door calls the virtual function
   `AP_ExternalControl::end_segment()`. The Plane backend
   (`ArduPlane/AP_ExternalControl_Plane.cpp`) returns
   `plane.nav_guided_end_segment()`.
5. The result is ACCEPTED when the function returns true, and NOT_READY
   when it returns false.

The companion is in control in AUTO while the segment is active and the
vehicle is armed, with no request (S-116, S-122). Each segment item is a
new start of control.

Copter and Rover keep the base function, which returns false. The command
changes no flight mode, and it selects no mission item.

## Plane-specific rules

- A segment keeps the flight type of its start. A plane in forward flight
  loiters at the companion's target. A QuadPlane that hovers stays a VTOL
  and flies to each target in VTOL flight.
- MAV_CMD_DO_VTOL_TRANSITION is refused in a segment, with the text "VTOL
  transition refused in guided segment".
- `Q_GUIDED_MODE` does not change a forward flight segment into a VTOL loiter.
- In a segment these work: position targets, hold, a station
  MAV_CMD_DO_REPOSITION (the vehicle stays in AUTO), and the altitude of
  SET_POSITION_TARGET_GLOBAL_INT.
- Only GUIDED mode accepts the guided slews (speed, altitude, heading), the
  airspeed setpoint and SET_ATTITUDE_TARGET.
- A segment uses `WP_LOITER_RAD`, not the radius of a reposition.
- AUTO clears the limits when it starts. A segment that AUTO resumes (for
  example after a fence return) keeps its limits, its start time and its
  start position. So a resume cannot give the companion more time or a new
  centre.
- The limits stay after a segment ends. A later segment with no limits
  item of its own uses them. Only a new limits item or a new start of AUTO
  changes them.

## Rules for a mission planner

1. Give each segment its own limits item, with a time limit in param1. The
   value is a whole number of seconds from 1 to 65535.
2. If param1 is 0, the segment ends after 60 s.
3. Put the limits item directly before the segment item. It must be the
   first DO item after the NAV item that comes before the segment.
4. If a different DO item is between that NAV item and the limits item,
   AP_Mission starts the limits item some mission updates after the
   segment item. For that short time the segment has the limits of the
   last limits item, or the default time limit.
5. Put a NAV item after each segment item. That item is the "on loss" item:
   the vehicle flies it after a limit trip, after an early end, and when
   the companion does nothing.
6. Do not use a jump to the segment item to give the companion more time.
   A restart keeps the first start time and the first start position.
7. The time limit must be longer than the task of the companion. The
   companion gives control back with the early end (the DDS vehicle
   command `CMD_END_SEGMENT`) when its task is done.

## The fault classes that F-22 closes

The audit of 2026-12-18 found these faults in the F-10 code. The numbers
are the audit ids. The F-10 code without F-22 has these faults, for example
fleet commit `abf4282edf`.

### EC-11, first part: a segment that no limit ends

Before F-22, `nav_guided_limit_tripped()` tested a limit only if its value
was not 0. A segment with no limits item, or with a limits item of four
zeros, had no limit. Such a segment ended only when a station or the pilot
changed the mission item or the mode.

The effect: if the companion did nothing, the aircraft held its position in
AUTO for an unlimited time. A companion that did not act, a stopped
companion and a lost link all gave this. A plane loitered and a QuadPlane
hovered until a person acted or a battery failsafe came.

A second case had the same effect. A segment with only a distance limit
did not end if the vehicle did not move away from the start.

The correction: each segment has a time limit (S-106). The plan of step 2
wanted to skip a segment with no limit. Ruling S-106 replaced that: the
segment starts and has the default time limit.

### EC-11, second part: a restart started the limits again

Before F-22, `start_command()` cleared `nav_guided.started` for each NAV
item, also for the item of the active segment. `do_nav_guided_enable()`
then wrote a new start time and a new start position.

The effect: each source that could set the current mission item to the
segment item got a new full time limit. It also moved the centre of the
distance limit to the present position. With some jumps in sequence, the
vehicle could go to each distance from the first start, and the segment
had no end. Thus the time limit and the distance limit were not limits for
such a source. At the date of the audit, the companion's MAVLink link could
send MISSION_SET_CURRENT and MAV_CMD_DO_SET_MISSION_CURRENT. Item F-18
removes these from that link.

This was a designed and tested behaviour of F-10 (test point P-3). F-22
inverts it by design.

The correction: a restart of the item of the active segment continues the
segment.

### EC-23: a limit that did not operate without position data

Before F-22, `nav_guided_limit_tripped()` did not test a height limit when
the AHRS gave no height. It did not test the distance limit when the AHRS
gave no horizontal position. It sent no text. The segment continued, and
that limit was not in force.

The correction: a set limit with no data for 2 s ends the segment.

How frequently the condition occurs on Plane: `AP_AHRS` selects the DCM
backend for a fixed wing vehicle class when EKF3 stops its aiding
(`libraries/AP_AHRS/AP_AHRS.cpp`, function `_active_EKF_type()`). The DCM
backend gives a dead reckoning position after its first GPS position
(`libraries/AP_AHRS/AP_AHRS_DCM.cpp`, function `get_location()`). EKF3
also keeps its position output while airspeed data aids it
(`libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp`). Thus a loss of GPS does
not give the condition with the default `AHRS_OPTIONS`. It can occur when
`AHRS_OPTIONS` disables the DCM fallback.

## Code map

| Part | File | Function |
|---|---|---|
| State of the segment | `ArduPlane/Plane.h` | struct `nav_guided`: started, vtol, end_requested, index, start_ms, start_ne_m, timeout_ms, told_limit_ms, no_position_ms, alt_min_m, alt_max_m, horiz_max_m |
| The mission items | `ArduPlane/commands_logic.cpp` | `do_guided_limits()`, `do_nav_guided_enable()`, `verify_nav_guided_enable()`, `nav_guided_limit_tripped()`, `nav_guided_time_limit_ms()`, `nav_guided_clear_limits()`, `nav_guided_set_target()`, `nav_guided_active()` |
| The restart rule | `ArduPlane/commands_logic.cpp` | `start_command()`, `do_nav_guided_enable()` |
| The early end | `ArduPlane/commands_logic.cpp` | `nav_guided_end_segment()`, `verify_nav_guided_enable()` |
| AUTO start and resume | `ArduPlane/mode_auto.cpp` | The limits are cleared, and restored for a resumed segment |
| VTOL segments | `ArduPlane/quadplane.cpp` | The segment in hover and the target height |
| MAVLink | `ArduPlane/GCS_MAVLink_Plane.cpp` | DO_REPOSITION in a segment, the refused transition, guided control in a segment |
| Companion backend | `ArduPlane/AP_ExternalControl_Plane.cpp` | `set_trajectory()`, `hold()`, `in_external_control_mode()` accept a segment as guided control |

## Segment texts

| Text | Function | Severity |
|---|---|---|
| `Guided segment started (fixed wing)`, `Guided segment started (VTOL)` | `do_nav_guided_enable()` | INFO |
| `Guided segment continues (fixed wing)`, `Guided segment continues (VTOL)` | `do_nav_guided_enable()`, restart | INFO |
| `Guided segment: no position, skipped` | `do_nav_guided_enable()` | WARNING |
| `Guided segment: fence off, skipped` | `companion_segment_skipped()` | WARNING |
| `Guided segment: default time limit 60 s` | `verify_nav_guided_enable()` | INFO |
| `Guided segment: new time limit <n> s` | `verify_nav_guided_enable()` | INFO |
| `Guided segment: ended by companion` | `verify_nav_guided_enable()` | INFO |
| `Guided segment: time limit` | `nav_guided_limit_tripped()` | INFO |
| `Guided segment: lowest height`, `Guided segment: highest height` | `nav_guided_limit_tripped()` | INFO |
| `Guided segment: distance limit` | `nav_guided_limit_tripped()` | INFO |
| `Guided segment: position lost` | `nav_guided_limit_tripped()` | WARNING |

An autotest that waits for `Guided segment: time limit` does not get the
default text or the new-limit text: the words before "time limit" are
different.

## Tests

| Test | File | What it proves |
|---|---|---|
| `VortexPlaneNavGuided` | `Tools/autotest/arduplane.py` | Each limit trip (time, heights, distance), the station hand-back with MAV_CMD_DO_SET_MISSION_CURRENT, each kind of item after a segment, the default time limit, the restart rule |
| `VortexQuadPlaneNavGuided` | `Tools/autotest/quadplane.py` | The same in VTOL flight, and a refused transition in a segment |

Both call `vortex_nav_guided_segments()` in
`Tools/autotest/vehicle_test_suite.py`.

The F-22 parts of the helper:

| Part | Steps | Pass conditions |
|---|---|---|
| Restart, time (P-3, inverted by design, S-92) | Start segment A (time limit 30 s on Plane, 20 s on QuadPlane). After half of that time, jump to its limits item again | The text `Guided segment continues` comes. The segment ends not later than 5 s after its time limit, measured from the first start. A QuadPlane stays in VTOL flight |
| Default time limit (inverted by design, S-106) | Start segment E. Its limits item has four zeros | The default text comes. The segment ends from 50 s to 65 s after its start. The next item becomes current |
| Restart, distance (P-3, inverted by design, S-92) | Start segment D. Fly to a first target. Jump to the limits item again. Fly to a far target | The text `Guided segment continues` comes. The distance limit trips. At the trip, the distance from the restart position is less than the limit minus half of the arrival radius |

Before F-22, P-3 proved the opposite: a jump moved the centre and started
the time again. Before F-22, a segment with no time limit did not end.
Segments B, C and D now give a time limit of 900 s, because each segment
has a time limit.

F-22 has no SITL autotest for these two parts:

- The limit without position data. In SITL a stop of the GPS does not give
  the condition on Plane: the AHRS changes to a dead reckoning position
  (refer to EC-23 above). With the DCM fallback disabled, a hover without
  aiding for 15 s (the EKF3 limit `tiltDriftTimeMax_ms`) is necessary
  first. The result of that flight is not known without a run. The proof
  is the code read.
- The early end. The SITL autotest build has no AP_DDS
  (`Tools/ardupilotwaf/boards.py` sets AP_DDS_ENABLED to 0 for SITL without
  the DDS option). No MAVLink command calls the function (decision Q-10).
  The proof is a QuadPlane scenario of the fw-e2e suite (item F-19) and
  the unit tests of the end command ([chapter 4](04-tests.md)). There is
  no scenario for a plane with no VTOL motors.

SITL flies a generic model. These tests are not evidence for a Vortex
airframe (owner ruling S-77).

## Release limit

The F-10 gate in the coordination log says this: a release to a Plane
airframe also needs that airframe in S-7, with its measured model (S-8)
and HIL. The owner names the airframe.
