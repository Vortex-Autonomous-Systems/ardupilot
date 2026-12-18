# 3.6 Plane companion segments in AUTO (F-10)

[Back to chapter 3](03-architecture.md)

Request F-10 (owner decision D-114) gives Plane and QuadPlane the companion
segments in AUTO that Copter has upstream. The user-level description is in
[COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md#companion-segments-in-auto).

## What it does

A mission gives control to the companion for one part of the flight:

1. The item MAV_CMD_DO_GUIDED_LIMITS sets the limits.
2. The item MAV_CMD_NAV_GUIDED_ENABLE (param1 1) starts the segment.
3. The vehicle stays in AUTO. It holds its position until the first
   companion target arrives.
4. When a limit trips, the segment ends and AUTO continues with the next
   item. The companion can also end it with MAV_CMD_DO_SET_MISSION_CURRENT.

The limits have the Copter meanings. A value of 0 disables a limit.

| DO_GUIDED_LIMITS | Limit |
|---|---|
| param1 | Time in seconds from the start of the segment |
| param2, param3 | Lowest and highest height in metres above the EKF origin |
| param4 | Largest horizontal distance in metres from the start of the segment |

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

## Code map

| Part | File | Function |
|---|---|---|
| State of the segment | `ArduPlane/Plane.h` | struct `nav_guided`: started, vtol, index, start_ms, start_ne_m, timeout_ms, alt_min_m, alt_max_m, horiz_max_m |
| The mission items | `ArduPlane/commands_logic.cpp` | `do_guided_limits()`, `do_nav_guided_enable()`, `verify_nav_guided_enable()`, `nav_guided_limit_tripped()`, `nav_guided_clear_limits()`, `nav_guided_set_target()`, `nav_guided_active()` |
| AUTO start and resume | `ArduPlane/mode_auto.cpp` | The limits are cleared, and restored for a resumed segment |
| VTOL segments | `ArduPlane/quadplane.cpp` | The segment in hover and the target height |
| MAVLink | `ArduPlane/GCS_MAVLink_Plane.cpp` | DO_REPOSITION in a segment, the refused transition, guided control in a segment |
| Companion backend | `ArduPlane/AP_ExternalControl_Plane.cpp` | `set_trajectory()`, `hold()`, `in_external_control_mode()` accept a segment as guided control |

## Tests

| Test | File | What it proves |
|---|---|---|
| `VortexPlaneNavGuided` | `Tools/autotest/arduplane.py` | Each limit trip (time, heights, distance), the hand-back with MAV_CMD_DO_SET_MISSION_CURRENT, each kind of item after a segment |
| `VortexQuadPlaneNavGuided` | `Tools/autotest/quadplane.py` | The same in VTOL flight, and a refused transition in a segment |

Both call `vortex_nav_guided_segments()` in
`Tools/autotest/vehicle_test_suite.py`.

## Release limit

The F-10 gate in the coordination log says this: a release to a Plane
airframe also needs that airframe in S-7, with its measured model (S-8)
and HIL. The owner names the airframe.
