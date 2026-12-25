#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""The Copter flight: the scenarios of scenarios_copter, then five missions of the station.

Vortex F-19 (contract review of 2026-12-21, owner rulings S-116, S-122).
The vehicle predicates of a mission have no unit test. These scenarios
prove them in SITL:

- segment: in a NAV_GUIDED_ENABLE item of a mission in AUTO the companion
  is in control with no request. Two segments with no other navigation
  item between: the second one is a new start of the control. Each segment
  has its own limits item. The end of the last segment ends the control
  with the reason SEGMENT_END;
- a target of the station in a segment (owner ruling 2026-12-25): the
  companion has no control until the segment ends;
- segment with no fence (owner ruling 2026-12-24): the vehicle skips the
  segment. When the fence goes off in the segment, the companion has no
  control until the station switches the fence on;
- script item: in a NAV_SCRIPT_TIME item a Lua script flies the vehicle.
  The companion is not in control there: each setpoint and each flight
  command gets NOT_READY, and each other command (servo, fence) too.

The missions start on the ground: they come after the landing of the
Copter scenarios. The station uploads the mission, selects AUTO and arms
(AUTO_OPTIONS 3). The script scripts/e2e_nav_script_time.lua (SCR_ENABLE 1)
ends a NAV_SCRIPT_TIME item after the time in its first argument.

Only the flight `copter` has these scenarios. The serial and PPP flights
fly the scenarios of scenarios_copter only.
"""

import os
import time

import scenarios_copter as copter
from harness import FENCE_TEXT, SKIP_TEXT, check, stays_true, wait_until
from helpers import (
    expect_refused,
    refusals_before,
    safety_modes_are_refused,
    station_target_ends_control,
    status,
    stop_and_hold,
)
from pymavlink import mavutil

from ardupilot_msgs.msg import ControlStatus
from ardupilot_msgs.srv import VehicleCommand

HERE = os.path.dirname(os.path.abspath(__file__))

AUTO, GUIDED, LAND = copter.AUTO, copter.GUIDED, copter.LAND
NED = copter.NED

PARAMS = dict(copter.PARAMS)
PARAMS.update(
    {
        # the Lua script of the NAV_SCRIPT_TIME item
        "SCR_ENABLE": 1,
        # the station arms in AUTO, and the take-off item starts with the throttle stick low
        "AUTO_OPTIONS": 3,
    }
)
# run.py puts these files in the scripts directory of the SITL
SCRIPTS = (os.path.join(HERE, "scripts", "e2e_nav_script_time.lua"),)

MISSION_ALT = 10.0
# the time limit of each companion segment (DO_GUIDED_LIMITS). It is short,
# so that the added flight time stays small
SEGMENT_TIME_S = 12
# the script keeps the NAV_SCRIPT_TIME item for this time (arg1). The time
# limit of the item is longer: the end of the item before the time limit
# shows that the script ended it
SCRIPT_HOLD_S = 15
SCRIPT_TIMEOUT_S = 60
SCRIPT_STARTED = "e2e script item started"
SCRIPT_DONE = "e2e script item done"

# the mission items. Item 0 is home, item 1 the take-off
FIRST_SEGMENT_ITEM = 3
SECOND_SEGMENT_ITEM = 5
SEGMENT_LAND_ITEM = 6
SCRIPT_ITEM = 2
SCRIPT_LAND_ITEM = 3


def _on_the_ground(flight):
    """The missions start on the ground. After --only the vehicle can be in the air: the station lands it."""
    companion = flight.companion
    companion.stop_stream()
    companion.heartbeat_enabled = True
    if flight.gcs.armed():
        flight.gcs.set_mode(LAND)
        wait_until(lambda: flight.gcs.mode() == LAND, 5, "the land mode from the station")
        wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    companion.wait_control(False, 3)
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)


def _upload(flight, items):
    """The station uploads a mission: home, a take-off to MISSION_ALT, the items, and a landing."""
    here = flight.gcs.get("GLOBAL_POSITION_INT", max_age=5)
    check(here is not None, "no position for the mission")
    m = mavutil.mavlink
    relative = m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    absolute = m.MAV_FRAME_GLOBAL
    mission = (
        [
            # item 0 is the home item: the vehicle puts home there
            (absolute, m.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, here.lat, here.lon, here.alt / 1000.0),
            (relative, m.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, here.lat, here.lon, MISSION_ALT),
        ]
        + items
        + [(relative, m.MAV_CMD_NAV_LAND, 0, 0, 0, 0, here.lat, here.lon, 0)]
    )
    result = flight.gcs.mission_upload(mission)
    check(result == m.MAV_MISSION_ACCEPTED, f"the mission upload gave the result {result}")


def _station_starts_the_mission(flight):
    """The station selects AUTO on the ground and arms. Returns the moment of the arm."""
    flight.pilot.set(3, 1000)
    flight.gcs.set_mode(AUTO)
    wait_until(lambda: flight.gcs.mode() == AUTO, 5, "AUTO mode from the station")
    flight.gcs.arm(120)
    return time.monotonic()


def _relative_alt(flight):
    position = flight.gcs.get("GLOBAL_POSITION_INT")
    return 0.0 if position is None else position.relative_alt / 1000.0


def two_segments_one_after_the_other(flight):
    """Owner rulings S-116, S-122: in a companion segment of a mission (NAV_GUIDED_ENABLE in AUTO) the companion
    is in control with no request, and it flies. Two segment items, each with its limits item: the second
    one is a new start of the control (the watchdog forgets the stream of the first segment). The end of the
    last segment ends the control with the reason SEGMENT_END.

    Before the segments, in the take-off item, the companion is not in
    control. In the segment it cannot select GUIDED: it does not leave the
    mission of the station (R2). Each segment ends at its time limit:
    Copter has no end of a segment on request. Before S-122 each segment
    needed a request and a grant with its own session number."""
    companion = flight.companion
    request = VehicleCommand.Request
    _on_the_ground(flight)
    m = mavutil.mavlink
    _upload(
        flight,
        [
            # each segment has its own limits
            (m.MAV_FRAME_GLOBAL, m.MAV_CMD_DO_GUIDED_LIMITS, SEGMENT_TIME_S, 0, 0, 0, 0, 0, 0),
            (m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, 0, 0, 0),
            (m.MAV_FRAME_GLOBAL, m.MAV_CMD_DO_GUIDED_LIMITS, SEGMENT_TIME_S, 0, 0, 0, 0, 0, 0),
            (m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, 0, 0, 0),
        ],
    )
    _station_starts_the_mission(flight)

    # the take-off item: AUTO, and no segment
    wait_until(lambda: _relative_alt(flight) > 4.0, 60, "the take-off above 4 m")
    current = flight.gcs.mission_current()
    check(current == 1, f"the mission is at item {current}, expected the take-off item before the segments")
    check(not status(flight).in_control, f"the companion is in control in the take-off item; {companion.describe()}")
    velocity = companion.trajectory(NED, velocity=(1, 0, 0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NOT_READY, "a velocity in AUTO"
    )

    # the first segment: the companion is in control with no request
    wait_until(lambda: flight.gcs.mission_current() == FIRST_SEGMENT_ITEM, 60, "the first segment item")
    started = time.monotonic()
    companion.wait_control(True, 3)
    took = time.monotonic() - started
    message = status(flight)
    check(message.segment, f"the control status gives no segment; {companion.describe()}")
    check(flight.gcs.mode() == AUTO, f"the mode is {flight.gcs.mode()} in the segment, expected AUTO")
    before = refusals_before(flight)
    check(not companion.set_mode(GUIDED), "the companion took the vehicle out of the mission of the station")
    wait_until(lambda: status(flight).rejected_count > before, 2, "the refusal of GUIDED in the control status")
    check(status(flight).last_result == ControlStatus.RESULT_DENIED, "GUIDED in the segment was not DENIED")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(1, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 0.7, 8, "the companion flies in the segment")
    check(
        status(flight).setpoint_type == ControlStatus.SETPOINT_VELOCITY,
        f"setpoint type reported as {status(flight).setpoint_type}",
    )
    stop_and_hold(flight)

    # the time limit ends the first segment, and the next item is a segment
    # again: a new start of the control, with no setpoint
    wait_until(
        lambda: flight.gcs.mission_current() == SECOND_SEGMENT_ITEM,
        SEGMENT_TIME_S + 10,
        "the second segment item after the time limit of the first",
    )
    wait_until(
        lambda: status(flight).in_control
        and status(flight).segment
        and status(flight).setpoint_type == ControlStatus.SETPOINT_NONE,
        3,
        "a new start of the control in the second segment",
    )
    response = companion.command(request.CMD_HOLD)
    check(response.accepted, f"hold in the second segment gave result {response.result}")
    check(flight.gcs.mission_current() == SECOND_SEGMENT_ITEM, "the hold changed the mission item")

    # the time limit ends the second segment: the control ends
    wait_until(
        lambda: flight.gcs.mission_current() == SEGMENT_LAND_ITEM,
        SEGMENT_TIME_S + 10,
        "the landing item after the time limit of the second segment",
    )
    companion.wait_control(False, 2, ControlStatus.REASON_SEGMENT_END)
    check(not status(flight).segment, f"the control status still gives a segment; {companion.describe()}")
    response = companion.command(request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NOT_READY,
        f"hold after the segments gave result {response.result}, expected NOT_READY",
    )
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    return f"in control {took:.2f}s after the first segment item; the end of the last segment gave SEGMENT_END"


def station_target_in_a_segment(flight):
    """Owner ruling 2026-12-25: the station sends a "go to" while the companion flies in its segment. The vehicle flies to
    the place of the station, in AUTO. The companion has no control until this segment ends: also AUTO, selected again by
    the station, does not give it back. The time limit ends the segment as before, and the next segment gives the control.

    The status has the time limit of the segment that runs."""
    companion, gcs = flight.companion, flight.gcs
    _on_the_ground(flight)
    m = mavutil.mavlink
    # 7 s to the flight, 15 s for the 15 m and 6 s of checks: less than 36 s
    long_s = 3 * SEGMENT_TIME_S
    segments = []
    for limit_s in (long_s, SEGMENT_TIME_S):
        segments += [
            (m.MAV_FRAME_GLOBAL, m.MAV_CMD_DO_GUIDED_LIMITS, limit_s, 0, 0, 0, 0, 0, 0),
            (m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, 0, 0, 0),
        ]
    _upload(flight, segments)
    _station_starts_the_mission(flight)
    wait_until(lambda: gcs.mission_current() == FIRST_SEGMENT_ITEM, 60, "the first segment item")
    started = time.monotonic()
    companion.wait_control(True, 3)
    limit_ms = status(flight).segment_limit_ms
    check(limit_ms == long_s * 1000, f"the status gives a time limit of {limit_ms} ms, expected {long_s} s")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 1, 0)))
    wait_until(lambda: gcs.local().vy > 0.7, 8, "the companion flies in the segment")
    start = gcs.local().x
    station_target_ends_control(flight, lambda: gcs.send_reposition(north_m=15))
    check(status(flight).segment, f"the control status gives no segment; {companion.describe()}")
    wait_until(lambda: gcs.local().x - start > 13, 15, "the vehicle at the place of the station")
    gcs.set_mode(AUTO)
    before = refusals_before(flight)
    stays_true(
        lambda: not status(flight).in_control and status(flight).segment and gcs.mode() == AUTO,
        3,
        "no control in this segment after AUTO of the station",
    )
    check(status(flight).rejected_count > before + 30, "the stream was not refused for 3 s")
    companion.stop_stream()

    wait_until(lambda: gcs.mission_current() == SECOND_SEGMENT_ITEM, long_s, "the second segment item")
    took = time.monotonic() - started
    check(long_s - 2 < took < long_s + 4, f"the first segment took {took:.1f}s, its limit is {long_s} s")
    companion.wait_control(True, 3)
    limit_ms = status(flight).segment_limit_ms
    check(limit_ms == SEGMENT_TIME_S * 1000, f"the second segment has a time limit of {limit_ms} ms in the status")
    companion.wait_control(False, SEGMENT_TIME_S + 10, ControlStatus.REASON_SEGMENT_END)
    check(status(flight).segment_limit_ms == 0, "the status gives a time limit after the segments")
    wait_until(lambda: not gcs.armed(), 90, "vehicle to land and disarm")
    return f"no control to the end of the first segment ({took:.0f}s), control in the second one"


def segment_is_skipped_with_the_fence_off(flight):
    """Owner ruling 2026-12-24: the fence is off, and no companion sends a heartbeat. The mission of the station has a
    segment with no time limit. The vehicle skips the segment with one text and continues with the landing: the
    mission goes to its end with no person and no companion."""
    companion = flight.companion
    _on_the_ground(flight)
    companion.heartbeat_enabled = False
    m = mavutil.mavlink
    _upload(flight, [(m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, 0, 0, 0)])
    since = time.monotonic()
    try:
        flight.gcs.fence_enable(False)
        wait_until(lambda: flight.gcs.fence_enabled() is False, 5, "fences reported as disabled")
        _station_starts_the_mission(flight)
        flight.gcs.wait_text(SKIP_TEXT, since, "no text for the skipped segment", timeout=60)
        skipped = time.monotonic()
        # item 1 is the take-off, item 2 the segment, item 3 the landing
        wait_until(lambda: flight.gcs.mission_current() == 3, 3, "the landing item after the skipped segment")
        check(not status(flight).in_control, f"the companion is in control; {companion.describe()}")
        wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
        took = time.monotonic() - skipped
        check(flight.gcs.mode() == AUTO, f"the mode is {flight.gcs.mode()} at the end of the mission, expected AUTO")
        texts = flight.gcs.count_text(SKIP_TEXT, since)
        check(texts == 1, f"the stations got the text of the skip {texts} times")
    finally:
        flight.gcs.fence_enable(True)
        companion.heartbeat_enabled = True
    return f"the vehicle was on the ground {took:.0f}s after the skipped segment"


def fence_off_in_a_segment_ends_control_until_it_is_on(flight):
    """Owner ruling 2026-12-24: the fence goes off while the companion flies in its segment. The control ends with the
    reason FENCE_OFF and one text, each velocity gets NOT_READY, and the vehicle holds in the segment. The station
    switches the fence on: the companion has control in the same segment, and it flies. The time limit ends the
    segment as before."""
    companion = flight.companion
    _on_the_ground(flight)
    m = mavutil.mavlink
    _upload(
        flight,
        [
            # 11 s to the flight, 11 s for the stop, 4 s for the refusals and 8 s of flight: less than 36 s
            (m.MAV_FRAME_GLOBAL, m.MAV_CMD_DO_GUIDED_LIMITS, 3 * SEGMENT_TIME_S, 0, 0, 0, 0, 0, 0),
            (m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, 0, 0, 0),
        ],
    )
    _station_starts_the_mission(flight)
    wait_until(lambda: flight.gcs.mission_current() == FIRST_SEGMENT_ITEM, 60, "the segment item")
    companion.wait_control(True, 3)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(1, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 0.7, 8, "the companion flies in the segment")

    since = time.monotonic()
    try:
        flight.gcs.fence_enable(False)
        companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)
        check(status(flight).segment, f"the control status gives no segment; {companion.describe()}")
        flight.gcs.wait_text(FENCE_TEXT, since, "no text for the fence in the segment")
        copter._wait_stopped(flight, timeout=8)
        before = refusals_before(flight)
        stays_true(
            lambda: flight.gcs.mode() == AUTO and flight.gcs.speed() < 1.0 and not status(flight).in_control,
            3,
            "the vehicle holds in the segment with no control of the companion",
        )
        check(status(flight).rejected_count > before + 30, "the stream was not refused for 3 s")
        check(status(flight).last_result == ControlStatus.RESULT_NOT_READY, "the stream was not refused with NOT_READY")
        check(flight.gcs.mission_current() == FIRST_SEGMENT_ITEM, "the segment ended with the fence off")
    finally:
        flight.gcs.fence_enable(True)
    companion.wait_control(True, 3)
    wait_until(lambda: flight.gcs.local().vx > 0.7, 8, "the companion flies in the segment with the fence on")
    companion.stop_stream()
    wait_until(
        lambda: flight.gcs.mission_current() == FIRST_SEGMENT_ITEM + 1,
        3 * SEGMENT_TIME_S + 10,
        "the landing item after the time limit of the segment",
    )
    companion.wait_control(False, 2, ControlStatus.REASON_SEGMENT_END)
    texts = flight.gcs.count_text(FENCE_TEXT, since)
    check(texts == 1, f"the stations got the text of the fence {texts} times")
    check(flight.gcs.count_text(SKIP_TEXT, since) == 0, "the vehicle skipped a segment that was active")
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    return "no control in the segment with the fence off; control in the same segment with the fence on"


def script_item_is_not_the_control_of_the_companion(flight):
    """Vortex F-19 (script item fault, S-116, S-122): in a NAV_SCRIPT_TIME item a Lua script flies the
    vehicle. The companion is not in control. Each setpoint, each flight command (hold, take-off, end of a
    segment) and each other command (servo, fence) gets NOT_READY. GUIDED is refused (R2). The vehicle
    stays in the item. The script ends the item before its time limit.

    The companion is not in control here, so a safety mode is refused also
    (R2): it does not end the item of the script."""
    companion = flight.companion
    request = VehicleCommand.Request
    not_ready = ControlStatus.RESULT_NOT_READY
    _on_the_ground(flight)
    m = mavutil.mavlink
    _upload(
        flight,
        [
            (
                m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                m.MAV_CMD_NAV_SCRIPT_TIME,
                0,  # command: the script does not use it
                SCRIPT_TIMEOUT_S,
                SCRIPT_HOLD_S,  # arg1: the time for which the script keeps the item
                0,
                0,
                0,
                0,
            ),
        ],
    )
    armed = _station_starts_the_mission(flight)

    flight.gcs.wait_text(SCRIPT_STARTED, armed, "the script did not start the item", timeout=60)
    started = time.monotonic()
    wait_until(lambda: flight.gcs.mission_current() == SCRIPT_ITEM, 3, "the script item as the current item")
    message = status(flight)
    check(not message.in_control, f"the companion is in control in the script item; {companion.describe()}")
    check(not message.segment, f"the script item is reported as a segment; {companion.describe()}")
    check(flight.gcs.mode() == AUTO, f"the mode is {flight.gcs.mode()} in the script item, expected AUTO")

    # the setpoints: the values are good, and the result is NOT_READY
    velocity = companion.trajectory(NED, velocity=(2, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(velocity), not_ready, "a velocity setpoint")
    here = flight.gcs.local()
    check(here is not None, "no local position from the vehicle")
    target = companion.trajectory(NED, position=(here.x + 20, here.y, here.z))
    expect_refused(flight, lambda: companion.pub_traj.publish(target), not_ready, "a position target")

    # the commands
    for command, arguments in (
        (request.CMD_HOLD, {}),
        (request.CMD_END_SEGMENT, {}),
        (request.CMD_SET_SERVO, {"param1": 9, "param2": 1500}),
        (request.CMD_FENCE_ENABLE, {"param1": 0}),
    ):
        response = companion.command(command, **arguments)
        check(
            not response.accepted and response.result == not_ready,
            f"command {command} in the script item gave accepted={response.accepted} result={response.result}",
        )
    check(not companion.takeoff(5), "the take-off service was accepted in the script item")
    result = status(flight).last_result
    check(result == not_ready, f"the last result is {result}, expected NOT_READY")
    before = refusals_before(flight)
    check(not companion.set_mode(GUIDED), "the mode service took the vehicle out of the script item")
    wait_until(lambda: status(flight).rejected_count > before, 2, "the refusal of GUIDED in the control status")
    result = status(flight).last_result
    check(result == ControlStatus.RESULT_DENIED, f"GUIDED in the script item gave the result {result}, expected DENIED")

    safety_modes_are_refused(flight, copter.SAFETY_MODES, "the mission of the station")

    # the script keeps the vehicle
    stays_true(
        lambda: flight.gcs.mode() == AUTO
        and flight.gcs.mission_current() == SCRIPT_ITEM
        and flight.gcs.speed() < 1.0,
        2,
        "the vehicle stays in the script item",
    )
    check(flight.gcs.fence_enabled() is not False, "the fence command switched the fence off in the script item")

    # the script ends the item, before its time limit
    flight.gcs.wait_text(SCRIPT_DONE, started, "the script did not end the item", timeout=SCRIPT_HOLD_S + 10)
    wait_until(lambda: flight.gcs.mission_current() == SCRIPT_LAND_ITEM, 3, "the landing item after the script item")
    took = time.monotonic() - started
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    return f"the script ended the item after {took:.1f}s; each refusal was NOT_READY, GUIDED was DENIED"


SCENARIOS = copter.SCENARIOS + [
    two_segments_one_after_the_other,
    station_target_in_a_segment,
    fence_off_in_a_segment_ends_control_until_it_is_on,
    segment_is_skipped_with_the_fence_off,
    script_item_is_not_the_control_of_the_companion,
]

setup_pilot = copter.setup_pilot

__all__ = ["PARAMS", "SCENARIOS", "SCRIPTS", "setup_pilot"]
