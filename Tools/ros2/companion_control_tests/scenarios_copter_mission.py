#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""The Copter flight: the scenarios of scenarios_copter, then two missions of the station.

Vortex F-19 (contract review of 2026-12-21). The vehicle predicates of a
mission have no unit test. These scenarios prove them in SITL:

- segment fault: two NAV_GUIDED_ENABLE items one after the other are two
  segments. The authority of the first segment ends at the item change
  (PILOT_HAS_CONTROL), and the second segment needs a new request;
- script item fault: in a NAV_SCRIPT_TIME item a Lua script flies the
  vehicle. Each setpoint and each command of the companion gets NOT_READY.

The missions start on the ground: they come after the landing of the
Copter scenarios. The station uploads the mission, selects AUTO and arms
(AUTO_OPTIONS 3). The script scripts/e2e_nav_script_time.lua (SCR_ENABLE 1)
ends a NAV_SCRIPT_TIME item after the time in its first argument.

Only the flight `copter` has these scenarios. The serial, PPP and vdca
flights fly the scenarios of scenarios_copter only.
"""

import os
import time

import scenarios_copter as copter
from harness import check, stays_true, wait_until
from helpers import expect_refused, status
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
SECOND_SEGMENT_ITEM = 4
SEGMENT_LAND_ITEM = 5
SCRIPT_ITEM = 2
SCRIPT_LAND_ITEM = 3


def _on_the_ground(flight):
    """The missions start on the ground with no latch. After --only the vehicle can be in the air: the station
    lands it."""
    companion = flight.companion
    companion.stop_stream()
    companion.heartbeat_enabled = True
    if flight.gcs.armed():
        flight.gcs.set_mode(LAND)
        wait_until(lambda: flight.gcs.mode() == LAND, 5, "the land mode from the station")
        wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    companion.wait_latch(ControlStatus.LATCH_NONE, 3)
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

    def station_arms():
        if not flight.gcs.armed():
            flight.gcs.arm_disarm(True)
        return flight.gcs.armed()

    wait_until(station_arms, 120, "the arm from the station", period=2.0)
    return time.monotonic()


def _relative_alt(flight):
    position = flight.gcs.get("GLOBAL_POSITION_INT")
    return 0.0 if position is None else position.relative_alt / 1000.0


def two_segments_one_after_the_other(flight):
    """Vortex F-19 (segment fault, S-112 with S-106): the mission has two NAV_GUIDED_ENABLE items one after the
    other. Each is a segment of its own. The authority of the first segment ends at the item change with the
    reason PILOT_HAS_CONTROL, also though the next item is a segment again. A new request in the second
    segment gets a new grant with a new session number.

    The station selects AUTO again in flight, before the segments. That
    gives "pilot has control", and the mission of the station permits its
    companion segments. Each segment ends at its time limit: Copter has no
    end of a segment on request."""
    companion = flight.companion
    request = VehicleCommand.Request
    _on_the_ground(flight)
    m = mavutil.mavlink
    _upload(
        flight,
        [
            # the time limit of the two segments: the limits stay for the next segment
            (m.MAV_FRAME_GLOBAL, m.MAV_CMD_DO_GUIDED_LIMITS, SEGMENT_TIME_S, 0, 0, 0, 0, 0, 0),
            (m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, 0, 0, 0),
            (m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, 0, 0, 0),
        ],
    )
    _station_starts_the_mission(flight)

    # S-112 with S-106: AUTO from the station in flight, before the segments
    wait_until(lambda: _relative_alt(flight) > 4.0, 60, "the take-off above 4 m")
    current = flight.gcs.mission_current()
    check(current == 1, f"the mission is at item {current}, expected the take-off item before the segments")
    flight.gcs.set_mode(AUTO)
    wait_until(lambda: status(flight).pilot_has_control, 3, "pilot has control after AUTO from the station in flight")

    # the first segment: a grant for this segment only
    wait_until(lambda: flight.gcs.mission_current() == FIRST_SEGMENT_ITEM, 60, "the first segment item")
    response = companion.request_authority()
    check(response.granted, f"authority was not granted in the first segment, reason {response.reason}")
    first_session = response.session
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2)
    check(status(flight).pilot_has_control, "the grant in the segment ended the state pilot has control")
    check(flight.gcs.mode() == AUTO, f"the mode is {flight.gcs.mode()} in the segment, expected AUTO")

    # the time limit ends the first segment, and the next item is a segment
    # again. The authority of the first segment ends at the item change
    wait_until(
        lambda: flight.gcs.mission_current() == SECOND_SEGMENT_ITEM,
        SEGMENT_TIME_S + 10,
        "the second segment item after the time limit of the first",
    )
    changed = time.monotonic()
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_HAS_CONTROL)
    took = time.monotonic() - changed
    message = status(flight)
    check(message.pilot_has_control, f"the end of the first segment ended pilot has control; {companion.describe()}")
    latch = message.latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"the end of the segment set the latch {latch}")
    response = companion.command(request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NO_AUTHORITY,
        f"a command with the grant of the first segment gave result {response.result}, expected NO_AUTHORITY",
    )

    # a new request in the second segment: a new grant and a new session
    response = companion.request_authority()
    check(response.granted, f"authority was not granted in the second segment, reason {response.reason}")
    check(response.session != first_session, f"the second grant has the session {response.session} of the first")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2)
    message = status(flight)
    check(message.session == response.session, f"the status has the session {message.session}, not {response.session}")
    check(flight.gcs.mission_current() == SECOND_SEGMENT_ITEM, "the grant changed the mission item")

    # the time limit ends the second segment. Its authority ends too
    wait_until(
        lambda: flight.gcs.mission_current() == SEGMENT_LAND_ITEM,
        SEGMENT_TIME_S + 10,
        "the landing item after the time limit of the second segment",
    )
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_HAS_CONTROL)
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    wait_until(lambda: not status(flight).pilot_has_control, 3, "the end of pilot has control at the disarm")
    return f"authority ended {took:.2f}s after the item change; sessions {first_session} and {response.session}"


def script_item_is_not_the_control_of_the_companion(flight):
    """Vortex F-19 (script item fault): in a NAV_SCRIPT_TIME item a Lua script flies the vehicle. The companion
    has authority (the station selected AUTO on the ground, before the request and the arm), but each setpoint
    and each command gets NOT_READY. The vehicle stays in the item, and no latch is set. The script ends the
    item before its time limit."""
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
    flight.pilot.set(3, 1000)
    flight.gcs.set_mode(AUTO)
    wait_until(lambda: flight.gcs.mode() == AUTO, 5, "AUTO mode from the station")
    # the request after the selection on the ground: a normal grant in AUTO
    response = companion.request_authority()
    check(response.granted, f"authority was not granted in AUTO on the ground, reason {response.reason}")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2)
    armed = _station_starts_the_mission(flight)

    flight.gcs.wait_text(SCRIPT_STARTED, armed, "the script did not start the item", timeout=60)
    started = time.monotonic()
    wait_until(lambda: flight.gcs.mission_current() == SCRIPT_ITEM, 3, "the script item as the current item")
    message = status(flight)
    check(message.authority != ControlStatus.AUTHORITY_RELEASED, f"the authority ended; {companion.describe()}")
    check(flight.gcs.mode() == AUTO, f"the mode is {flight.gcs.mode()} in the script item, expected AUTO")

    # the setpoints: the values are good, and the result is NOT_READY
    velocity = companion.trajectory(NED, velocity=(2, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(velocity), not_ready, "a velocity setpoint")
    here = flight.gcs.local()
    check(here is not None, "no local position from the vehicle")
    target = companion.trajectory(NED, position=(here.x + 20, here.y, here.z))
    expect_refused(flight, lambda: companion.pub_traj.publish(target), not_ready, "a position target")

    # the commands
    for command in (request.CMD_HOLD, request.CMD_LAND, request.CMD_RTL):
        response = companion.command(command)
        check(
            not response.accepted and response.result == not_ready,
            f"command {command} in the script item gave accepted={response.accepted} result={response.result}",
        )
    check(not companion.set_mode(GUIDED), "the mode service took the vehicle out of the script item")
    check(not companion.takeoff(5), "the take-off service was accepted in the script item")
    result = status(flight).last_result
    check(result == not_ready, f"the last result is {result}, expected NOT_READY")

    # the script keeps the vehicle
    stays_true(
        lambda: flight.gcs.mode() == AUTO
        and flight.gcs.mission_current() == SCRIPT_ITEM
        and (flight.gcs.speed() or 0) < 1.0,
        2,
        "the vehicle stays in the script item",
    )
    message = status(flight)
    check(
        message.authority != ControlStatus.AUTHORITY_RELEASED,
        f"the refusals ended the authority; {companion.describe()}",
    )
    check(message.latch_reason == ControlStatus.LATCH_NONE, f"NOT_READY results set the latch {message.latch_reason}")

    # the script ends the item, before its time limit
    flight.gcs.wait_text(SCRIPT_DONE, started, "the script did not end the item", timeout=SCRIPT_HOLD_S + 10)
    wait_until(lambda: flight.gcs.mission_current() == SCRIPT_LAND_ITEM, 3, "the landing item after the script item")
    took = time.monotonic() - started
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    return f"the script ended the item after {took:.1f}s; each refusal was NOT_READY"


SCENARIOS = copter.SCENARIOS + [
    two_segments_one_after_the_other,
    script_item_is_not_the_control_of_the_companion,
]

setup_pilot = copter.setup_pilot

__all__ = ["PARAMS", "SCENARIOS", "SCRIPTS", "setup_pilot"]
