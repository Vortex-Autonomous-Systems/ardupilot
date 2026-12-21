#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""QuadPlane (VTOL) scenarios for the DDS companion control interface.

Plane's guided mode takes position targets only, so a QuadPlane is
commanded with take-off, position targets, hold, return and land.
Velocity and attitude setpoints are refused and reported.
"""

import math
import time

from harness import check, critical, stays_true, wait_until
from helpers import (
    check_arming_needs_the_cutoff,
    check_fence_refuses_a_far_target,
    check_mode_service_accepts_only,
    ensure_control,
    expect_locked_out,
    expect_refused,
    handover,
    rejected,
    relaunch,
    status,
)
from pymavlink import mavutil

from ardupilot_msgs.msg import AttitudeSetpoint, ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

# Plane mode numbers
FBWA, AUTO, RTL, GUIDED, QLOITER, QLAND, QRTL = 5, 10, 11, 15, 19, 20, 21
# the last mode number of Plane (AUTOLAND)
LAST_MODE = 26

# RC channel used for the pilot's flight mode switch and its positions
MODE_CHANNEL = 5
PWM_FBWA = 1800
PWM_QLOITER = 1650

# RC channel of the pilot's cut-off switch
CUTOFF_CHANNEL = 10

TAKEOFF_ALT = 15.0

NED = TrajectorySetpoint.FRAME_LOCAL_NED
ENU = TrajectorySetpoint.FRAME_LOCAL_ENU

PARAMS = {
    # Vortex F-19 (S-90): companion control needs the cut-off channel, or the vehicle does not arm
    "DDS_RC_CUT_CH": CUTOFF_CHANNEL,
    # fly guided targets as a VTOL
    "Q_GUIDED_MODE": 1,
    "THR_FAILSAFE": 0,
}


def setup_pilot(flight):
    flight.pilot.set(MODE_CHANNEL, PWM_FBWA)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)


def relaunch_vtol(flight, land_timeout=150):
    """Vortex F-19 (S-81): end a latch. The station lands the aircraft (QLAND), then the companion takes
    off again as a VTOL. The aircraft hovers in the wind of the simulation, so there is no wait for a stop."""
    relaunch(
        flight,
        GUIDED,
        QLAND,
        TAKEOFF_ALT,
        altitude_margin=2.0,
        arm_timeout=180,
        land_timeout=land_timeout,
        settle=False,
    )


def _height(flight):
    local = flight.gcs.local()
    return 0.0 if local is None else -local.z


@critical
def no_authority_is_refused(flight):
    """Before the handshake the vehicle refuses everything the companion sends."""
    companion = flight.companion
    check(status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "vehicle did not start with authority released")
    check(not companion.arm(True), "arming was accepted without authority")
    check(not companion.set_mode(GUIDED), "mode change was accepted without authority")
    check(not companion.takeoff(10), "take-off was accepted without authority")
    target = companion.trajectory(NED, position=(50, 0, -20))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(target), ControlStatus.RESULT_NO_AUTHORITY, "trajectory setpoint"
    )
    check(not flight.gcs.armed(), "vehicle armed without authority")


def arming_needs_the_cutoff_switch(flight):
    """Vortex F-19 (S-90, S-105): with no RC cut-off channel the vehicle does not arm, by any method."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    response = companion.request_authority()
    check(response.granted, f"authority was not granted, reason {response.reason}")
    check_arming_needs_the_cutoff(flight, GUIDED, CUTOFF_CHANNEL, PARAMS.get("DDS_OPTIONS", 0), 180)


@critical
def vtol_takeoff(flight):
    """Take authority, enter guided, arm and take off vertically, all over DDS."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    response = companion.request_authority()
    check(response.granted, f"authority was not granted, reason {response.reason}")
    check(companion.set_mode(GUIDED), "could not switch to guided")
    wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "guided mode")
    wait_until(lambda: companion.arm(True), 180, "vehicle to arm", period=2.0)
    wait_until(flight.gcs.armed, 5, "armed state on the ground station")
    check(companion.takeoff(TAKEOFF_ALT), "take-off was refused")
    wait_until(lambda: _height(flight) > TAKEOFF_ALT - 2, 90, "take-off altitude")
    # the pilot centres the throttle stick once airborne
    flight.pilot.set(3, 1500)
    check(
        status(flight).authority == ControlStatus.AUTHORITY_ACTIVE,
        f"authority changed during take-off: {companion.describe()}",
    )
    return f"reached {_height(flight):.1f} m"


def position_target_is_flown(flight):
    """A position target in ROS axes is flown to as a VTOL."""
    companion = flight.companion
    start = flight.gcs.local()
    target_north, target_east = start.x + 10, start.y + 40
    message = companion.trajectory(ENU, position=(target_east, target_north, -start.z))
    for _ in range(3):
        companion.pub_traj.publish(message)
        time.sleep(0.05)

    def arrived():
        local = flight.gcs.local()
        return local is not None and math.hypot(local.x - target_north, local.y - target_east) < 6.0

    took = wait_until(arrived, 120, "arrival at the position target")
    check(
        status(flight).authority == ControlStatus.AUTHORITY_ACTIVE,
        f"watchdog tripped on a position target: {companion.describe()}",
    )
    check(flight.gcs.mode() == GUIDED, "mode changed")
    return f"arrived in {took:.1f}s"


def position_target_below_the_floor_is_refused(flight):
    """Vortex F-19 (S-102, EC-14): a position target below the altitude floor of the companion is refused."""
    companion = flight.companion
    here = flight.gcs.local()
    check(-here.z > 8.0, f"scenario expects the vehicle above 8 m, it is at {-here.z:.1f} m")
    # 1 m below the take-off point: 3 m below the default floor (DDS_ALT_MIN 2)
    low = companion.trajectory(NED, position=(here.x, here.y, 1.0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(low), ControlStatus.RESULT_INVALID, "a target below the floor"
    )
    stays_true(lambda: _height(flight) > 8.0, 5, "vehicle keeps its height")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")


def position_target_outside_the_fence_is_refused(flight):
    """Vortex F-19 (EC-07): a position target outside the fence of the operator is refused. Before F-19
    only Copter made this check."""
    companion = flight.companion
    start = flight.gcs.local()
    # 3 km north: outside a circle fence of 1 km around home
    far = companion.trajectory(NED, position=(start.x + 3000, start.y, start.z))
    check_fence_refuses_a_far_target(flight, lambda: companion.pub_traj.publish(far))

    def near():
        local = flight.gcs.local()
        return local is not None and math.hypot(local.x - start.x, local.y - start.y) < 30

    stays_true(near, 5, "vehicle does not fly to the target")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")


def mode_service_accepts_only_guided(flight):
    """Vortex F-19 (S-88, EC-01): the mode service refuses each mode that is not GUIDED."""
    ensure_control(flight, GUIDED)
    return check_mode_service_accepts_only(flight, GUIDED, last_mode=LAST_MODE)


def unsupported_setpoints_are_refused(flight):
    """Setpoints Plane's guided mode cannot follow are refused and reported."""
    companion = flight.companion
    denied = ControlStatus.RESULT_DENIED
    velocity = companion.trajectory(NED, velocity=(3, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(velocity), denied, "velocity setpoint")
    acceleration = companion.trajectory(NED, acceleration=(1, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(acceleration), denied, "acceleration setpoint")
    attitude = companion.attitude(AttitudeSetpoint.FRAME_NED_FRD)
    expect_refused(flight, lambda: companion.pub_attitude.publish(attitude), denied, "attitude setpoint")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")


def hold_command_stops_the_transit(flight):
    """The hold command stops a move to a far position target."""
    companion = flight.companion
    start = flight.gcs.local()
    message = companion.trajectory(NED, position=(start.x + 150, start.y, start.z))
    for _ in range(3):
        companion.pub_traj.publish(message)
        time.sleep(0.05)
    wait_until(lambda: (flight.gcs.ground_speed() or 0) > 2.0, 30, "vehicle moving toward the far target")

    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")
    wait_until(lambda: (flight.gcs.ground_speed() or 99) < 1.0, 40, "vehicle to stop")
    local = flight.gcs.local()
    check(local.x - start.x < 120, "vehicle carried on to the far target after the hold command")
    check(flight.gcs.mode() == GUIDED, "mode changed")


def pilot_mode_switch_takes_control(flight):
    """The pilot's mode switch takes the vehicle away from the companion at once."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    flight.pilot.set(MODE_CHANNEL, PWM_QLOITER)
    took = companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == QLOITER, 3, "QLOITER mode on the ground station")
    target = companion.trajectory(NED, position=(0, 0, -30))
    before = rejected(flight)
    for _ in range(5):
        companion.pub_traj.publish(target)
        time.sleep(0.05)
    wait_until(lambda: rejected(flight) > before, 3, "position target to be refused after the pilot took over")
    check(not companion.set_mode(GUIDED), "companion could change mode after the pilot took over")
    stays_true(lambda: flight.gcs.mode() == QLOITER, 2, "vehicle stays in the pilot's mode")
    return f"authority released {took:.2f}s after the switch"


def heartbeat_loss_returns_as_vtol(flight):
    """With the loss action set to RTL a QuadPlane in VTOL flight returns as a VTOL."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 1)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    ensure_control(flight, GUIDED)
    wait_until(
        lambda: status(flight).loss_action == 1 and status(flight).heartbeat_timeout_ms == 2000,
        3,
        "new watchdog settings",
    )

    died = time.monotonic()
    companion.heartbeat_enabled = False
    wait_until(lambda: flight.gcs.mode() in (QRTL, RTL), 4, "return to launch")
    took = time.monotonic() - died
    check(flight.gcs.mode() == QRTL, f"returned in mode {flight.gcs.mode()}, expected QRTL")
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_HEARTBEAT_TIMEOUT)

    # Vortex F-19 (S-81): the companion comes back, and it is locked out
    # until the disarm. The station lands the aircraft
    companion.heartbeat_enabled = True
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    check(not companion.set_mode(GUIDED), "the mode service accepted a companion that is locked out")
    stays_true(lambda: flight.gcs.mode() == QRTL, 3, "the loss action keeps the vehicle")
    relaunch_vtol(flight)
    return f"returning {took:.2f}s after the companion died; control again after a disarm"


def heartbeat_loss_lands(flight):
    """With the loss action set to Land a QuadPlane lands vertically when the companion dies."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 2)
    ensure_control(flight, GUIDED)
    wait_until(lambda: status(flight).loss_action == 2, 3, "new loss action to take effect")

    died = time.monotonic()
    companion.heartbeat_enabled = False
    wait_until(lambda: flight.gcs.mode() == QLAND, 4, "QLAND mode")
    took = time.monotonic() - died
    # Vortex F-19 (S-81): the companion comes back, and it cannot stop the landing
    companion.heartbeat_enabled = True
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    wait_until(lambda: not flight.gcs.armed(), 150, "vehicle to land and disarm")
    # the disarm ends the latch
    companion.wait_latch(ControlStatus.LATCH_NONE, 3)
    return f"landing {took:.2f}s after the companion died"


def _mission_with_two_segments(flight, alt, time_limit_s):
    """A mission with two companion segments one after the other: 1 VTOL take-off, 2 the limits of the
    segments, 3 the first segment, 4 the second segment, 5 stay a VTOL, 6 loiter. The autotest
    VortexQuadPlaneNavGuided has one segment."""
    here = flight.gcs.get("GLOBAL_POSITION_INT", max_age=5)
    check(here is not None, "no position for the mission")
    m = mavutil.mavlink
    relative = m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    absolute = m.MAV_FRAME_GLOBAL
    return [
        # item 0 is the home item: the vehicle puts home there
        (absolute, m.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, here.lat, here.lon, here.alt / 1000.0),
        (relative, m.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 0, 0, here.lat, here.lon, alt),
        (absolute, m.MAV_CMD_DO_GUIDED_LIMITS, time_limit_s, 0, 0, 0, 0, 0, 0),
        (relative, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, here.lat, here.lon, alt),
        # Vortex F-19 (segment fault): the next item is a segment again
        (relative, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, here.lat, here.lon, alt),
        (absolute, m.MAV_CMD_DO_VTOL_TRANSITION, m.MAV_VTOL_STATE_MC, 0, 0, 0, 0, 0, 0),
        (relative, m.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 0, 0, here.lat, here.lon, alt),
    ]


SEGMENT_ITEM = 3
SECOND_SEGMENT_ITEM = 4
LOITER_ITEM = 6


def companion_ends_a_mission_segment(flight):
    """Vortex F-19, F-22 (S-106): CMD_END_SEGMENT ends the active companion segment of a mission. The
    mission continues with its next item, in AUTO. With no active segment the command gives NOT_READY.

    The aircraft is on the ground and disarmed at the start. The station
    uploads the mission, selects AUTO and arms: a mission is the work of
    the operator. The companion only ends its segment.

    Owner ruling S-112 with S-106: the station selects AUTO again in flight,
    before the segment. That gives "pilot has control", and the mission of
    the station permits its companion segment, and only it. The authority in
    the segment ends with the segment. Outside the segment the end command
    gives NO_AUTHORITY now (it gave NOT_READY), and the companion gets
    GUIDED only with the handover of the station.

    Vortex F-19 (segment fault): the mission has two segments one after the
    other. The end of the first segment ends its authority with the reason
    PILOT_HAS_CONTROL, also though the next item is a segment again. A new
    request in the second segment gets a new grant with a new session
    number."""
    companion = flight.companion
    request = VehicleCommand.Request
    not_ready = ControlStatus.RESULT_NOT_READY
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    companion.wait_latch(ControlStatus.LATCH_NONE, 3)

    result = flight.gcs.mission_upload(_mission_with_two_segments(flight, 20.0, 120))
    check(result == mavutil.mavlink.MAV_MISSION_ACCEPTED, f"the mission upload gave the result {result}")
    flight.pilot.set(3, 1000)
    flight.gcs.set_mode(AUTO)
    wait_until(lambda: flight.gcs.mode() == AUTO, 5, "AUTO mode from the station")
    since = time.monotonic()

    def station_arms():
        if not flight.gcs.armed():
            flight.gcs.arm_disarm(True)
        return flight.gcs.armed()

    wait_until(station_arms, 180, "the arm from the station", period=2.0)
    # S-112 with S-106: AUTO from the station in flight, before the segment
    wait_until(lambda: _height(flight) > 5.0, 90, "the take-off above 5 m")
    current = flight.gcs.mission_current()
    check(current == 1, f"the mission is at item {current}, expected the take-off item before the segment")
    flight.gcs.set_mode(AUTO)
    wait_until(lambda: status(flight).pilot_has_control, 3, "pilot has control after AUTO from the station in flight")
    # the take-off to 20 m, then the segment starts with no companion
    flight.gcs.wait_text("Guided segment started (VTOL)", since, "the segment did not start", timeout=180)
    flight.pilot.set(3, 1500)
    wait_until(lambda: flight.gcs.mission_current() == SEGMENT_ITEM, 5, "the segment item as the current item")
    check(flight.gcs.mode() == AUTO, f"the mode is {flight.gcs.mode()} in the segment, expected AUTO")

    # the command needs authority
    response = companion.command(request.CMD_END_SEGMENT)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NO_AUTHORITY,
        f"end segment with no authority gave result {response.result}",
    )
    stays_true(lambda: flight.gcs.mission_current() == SEGMENT_ITEM, 2, "the segment continues")

    # authority is given in AUTO while the segment is active (S-112 with
    # S-106: the mission of the station permits it)
    companion.heartbeat_enabled = True
    response = companion.request_authority()
    check(response.granted, f"authority was not granted in the segment, reason {response.reason}")
    check(status(flight).pilot_has_control, "the grant in the segment ended the state pilot has control")
    stays_true(
        lambda: flight.gcs.mode() == AUTO and flight.gcs.mission_current() == SEGMENT_ITEM,
        2,
        "the grant changes no mode and no mission item",
    )
    # the companion does not leave the mission of the station
    check(not companion.set_mode(GUIDED), "the mode service took the aircraft out of the mission of the station")
    first_session = response.session

    # the end of the first segment. The next item is a segment again, and
    # the authority of the first segment ends at the item change
    ended = time.monotonic()
    response = companion.command(request.CMD_END_SEGMENT)
    check(response.accepted, f"end of the first segment gave result {response.result}")
    wait_until(lambda: flight.gcs.mission_current() == SECOND_SEGMENT_ITEM, 2, "the second segment item")
    flight.gcs.wait_text("Guided segment started (VTOL)", ended, "the second segment did not start")
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_HAS_CONTROL)
    check(status(flight).pilot_has_control, "the end of the first segment ended the state pilot has control")
    response = companion.command(request.CMD_END_SEGMENT)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NO_AUTHORITY,
        f"end segment with the grant of the first segment gave result {response.result}, expected NO_AUTHORITY",
    )
    stays_true(lambda: flight.gcs.mission_current() == SECOND_SEGMENT_ITEM, 1, "the second segment continues")

    # a new request in the second segment: a new grant and a new session
    response = companion.request_authority()
    check(response.granted, f"authority was not granted in the second segment, reason {response.reason}")
    check(response.session != first_session, f"the second grant has the session {response.session} of the first")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2)
    session = status(flight).session
    check(session == response.session, f"the status has the session {session}, not {response.session}")

    ended = time.monotonic()
    response = companion.command(request.CMD_END_SEGMENT)
    check(response.accepted, f"end of the second segment gave result {response.result}")
    took = wait_until(lambda: flight.gcs.mission_current() == LOITER_ITEM, 2, "the loiter item as the current item")
    flight.gcs.wait_text("Guided segment: ended by companion", ended, "the station got no text for the early end")
    check(flight.gcs.mode() == AUTO, f"the mode changed to {flight.gcs.mode()} at the end of the segment")

    # the end of the segment ends the authority: the station has control again
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_HAS_CONTROL)
    # outside a segment: NO_AUTHORITY, and the mission item does not change
    response = companion.command(request.CMD_END_SEGMENT)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NO_AUTHORITY,
        f"end segment outside a segment gave result {response.result}, expected NO_AUTHORITY",
    )
    stays_true(
        lambda: flight.gcs.mode() == AUTO and flight.gcs.mission_current() == LOITER_ITEM,
        3,
        "the mission stays at the loiter item in AUTO",
    )
    texts = flight.gcs.count_text("Guided segment: ended by companion", ended)
    check(texts == 1, f"the station got the text of the early end {texts} times")

    # in GUIDED: NOT_READY. The companion gets GUIDED with the handover of the station (S-112)
    response = companion.request_authority()
    check(not response.granted, "authority was granted outside the segment of the mission of the station")
    handover(flight, GUIDED, response)
    wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "guided mode")
    response = companion.command(request.CMD_END_SEGMENT)
    check(
        not response.accepted and response.result == not_ready,
        f"end segment in GUIDED gave result {response.result}, expected NOT_READY",
    )
    stays_true(
        lambda: flight.gcs.mode() == GUIDED and flight.gcs.mission_current() == LOITER_ITEM,
        2,
        "the command changes no mode and no mission item",
    )
    latch = status(flight).latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"NOT_READY results set the latch {latch}")

    response = companion.command(request.CMD_LAND)
    check(response.accepted, f"land refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == QLAND, 3, "QLAND mode")
    wait_until(lambda: not flight.gcs.armed(), 150, "vehicle to land and disarm")
    return f"the loiter item was current {took:.2f}s after the command"


SCENARIOS = [
    no_authority_is_refused,
    arming_needs_the_cutoff_switch,
    vtol_takeoff,
    position_target_is_flown,
    position_target_below_the_floor_is_refused,
    position_target_outside_the_fence_is_refused,
    unsupported_setpoints_are_refused,
    mode_service_accepts_only_guided,
    hold_command_stops_the_transit,
    pilot_mode_switch_takes_control,
    heartbeat_loss_returns_as_vtol,
    heartbeat_loss_lands,
    companion_ends_a_mission_segment,
]
