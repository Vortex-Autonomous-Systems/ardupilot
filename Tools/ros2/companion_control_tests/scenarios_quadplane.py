#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""QuadPlane (VTOL) scenarios for the DDS companion control interface.

Plane's guided mode takes position targets only, so a QuadPlane is
commanded with take-off, position targets, hold, return and land.
Velocity and attitude setpoints are refused and reported.

Vortex F-19 (owner rulings S-122 to S-129, R1, R2): the flight mode is the
authority. The station arms, and GUIDED or a companion segment of a
mission gives the control to the companion. In flight the companion
selects only a safety mode (RTL, LOITER, QLAND, QRTL, QLOITER).
"""

import math
import time

from harness import SILENT_TEXT, SKIP_TEXT, check, critical, stays_true, wait_until
from helpers import (
    check_arming_needs_the_cutoff,
    check_fast_entry_ends_the_loss,
    check_fence_off_ends_control,
    check_fence_refuses_a_far_target,
    check_loss_wait_returns,
    check_mode_block,
    check_mode_rule_in_flight,
    check_station_target_takes_control,
    companion_selects_guided_on_the_ground,
    ensure_control,
    expect_refused,
    rejected,
    relaunch,
    safety_modes_are_refused,
    station_gives_control,
    status,
)
from pymavlink import mavutil

from ardupilot_msgs.msg import AttitudeSetpoint, ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

# Plane mode numbers
FBWA, AUTO, RTL, LOITER, GUIDED, QLOITER, QLAND, QRTL = 5, 10, 11, 12, 15, 19, 20, 21
# the last mode number of Plane (AUTOLAND)
LAST_MODE = 26
# Vortex F-18, F-19 (owner ruling R2): the modes that the companion can select in flight
SAFETY_MODES = (RTL, LOITER, QLOITER, QLAND, QRTL)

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
    """A new flight (S-125): the station lands the aircraft (QLAND) if it flies, then the station arms and the
    companion takes off as a VTOL. The aircraft hovers in the wind of the simulation, so there is no wait
    for a stop."""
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


def _start_disarmed(flight):
    """A scenario before this one can fail and leave the aircraft armed. The station lands it (QLAND). On the ground
    the station disarms it by force, because the normal disarm can be the fault that the other scenario found."""
    if not flight.gcs.armed():
        return
    if _height(flight) > 2.0:
        flight.gcs.set_mode(QLAND)
        wait_until(lambda: not flight.gcs.armed(), 150, "vehicle to land and disarm before the scenario")
    else:
        flight.gcs.force_disarm()
        wait_until(lambda: not flight.gcs.armed(), 5, "the disarm by the station before the scenario")


@critical
def not_in_control_on_the_ground(flight):
    """Owner rulings S-122, S-125: on the ground and disarmed the companion is not in control. Its arm request
    is refused (DENIED): only the pilot or the station arms. The take-off and a setpoint get NOT_READY."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    check(not status(flight).in_control, f"the companion is in control on the ground; {companion.describe()}")
    before = rejected(flight)
    check(not companion.arm(True), "the companion armed the vehicle")
    wait_until(lambda: rejected(flight) > before, 2, "the refusal of the arm in the control status")
    check(status(flight).last_result == ControlStatus.RESULT_DENIED, "the arm of the companion was not DENIED")
    check(not companion.takeoff(10), "take-off was accepted on the ground with no control")
    target = companion.trajectory(NED, position=(50, 0, -20))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(target), ControlStatus.RESULT_NOT_READY, "trajectory setpoint"
    )
    check(not flight.gcs.armed(), "vehicle armed")


def arming_needs_the_cutoff_switch(flight):
    """Vortex F-19 (S-90, S-105): with no RC cut-off channel the vehicle does not arm.

    Owner ruling S-125: the station arms. The companion never arms, also
    when the vehicle is ready; it disarms on the ground."""
    check_arming_needs_the_cutoff(flight, GUIDED, CUTOFF_CHANNEL, PARAMS.get("DDS_OPTIONS", 0), 180)


@critical
def vtol_takeoff(flight):
    """The companion selects guided on the ground (R2), the station arms (S-125), and the companion takes
    off vertically.

    The take-off command comes 6 s after the arm. The motors idle on the ground in that time. The upstream
    landing detector says "flying" after 5 s, and the vehicle must still accept the take-off."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    _start_disarmed(flight)
    companion_selects_guided_on_the_ground(flight, GUIDED)
    flight.gcs.arm(180)
    companion.wait_control(True, 3)
    stays_true(lambda: flight.gcs.armed() and _height(flight) < 2.0, 6, "the aircraft waits armed on the ground")
    check(companion.takeoff(TAKEOFF_ALT), f"take-off was refused; {companion.describe()}")
    wait_until(lambda: _height(flight) > TAKEOFF_ALT - 2, 90, "take-off altitude")
    # the pilot centres the throttle stick once airborne
    flight.pilot.set(3, 1500)
    check(status(flight).in_control, f"the control ended during the take-off: {companion.describe()}")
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
    check(status(flight).in_control, f"the control ended on a position target: {companion.describe()}")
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


def mode_service_in_flight_accepts_only_safety_modes(flight):
    """Owner ruling R2: in flight the mode service refuses each mode that is not a safety mode, GUIDED and
    AUTO included. A safety mode that the operator stops with FLTMODE_GCSBLOCK is refused also."""
    ensure_control(flight, GUIDED)
    result = check_mode_rule_in_flight(flight, GUIDED, SAFETY_MODES, last_mode=LAST_MODE)
    # bit 17: QLOITER
    check_mode_block(flight, 1 << 17, QLOITER)
    return f"{result}; QLOITER refused with FLTMODE_GCSBLOCK"


def fence_off_ends_control(flight):
    """Owner ruling 2026-12-24: the station switches the fence off on the way to a position target. The control
    ends with the reason FENCE_OFF, and the vehicle stops. With the fence on the companion has control again."""
    ended, again = check_fence_off_ends_control(flight, GUIDED, distance_m=150, moving=2.0, stopped=1.0)
    return f"control ended {ended:.2f}s after the fence went off, and came back {again:.2f}s after it was on"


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
    wait_until(lambda: flight.gcs.ground_speed() > 2.0, 30, "vehicle moving toward the far target")

    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")
    wait_until(lambda: flight.gcs.ground_speed() < 1.0, 40, "vehicle to stop")
    local = flight.gcs.local()
    check(local.x - start.x < 120, "vehicle carried on to the far target after the hold command")
    check(flight.gcs.mode() == GUIDED, "mode changed")


def station_target_takes_control(flight):
    """Owner ruling 2026-12-25: a "go to" of the station ends the control of the companion, and the aircraft flies to it
    as a VTOL against a stream of position targets at 20 Hz. A choice of GUIDED by the station gives the control back.
    The "go to" of a Plane also selects GUIDED: this is one act, and it does not give the control back."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    here = flight.gcs.local()
    # 200 m east: the aircraft does not come to this target
    target = companion.trajectory(NED, position=(here.x, here.y + 200, here.z))
    # the aircraft moves in the wind: 8 m is far from the 40 m of the station
    took = check_station_target_takes_control(flight, GUIDED, SAFETY_MODES, target, 40, 8, 90)
    return f"40 m to the target of the station in {took:.1f}s"


def pilot_mode_switch_takes_control(flight):
    """The pilot's mode switch takes the vehicle away from the companion at once."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    flight.pilot.set(MODE_CHANNEL, PWM_QLOITER)
    took = companion.wait_control(False, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == QLOITER, 3, "QLOITER mode on the ground station")
    target = companion.trajectory(NED, position=(0, 0, -30))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(target), ControlStatus.RESULT_NOT_READY, "a position target"
    )
    check(not companion.set_mode(GUIDED), "companion could select GUIDED after the pilot took over")
    stays_true(lambda: flight.gcs.mode() == QLOITER, 2, "vehicle stays in the pilot's mode")
    return f"control ended {took:.2f}s after the switch"


def lost_companion_returns_after_the_wait(flight):
    """The action hold with DDS_LOSS_WAIT: a QuadPlane hovers, and then it returns as a VTOL. The station gives the
    control back."""
    took = check_loss_wait_returns(flight, GUIDED, (QRTL,))
    station_gives_control(flight, GUIDED)
    check_fast_entry_ends_the_loss(flight, QLOITER, GUIDED)
    return f"returning {took:.1f}s after the start of the wait"


def heartbeat_loss_returns_as_vtol(flight):
    """With the loss action set to RTL a QuadPlane in VTOL flight returns as a VTOL. The companion that comes
    back cannot take the aircraft from the return (R2). The station can: its choice of GUIDED gives the
    control back (S-123), in the same flight.

    Inverted by design: before S-122 the companion was locked out until the
    disarm (S-81), and the station landed the aircraft for a new take-off."""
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
    try:
        wait_until(lambda: flight.gcs.mode() in (QRTL, RTL), 4, "return to launch")
        took = time.monotonic() - died
        check(flight.gcs.mode() == QRTL, f"returned in mode {flight.gcs.mode()}, expected QRTL")
        companion.wait_control(False, 2, ControlStatus.REASON_HEARTBEAT_LOST)
        # the companion comes back. The heartbeat ends the state "companion lost", but the aircraft is in QRTL
        companion.heartbeat_enabled = True
        check(not companion.set_mode(GUIDED), "the companion took the aircraft from the return with GUIDED")
        safety_modes_are_refused(flight, SAFETY_MODES, "the loss action")
        stays_true(
            lambda: flight.gcs.mode() == QRTL and not status(flight).in_control, 2, "the loss action keeps the vehicle"
        )
    finally:
        companion.heartbeat_enabled = True
        flight.gcs.param_set("DDS_LOSS_ACT", 0)
    given = station_gives_control(flight, GUIDED)
    return f"returning {took:.2f}s after the companion died; control again {given:.2f}s after GUIDED"


def heartbeat_loss_lands(flight):
    """With the loss action set to Land a QuadPlane lands vertically when the companion dies. The companion
    that comes back cannot stop the landing with GUIDED (R2)."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 2)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    ensure_control(flight, GUIDED)
    wait_until(
        lambda: status(flight).loss_action == 2 and status(flight).heartbeat_timeout_ms == 2000,
        3,
        "new watchdog settings",
    )

    died = time.monotonic()
    companion.heartbeat_enabled = False
    try:
        wait_until(lambda: flight.gcs.mode() == QLAND, 4, "QLAND mode")
        took = time.monotonic() - died
        companion.wait_control(False, 2, ControlStatus.REASON_HEARTBEAT_LOST)
        companion.heartbeat_enabled = True
        check(not companion.set_mode(GUIDED), "the companion stopped the landing with GUIDED")
        safety_modes_are_refused(flight, SAFETY_MODES, "the loss action")
    finally:
        companion.heartbeat_enabled = True
    wait_until(lambda: not flight.gcs.armed(), 150, "vehicle to land and disarm")
    check(not status(flight).in_control, f"the companion is in control after the disarm; {companion.describe()}")
    return f"landing {took:.2f}s after the companion died"


def _mission_with_two_segments(flight, alt, time_limit_s):
    """A mission with two companion segments one after the other: 1 VTOL take-off, 2 the limits of the
    first segment, 3 the first segment, 4 the second segment (it has no limits item, so its time limit is 60 s),
    5 stay a VTOL, 6 loiter. The autotest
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
    """Vortex F-19, F-22 (S-106, S-116, S-122): CMD_END_SEGMENT ends the active companion segment of a mission.
    The mission continues with its next item, in AUTO. With no active segment the command gives NOT_READY.

    The aircraft is on the ground and disarmed at the start. The station
    uploads the mission, selects AUTO and arms: a mission is the work of
    the operator. In a segment the companion is in control with no request.
    It cannot leave the mission with GUIDED (R2).

    The mission has two segments one after the other. The second segment is
    a new start of the control. The end of the last segment ends the control
    with the reason SEGMENT_END. Then the station selects GUIDED and the
    companion is in control: the end command gives NOT_READY (no segment).
    Before S-122 each segment needed a request and a grant with its own
    session number, and GUIDED needed the handover of the station."""
    companion = flight.companion
    request = VehicleCommand.Request
    not_ready = ControlStatus.RESULT_NOT_READY
    _start_disarmed(flight)
    companion.heartbeat_enabled = True
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)

    result = flight.gcs.mission_upload(_mission_with_two_segments(flight, 20.0, 120))
    check(result == mavutil.mavlink.MAV_MISSION_ACCEPTED, f"the mission upload gave the result {result}")
    flight.pilot.set(3, 1000)
    flight.gcs.set_mode(AUTO)
    wait_until(lambda: flight.gcs.mode() == AUTO, 5, "AUTO mode from the station")
    since = time.monotonic()
    flight.gcs.arm(180)

    # the take-off item: no segment, no control
    wait_until(lambda: _height(flight) > 5.0, 90, "the take-off above 5 m")
    current = flight.gcs.mission_current()
    check(current == 1, f"the mission is at item {current}, expected the take-off item before the segment")
    response = companion.command(request.CMD_END_SEGMENT)
    check(
        not response.accepted and response.result == not_ready,
        f"end segment in the take-off item gave result {response.result}, expected NOT_READY",
    )

    # the take-off to 20 m, then the segment starts: the companion is in control
    flight.gcs.wait_text("Guided segment started (VTOL)", since, "the segment did not start", timeout=180)
    flight.pilot.set(3, 1500)
    wait_until(lambda: flight.gcs.mission_current() == SEGMENT_ITEM, 5, "the segment item as the current item")
    companion.wait_control(True, 3)
    check(status(flight).segment, f"the control status gives no segment; {companion.describe()}")
    check(flight.gcs.mode() == AUTO, f"the mode is {flight.gcs.mode()} in the segment, expected AUTO")
    # the companion does not leave the mission of the station
    check(not companion.set_mode(GUIDED), "the mode service took the aircraft out of the mission of the station")
    stays_true(
        lambda: flight.gcs.mode() == AUTO and flight.gcs.mission_current() == SEGMENT_ITEM,
        2,
        "the refusal changes no mode and no mission item",
    )

    # the end of the first segment. The next item is a segment again: a new start of the control
    ended = time.monotonic()
    response = companion.command(request.CMD_END_SEGMENT)
    check(response.accepted, f"end of the first segment gave result {response.result}")
    wait_until(lambda: flight.gcs.mission_current() == SECOND_SEGMENT_ITEM, 2, "the second segment item")
    flight.gcs.wait_text("Guided segment started (VTOL)", ended, "the second segment did not start")
    wait_until(
        lambda: status(flight).in_control
        and status(flight).segment
        and status(flight).setpoint_type == ControlStatus.SETPOINT_NONE,
        3,
        "a new start of the control in the second segment",
    )

    ended = time.monotonic()
    response = companion.command(request.CMD_END_SEGMENT)
    check(response.accepted, f"end of the second segment gave result {response.result}")
    took = wait_until(lambda: flight.gcs.mission_current() == LOITER_ITEM, 2, "the loiter item as the current item")
    flight.gcs.wait_text("Guided segment: ended by companion", ended, "the station got no text for the early end")
    check(flight.gcs.mode() == AUTO, f"the mode changed to {flight.gcs.mode()} at the end of the segment")

    # the end of the last segment ends the control
    companion.wait_control(False, 2, ControlStatus.REASON_SEGMENT_END)
    # outside a segment: NOT_READY, and the mission item does not change
    response = companion.command(request.CMD_END_SEGMENT)
    check(
        not response.accepted and response.result == not_ready,
        f"end segment outside a segment gave result {response.result}, expected NOT_READY",
    )
    stays_true(
        lambda: flight.gcs.mode() == AUTO and flight.gcs.mission_current() == LOITER_ITEM,
        3,
        "the mission stays at the loiter item in AUTO",
    )
    texts = flight.gcs.count_text("Guided segment: ended by companion", ended)
    check(texts == 1, f"the station got the text of the early end {texts} times")

    # in GUIDED, in control: NOT_READY, because no segment is active
    station_gives_control(flight, GUIDED)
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
    check(status(flight).in_control, f"the refusal ended the control; {companion.describe()}")

    response = companion.command(request.CMD_LAND)
    check(response.accepted, f"land refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == QLAND, 3, "QLAND mode")
    companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)
    wait_until(lambda: not flight.gcs.armed(), 150, "vehicle to land and disarm")
    return f"the loiter item was current {took:.2f}s after the command"


def segments_with_no_fence_always_end(flight):
    """Owner ruling 2026-12-24: a companion segment has an end when the fence is off. On a Plane each segment has a time
    limit (S-106), and this limit continues with the fence off.

    The mission has two segments, and the first one has a limit of 20 s. The fence goes off in
    the first segment, and the companion stops: the control ends, the
    aircraft hovers until the time limit, and no loss action comes
    (DDS_LOSS_ACT 1 and DDS_HB_TIMEOUT 3 s would return in that time). The
    aircraft skips the second segment at its start. The mission continues to
    its loiter item."""
    companion, gcs = flight.companion, flight.gcs
    limit_s = 20
    _start_disarmed(flight)
    companion.heartbeat_enabled = True
    old = {name: gcs.param_get(name) for name in ("DDS_LOSS_ACT", "DDS_HB_TIMEOUT", "MIS_RESTART")}
    try:
        # AUTO starts the mission at its first item, also after the mission of the scenario before
        gcs.param_set("MIS_RESTART", 1)
        gcs.param_set("DDS_LOSS_ACT", 1)
        gcs.param_set("DDS_HB_TIMEOUT", 3000)
        result = gcs.mission_upload(_mission_with_two_segments(flight, 20.0, limit_s))
        check(result == mavutil.mavlink.MAV_MISSION_ACCEPTED, f"the mission upload gave the result {result}")
        flight.pilot.set(3, 1000)
        gcs.set_mode(AUTO)
        wait_until(lambda: gcs.mode() == AUTO, 5, "AUTO mode from the station")
        since = time.monotonic()
        gcs.arm(180)
        gcs.wait_text("Guided segment started (VTOL)", since, "the segment did not start", timeout=180)
        started = time.monotonic()
        flight.pilot.set(3, 1500)
        companion.wait_control(True, 3)

        gcs.fence_enable(False)
        companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)
        check(status(flight).segment, f"the control status gives no segment; {companion.describe()}")
        companion.heartbeat_enabled = False
        gcs.wait_text("Guided segment: time limit", since, "no end of the first segment", timeout=limit_s + 5)
        held = time.monotonic() - started
        gcs.wait_text(SKIP_TEXT, since, "no text for the second segment", timeout=5)
        wait_until(lambda: gcs.mission_current() == LOITER_ITEM, 3, "the loiter item after the segments")
        check(gcs.mode() == AUTO, f"the mode is {gcs.mode()} after the segments, expected AUTO")
        # the companion that stopped gives its own warning, which is no action
        others = gcs.count_text("ExtCtrl:", since) - gcs.count_text(SILENT_TEXT, since)
        check(others == 0, "a loss action came in a segment with a time limit")
        texts = gcs.count_text(SKIP_TEXT, since)
        check(texts == 1, f"the stations got the text of the skip {texts} times")
    finally:
        companion.heartbeat_enabled = True
        gcs.fence_enable(True)
        for name, value in old.items():
            gcs.param_set(name, value)
    gcs.set_mode(QLAND)
    wait_until(lambda: not gcs.armed(), 150, "vehicle to land and disarm")
    return f"the first segment ended {held:.0f}s after its start, the second one was skipped"


SCENARIOS = [
    not_in_control_on_the_ground,
    arming_needs_the_cutoff_switch,
    vtol_takeoff,
    position_target_is_flown,
    position_target_below_the_floor_is_refused,
    position_target_outside_the_fence_is_refused,
    fence_off_ends_control,
    unsupported_setpoints_are_refused,
    mode_service_in_flight_accepts_only_safety_modes,
    hold_command_stops_the_transit,
    station_target_takes_control,
    pilot_mode_switch_takes_control,
    lost_companion_returns_after_the_wait,
    heartbeat_loss_returns_as_vtol,
    heartbeat_loss_lands,
    companion_ends_a_mission_segment,
    segments_with_no_fence_always_end,
]
