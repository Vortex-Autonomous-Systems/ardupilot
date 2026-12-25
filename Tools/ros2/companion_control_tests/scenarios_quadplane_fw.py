#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""QuadPlane flight with the default Q_GUIDED_MODE of 0, through forward flight.

With Q_GUIDED_MODE at 0 a guided position target is flown as a fixed wing:
the aircraft transitions to forward flight, flies to the target and circles
it.  That is how a companion takes a QuadPlane into forward flight.  The
flight checks that a hold or a lost companion never starts that transition
on an aircraft that is hovering, and that forward flight is handled all the
way to a vertical landing.

Vortex F-19 (owner rulings S-122 to S-129, R1, R2): after a loss of the companion
there is no latch. The next heartbeat ends the state "companion lost", and
a choice of GUIDED by the station gives the control back after a loss
action. Thus the flight needs no landing and no new take-off in the middle.
"""

import math
import time

import scenarios_quadplane as quadplane
from harness import check, stays_true, wait_until
from helpers import (
    check_loss_wait_returns,
    check_mode_block,
    ensure_control,
    expect_refused,
    rejected,
    safety_modes_are_refused,
    station_gives_control,
    station_target_ends_control,
    status,
)
from pymavlink import mavutil

from ardupilot_msgs.msg import ControlStatus
from ardupilot_msgs.srv import VehicleCommand

FBWA, RTL, GUIDED, QLAND = quadplane.FBWA, quadplane.RTL, quadplane.GUIDED, quadplane.QLAND
LOITER = quadplane.LOITER
NED = quadplane.NED

# speeds that tell hovering from forward flight
HOVER_SPEED = 4.0
CRUISE_SPEED = 12.0

PARAMS = {
    # Vortex F-19 (S-90): companion control needs the cut-off channel, or the vehicle does not arm
    "DDS_RC_CUT_CH": quadplane.CUTOFF_CHANNEL,
    "Q_GUIDED_MODE": 0,
    "THR_FAILSAFE": 0,
}

setup_pilot = quadplane.setup_pilot


def _height(flight):
    local = flight.gcs.local()
    return 0.0 if local is None else -local.z


def _hovering(flight):
    """True while the aircraft is flying as a multicopter."""
    if flight.gcs.ground_speed() > HOVER_SPEED:
        return False
    state = flight.gcs.get("EXTENDED_SYS_STATE")
    return state is None or state.vtol_state in (
        mavutil.mavlink.MAV_VTOL_STATE_MC,
        mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
    )


def _ensure_forward_flight(flight):
    """The companion is in control in forward flight. If a scenario before this one failed and left the aircraft in
    a hover, a far target starts the forward flight again."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    if flight.gcs.ground_speed() > 8.0:
        return
    start = flight.gcs.local()
    target = companion.trajectory(NED, position=(start.x + 500, start.y, -60.0))
    for _ in range(3):
        companion.pub_traj.publish(target)
        time.sleep(0.05)
    wait_until(lambda: flight.gcs.ground_speed() > CRUISE_SPEED, 90, "forward flight before the scenario")


def hold_keeps_a_hovering_aircraft_hovering(flight):
    """A hold must never start a transition to forward flight."""
    companion = flight.companion
    start = flight.gcs.local()
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")
    stays_true(lambda: _hovering(flight), 12, "aircraft keeps hovering after a hold", period=0.2)
    local = flight.gcs.local()
    drift = math.hypot(local.x - start.x, local.y - start.y)
    check(drift < 15, f"aircraft moved {drift:.0f} m after a hold")
    check(abs(local.z - start.z) < 5, f"aircraft changed height by {abs(local.z - start.z):.1f} m after a hold")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")
    return f"drift {drift:.1f} m in 12 s"


def lost_companion_leaves_the_aircraft_hovering(flight):
    """With the default loss action a hovering aircraft holds its hover when the companion dies. The next
    heartbeat gives the control back in GUIDED (S-122).

    Inverted by design: before S-122 the companion was locked out until the
    disarm (S-81), and the station landed the aircraft for a new take-off."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    ensure_control(flight, GUIDED)
    wait_until(
        lambda: status(flight).loss_action == 0 and status(flight).heartbeat_timeout_ms == 2000,
        3,
        "watchdog settings",
    )
    start = flight.gcs.local()
    died = time.monotonic()
    companion.heartbeat_enabled = False
    try:
        companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
        flight.gcs.wait_text("companion lost, holding", died, "operator was not told the companion was lost")
        stays_true(lambda: _hovering(flight), 12, "aircraft keeps hovering after the companion died", period=0.2)
        local = flight.gcs.local()
        drift = math.hypot(local.x - start.x, local.y - start.y)
        check(drift < 15, f"aircraft moved {drift:.0f} m after the companion died")
        check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")
    finally:
        companion.heartbeat_enabled = True
    companion.wait_control(True, 2)
    return f"drift {drift:.1f} m in 12 s; control again with the next heartbeat"


def position_target_takes_the_aircraft_into_forward_flight(flight):
    """A far position target is flown as a fixed wing."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    start = flight.gcs.local()
    target = companion.trajectory(NED, position=(start.x + 500, start.y, -60.0))
    for _ in range(3):
        companion.pub_traj.publish(target)
        time.sleep(0.05)
    took = wait_until(lambda: flight.gcs.ground_speed() > CRUISE_SPEED, 90, "forward flight")
    wait_until(lambda: _height(flight) > 45, 90, "climb toward the target height")
    check(status(flight).in_control, f"companion lost control during the transition: {companion.describe()}")
    check(flight.gcs.mode() == GUIDED, "mode changed")
    return f"forward flight {took:.1f}s after the target"


def hold_in_forward_flight_circles(flight):
    """A hold in forward flight keeps the aircraft flying, circling where it was. LOITER, which the operator stops
    with FLTMODE_GCSBLOCK, is refused in forward flight also."""
    companion = flight.companion
    here = flight.gcs.local()
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")

    def flying_nearby():
        local = flight.gcs.local()
        return (
            local is not None
            and flight.gcs.ground_speed() > 8.0
            and math.hypot(local.x - here.x, local.y - here.y) < 300
            and -local.z > 30
        )

    stays_true(flying_nearby, 30, "aircraft circles near where it was told to hold", period=0.5)
    check(flight.gcs.mode() == GUIDED, "mode changed")
    # bit 10: LOITER
    check_mode_block(flight, 1 << 10, LOITER)
    return "LOITER refused with FLTMODE_GCSBLOCK"


def _fence_returns_the_aircraft(flight):
    """A breach of the circle fence with `FENCE_ACTION` 6 (GUIDED): the aircraft flies to its return point (home).
    The mode stays GUIDED, but it belongs to the fence now (R2). The companion has no control: a hold and a
    position target are refused with NOT_READY, and the aircraft returns.

    The companion flies more than 450 m from home. The operator then makes
    the circle fence smaller, to 200 m. A hold that the vehicle accepts
    would keep the aircraft there, outside the fence. Source:
    `Plane::fence_check()` and `AP_ExternalControl::mode_permits_control()`."""
    companion = flight.companion
    radius = 200.0
    ensure_control(flight, GUIDED)

    def distance():
        local = flight.gcs.local()
        return math.hypot(local.x, local.y)

    far = companion.trajectory(NED, position=(600.0, 0.0, -60.0))
    for _ in range(3):
        companion.pub_traj.publish(far)
        time.sleep(0.05)
    wait_until(lambda: distance() > 450, 120, "the aircraft 450 m from home")
    check(flight.gcs.ground_speed() > 8.0, "aircraft is not in forward flight")
    old = {name: flight.gcs.param_get(name) for name in ("FENCE_RADIUS", "FENCE_ACTION")}
    try:
        flight.gcs.param_set("FENCE_ACTION", 6)
        since = time.monotonic()
        flight.gcs.param_set("FENCE_RADIUS", radius)
        flight.gcs.wait_text("fence breached", since, "no text for the breach", timeout=5)
        companion.wait_control(False, 3, ControlStatus.REASON_FAILSAFE)
        # a target inside the fence, away from the return point: only the control rule can refuse it
        near = companion.trajectory(NED, position=(0.0, 150.0, -60.0))
        asked = 0

        def back_inside():
            nonlocal asked
            if time.monotonic() - since > 3 * asked:
                asked += 1
                response = companion.command(VehicleCommand.Request.CMD_HOLD)
                check(
                    not response.accepted and response.result == ControlStatus.RESULT_NOT_READY,
                    f"hold in the return of the fence gave result {response.result}, expected NOT_READY",
                )
                expect_refused(
                    flight,
                    lambda: companion.pub_traj.publish(near),
                    ControlStatus.RESULT_NOT_READY,
                    "a target in the return of the fence",
                )
                check(flight.gcs.mode() == GUIDED, f"the mode is {flight.gcs.mode()} in the return of the fence")
            return distance() < radius - 50

        # 300 m or more at 15 m/s, and a turn
        took = wait_until(back_inside, 90, "the return of the aircraft into the fence")
        stays_true(lambda: not status(flight).in_control, 2, "the companion gets no control inside the fence")
        # The mode before the return was GUIDED too. With the fence off the aircraft thus stays in GUIDED at its
        # return point: the end of the fence action gives no control to the companion (R2)
        flight.gcs.fence_enable(False)
        wait_until(lambda: flight.gcs.fence_enabled() is False, 5, "fences reported as disabled")
        stays_true(
            lambda: flight.gcs.mode() == GUIDED and not status(flight).in_control,
            2,
            "GUIDED with no control of the companion after the fence action",
        )
        response = companion.command(VehicleCommand.Request.CMD_HOLD)
        check(
            not response.accepted and response.result == ControlStatus.RESULT_NOT_READY,
            f"hold after the end of the fence action gave result {response.result}, expected NOT_READY",
        )
    finally:
        for name, value in old.items():
            flight.gcs.param_set(name, value)
        flight.gcs.fence_enable(True)
    # the fence is on again, so the fence rule does not refuse the control now. This GUIDED still gives no control
    wait_until(lambda: flight.gcs.fence_enabled(), 5, "fences reported as enabled")
    stays_true(
        lambda: flight.gcs.mode() == GUIDED and not status(flight).in_control,
        2,
        "GUIDED of the fence action gives no control with the fence on",
    )
    # S-123: the station selects GUIDED while the mode is GUIDED already, and that gives the control
    station_gives_control(flight, GUIDED)
    return f"back inside the fence {took:.0f}s after the breach; {asked} holds and targets refused"


def fence_return_wins_over_the_guided_of_the_companion(flight):
    """The fence action GUIDED takes the aircraft when the companion selected GUIDED (on the ground)."""
    return _fence_returns_the_aircraft(flight)


def fence_return_wins_over_the_guided_of_the_station(flight):
    """The fence action GUIDED takes the aircraft when the station selected GUIDED in flight. The station did it in
    the scenario before (R2)."""
    return _fence_returns_the_aircraft(flight)


def a_station_heading_ends_with_the_next_target(flight):
    """The station gives a course with GUIDED_CHANGE_HEADING, and this ends the control of the companion (owner ruling
    2026-12-25). The station gives the control back. Then the next position target ends the course, from each source:

    1. a target of the companion 400 m from the aircraft, against the course:
       the aircraft goes there;
    2. the hold of the loss action (DDS_LOSS_ACT 0): the aircraft circles at
       the place of the loss.

    At 15 m/s or more an aircraft that keeps its course is 450 m away after
    30 s. The loiter circle has a radius of 80 m."""
    companion, gcs = flight.companion, flight.gcs
    gcs.param_set("DDS_LOSS_ACT", 0)
    gcs.param_set("DDS_HB_TIMEOUT", 2000)
    _ensure_forward_flight(flight)

    def distance(x, y):
        local = gcs.local()
        return math.hypot(local.x - x, local.y - y)

    def fly_a_course(heading_deg):
        """The aircraft flies the course of the station for 5 s, and the companion has the control."""
        station_target_ends_control(flight, lambda: gcs.send_change_heading(heading_deg))
        east = 1 if heading_deg == 90 else -1
        wait_until(
            lambda: east * gcs.local().vy > 10 and abs(gcs.local().vx) < 5, 60, f"the course of {heading_deg} degrees"
        )
        station_gives_control(flight, GUIDED, ask=False)
        stays_true(lambda: east * gcs.local().vy > 8, 5, "the aircraft keeps the course of the station")

    fly_a_course(90)
    here = gcs.local()
    goal = (here.x, here.y - 400)
    target = companion.trajectory(NED, position=(goal[0], goal[1], -60.0))
    for _ in range(3):
        companion.pub_traj.publish(target)
        time.sleep(0.05)
    took = wait_until(lambda: distance(*goal) < 150, 90, "the aircraft at the target of the companion")
    check(status(flight).in_control, f"the control ended on the way to the target; {companion.describe()}")

    fly_a_course(270)
    died = time.monotonic()
    companion.heartbeat_enabled = False
    try:
        companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
        gcs.wait_text("companion lost, holding", died, "operator was not told the companion was lost")
        place = gcs.local()
        stays_true(lambda: distance(place.x, place.y) < 300, 40, "the aircraft circles at the place of the loss", period=0.5)
        check(gcs.ground_speed() > 8.0 and gcs.mode() == GUIDED, "the aircraft does not circle in GUIDED")
    finally:
        companion.heartbeat_enabled = True
    companion.wait_control(True, 2)
    return f"at the target of the companion after {took:.0f}s; circled at the place of the loss"


def _companion_dies_in_forward_flight(flight):
    """The loss action RTL in forward flight. Returns the time from the last heartbeat to RTL."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 1)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    _ensure_forward_flight(flight)
    wait_until(
        lambda: status(flight).loss_action == 1 and status(flight).heartbeat_timeout_ms == 2000,
        3,
        "new watchdog settings",
    )

    died = time.monotonic()
    companion.heartbeat_enabled = False
    wait_until(lambda: flight.gcs.mode() == RTL, 4, "RTL mode")
    took = time.monotonic() - died
    companion.wait_control(False, 2, ControlStatus.REASON_HEARTBEAT_LOST)
    return took


def lost_companion_circles_and_then_returns(flight):
    """The action hold with DDS_LOSS_WAIT in forward flight: the aircraft circles, and then it returns as a fixed
    wing."""
    _ensure_forward_flight(flight)
    took = check_loss_wait_returns(flight, GUIDED, (RTL,), holds=lambda: flight.gcs.ground_speed() > 8.0)
    return f"returning {took:.1f}s after the start of the wait"


def lost_companion_in_forward_flight_returns(flight):
    """With the loss action set to RTL an aircraft in forward flight returns as a fixed wing."""
    took = _companion_dies_in_forward_flight(flight)
    stays_true(lambda: flight.gcs.ground_speed() > 8.0, 5, "aircraft keeps flying on its way home")
    return f"returning {took:.2f}s after the companion died"


def companion_stays_locked_out_in_forward_flight(flight):
    """A companion that comes back cannot take the aircraft from the return of the loss action (R2): GUIDED
    is refused, and a hold gets NOT_READY. The station can: its choice of GUIDED gives the control back
    (S-123), in forward flight.

    Inverted by design: before S-122 the companion was locked out until the
    disarm (S-81), and the station landed the aircraft."""
    companion = flight.companion
    if flight.gcs.mode() != RTL:
        # the scenario before this one failed: the loss action must run first
        _companion_dies_in_forward_flight(flight)
    companion.heartbeat_enabled = True
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    before = rejected(flight)
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NOT_READY,
        f"hold in the return gave result {response.result}, expected NOT_READY",
    )
    # The status comes each 200 ms, and a refusal does not send it before that. Wait for the refusal of the hold,
    # then for the refusal of the mode: else the status still shows the result of the hold
    wait_until(lambda: rejected(flight) > before, 2, "the refusal of the hold in the control status")
    safety_modes_are_refused(flight, (GUIDED,), "the loss action")
    stays_true(
        lambda: flight.gcs.mode() == RTL and not status(flight).in_control, 5, "the loss action keeps the aircraft"
    )
    took = station_gives_control(flight, GUIDED)
    stays_true(lambda: flight.gcs.ground_speed() > 8.0, 5, "aircraft keeps flying forward in GUIDED")
    return f"control again {took:.2f}s after the station selected GUIDED"


def companion_lands_from_forward_flight(flight):
    """The companion lands the aircraft vertically from forward flight. QLAND is a safety mode (R2): the
    choice ends the control with the reason COMPANION_MODE_CHANGE.

    Before S-122 the flight before this scenario ended with a latch, and the
    companion took off and flew forward again first."""
    companion = flight.companion
    _ensure_forward_flight(flight)
    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.accepted, f"land refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == QLAND, 3, "QLAND mode")
    companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)
    took = wait_until(lambda: not flight.gcs.armed(), 300, "aircraft to land and disarm")
    check(_height(flight) < 3, f"aircraft disarmed {_height(flight):.1f} m up")
    return f"on the ground {took:.0f}s after the land command"


SCENARIOS = [
    quadplane.not_in_control_on_the_ground,
    quadplane.vtol_takeoff,
    hold_keeps_a_hovering_aircraft_hovering,
    lost_companion_leaves_the_aircraft_hovering,
    position_target_takes_the_aircraft_into_forward_flight,
    hold_in_forward_flight_circles,
    a_station_heading_ends_with_the_next_target,
    fence_return_wins_over_the_guided_of_the_companion,
    lost_companion_circles_and_then_returns,
    lost_companion_in_forward_flight_returns,
    companion_stays_locked_out_in_forward_flight,
    fence_return_wins_over_the_guided_of_the_station,
    companion_lands_from_forward_flight,
]

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
