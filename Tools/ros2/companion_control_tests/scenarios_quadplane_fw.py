#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""QuadPlane flight with the default Q_GUIDED_MODE of 0, through forward flight.

With Q_GUIDED_MODE at 0 a guided position target is flown as a fixed wing:
the aircraft transitions to forward flight, flies to the target and circles
it.  That is how a companion takes a QuadPlane into forward flight.  The
flight checks that a hold or a lost companion never starts that transition
on an aircraft that is hovering, and that forward flight is handled all the
way to a vertical landing.
"""

import math
import time

import scenarios_quadplane as quadplane
from harness import check, stays_true, wait_until
from helpers import ensure_control, expect_locked_out, status
from pymavlink import mavutil

from ardupilot_msgs.msg import ControlStatus
from ardupilot_msgs.srv import VehicleCommand

FBWA, RTL, GUIDED, QLAND = quadplane.FBWA, quadplane.RTL, quadplane.GUIDED, quadplane.QLAND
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
    if (flight.gcs.ground_speed() or 0) > HOVER_SPEED:
        return False
    state = flight.gcs.get("EXTENDED_SYS_STATE")
    return state is None or state.vtol_state in (
        mavutil.mavlink.MAV_VTOL_STATE_MC,
        mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
    )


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
    """With the default loss action a hovering aircraft holds its hover when the companion dies."""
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
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 4, ControlStatus.REASON_HEARTBEAT_TIMEOUT)
    flight.gcs.wait_text("companion lost, holding", died, "operator was not told the companion was lost")
    stays_true(lambda: _hovering(flight), 12, "aircraft keeps hovering after the companion died", period=0.2)
    local = flight.gcs.local()
    drift = math.hypot(local.x - start.x, local.y - start.y)
    check(drift < 15, f"aircraft moved {drift:.0f} m after the companion died")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")
    # Vortex F-19 (S-81): the aircraft is armed, so the heartbeat loss sets
    # the latch. The station lands the aircraft, and the companion takes
    # off again
    companion.heartbeat_enabled = True
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    quadplane.relaunch_vtol(flight)
    return f"drift {drift:.1f} m in 12 s; control again after a disarm"


def position_target_takes_the_aircraft_into_forward_flight(flight):
    """A far position target is flown as a fixed wing."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    start = flight.gcs.local()
    target = companion.trajectory(NED, position=(start.x + 500, start.y, -60.0))
    for _ in range(3):
        companion.pub_traj.publish(target)
        time.sleep(0.05)
    took = wait_until(lambda: (flight.gcs.ground_speed() or 0) > CRUISE_SPEED, 90, "forward flight")
    wait_until(lambda: _height(flight) > 45, 90, "climb toward the target height")
    check(
        status(flight).authority == ControlStatus.AUTHORITY_ACTIVE,
        f"companion lost control during the transition: {companion.describe()}",
    )
    check(flight.gcs.mode() == GUIDED, "mode changed")
    return f"forward flight {took:.1f}s after the target"


def hold_in_forward_flight_circles(flight):
    """A hold in forward flight keeps the aircraft flying, circling where it was."""
    companion = flight.companion
    here = flight.gcs.local()
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")

    def flying_nearby():
        local = flight.gcs.local()
        return (
            local is not None
            and (flight.gcs.ground_speed() or 0) > 8.0
            and math.hypot(local.x - here.x, local.y - here.y) < 300
            and -local.z > 30
        )

    stays_true(flying_nearby, 30, "aircraft circles near where it was told to hold", period=0.5)
    check(flight.gcs.mode() == GUIDED, "mode changed")


def lost_companion_in_forward_flight_returns(flight):
    """With the loss action set to RTL an aircraft in forward flight returns as a fixed wing."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 1)
    ensure_control(flight, GUIDED)
    wait_until(lambda: status(flight).loss_action == 1, 3, "new loss action to take effect")
    check((flight.gcs.ground_speed() or 0) > 8.0, "aircraft is not in forward flight")

    died = time.monotonic()
    companion.heartbeat_enabled = False
    wait_until(lambda: flight.gcs.mode() == RTL, 4, "RTL mode")
    took = time.monotonic() - died
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_HEARTBEAT_TIMEOUT)
    stays_true(lambda: (flight.gcs.ground_speed() or 0) > 8.0, 5, "aircraft keeps flying on its way home")
    return f"returning {took:.2f}s after the companion died"


def companion_stays_locked_out_in_forward_flight(flight):
    """A companion that comes back cannot take the aircraft from the return of the loss action.

    Vortex F-19 (S-81): inverted by design. Before F-19 the companion took
    the aircraft back with a request and landed it. Now the station lands it."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NO_AUTHORITY,
        f"land from a companion that is locked out gave result {response.result}",
    )
    check(not companion.set_mode(GUIDED), "the mode service accepted a companion that is locked out")
    stays_true(lambda: flight.gcs.mode() == RTL, 5, "the loss action keeps the aircraft")

    # the station lands the aircraft. The disarm ends the latch
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.set_mode(QLAND)
    wait_until(lambda: flight.gcs.mode() == QLAND, 5, "QLAND mode from the station")
    took = wait_until(lambda: not flight.gcs.armed(), 300, "aircraft to land and disarm")
    companion.wait_latch(ControlStatus.LATCH_NONE, 3)
    return f"on the ground {took:.0f}s after the land mode of the station"


def companion_lands_from_forward_flight(flight):
    """The companion lands the aircraft vertically from forward flight.

    Vortex F-19 (S-81): the flight before this scenario ended with a latch
    and a landing by the station. This scenario thus starts on the ground:
    the companion takes off and flies forward again, then it lands."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    quadplane.relaunch_vtol(flight)
    position_target_takes_the_aircraft_into_forward_flight(flight)
    ensure_control(flight, GUIDED)
    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.accepted, f"land refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == QLAND, 3, "QLAND mode")
    took = wait_until(lambda: not flight.gcs.armed(), 300, "aircraft to land and disarm")
    check(_height(flight) < 3, f"aircraft disarmed {_height(flight):.1f} m up")
    check(
        status(flight).authority != ControlStatus.AUTHORITY_RELEASED,
        f"authority lost during the landing: {companion.describe()}",
    )
    return f"on the ground {took:.0f}s after the land command"


SCENARIOS = [
    quadplane.no_authority_is_refused,
    quadplane.vtol_takeoff,
    hold_keeps_a_hovering_aircraft_hovering,
    lost_companion_leaves_the_aircraft_hovering,
    position_target_takes_the_aircraft_into_forward_flight,
    hold_in_forward_flight_circles,
    lost_companion_in_forward_flight_returns,
    companion_stays_locked_out_in_forward_flight,
    companion_lands_from_forward_flight,
]

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
