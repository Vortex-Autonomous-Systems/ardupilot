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
from helpers import ensure_control, expect_refused, rejected, status

from ardupilot_msgs.msg import AttitudeSetpoint, ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

# Plane mode numbers
FBWA, RTL, GUIDED, QLOITER, QLAND, QRTL = 5, 11, 15, 19, 20, 21

# RC channel used for the pilot's flight mode switch and its positions
MODE_CHANNEL = 5
PWM_FBWA = 1800
PWM_QLOITER = 1650

TAKEOFF_ALT = 15.0

NED = TrajectorySetpoint.FRAME_LOCAL_NED
ENU = TrajectorySetpoint.FRAME_LOCAL_ENU

PARAMS = {
    # fly guided targets as a VTOL
    "Q_GUIDED_MODE": 1,
    "THR_FAILSAFE": 0,
}


def setup_pilot(flight):
    flight.pilot.set(MODE_CHANNEL, PWM_FBWA)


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
    return f"returning {took:.2f}s after the companion died"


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
    # the companion is not coming back: let the vehicle finish the landing
    wait_until(lambda: not flight.gcs.armed(), 150, "vehicle to land and disarm")
    return f"landing {took:.2f}s after the companion died"


SCENARIOS = [
    no_authority_is_refused,
    vtol_takeoff,
    position_target_is_flown,
    unsupported_setpoints_are_refused,
    hold_command_stops_the_transit,
    pilot_mode_switch_takes_control,
    heartbeat_loss_returns_as_vtol,
    heartbeat_loss_lands,
]
