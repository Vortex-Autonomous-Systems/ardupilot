#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Rover scenarios for the DDS companion control interface."""

import math
import time

from harness import check, critical, stays_true, wait_until
from helpers import (
    check_arming_needs_the_cutoff,
    check_fence_refuses_a_far_target,
    check_mode_service_accepts_only,
    east,
    ensure_control,
    expect_locked_out,
    expect_refused,
    north,
    rejected,
    status,
    wait_stopped,
)

from ardupilot_msgs.msg import AttitudeSetpoint, ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

# Rover mode numbers
MANUAL, HOLD, AUTO, RTL, SMART_RTL, GUIDED = 0, 4, 10, 11, 12, 15

# RC channel used for the pilot's mode switch and its positions
MODE_CHANNEL = 8
PWM_MANUAL = 1100
PWM_HOLD = 1900

NED = TrajectorySetpoint.FRAME_LOCAL_NED
ENU = TrajectorySetpoint.FRAME_LOCAL_ENU

# RC channel of the pilot's cut-off switch
CUTOFF_CHANNEL = 10

PARAMS = {
    # Vortex F-19 (S-90): companion control needs the cut-off channel, or the vehicle does not arm
    "DDS_RC_CUT_CH": CUTOFF_CHANNEL,
    "MODE_CH": MODE_CHANNEL,
    "MODE1": MANUAL,
    "MODE6": HOLD,
    "FS_THR_ENABLE": 0,
}


def setup_pilot(flight):
    flight.pilot.set(MODE_CHANNEL, PWM_MANUAL)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)
    # throttle and steering sticks centred
    flight.pilot.set(3, 1500)
    flight.pilot.set(1, 1500)


@critical
def no_authority_is_refused(flight):
    """Before the handshake the vehicle refuses everything the companion sends."""
    companion = flight.companion
    check(status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "vehicle did not start with authority released")
    check(not companion.arm(True), "arming was accepted without authority")
    check(not companion.set_mode(GUIDED), "mode change was accepted without authority")
    velocity = companion.trajectory(NED, velocity=(1, 0, 0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NO_AUTHORITY, "trajectory setpoint"
    )
    check(not flight.gcs.armed(), "vehicle armed without authority")


@critical
def handshake_and_arm(flight):
    """Take authority, enter guided and arm, all over DDS."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    response = companion.request_authority()
    check(response.granted, f"authority was not granted, reason {response.reason}")
    check(companion.set_mode(GUIDED), "could not switch to guided")
    wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "guided mode")
    wait_until(lambda: companion.arm(True), 120, "vehicle to arm", period=2.0)
    wait_until(flight.gcs.armed, 5, "armed state on the ground station")


def _rearm_after_a_latch(flight, latches):
    """Vortex F-19 (S-81): the companion is locked out until the disarm. The station disarms the rover.
    Then the companion asks for authority and arms again."""
    companion = flight.companion
    companion.stop_stream()
    companion.heartbeat_enabled = True
    expect_locked_out(flight, latches)
    check(not companion.arm(False), "the disarm service accepted a companion that is locked out")
    if flight.gcs.mode() != HOLD:
        flight.gcs.set_mode(HOLD)
        wait_until(lambda: flight.gcs.mode() == HOLD, 5, "hold mode from the station")
    wait_stopped(flight, limit=0.3, horizontal=True, timeout=20)
    flight.gcs.arm_disarm(False)
    wait_until(lambda: not flight.gcs.armed(), 10, "the disarm from the station")
    companion.wait_latch(ControlStatus.LATCH_NONE, 3)
    ensure_control(flight, GUIDED)
    wait_until(lambda: companion.arm(True), 60, "vehicle to arm again", period=2.0)
    wait_until(flight.gcs.armed, 5, "armed state on the ground station")


def arming_needs_the_cutoff_switch(flight):
    """Vortex F-19 (S-90, S-105): with no RC cut-off channel the vehicle does not arm, by any method."""
    check_arming_needs_the_cutoff(flight, GUIDED, CUTOFF_CHANNEL, PARAMS.get("DDS_OPTIONS", 0), 120, leave_armed=True)


def velocity_setpoint_drives_east(flight):
    """A velocity to the east turns the rover east and drives it."""
    companion = flight.companion
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: east(flight) > 1.4, 25, "2 m/s east")
    check(abs(north(flight)) < 0.8, f"rover is also moving north/south at {north(flight):.2f} m/s")
    check(status(flight).setpoint_type == ControlStatus.SETPOINT_VELOCITY, "setpoint type not reported as velocity")
    return f"vn={north(flight):.2f} ve={east(flight):.2f}"


def setpoint_timeout_stops(flight):
    """When the setpoint stream stops the rover stops, and the companion keeps authority."""
    companion = flight.companion
    companion.stop_stream()
    took = companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2, ControlStatus.REASON_SETPOINT_TIMEOUT)
    stopped = wait_stopped(flight, limit=0.3, horizontal=True)
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")
    return f"hold after {took:.2f}s, stopped {stopped:.1f}s later"


def velocity_in_ros_axes_drives_north(flight):
    """A velocity along ROS y (north) drives the rover north."""
    companion = flight.companion
    companion.stream(companion.pub_traj, companion.trajectory(ENU, velocity=(0, 2, 0)))
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2, ControlStatus.REASON_SETPOINT_RESUMED)
    wait_until(lambda: north(flight) > 1.4, 25, "2 m/s north")
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    wait_stopped(flight, limit=0.3, horizontal=True)


def heading_setpoint(flight):
    """A velocity with a heading drives along that heading."""
    companion = flight.companion
    # west, in NED axes
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -1.5, 0), yaw=-math.pi / 2))
    wait_until(lambda: east(flight) < -1.0, 25, "1.5 m/s west")
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    wait_stopped(flight, limit=0.3, horizontal=True)


def turn_rate_setpoint(flight):
    """A velocity with a yaw rate drives forward while turning."""
    companion = flight.companion
    yaw = flight.gcs.yaw()
    forward = (1.5 * math.cos(yaw), 1.5 * math.sin(yaw), 0)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=forward, yaw_rate=0.4))
    time.sleep(5.0)
    turned = (flight.gcs.yaw() - yaw + math.pi) % (2 * math.pi) - math.pi
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    check(0.6 < turned < 2.8, f"turned {turned:.2f} rad in 5 s at 0.4 rad/s, expected a clockwise turn of about 2")
    wait_stopped(flight, limit=0.3, horizontal=True)
    return f"turned {math.degrees(turned):.0f} deg clockwise"


def unsupported_setpoints_are_refused(flight):
    """Setpoints a rover cannot follow are refused and reported."""
    companion = flight.companion
    denied = ControlStatus.RESULT_DENIED
    acceleration = companion.trajectory(NED, acceleration=(1, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(acceleration), denied, "acceleration setpoint")
    both = companion.trajectory(NED, position=(10, 10, 0), velocity=(1, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(both), denied, "position with velocity")
    attitude = companion.attitude(AttitudeSetpoint.FRAME_NED_FRD)
    expect_refused(flight, lambda: companion.pub_attitude.publish(attitude), denied, "attitude setpoint")
    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.result == denied, f"land on a rover gave result {response.result}")
    stays_true(lambda: (flight.gcs.ground_speed() or 0) < 0.4, 2, "rover stays stopped")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")


def position_target_is_driven_without_a_stream(flight):
    """A position target is sent once and driven to completion with no watchdog trip."""
    companion = flight.companion
    start = flight.gcs.local()
    target_north, target_east = start.x + 15, start.y + 20
    message = companion.trajectory(ENU, position=(target_east, target_north, 0))
    for _ in range(3):
        companion.pub_traj.publish(message)
        time.sleep(0.05)

    def arrived():
        local = flight.gcs.local()
        return local is not None and math.hypot(local.x - target_north, local.y - target_east) < 3.0

    took = wait_until(arrived, 90, "arrival at the position target")
    check(
        status(flight).authority == ControlStatus.AUTHORITY_ACTIVE,
        f"watchdog tripped on a position target: {companion.describe()}",
    )
    return f"arrived in {took:.1f}s"


def position_target_outside_the_fence_is_refused(flight):
    """Vortex F-19 (EC-07): a position target outside the fence of the operator is refused. Before F-19
    only Copter made this check."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    start = flight.gcs.local()
    # 3 km north: outside a circle fence of 1 km around home
    far = companion.trajectory(NED, position=(start.x + 3000, start.y, 0))
    check_fence_refuses_a_far_target(flight, lambda: companion.pub_traj.publish(far))
    stays_true(lambda: (flight.gcs.ground_speed() or 0) < 0.4, 3, "rover does not drive to the target")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")


def mode_service_accepts_only_guided(flight):
    """Vortex F-19 (S-88, EC-01): the mode service refuses each mode that is not GUIDED."""
    ensure_control(flight, GUIDED)
    return check_mode_service_accepts_only(flight, GUIDED, last_mode=16)


def pilot_mode_switch_takes_control(flight):
    """The pilot's mode switch takes the rover away from the companion at once."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: (flight.gcs.ground_speed() or 0) > 1.2, 25, "rover under companion control")

    flight.pilot.set(MODE_CHANNEL, PWM_HOLD)
    took = companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == HOLD, 3, "hold mode on the ground station")
    before = rejected(flight)
    wait_until(lambda: rejected(flight) > before + 5, 3, "setpoints to be refused after the pilot took over")
    check(not companion.set_mode(GUIDED), "companion could change mode after the pilot took over")
    companion.stop_stream()
    wait_stopped(flight, limit=0.3, horizontal=True)
    return f"authority released {took:.2f}s after the switch"


def heartbeat_loss_holds(flight):
    """Companion dies while driving the rover: it stops and waits."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    ensure_control(flight, GUIDED)
    wait_until(lambda: status(flight).heartbeat_timeout_ms == 2000, 3, "new heartbeat timeout to take effect")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: (flight.gcs.ground_speed() or 0) > 1.2, 25, "rover under companion control")

    died = time.monotonic()
    companion.stop_stream()
    companion.heartbeat_enabled = False
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 4, ControlStatus.REASON_HEARTBEAT_TIMEOUT)
    released = time.monotonic() - died
    wait_stopped(flight, limit=0.3, horizontal=True)
    stays_true(lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed(), 3, "rover waits in guided")
    # Vortex F-19 (S-81): the rover is armed, so the heartbeat loss sets the
    # latch. The disarm by the station ends it
    _rearm_after_a_latch(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    return f"released {released:.2f}s after the companion died; control again after a disarm"


def heartbeat_loss_returns_home(flight):
    """With the loss action set to RTL the rover drives home when the companion dies."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 1)
    ensure_control(flight, GUIDED)
    wait_until(lambda: status(flight).loss_action == 1, 3, "new loss action to take effect")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: (flight.gcs.ground_speed() or 0) > 1.2, 25, "rover under companion control")

    died = time.monotonic()
    companion.stop_stream()
    companion.heartbeat_enabled = False
    wait_until(lambda: flight.gcs.mode() in (RTL, SMART_RTL), 4, "return to launch")
    return f"returning {time.monotonic() - died:.2f}s after the companion died (mode {flight.gcs.mode()})"


def stop_and_disarm(flight):
    """Stop the rover by command and disarm.

    Vortex F-19 (S-81): the first part is inverted by design. Before F-19
    the companion took the rover back from the return of the loss action.
    Now it is locked out until the station disarms the rover."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    _rearm_after_a_latch(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: (flight.gcs.ground_speed() or 0) > 1.2, 25, "rover under companion control again")
    companion.stop_stream()
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")
    wait_stopped(flight, limit=0.3, horizontal=True, timeout=20)
    wait_until(lambda: companion.arm(False), 15, "rover to disarm", period=1.0)
    wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")


SCENARIOS = [
    no_authority_is_refused,
    handshake_and_arm,
    arming_needs_the_cutoff_switch,
    velocity_setpoint_drives_east,
    setpoint_timeout_stops,
    velocity_in_ros_axes_drives_north,
    heading_setpoint,
    turn_rate_setpoint,
    unsupported_setpoints_are_refused,
    position_target_is_driven_without_a_stream,
    position_target_outside_the_fence_is_refused,
    mode_service_accepts_only_guided,
    pilot_mode_switch_takes_control,
    heartbeat_loss_holds,
    heartbeat_loss_returns_home,
    stop_and_disarm,
]
