#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight with a simple client (owner rulings S-122, S-123).

A simple client never calls the control request service and sends no
heartbeat. The operator sets DDS_HB_TIMEOUT 0: the heartbeat watchdog is
off. The station selects GUIDED and arms, and the client flies. The setpoint
watchdog and the priority of the pilot and the station still apply.

The flight keeps its name from the time of the implicit authority
(DDS_OPTIONS bit 0). The bit stays set here: it has no effect now (S-122).
A command of the client never takes the control. Only a choice of GUIDED
by the pilot or the station gives it.
"""

import time

import scenarios_copter as copter
from harness import check, critical, stays_true, wait_until
from helpers import east, expect_refused, north, status, stop_and_hold, wait_stopped

from ardupilot_msgs.msg import ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

STABILIZE, GUIDED, LOITER, LAND = 0, 4, 5, 9

NED = TrajectorySetpoint.FRAME_LOCAL_NED

MODE_CHANNEL = 5
PWM_STABILIZE = 1800
PWM_LOITER = 1650

# RC channel of the pilot's cut-off switch
CUTOFF_CHANNEL = 10

PARAMS = {
    # bit 0 was the implicit authority. It has no effect now (S-122)
    "DDS_OPTIONS": 1,
    # the simple client sends no heartbeat: the operator turns the heartbeat watchdog off
    "DDS_HB_TIMEOUT": 0,
    # Vortex F-19 (S-90): companion control needs the cut-off channel, or the vehicle does not arm
    "DDS_RC_CUT_CH": CUTOFF_CHANNEL,
    "FS_THR_ENABLE": 0,
}


def setup_pilot(flight):
    flight.pilot.set(MODE_CHANNEL, PWM_STABILIZE)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)


@critical
def takeoff_without_a_request(flight):
    """The station selects GUIDED and arms. The client takes off with no request and no heartbeat."""
    companion = flight.companion
    check(not status(flight).in_control, f"the client is in control at the start; {companion.describe()}")
    # the client does not take the control with a command (bit 0 has no effect)
    velocity = companion.trajectory(NED, velocity=(1, 0, 0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NOT_READY, "a setpoint on the ground"
    )
    flight.gcs.set_mode(GUIDED)
    wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "guided mode from the station")
    flight.gcs.arm(120)
    companion.wait_control(True, 3)
    check(companion.takeoff(10), f"take-off was refused; {companion.describe()}")
    wait_until(lambda: flight.gcs.local() is not None and flight.gcs.local().z < -9, 60, "take-off altitude")
    flight.pilot.set(3, 1500)
    wait_stopped(flight)


def no_heartbeat_is_needed_with_the_watchdog_off(flight):
    """With DDS_HB_TIMEOUT 0 a client that never sends a heartbeat stays in control."""
    companion = flight.companion
    companion.stream(companion.pub_cmd_vel, companion.twist("map", (2, 0, 0)))
    wait_until(lambda: east(flight) > 1.5, 10, "2 m/s east from cmd_vel")
    check(abs(north(flight)) < 0.7, "vehicle is also moving north/south")
    # longer than the default heartbeat time limit of 5 s
    stays_true(lambda: status(flight).in_control, 7, "the client stays in control with no heartbeat")
    message = status(flight)
    check(not message.heartbeat_seen, "a heartbeat was reported although none was sent")
    check(message.heartbeat_timeout_ms == 0, f"the heartbeat timeout is {message.heartbeat_timeout_ms}, expected 0")


def setpoint_watchdog_still_applies(flight):
    """Stopping the stream still ends in a hold, and the client stays in control."""
    stop_and_hold(flight)
    wait_stopped(flight)
    check(flight.gcs.mode() == GUIDED, "mode changed")


def a_stream_does_not_take_the_vehicle_back(flight):
    """Once the station has selected a different mode, a stream that carries on is refused, and a command
    of the client does not take the vehicle back (S-122: no implicit authority). The station selects
    GUIDED again, and the client flies.

    Inverted by design: before S-122 a hold command of the client took the
    authority again."""
    companion = flight.companion
    companion.stream(companion.pub_cmd_vel, companion.twist("map", (0, 2, 0)))
    wait_until(lambda: north(flight) > 1.5, 10, "2 m/s north from cmd_vel")

    flight.gcs.set_mode(LOITER)
    companion.wait_control(False, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    wait_stopped(flight)
    before = status(flight).rejected_count
    stays_true(lambda: flight.gcs.speed() < 0.6, 3, "vehicle obeys the station, not the stream")
    check(status(flight).rejected_count > before + 30, "the stream was not refused for 3 s")
    check(status(flight).last_result == ControlStatus.RESULT_NOT_READY, "the stream was not refused with NOT_READY")
    companion.stop_stream()

    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NOT_READY,
        f"a hold command of the client gave result {response.result}, expected NOT_READY",
    )
    check(not companion.set_mode(GUIDED), "the client selected GUIDED in flight")
    stays_true(lambda: flight.gcs.mode() == LOITER, 1, "vehicle stays in the mode of the station")

    flight.gcs.set_mode(GUIDED)
    companion.wait_control(True, 2)
    companion.stream(companion.pub_cmd_vel, companion.twist("map", (0, -2, 0)))
    wait_until(lambda: north(flight) < -1.5, 10, "the client flies again after the choice of GUIDED")
    stop_and_hold(flight)
    wait_stopped(flight)


def the_client_writes_only_the_update_lease_in_flight(flight):
    """Owner ruling R1: while the vehicle is armed the client writes no parameter, also not a parameter of the
    permitted list. The one exception is the update lease DDS_UPD_LOCK, which only stops an arm."""
    companion = flight.companion
    check(flight.gcs.armed(), "scenario expects an armed vehicle")
    for name, value in (("FS_THR_ENABLE", 1), (copter.TUNING_PARAMETER, 25)):
        before = flight.gcs.param_get(name)
        check(before != value, f"scenario expects {name} different from {value}")
        result = companion.set_param(name, value)
        check(not result.successful, f"{name} was changed over DDS in flight")
        check("operator-only" in result.reason, f"{name} was refused for the wrong reason: {result.reason}")
        after = flight.gcs.param_get(name)
        check(after == before, f"{name} changed from {before} to {after}")
    try:
        result = companion.set_param("DDS_UPD_LOCK", 60)
        check(result.successful, f"the client could not write DDS_UPD_LOCK: {result.reason}")
        # the lease counts down while the station reads it
        lease = flight.gcs.param_get("DDS_UPD_LOCK")
        check(50 <= lease <= 60, f"DDS_UPD_LOCK is {lease} after a write of 60")
    finally:
        result = companion.set_param("DDS_UPD_LOCK", 0)
    check(result.successful, f"the client could not write DDS_UPD_LOCK back: {result.reason}")
    lease = flight.gcs.param_get("DDS_UPD_LOCK")
    check(lease == 0, f"DDS_UPD_LOCK is {lease} after a write of 0")
    check(flight.gcs.armed() and flight.gcs.mode() == GUIDED, "the writes changed the state of the vehicle")
    check(status(flight).in_control, f"the writes ended the control; {companion.describe()}")


def pilot_still_outranks_the_client(flight):
    """The pilot's mode switch still takes the vehicle. The client cannot select GUIDED in flight (R2).
    The station gives the vehicle back with a choice of GUIDED (S-123). The client needs no request.

    Inverted by design: before S-122 the command of the client waited as a
    request for the handover of the station (S-112)."""
    companion = flight.companion
    flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
    companion.wait_control(False, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    stays_true(lambda: flight.gcs.mode() == LOITER, 2, "vehicle stays in the pilot's mode")
    check(not companion.set_mode(GUIDED), "the client took the vehicle back from the pilot")
    check(status(flight).last_result == ControlStatus.RESULT_DENIED, "GUIDED from the client was not DENIED")
    stays_true(lambda: flight.gcs.mode() == LOITER, 1, "vehicle stays in the pilot's mode")

    flight.gcs.set_mode(GUIDED)
    companion.wait_control(True, 3)
    check(flight.gcs.mode() == GUIDED, f"the mode is {flight.gcs.mode()} after the choice of the station")


def heartbeat_watchdog_set_by_the_operator(flight):
    """Owner ruling S-122: the heartbeat watchdog counts from the first setpoint or the last heartbeat.

    The operator sets DDS_HB_TIMEOUT 2000. The client sent nothing since
    the choice of GUIDED: no loss action. Then the client flies with no
    heartbeat: it is lost 2 s after its first setpoint, and the vehicle
    holds. The first
    heartbeat of the client gives the control back. When the heartbeat
    stops, the client is lost again after 2 s. With the watchdog off again,
    a new choice of GUIDED by the station ends the state "companion lost"."""
    companion = flight.companion
    check(status(flight).in_control, f"scenario expects the client in control; {companion.describe()}")
    since = time.monotonic()
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    try:
        stays_true(lambda: status(flight).in_control, 3, "no loss action before the client sends a setpoint")
        check(not flight.gcs.saw_text("companion lost", since), "a loss action occurred with no client")
        since = time.monotonic()
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(1, 0, 0)))
        companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
        took = time.monotonic() - since
        companion.stop_stream()
        check(1.6 < took < 3.2, f"the client was lost {took:.2f}s after its first setpoint, expected about 2s")
        flight.gcs.wait_text("companion lost, holding", since, "operator was not told the client was lost")
        stays_true(
            lambda: flight.gcs.mode() == GUIDED and flight.gcs.speed() < 0.6, 2, "vehicle holds in guided"
        )
        velocity = companion.trajectory(NED, velocity=(2, 0, 0))
        expect_refused(
            flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NOT_READY, "a lost client"
        )

        # the first heartbeat gives the control back
        companion.heartbeat_enabled = True
        companion.wait_control(True, 2)
        check(status(flight).heartbeat_seen, "the heartbeat was not seen")

        # the heartbeat stops: the client is lost again after the time limit
        stopped = time.monotonic()
        companion.heartbeat_enabled = False
        companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
        lost = time.monotonic() - stopped
        check(1.6 < lost < 3.2, f"the client was lost {lost:.2f}s after its last heartbeat, expected about 2s")
    finally:
        companion.stop_stream()
        companion.heartbeat_enabled = False
        flight.gcs.param_set("DDS_HB_TIMEOUT", 0)

    # a new choice of GUIDED by the station ends the state "companion lost"
    flight.gcs.set_mode(LOITER)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
    flight.gcs.set_mode(GUIDED)
    companion.wait_control(True, 3)
    stays_true(lambda: status(flight).in_control, 3, "the client stays in control with the watchdog off")
    return f"lost {lost:.2f}s after the last heartbeat; control again with a heartbeat and with GUIDED"


def land(flight):
    """Land by command. LAND is a safety mode (R2), and the choice ends the control."""
    companion = flight.companion
    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.accepted, f"land refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == LAND, 3, "land mode")
    companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")


SCENARIOS = [
    takeoff_without_a_request,
    no_heartbeat_is_needed_with_the_watchdog_off,
    setpoint_watchdog_still_applies,
    a_stream_does_not_take_the_vehicle_back,
    the_client_writes_only_the_update_lease_in_flight,
    pilot_still_outranks_the_client,
    heartbeat_watchdog_set_by_the_operator,
    land,
]
