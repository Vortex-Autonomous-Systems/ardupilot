#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight with implicit authority (DDS_OPTIONS bit 0).

Older clients command the vehicle without the control authority handshake
and without a heartbeat.  With implicit authority they keep working, and
the setpoint watchdog and the pilot's priority still apply.
"""

import time

from harness import check, critical, stays_true, wait_until
from helpers import east, north, status, wait_stopped

from ardupilot_msgs.msg import ControlStatus
from ardupilot_msgs.srv import VehicleCommand

STABILIZE, GUIDED, LOITER, LAND = 0, 4, 5, 9

MODE_CHANNEL = 5
PWM_STABILIZE = 1800
PWM_LOITER = 1650

PARAMS = {
    "DDS_OPTIONS": 1,
    "FS_THR_ENABLE": 0,
}


def setup_pilot(flight):
    flight.pilot.set(MODE_CHANNEL, PWM_STABILIZE)


@critical
def takeoff_without_a_handshake(flight):
    """Mode change, arming and take-off work with no authority request and no heartbeat."""
    companion = flight.companion
    check(status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "vehicle did not start with authority released")
    check(companion.set_mode(GUIDED), "could not switch to guided")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2, ControlStatus.REASON_GRANTED)
    wait_until(lambda: companion.arm(True), 120, "vehicle to arm", period=2.0)
    check(companion.takeoff(10), "take-off was refused")
    wait_until(lambda: flight.gcs.local() is not None and flight.gcs.local().z < -9, 60, "take-off altitude")
    flight.pilot.set(3, 1500)
    wait_stopped(flight)


def no_heartbeat_is_tolerated(flight):
    """A client that never sends a heartbeat keeps authority beyond the heartbeat timeout."""
    companion = flight.companion
    companion.stream(companion.pub_cmd_vel, companion.twist("map", (2, 0, 0)))
    wait_until(lambda: east(flight) > 1.5, 10, "2 m/s east from cmd_vel")
    check(abs(north(flight)) < 0.7, "vehicle is also moving north/south")
    time.sleep(7)
    check(status(flight).authority == ControlStatus.AUTHORITY_ACTIVE, f"authority was lost: {companion.describe()}")
    check(not status(flight).heartbeat_seen, "a heartbeat was reported although none was sent")


def setpoint_watchdog_still_applies(flight):
    """Stopping the stream still ends in a hold."""
    companion = flight.companion
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2, ControlStatus.REASON_SETPOINT_TIMEOUT)
    wait_stopped(flight)
    check(flight.gcs.mode() == GUIDED, "mode changed")


def a_stream_does_not_take_the_vehicle_back(flight):
    """Once the ground station has taken the vehicle, a stream that carries on is ignored."""
    companion = flight.companion
    companion.stream(companion.pub_cmd_vel, companion.twist("map", (0, 2, 0)))
    wait_until(lambda: north(flight) > 1.5, 10, "2 m/s north from cmd_vel")

    flight.gcs.send_guided_velocity(0, 0, 0)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_GCS_OVERRIDE)
    wait_stopped(flight)
    stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 3, "vehicle obeys the ground station, not the stream")
    check(status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "the stream took authority back")
    companion.stop_stream()

    # a deliberate request does take it back
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2)


def parameters_cannot_be_changed_unless_enabled(flight):
    """Without DDS_OPTIONS bit 1 the companion cannot change any parameter."""
    result = flight.companion.set_param("GUID_TIMEOUT", 3.0)
    check(not result.successful, "a parameter was changed although the operator has not enabled it")
    check("Not enabled" in result.reason, f"refused for the wrong reason: {result.reason}")


def pilot_still_outranks_the_client(flight):
    """The pilot's mode switch still takes the vehicle, and the next command takes authority again."""
    companion = flight.companion
    flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    stays_true(lambda: flight.gcs.mode() == LOITER, 2, "vehicle stays in the pilot's mode")

    check(companion.set_mode(GUIDED), "client could not take the vehicle back")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2, ControlStatus.REASON_GRANTED)


def heartbeat_is_enforced_once_seen(flight):
    """A client that starts sending a heartbeat is held to it."""
    companion = flight.companion
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    wait_until(lambda: status(flight).heartbeat_timeout_ms == 2000, 3, "new heartbeat timeout")
    companion.heartbeat_enabled = True
    wait_until(lambda: status(flight).heartbeat_seen, 3, "heartbeat to be seen")
    companion.heartbeat_enabled = False
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 4, ControlStatus.REASON_HEARTBEAT_TIMEOUT)


def land(flight):
    """Land by command."""
    companion = flight.companion
    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.accepted, f"land refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == LAND, 3, "land mode")
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")


SCENARIOS = [
    takeoff_without_a_handshake,
    no_heartbeat_is_tolerated,
    setpoint_watchdog_still_applies,
    a_stream_does_not_take_the_vehicle_back,
    parameters_cannot_be_changed_unless_enabled,
    pilot_still_outranks_the_client,
    heartbeat_is_enforced_once_seen,
    land,
]
