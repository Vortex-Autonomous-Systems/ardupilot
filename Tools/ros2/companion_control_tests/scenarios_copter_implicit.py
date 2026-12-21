#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight with implicit authority (DDS_OPTIONS bit 0).

Older clients command the vehicle without the control authority handshake
and without a heartbeat.  With implicit authority they keep working, and
the setpoint watchdog and the pilot's priority still apply.
"""

import time

from harness import check, critical, stays_true, wait_until
from helpers import east, expect_locked_out, north, status, wait_stopped

from ardupilot_msgs.msg import ControlStatus
from ardupilot_msgs.srv import VehicleCommand

STABILIZE, GUIDED, LOITER, LAND = 0, 4, 5, 9

MODE_CHANNEL = 5
PWM_STABILIZE = 1800
PWM_LOITER = 1650

# RC channel of the pilot's cut-off switch
CUTOFF_CHANNEL = 10

PARAMS = {
    "DDS_OPTIONS": 1,
    # Vortex F-19 (S-90): companion control needs the cut-off channel, or the vehicle does not arm
    "DDS_RC_CUT_CH": CUTOFF_CHANNEL,
    "FS_THR_ENABLE": 0,
}


def setup_pilot(flight):
    flight.pilot.set(MODE_CHANNEL, PWM_STABILIZE)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)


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
    """The companion cannot change any parameter.

    Vortex F-19 (owner ruling S-89): no option enables the parameter write
    now. DDS_OPTIONS bit 1 is reserved. The reason text is thus different."""
    before = flight.gcs.param_get("GUID_TIMEOUT")
    result = flight.companion.set_param("GUID_TIMEOUT", before + 1.5)
    check(not result.successful, "a parameter was changed over DDS")
    check("protected" in result.reason, f"refused for the wrong reason: {result.reason}")
    after = flight.gcs.param_get("GUID_TIMEOUT")
    check(abs(after - before) < 1e-4, f"GUID_TIMEOUT changed from {before} to {after}")


def pilot_still_outranks_the_client(flight):
    """The pilot's mode switch still takes the vehicle.

    Vortex F-19 (owner ruling S-112): inverted by design (S-112). Before
    S-112 the next command of the client took the authority again. Now the
    implicit grant is refused while the pilot has control. The command waits
    as a request, the stations get the text, and the station selects GUIDED
    to give the vehicle back to the client (HANDOVER_GRANTED)."""
    companion = flight.companion
    flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    stays_true(lambda: flight.gcs.mode() == LOITER, 2, "vehicle stays in the pilot's mode")

    since = time.monotonic()
    check(not companion.set_mode(GUIDED), "the client took the vehicle back from the pilot")
    wait_until(lambda: status(flight).request_waiting, 2, "the command of the client as a waiting request")
    check(
        status(flight).reason == ControlStatus.REASON_PILOT_HAS_CONTROL,
        f"the control status gives the reason {status(flight).reason}, expected PILOT_HAS_CONTROL",
    )
    flight.gcs.wait_text("Companion requests control", since, "the stations got no text for the request")
    stays_true(lambda: flight.gcs.mode() == LOITER, 1, "vehicle stays in the pilot's mode")

    # the handover: the station selects GUIDED
    flight.gcs.set_mode(GUIDED)
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 3, ControlStatus.REASON_HANDOVER_GRANTED)
    check(flight.gcs.mode() == GUIDED, f"the mode is {flight.gcs.mode()} after the handover")


def heartbeat_is_enforced_once_seen(flight):
    """A client that starts sending a heartbeat is held to it.

    Vortex F-19: a heartbeat counts only with the session number of the
    grant. A client with no handshake reads the number in the control
    status. Owner ruling S-81: the heartbeat loss sets the latch, and no
    command takes the vehicle back in this flight (inverted by design)."""
    companion = flight.companion
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    wait_until(lambda: status(flight).heartbeat_timeout_ms == 2000, 3, "new heartbeat timeout")

    # a heartbeat with no session number is not a proof of life
    companion.session = 0
    companion.heartbeat_enabled = True
    stays_true(lambda: not status(flight).heartbeat_seen, 3, "a heartbeat with the session number 0 does not count")
    check(status(flight).authority != ControlStatus.AUTHORITY_RELEASED, f"authority was lost: {companion.describe()}")

    session = status(flight).session
    check(session != 0, "the control status gives no session number for the implicit grant")
    companion.session = session
    wait_until(lambda: status(flight).heartbeat_seen, 3, "heartbeat to be seen")
    companion.heartbeat_enabled = False
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 4, ControlStatus.REASON_HEARTBEAT_TIMEOUT)

    # inverted by design (S-81): the vehicle is armed, so the latch is set.
    # A command took authority again before F-19
    companion.wait_latch(ControlStatus.LATCH_HEARTBEAT_TIMEOUT, 2)
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NO_AUTHORITY,
        f"a command took the vehicle back while the latch was set: result {response.result}",
    )
    check(not companion.set_mode(GUIDED), "a mode request took the vehicle back while the latch was set")
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    stays_true(lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed(), 2, "vehicle holds in guided")


def new_flight_after_the_latch(flight):
    """Vortex F-19 (S-81): the disarm ends the latch. Then a client with no handshake flies again."""
    companion = flight.companion
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    # the station lands the vehicle: the client cannot
    flight.gcs.set_mode(LAND)
    wait_until(lambda: flight.gcs.mode() == LAND, 5, "land mode from the station")
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    companion.wait_latch(ControlStatus.LATCH_NONE, 3)

    flight.pilot.set(3, 1000)
    check(companion.set_mode(GUIDED), "could not switch to guided after the latch ended")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2, ControlStatus.REASON_GRANTED)
    wait_until(lambda: companion.arm(True), 120, "vehicle to arm", period=2.0)
    ground = flight.gcs.local()
    check(companion.takeoff(10), "take-off was refused")
    wait_until(lambda: flight.gcs.local() is not None and ground.z - flight.gcs.local().z > 9, 60, "take-off altitude")
    flight.pilot.set(3, 1500)
    wait_stopped(flight)
    # no heartbeat was sent with the new session number: none is necessary
    time.sleep(6)
    check(status(flight).authority != ControlStatus.AUTHORITY_RELEASED, f"authority was lost: {companion.describe()}")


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
    new_flight_after_the_latch,
    land,
]
