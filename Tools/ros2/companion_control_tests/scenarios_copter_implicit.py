#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight with a simple client (owner rulings S-122, S-123).

A simple client never calls the control request service. It sends only its
heartbeat and its setpoints. The station selects GUIDED and arms, and the
client flies. The two watchdogs and the priority of the pilot and the station
apply. The heartbeat watchdog is never off: a client that sends no heartbeat
is lost, also when the station writes 0 to DDS_HB_TIMEOUT in flight.

The flight keeps its name from the time of the implicit authority
(DDS_OPTIONS bit 0). The bit stays set here: it has no effect now (S-122).
A command of the client never takes the control. Only a choice of GUIDED
by the pilot or the station gives it.

The vehicle has a rangefinder for the last scenario: the fence check of a
take-off to a height above the ground (EC-02).
"""

import time

import scenarios_copter as copter
from harness import check, critical, stays_true, wait_until
from helpers import east, expect_refused, north, refusals_before, rejected, status, stop_and_hold, wait_stopped

from ardupilot_msgs.msg import ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

STABILIZE, GUIDED, LOITER, LAND = 0, 4, 5, 9

NED = TrajectorySetpoint.FRAME_LOCAL_NED

MODE_CHANNEL = 5
PWM_STABILIZE = 1800
PWM_LOITER = 1650

# RC channel of the pilot's cut-off switch
CUTOFF_CHANNEL = 10

# the default of DDS_HB_TIMEOUT (ms). It also operates while the parameter has a wrong value
HB_TIMEOUT_DEFAULT = 5000

PARAMS = {
    # bit 0 was the implicit authority. It has no effect now (S-122)
    "DDS_OPTIONS": 1,
    "DDS_HB_TIMEOUT": HB_TIMEOUT_DEFAULT,
    # Vortex F-19 (S-90): companion control needs the cut-off channel, or the vehicle does not arm
    "DDS_RC_CUT_CH": CUTOFF_CHANNEL,
    "FS_THR_ENABLE": 0,
    # a rangefinder that looks down, as the autotests have it (analog_rangefinder_parameters()). The take-off uses it
    # only in the last scenario
    "RNGFND1_TYPE": 1,
    "RNGFND1_MIN": 0,
    "RNGFND1_MAX": 40,
    "RNGFND1_SCALING": 12.12,
    "RNGFND1_PIN": 0,
    "WP_RFND_USE": 0,
}


def setup_pilot(flight):
    flight.pilot.set(MODE_CHANNEL, PWM_STABILIZE)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)


def _arm(flight, timeout):
    """The station arms in GUIDED. The client sends its heartbeat, and it is in control with no request."""
    flight.companion.heartbeat_enabled = True
    flight.gcs.arm(timeout)
    flight.companion.wait_control(True, 3)


def _client_in_control(flight):
    """The precondition of a scenario in flight. The station selects GUIDED if the client is not in control.
    ensure_control() of the helpers is not for this flight: it asks for the control."""
    flight.companion.heartbeat_enabled = True
    if status(flight).in_control and flight.gcs.mode() == GUIDED:
        return
    check(flight.gcs.armed(), "scenario expects an armed vehicle: only the station arms (S-125)")
    if flight.gcs.mode() == GUIDED:
        # a new entry into GUIDED gives the control
        flight.gcs.set_mode(LOITER)
        wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
    flight.gcs.set_mode(GUIDED)
    flight.companion.wait_control(True, 3)
    wait_until(lambda: flight.gcs.mode() == GUIDED, 3, "guided mode from the station")
    wait_stopped(flight)


def _on_the_ground(flight):
    """The precondition of a scenario on the ground. The station lands the vehicle if it flies."""
    if not flight.gcs.armed():
        return
    flight.gcs.set_mode(LAND)
    wait_until(lambda: flight.gcs.mode() == LAND, 5, "the land mode from the station")
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")


@critical
def takeoff_without_a_request(flight):
    """The station selects GUIDED and arms. The client takes off with no request."""
    companion = flight.companion
    check(not status(flight).in_control, f"the client is in control at the start; {companion.describe()}")
    # the client does not take the control with a command (bit 0 has no effect)
    velocity = companion.trajectory(NED, velocity=(1, 0, 0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NOT_READY, "a setpoint on the ground"
    )
    flight.gcs.set_mode(GUIDED)
    wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "guided mode from the station")
    _arm(flight, 120)
    check(companion.takeoff(10), f"take-off was refused; {companion.describe()}")
    wait_until(lambda: flight.gcs.local() is not None and flight.gcs.local().z < -9, 60, "take-off altitude")
    flight.pilot.set(3, 1500)
    wait_stopped(flight)


def a_wrong_time_limit_does_not_switch_the_watchdog_off(flight):
    """The station writes DDS_HB_TIMEOUT 0 in flight: the default of 5 s operates, and the control status has it. The
    client flies on with its heartbeat. With no heartbeat it is lost after 5 s, and the vehicle holds. The next
    heartbeat gives the control back.

    Inverted by design: before this rule the value 0 was a flight with no heartbeat watchdog."""
    companion = flight.companion
    # a good value that is not the default: the change to the default is visible
    flight.gcs.param_set("DDS_HB_TIMEOUT", 9000)
    wait_until(lambda: status(flight).heartbeat_timeout_ms == 9000, 3, "the time limit of 9 s")
    try:
        flight.gcs.param_set("DDS_HB_TIMEOUT", 0)
        wait_until(lambda: status(flight).heartbeat_timeout_ms == HB_TIMEOUT_DEFAULT, 3, "the default time limit")
        companion.stream(companion.pub_cmd_vel, companion.twist("map", (2, 0, 0)))
        wait_until(lambda: east(flight) > 1.5, 10, "2 m/s east from cmd_vel")
        check(abs(north(flight)) < 0.7, "vehicle is also moving north/south")
        since = time.monotonic()
        companion.heartbeat_enabled = False
        companion.wait_control(False, 7, ControlStatus.REASON_HEARTBEAT_LOST)
        lost = time.monotonic() - since
        # the heartbeat has 10 Hz, and the status comes 5 times in a second. 9 s is the value from before
        check(4.5 < lost < 6.5, f"the client was lost {lost:.2f}s after its last heartbeat, expected about 5s")
        flight.gcs.wait_text("companion lost, holding", since, "operator was not told the client was lost")
        companion.stop_stream()
        wait_stopped(flight)
        companion.heartbeat_enabled = True
        companion.wait_control(True, 2)
        # a stream, for the next scenario
        companion.stream(companion.pub_cmd_vel, companion.twist("map", (2, 0, 0)))
        wait_until(lambda: east(flight) > 1.5, 10, "2 m/s east after the heartbeat came back")
    finally:
        companion.heartbeat_enabled = True
        flight.gcs.param_set("DDS_HB_TIMEOUT", HB_TIMEOUT_DEFAULT)
    return f"lost {lost:.2f}s after the last heartbeat with DDS_HB_TIMEOUT 0"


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


def the_client_only_ends_the_update_lease_in_flight(flight):
    """Owner ruling R1: while the vehicle is armed the client writes no parameter. The one exception is the value 0
    of the update lease DDS_UPD_LOCK, which ends the lease. The vehicle refuses each other value in flight: it would
    be active after a restart in flight. A tuning parameter is refused as on the ground (owner ruling 2026-12-24)."""
    companion = flight.companion
    check(flight.gcs.armed(), "scenario expects an armed vehicle")
    for name, value in (("FS_THR_ENABLE", 1), (copter.TUNING_PARAMETER, 25), ("DDS_UPD_LOCK", 60), ("DDS_UPD_LOCK", 30000)):
        before = flight.gcs.param_get(name)
        check(before != value, f"scenario expects {name} different from {value}")
        result = companion.set_param(name, value)
        check(not result.successful, f"{name} was changed over DDS in flight")
        check("operator-only" in result.reason, f"{name} was refused for the wrong reason: {result.reason}")
        after = flight.gcs.param_get(name)
        check(after == before, f"{name} changed from {before} to {after}")
    result = companion.set_param("DDS_UPD_LOCK", 0)
    check(result.successful, f"the client could not write 0 to DDS_UPD_LOCK: {result.reason}")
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
    before = refusals_before(flight)
    check(not companion.set_mode(GUIDED), "the client took the vehicle back from the pilot")
    # a refusal comes in the next status, up to 200 ms after the answer of the service
    wait_until(lambda: rejected(flight) > before, 2, "the refusal of GUIDED in the control status")
    result = status(flight).last_result
    check(result == ControlStatus.RESULT_DENIED, f"GUIDED from the client gave the result {result}, expected DENIED")
    stays_true(lambda: flight.gcs.mode() == LOITER, 1, "vehicle stays in the pilot's mode")

    flight.gcs.set_mode(GUIDED)
    companion.wait_control(True, 3)
    check(flight.gcs.mode() == GUIDED, f"the mode is {flight.gcs.mode()} after the choice of the station")


def heartbeat_watchdog_set_by_the_operator(flight):
    """Owner ruling S-122: the heartbeat watchdog counts from the first setpoint or the last heartbeat.

    The operator sets DDS_HB_TIMEOUT 2000. The heartbeat of the client stops,
    and the station selects GUIDED later. The client sent nothing since
    the choice of GUIDED: no loss action. Then the client flies with no
    heartbeat: it is lost 2 s after its first setpoint, and the vehicle
    holds. The first
    heartbeat of the client gives the control back. When the heartbeat
    stops, the client is lost again after 2 s. A new choice of GUIDED by
    the station ends the state "companion lost"."""
    companion = flight.companion
    _client_in_control(flight)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    try:
        flight.gcs.set_mode(LOITER)
        wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
        companion.heartbeat_enabled = False
        wait_until(lambda: status(flight).heartbeat_age_ms > 2500, 5, "an old heartbeat")
        since = time.monotonic()
        flight.gcs.set_mode(GUIDED)
        companion.wait_control(True, 3)
        stays_true(lambda: status(flight).in_control, 3, "no loss action before the client sends a setpoint")
        check(not flight.gcs.saw_text("companion lost", since), "a loss action occurred with no client")
        since = time.monotonic()
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(1, 0, 0)))
        companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
        took = time.monotonic() - since
        companion.stop_stream()
        check(1.6 < took < 3.2, f"the client was lost {took:.2f}s after its first setpoint, expected about 2s")
        flight.gcs.wait_text("companion lost, holding", since, "operator was not told the client was lost")
        # the vehicle still flies 1 m/s when the text comes, and it must brake first
        wait_stopped(flight)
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
        flight.gcs.param_set("DDS_HB_TIMEOUT", HB_TIMEOUT_DEFAULT)

    # a new choice of GUIDED by the station ends the state "companion lost"
    flight.gcs.set_mode(LOITER)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
    flight.gcs.set_mode(GUIDED)
    companion.wait_control(True, 3)
    companion.heartbeat_enabled = True
    stays_true(lambda: status(flight).in_control, 7, "the client stays in control with its heartbeat")
    return f"lost {lost:.2f}s after the last heartbeat; control again with a heartbeat and with GUIDED"


def land(flight):
    """Land by command. LAND is a safety mode (R2), and the choice ends the control."""
    companion = flight.companion
    _client_in_control(flight)
    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.accepted, f"land refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == LAND, 3, "land mode")
    companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")


def a_restart_of_the_autopilot_forgets_the_target(flight):
    """The autopilot restarts while the client streams a position target. No old target acts after the restart.

    The heartbeat of the client does not stop, so the heartbeat watchdog does
    not end its control: only the mode and the arm state stop it. The target is 60 m north, and the
    vehicle flies to it (positive control). The autopilot then starts again
    on the ground, and the stream does not stop.

    1. On the ground for 5 s: the vehicle is disarmed, it is not in GUIDED,
       and each setpoint gets NOT_READY.
    2. The stream stops. The station selects GUIDED and arms, and the client
       takes off. For 10 s the vehicle stays within 2 m of its place. The
       old target would move it 10 m or more in this time.
    3. A new target moves the vehicle (positive control).

    A restart in flight is a crash of a real aircraft. This scenario proves
    only what the client can do after the restart."""
    companion = flight.companion
    altitude, distance = 10.0, 60.0

    def station_selects_guided():
        # GUIDED needs a position, and after a restart the estimator needs some time for it
        if flight.gcs.mode() != GUIDED:
            flight.gcs.set_mode(GUIDED)
        return flight.gcs.mode() == GUIDED

    def take_off():
        flight.pilot.set(3, 1000)
        wait_until(station_selects_guided, 120, "guided mode from the station", period=1.0)
        _arm(flight, 120)
        ground = flight.gcs.local().z
        check(companion.takeoff(altitude), f"take-off was refused; {companion.describe()}")
        wait_until(lambda: ground - flight.gcs.local().z > altitude - 1, 60, "take-off altitude")
        flight.pilot.set(3, 1500)
        wait_stopped(flight)
        return flight.gcs.local()

    def target(place, north_m):
        return companion.trajectory(NED, position=(place.x + north_m, place.y, place.z))

    _on_the_ground(flight)
    start = take_off()
    companion.stream(companion.pub_traj, target(start, distance))
    wait_until(lambda: flight.gcs.local().x > start.x + 5, 20, "the vehicle on its way to the target")

    took = flight.restart_autopilot()
    before = rejected(flight)
    stays_true(
        lambda: not flight.gcs.armed() and flight.gcs.mode() != GUIDED and not status(flight).in_control,
        5,
        "the vehicle is disarmed, and the client has no control after the restart",
    )
    count = rejected(flight) - before
    # 20 Hz for 5 s are 100 setpoints. The half is sufficient for the proof that the stream arrived
    check(count > 50, f"only {count} setpoints were refused after the restart: the stream did not arrive")
    result = status(flight).last_result
    check(result == ControlStatus.RESULT_NOT_READY, f"the stream gave the result {result}, expected NOT_READY")
    companion.stop_stream()

    start = take_off()
    check(status(flight).in_control, f"the client is not in control; {companion.describe()}")
    stays_true(
        lambda: abs(flight.gcs.local().x - start.x) < 2 and abs(flight.gcs.local().y - start.y) < 2,
        10,
        "the vehicle stays at its place, and no old target moves it",
    )
    for _ in range(3):
        companion.pub_traj.publish(target(start, -10))
        time.sleep(0.05)
    wait_until(lambda: flight.gcs.local().x < start.x - 8, 20, "a new target of the client moves the vehicle")
    _on_the_ground(flight)
    return f"control status {took:.1f}s after the restart, {count} old setpoints refused"


def takeoff_with_a_rangefinder_stays_below_the_ceiling(flight):
    """EC-02: the fence check of a take-off uses the real end point. With a rangefinder the height of the take-off is
    above the ground, not above home.

    The station puts home 5 m below the vehicle, and the ceiling of the fence
    is 15 m above home. A take-off to 12 m ends 17 m above home: DENIED, and
    the vehicle stays on the ground. (With the height above home the check
    gave 12 m, and the vehicle climbed through the ceiling.) A take-off to
    7 m ends 12 m above home: ACCEPTED. The vehicle climbs 7 m from the
    ground, which proves that it uses the rangefinder.

    Source: `ModeGuided::get_takeoff_target()` and
    `AC_Fence::check_destination_within_fence()`. The other causes of a
    refusal in `Mode::do_user_takeoff_U_m()` are not possible for 12 m if
    7 m is accepted. This is the last scenario: the home stays where the
    scenario puts it."""
    companion = flight.companion
    ground_above_home, ceiling, too_high, permitted = 5.0, 15.0, 12.0, 7.0
    _on_the_ground(flight)
    old = {name: flight.gcs.param_get(name) for name in ("FENCE_TYPE", "FENCE_ALT_MAX", "FENCE_ACTION", "WP_RFND_USE")}

    def above_home():
        position = flight.gcs.get("GLOBAL_POSITION_INT")
        check(position is not None, "no global position from the vehicle")
        return position.relative_alt / 1000.0

    ground = flight.gcs.local().z

    def climbed():
        return ground - flight.gcs.local().z

    try:
        flight.gcs.set_home_below(ground_above_home)
        wait_until(lambda: abs(above_home() - ground_above_home) < 0.5, 5, "home 5 m below the vehicle")
        flight.gcs.param_set("WP_RFND_USE", 1)
        # the ceiling and the circle of the flight: a ceiling alone gives the client no control
        flight.gcs.param_set("FENCE_ALT_MAX", ceiling)
        flight.gcs.param_set("FENCE_ACTION", 1)
        flight.gcs.param_set("FENCE_TYPE", 3)
        wait_until(lambda: flight.gcs.fence_enabled(), 5, "fences reported as enabled")
        flight.pilot.set(3, 1000)
        flight.gcs.set_mode(GUIDED)
        wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "guided mode from the station")
        _arm(flight, 60)
        # the arm must not move home
        check(abs(above_home() - ground_above_home) < 0.5, f"the vehicle is {above_home():.1f} m above home after the arm")

        before = refusals_before(flight)
        check(not companion.takeoff(too_high), f"a take-off to {too_high} m above the ground was accepted")
        wait_until(lambda: rejected(flight) > before, 2, "the refusal of the take-off in the control status")
        result = status(flight).last_result
        check(result == ControlStatus.RESULT_DENIED, f"the take-off gave the result {result}, expected DENIED")
        # less than DISARM_DELAY (10 s): the vehicle must still be armed for the next take-off
        stays_true(lambda: abs(climbed()) < 0.5, 3, "the vehicle stays on the ground after the refusal")
        check(flight.gcs.armed() and status(flight).in_control, f"the refusal ended the control; {companion.describe()}")

        check(companion.takeoff(permitted), f"a take-off to {permitted} m was refused; {companion.describe()}")
        wait_until(lambda: climbed() > permitted - 1, 30, f"a climb of {permitted} m from the ground")
        wait_stopped(flight)
        reached = climbed()
        check(abs(reached - permitted) < 1, f"the vehicle climbed {reached:.1f} m, expected {permitted} m")
        check(flight.gcs.mode() == GUIDED, f"the mode is {flight.gcs.mode()} below the ceiling, expected GUIDED")
        response = companion.command(VehicleCommand.Request.CMD_LAND)
        check(response.accepted, f"land refused with result {response.result}")
        wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    finally:
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    return f"12 m refused below a ceiling of 10 m above the ground; 7 m gave {reached:.1f} m"


SCENARIOS = [
    takeoff_without_a_request,
    a_wrong_time_limit_does_not_switch_the_watchdog_off,
    setpoint_watchdog_still_applies,
    a_stream_does_not_take_the_vehicle_back,
    the_client_only_ends_the_update_lease_in_flight,
    pilot_still_outranks_the_client,
    heartbeat_watchdog_set_by_the_operator,
    land,
    a_restart_of_the_autopilot_forgets_the_target,
    takeoff_with_a_rangefinder_stays_below_the_ceiling,
]
