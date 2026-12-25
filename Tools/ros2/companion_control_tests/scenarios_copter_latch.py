#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""The failsafe and crash cases of the companion control, on a Copter (owner rulings S-122, S-125).

The flight keeps its name from the time of the trust latch (S-81, S-103).
There is no latch now: the flight mode is the authority. This flight
proves that:

- the companion has control only while a fence limits the distance (owner
  ruling 2026-12-24): the circle or an inclusion zone, with a fence action
  that acts. The arm, the station and the safety actions do not need it;
- a take-off of the station ends the control (owner ruling 2026-12-25);
- invalid setpoints do not end the control (there is no bad-data latch);
- a failsafe action of the vehicle (the fence action of the operator) ends
  the control with the reason FAILSAFE. The station gives the control back
  with a choice of GUIDED, in the same flight;
- an emergency stop of the station (a forced disarm in flight) ends the
  control with the reason DISARMED. The companion cannot arm: the station
  arms the next flight, and the companion takes off;
- a parachute release disarms the vehicle and ends the control. The
  companion cannot arm, and the station cannot arm before a boot.

The flight has its own parameter set, because it has a parachute. The
parachute release is the last scenario: the vehicle does not fly after it.
"""

import math
import time

import scenarios_copter as copter
from harness import FENCE_TEXT, check, stays_true, wait_until
from helpers import (
    check_fence_off_ends_control,
    companion_selects_guided_on_the_ground,
    expect_refused,
    refusals_before,
    safety_modes_are_refused,
    station_gives_control,
    station_target_ends_control,
    stop_and_hold,
)
from pymavlink import mavutil

from ardupilot_msgs.msg import ControlStatus
from ardupilot_msgs.srv import VehicleCommand

GUIDED, RTL, SMART_RTL, LAND = copter.GUIDED, copter.RTL, copter.SMART_RTL, copter.LAND
LOITER = copter.LOITER
NED = copter.NED

PARAMS = dict(copter.PARAMS)
# a parachute on output 9, as the autotest Parachute has it
PARAMS.update(
    {
        "CHUTE_ENABLED": 1,
        "CHUTE_TYPE": 10,
        "SERVO9_FUNCTION": 27,
        "SIM_PARA_ENABLE": 1,
        "SIM_PARA_PIN": 9,
    }
)

setup_pilot = copter.setup_pilot

_ensure_control = copter._ensure_control
_relaunch = copter._relaunch
_relative_alt = copter._relative_alt
_rejected = copter._rejected
_status = copter._status


def _fly_to_height(flight, height, timeout=30):
    """The companion flies to a height above the take-off point with a position target."""
    companion = flight.companion
    here = flight.gcs.local()
    check(here is not None, "no local position from the vehicle")
    target = companion.trajectory(NED, position=(here.x, here.y, -height))
    for _ in range(3):
        companion.pub_traj.publish(target)
        time.sleep(0.05)
    wait_until(lambda: abs((_relative_alt(flight) or 0) - height) < 1.0, timeout, f"a height of {height:.0f} m")
    copter._wait_stopped(flight)


def _companion_cannot_arm(flight):
    """Owner ruling S-125: the arm request of the companion is refused (DENIED), also on the ground."""
    companion = flight.companion
    before = refusals_before(flight)
    check(not companion.arm(True), "the companion armed the vehicle")
    wait_until(lambda: _rejected(flight) > before, 2, "the refusal of the arm in the control status")
    result = _status(flight).last_result
    check(result == ControlStatus.RESULT_DENIED, f"the arm of the companion gave the result {result}, expected DENIED")
    check(not companion.takeoff(5), "the take-off service was accepted on a disarmed vehicle")
    stays_true(lambda: not flight.gcs.armed(), 2, "the vehicle stays disarmed")


def no_control_on_the_ground_without_a_fence(flight):
    """Owner ruling 2026-12-24: with no fence that limits the distance the station arms the vehicle, and the
    companion has no control. The reason is FENCE_OFF, and the stations get one text for each arm. A take-off and
    a velocity get NOT_READY. No fence means: the fence is off, it has only a ceiling, FENCE_ACTION 0 only reports,
    or FENCE_AUTOENABLE 1 or 2 with FENCE_ENABLE 0 (such a fence starts after a take-off).

    With FENCE_AUTOENABLE 3 the arm starts the fence: the companion has
    control on the ground, 3 s or less after the arm (positive control). The
    station disarms the vehicle after each case: a vehicle that waits on the
    ground disarms after 10 s (DISARM_DELAY)."""
    companion, gcs = flight.companion, flight.gcs
    companion.heartbeat_enabled = True
    velocity = companion.trajectory(NED, velocity=(1, 0, 0))
    normal = {"FENCE_AUTOENABLE": 0, "FENCE_TYPE": 2, "FENCE_ACTION": 1, "FENCE_ENABLE": 1}
    cases = (
        ("the fence is off", {}, False),
        ("only a ceiling", {"FENCE_TYPE": 1}, False),
        ("a fence that only reports", {"FENCE_ACTION": 0}, False),
        ("FENCE_AUTOENABLE 1", {"FENCE_ENABLE": 0, "FENCE_AUTOENABLE": 1}, False),
        ("FENCE_AUTOENABLE 2", {"FENCE_ENABLE": 0, "FENCE_AUTOENABLE": 2}, False),
        ("FENCE_AUTOENABLE 3", {"FENCE_ENABLE": 0, "FENCE_AUTOENABLE": 3}, True),
    )

    def station_disarms():
        if gcs.armed():
            gcs.arm_disarm(False)
        return not gcs.armed()

    try:
        for what, parameters, control in cases:
            for name, value in {**normal, **parameters}.items():
                gcs.param_set(name, value)
            # the operator switches the fence of the parameters on or off: only the first case has it off
            if parameters.get("FENCE_ENABLE", 1) == 1:
                gcs.fence_enable(what != "the fence is off")
            companion_selects_guided_on_the_ground(flight, GUIDED)
            # the vehicle counts a fence as off after 0.5 s
            time.sleep(1.0)
            since = time.monotonic()
            # the arm itself needs no fence. The first arm waits for the estimator and the GPS
            gcs.arm(120, f"the arm from the station: {what}")
            if control:
                companion.wait_control(True, 3)
                check(gcs.count_text(FENCE_TEXT, since) == 0, f"{what}: the stations got the text of the fence")
            else:
                companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)
                gcs.wait_text(FENCE_TEXT, since, f"{what}: no text for the fence")
                before = refusals_before(flight)
                check(not companion.takeoff(copter.TAKEOFF_ALT), f"{what}: the take-off was accepted")
                wait_until(lambda: _rejected(flight) > before, 2, "the refusal of the take-off in the control status")
                result = _status(flight).last_result
                check(result == ControlStatus.RESULT_NOT_READY, f"{what}: the take-off gave the result {result}")
                expect_refused(
                    flight,
                    lambda: companion.pub_traj.publish(velocity),
                    ControlStatus.RESULT_NOT_READY,
                    f"{what}: a velocity setpoint",
                )
                texts = gcs.count_text(FENCE_TEXT, since)
                check(texts == 1, f"{what}: the stations got the text of the fence {texts} times")
            check(gcs.armed(), f"{what}: the vehicle disarmed")
            wait_until(station_disarms, 10, f"{what}: the disarm from the station", period=1.0)
    finally:
        for name, value in normal.items():
            gcs.param_set(name, value)
        gcs.fence_enable(True)
    wait_until(lambda: gcs.fence_enabled(), 5, "fences reported as enabled")
    wait_until(station_disarms, 10, "the vehicle disarmed for the take-off", period=1.0)
    return "5 cases with no control, 1 case with control"


def station_takeoff_takes_control(flight):
    """Owner ruling 2026-12-25: a take-off of the station is a target of the station. The companion, in control on the
    ground, loses the control with the reason OTHER_TARGET. Its velocity in the climb and its take-off are refused, and
    the vehicle goes to the height of the station. The station selects GUIDED again: the companion flies. The station
    lands the vehicle, and the disarm ends the state: the next arm gives the control."""
    companion, gcs = flight.companion, flight.gcs
    companion.heartbeat_enabled = True
    companion_selects_guided_on_the_ground(flight, GUIDED)
    flight.pilot.set(3, 1000)
    gcs.arm(120)
    companion.wait_control(True, 3)
    station_target_ends_control(flight, lambda: gcs.send_takeoff(copter.TAKEOFF_ALT))
    velocity = companion.trajectory(NED, velocity=(3, 0, 0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NOT_READY, "a velocity in the climb"
    )
    check(not companion.takeoff(copter.TAKEOFF_ALT), "the take-off of the companion was accepted")
    start = gcs.local()
    took = wait_until(lambda: _relative_alt(flight) > copter.TAKEOFF_ALT - 1, 60, "the take-off height of the station")
    flight.pilot.set(3, 1500)
    copter._wait_stopped(flight)
    here = gcs.local()
    # with the velocity of the companion the vehicle goes 3 m in each second
    check(math.hypot(here.x - start.x, here.y - start.y) < 2, "the vehicle did not climb at its place")
    companion.wait_control(False, 1, ControlStatus.REASON_OTHER_TARGET)

    station_gives_control(flight, GUIDED, ask=False)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: gcs.local().vx > 1.5, 10, "vehicle under companion control")
    station_target_ends_control(flight, lambda: gcs.send_guided_velocity(0, 0, 0))
    companion.stop_stream()
    gcs.set_mode(LAND)
    wait_until(lambda: not gcs.armed(), 90, "vehicle to land and disarm")
    flight.pilot.set(3, 1000)

    companion_selects_guided_on_the_ground(flight, GUIDED)
    gcs.arm(30, "the next arm of the station")
    companion.wait_control(True, 3)
    check(companion.arm(False), "the companion could not disarm on the ground")
    wait_until(lambda: not gcs.armed(), 5, "disarmed state on the ground station")
    return f"{copter.TAKEOFF_ALT:.0f} m in {took:.1f}s with no control of the companion"


def fence_off_in_flight_ends_control(flight):
    """Owner ruling 2026-12-24: the station switches the fence off in flight. A position target of the companion
    ends, the vehicle holds, and the old target does not start again with the fence on.

    Then, with the fence off: the station flies the vehicle in GUIDED, and
    the companion selects no mode in this time. The station selects GUIDED
    again, and the companion selects LOITER and lands (its safety actions
    need no fence)."""
    companion, gcs = flight.companion, flight.gcs
    ended, again = check_fence_off_ends_control(flight, GUIDED, distance_m=150, moving=2.0, stopped=0.6)
    try:
        gcs.fence_enable(False)
        companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)

        def station_flies():
            gcs.send_guided_velocity(-2, 0, 0)
            return gcs.local().vx < -1.5

        wait_until(station_flies, 15, "the station flies the vehicle in GUIDED with the fence off", period=0.3)
        for _ in range(10):
            check(station_flies(), "the vehicle does not follow the station with the fence off")
            time.sleep(0.3)
        gcs.send_guided_velocity(0, 0, 0)
        copter._wait_stopped(flight)
        # owner ruling 2026-12-25: a person flies, so the companion selects no mode. With the choice of GUIDED only the
        # fence refuses the control
        companion.wait_control(False, 1, ControlStatus.REASON_OTHER_TARGET)
        safety_modes_are_refused(flight, (LOITER,), "the station")
        gcs.set_mode(GUIDED)
        companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)

        check(companion.set_mode(LOITER), "LOITER of the companion was refused with the fence off")
        wait_until(lambda: gcs.mode() == LOITER, 3, "the LOITER of the companion")
        response = companion.command(VehicleCommand.Request.CMD_LAND)
        check(response.accepted, f"land with the fence off gave the result {response.result}")
        wait_until(lambda: gcs.mode() == LAND, 3, "the LAND of the companion")
    finally:
        gcs.fence_enable(True)
    station_gives_control(flight, GUIDED)
    _fly_to_height(flight, copter.TAKEOFF_ALT)
    return f"control ended {ended:.2f}s after the fence went off, and came back {again:.2f}s after it was on"


def _zone(flight, half_side_deg, command, north_deg=0.0):
    """The items of a square polygon zone, or of a circle zone with a radius of 20 m, for an upload by the station."""
    m = mavutil.mavlink
    here = flight.gcs.get("GLOBAL_POSITION_INT", max_age=5)
    check(here is not None, "no position for the zone")
    lat, lon = here.lat + int(north_deg * 1e7), here.lon
    if command == m.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION:
        return [(m.MAV_FRAME_GLOBAL_INT, command, 20, 0, 0, 0, lat, lon, 0)]
    side = int(half_side_deg * 1e7)
    corners = ((-1, -1), (-1, 1), (1, 1), (1, -1))
    return [
        (m.MAV_FRAME_GLOBAL_INT, command, len(corners), 0, 0, 0, lat + dy * side, lon + dx * side, 0)
        for dy, dx in corners
    ]


def an_inclusion_zone_gives_control(flight):
    """Owner ruling 2026-12-24: an inclusion polygon is a limit of the distance. An exclusion zone alone is not.

    The station uploads an inclusion polygon three times in flight: with the
    circle also on (FENCE_TYPE 7, two times), then with only the polygon fence
    (FENCE_TYPE 4). The vehicle replaces the zones in one step, so the
    control does not end: no change in the status, and no text. Then the
    station removes the polygon: the control ends. An exclusion zone gives no
    control. A new inclusion polygon gives control.

    The polygon has its sides 0.005 degrees or more from the vehicle (about
    500 m). The exclusion circle of 20 m is 0.003 degrees north (333 m)."""
    companion, gcs = flight.companion, flight.gcs
    m = mavutil.mavlink
    fence, accepted = m.MAV_MISSION_TYPE_FENCE, m.MAV_MISSION_ACCEPTED
    inclusion, exclusion = m.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, m.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION

    def upload(items):
        result = gcs.mission_upload(items, mission=fence)
        check(result == accepted, f"the fence upload gave the result {result}")
        return time.monotonic()

    _ensure_control(flight)
    try:
        changes = _status(flight).change_count
        since = time.monotonic()
        gcs.param_set("FENCE_TYPE", 7)
        for fence_type, half_side_deg in ((7, 0.005), (7, 0.006), (4, 0.007)):
            gcs.param_set("FENCE_TYPE", fence_type)
            upload(_zone(flight, half_side_deg, inclusion))
            stays_true(lambda: _status(flight).in_control, 2, f"control after a load, FENCE_TYPE {fence_type}")
        check(_status(flight).change_count == changes, f"a load of the fence ended the control; {companion.describe()}")
        check(gcs.count_text(FENCE_TEXT, since) == 0, "a load of the fence gave the text of the fence")

        # FENCE_TYPE 4 and no zone
        since = time.monotonic()
        result = gcs.fence_clear()
        check(result == accepted, f"the fence clear gave the result {result}")
        companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)
        gcs.wait_text(FENCE_TEXT, since, "no text for the fence with no zone")
        velocity = companion.trajectory(NED, velocity=(1, 0, 0))
        upload(_zone(flight, 0, exclusion, north_deg=0.003))
        stays_true(lambda: not _status(flight).in_control, 2, "no control with only an exclusion zone")
        expect_refused(
            flight,
            lambda: companion.pub_traj.publish(velocity),
            ControlStatus.RESULT_NOT_READY,
            "a velocity with only an exclusion zone",
        )
        loaded = upload(_zone(flight, 0.005, inclusion))
        companion.wait_control(True, 3)
        took = time.monotonic() - loaded
        texts = gcs.count_text(FENCE_TEXT, since)
        check(texts == 1, f"the stations got the text of the fence {texts} times")
    finally:
        # first the circle, then no zone: the control does not end here
        gcs.param_set("FENCE_TYPE", 2)
        gcs.fence_clear()
    companion.wait_control(True, 3)
    return f"3 loads with no end of the control; control {took:.2f}s after the upload of an inclusion polygon"


def invalid_setpoints_never_end_control(flight):
    """Owner ruling S-122: there is no bad-data latch. 15 invalid setpoints in 1.5 s are each refused
    (INVALID), and the companion stays in control. Its next valid setpoint flies the vehicle.

    Inverted by design: before S-122, 10 results INVALID in 5 s set the
    bad-data latch and gave the loss action (S-81)."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    _ensure_control(flight)
    since = time.monotonic()
    # a trajectory setpoint that commands nothing: INVALID
    invalid = companion.trajectory(NED)
    before = _rejected(flight)
    for _ in range(15):
        companion.pub_traj.publish(invalid)
        time.sleep(0.1)
    wait_until(lambda: _rejected(flight) >= before + 12, 3, "the invalid setpoints to be refused")
    result = _status(flight).last_result
    check(result == ControlStatus.RESULT_INVALID, f"the setpoints were refused with result {result}, expected INVALID")
    stays_true(
        lambda: _status(flight).in_control and flight.gcs.mode() == GUIDED and flight.gcs.speed() < 0.6,
        3,
        "the companion stays in control and the vehicle holds",
    )
    check(not flight.gcs.saw_text("companion lost", since), "the invalid setpoints gave the loss action")
    refused = _rejected(flight) - before
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "the next valid setpoint flies the vehicle")
    stop_and_hold(flight)
    copter._wait_stopped(flight)
    return f"{refused} invalid setpoints refused; the companion stayed in control"


def fence_action_ends_control_with_failsafe(flight):
    """Owner ruling S-122 (EC-07): the fence action of the operator takes the vehicle from the companion with
    the reason FAILSAFE. The stream of the companion continues and does not move the vehicle. The station
    then gives the control back with a choice of GUIDED (S-123), in the same flight.

    The operator sets an altitude fence below the vehicle while the companion
    climbs. A companion cannot fly a guided velocity through a fence: the
    avoidance of the vehicle stops it there. So the fence comes to the vehicle.
    Before S-122 the fence action set the latch until the disarm (S-81)."""
    companion = flight.companion
    _ensure_control(flight)
    old = {name: flight.gcs.param_get(name) for name in ("FENCE_TYPE", "FENCE_ALT_MAX", "FENCE_ACTION")}
    wait_until(lambda: _relative_alt(flight) is not None, 3, "the height above home from the vehicle")
    start = _relative_alt(flight)
    try:
        # the companion climbs at 1.5 m/s
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 0, -1.5)))
        wait_until(lambda: (_relative_alt(flight) or 0) > start + 6.0, 15, "a climb of 6 m under companion control")
        # an altitude fence 3 m or more below the vehicle. The action is RTL, or land
        limit = max(10.0, math.floor(_relative_alt(flight) - 3.0))
        check(_relative_alt(flight) > limit + 2.0, f"vehicle is at {_relative_alt(flight):.1f} m, fence at {limit} m")
        flight.gcs.param_set("FENCE_ALT_MAX", limit)
        flight.gcs.param_set("FENCE_ACTION", 1)
        since = time.monotonic()
        # the ceiling in addition to the circle of the flight: the companion has control only with the circle
        flight.gcs.param_set("FENCE_TYPE", 3)
        wait_until(lambda: flight.gcs.mode() in (RTL, SMART_RTL, LAND), 5, "the fence action")
        took = time.monotonic() - since
        companion.wait_control(False, 2, ControlStatus.REASON_FAILSAFE)

        # the companion continues to stream the climb for 5 s (100 setpoints), to no effect
        top = _relative_alt(flight)
        before = _rejected(flight)
        stays_true(
            lambda: flight.gcs.mode() in (RTL, SMART_RTL, LAND) and (_relative_alt(flight) or 0) < top + 2.0,
            5,
            "the fence action keeps the vehicle, and the vehicle does not climb",
        )
        refused = _rejected(flight) - before
        check(refused > 50, f"only {refused} setpoints of the companion were refused in 5 s")
        result = _status(flight).last_result
        check(result == ControlStatus.RESULT_NOT_READY, f"the stream was refused with result {result}")
    finally:
        companion.stop_stream()
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    # R2: the companion cannot take the vehicle from the fence action, with GUIDED or with a safety mode
    check(not companion.set_mode(GUIDED), "the companion took the vehicle from the fence action with GUIDED")
    safety_modes_are_refused(flight, copter.SAFETY_MODES, "the fence action")
    given = station_gives_control(flight, GUIDED)
    _fly_to_height(flight, copter.TAKEOFF_ALT)
    return (
        f"fence action {took:.2f}s after the ceiling was on; {refused} setpoints refused; "
        f"control again {given:.2f}s after GUIDED"
    )


def emergency_stop_ends_control_and_the_station_arms_again(flight):
    """Owner rulings S-122, S-125: the station stops the motors in flight (a forced disarm). The control ends
    with the reason DISARMED. On the ground the companion cannot arm: the station arms the next flight, and
    the companion takes off.

    The companion first descends to 2.5 m, so that the fall is short."""
    companion = flight.companion
    _ensure_control(flight)
    _fly_to_height(flight, 2.5)
    since = time.monotonic()
    flight.gcs.force_disarm()
    wait_until(lambda: not flight.gcs.armed(), 5, "the emergency stop of the station")
    took = time.monotonic() - since
    companion.wait_control(False, 3, ControlStatus.REASON_DISARMED)
    copter._wait_stopped(flight, timeout=20)
    _companion_cannot_arm(flight)
    # the next flight: the companion selects GUIDED on the ground, the station arms, the companion takes off
    _relaunch(flight)
    return f"disarmed {took:.2f}s after the emergency stop; the station armed the next flight"


def parachute_release_ends_control(flight):
    """A parachute release disarms the vehicle, and the control ends with the reason DISARMED (S-122). The
    companion cannot arm (S-125). The station cannot arm either: the pre-arm check of the parachute
    ("Chute is released") stays until a boot.

    This is the last scenario of the flight. Before S-122 the release set
    the crash latch (S-103)."""
    companion = flight.companion
    _ensure_control(flight)
    wait_until(lambda: _relative_alt(flight) is not None, 3, "the height above home from the vehicle")
    # the parachute has a minimum height (CHUTE_ALT_MIN, 10 m). The companion climbs to 18 m above home
    _fly_to_height(flight, 18.0)
    check(flight.gcs.armed(), "the vehicle is not armed before the release")

    # the operator releases the parachute
    since = time.monotonic()
    flight.gcs.mav.mav.command_long_send(
        flight.gcs.mav.target_system,
        flight.gcs.mav.target_component,
        mavutil.mavlink.MAV_CMD_DO_PARACHUTE,
        0,
        mavutil.mavlink.PARACHUTE_RELEASE,
        0,
        0,
        0,
        0,
        0,
        0,
    )
    wait_until(lambda: not flight.gcs.armed(), 10, "the disarm of the parachute release")
    took = time.monotonic() - since
    companion.wait_control(False, 3, ControlStatus.REASON_DISARMED)
    wait_until(lambda: (_relative_alt(flight) or 99) < 1.0, 90, "the vehicle on the ground under the parachute")
    _companion_cannot_arm(flight)
    asked = time.monotonic()
    for _ in range(3):
        flight.gcs.arm_disarm(True)
        time.sleep(0.5)
    flight.gcs.wait_text("Chute is released", asked, "no pre-arm text for the released parachute", timeout=5)
    stays_true(lambda: not flight.gcs.armed(), 3, "the vehicle stays disarmed after the release")
    return f"disarmed {took:.2f}s after the release command; no arm by the companion or the station"


SCENARIOS = [
    no_control_on_the_ground_without_a_fence,
    station_takeoff_takes_control,
    copter.takeoff,
    fence_off_in_flight_ends_control,
    an_inclusion_zone_gives_control,
    invalid_setpoints_never_end_control,
    fence_action_ends_control_with_failsafe,
    emergency_stop_ends_control_and_the_station_arms_again,
    parachute_release_ends_control,
]

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
