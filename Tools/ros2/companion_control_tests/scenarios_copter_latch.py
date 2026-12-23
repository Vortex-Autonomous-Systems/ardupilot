#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""The failsafe and crash cases of the companion control, on a Copter (owner rulings S-122, S-125).

The flight keeps its name from the time of the trust latch (S-81, S-103).
There is no latch now: the flight mode is the authority. This flight
proves that:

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
from harness import check, stays_true, wait_until
from helpers import refusals_before, safety_modes_are_refused, station_gives_control, stop_and_hold
from pymavlink import mavutil

from ardupilot_msgs.msg import ControlStatus

GUIDED, RTL, SMART_RTL, LAND = copter.GUIDED, copter.RTL, copter.SMART_RTL, copter.LAND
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
        flight.gcs.param_set("FENCE_TYPE", 1)
        flight.gcs.param_set("FENCE_ALT_MAX", limit)
        flight.gcs.param_set("FENCE_ACTION", 1)
        since = time.monotonic()
        flight.gcs.fence_enable(True)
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
        flight.gcs.fence_enable(False)
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    wait_until(lambda: flight.gcs.fence_enabled() is False, 5, "fences reported as disabled")
    # R2: the companion cannot take the vehicle from the fence action, with GUIDED or with a safety mode
    check(not companion.set_mode(GUIDED), "the companion took the vehicle from the fence action with GUIDED")
    safety_modes_are_refused(flight, copter.SAFETY_MODES, "the fence action")
    given = station_gives_control(flight, GUIDED)
    _fly_to_height(flight, copter.TAKEOFF_ALT)
    return (
        f"fence action {took:.2f}s after the fence was enabled; {refused} setpoints refused; "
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
    copter.takeoff,
    invalid_setpoints_never_end_control,
    fence_action_ends_control_with_failsafe,
    emergency_stop_ends_control_and_the_station_arms_again,
    parachute_release_ends_control,
]

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
