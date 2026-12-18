#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Scenarios for the trust latch of the companion (Vortex F-19, owner rulings S-81 and S-103), on a Copter.

A latch refuses each request and each command of the companion. The
latches of this flight:

- bad data: 10 refused setpoints in 5 s (the latch ends at the disarm);
- a failsafe action: the fence action of the operator (ends at the disarm);
- a parachute release (the disarm does not end it).

The flight has its own parameter set, because it has a parachute. The
parachute release is the last scenario: the vehicle does not fly after it.
The scenarios for the heartbeat latch and the link latch are in
scenarios_copter.py, with the watchdog scenarios.
"""

import math
import time

import scenarios_copter as copter
from harness import check, stays_true, wait_until
from helpers import bad_data_gap, expect_locked_out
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


def latch_after_bad_data(flight):
    """Vortex F-19 (S-81): 10 refused setpoints in 5 s set the latch, give the loss action and lock the
    companion out until the disarm. 9 do not."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    _ensure_control(flight)
    wait_until(lambda: _status(flight).loss_action == 0, 3, "loss action hold")
    bad_data_gap()
    # a trajectory setpoint that commands nothing: INVALID
    invalid = companion.trajectory(NED)

    # 9 in 3 s: no latch
    before = _rejected(flight)
    for _ in range(9):
        companion.pub_traj.publish(invalid)
        time.sleep(0.33)
    time.sleep(1.0)
    arrived = _rejected(flight) - before
    check(0 < arrived <= 9, f"9 invalid setpoints gave {arrived} refusals")
    result = _status(flight).last_result
    check(result == ControlStatus.RESULT_INVALID, f"the setpoints were refused with result {result}, expected INVALID")
    stays_true(lambda: _status(flight).latch_reason == ControlStatus.LATCH_NONE, 1, "no latch after 9 bad results")
    check(
        _status(flight).authority != ControlStatus.AUTHORITY_RELEASED,
        f"9 bad results removed authority; {companion.describe()}",
    )
    # the 9 results go out of the 5 s of the rule
    time.sleep(6.0)

    # 10 in less than 3 s: the latch. 12 are sent at most, so that 2 lost messages do not change the result
    since = time.monotonic()
    sent = 0
    while sent < 12 and companion.latch() != ControlStatus.LATCH_BAD_DATA:
        companion.pub_traj.publish(invalid)
        sent += 1
        time.sleep(0.25)
    companion.wait_latch(ControlStatus.LATCH_BAD_DATA, 1)
    took = time.monotonic() - since
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_BAD_DATA)
    # the loss action of DDS_LOSS_ACT 0: hold. The operator gets the text one time
    flight.gcs.wait_text("companion lost, holding", since, "operator was not told the companion was lost")
    stays_true(
        lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed() and (flight.gcs.speed() or 0) < 0.6,
        3,
        "vehicle holds in guided",
    )
    texts = flight.gcs.count_text("companion lost, holding", since)
    check(texts == 1, f"the operator got the text {texts} times")
    expect_locked_out(flight, (ControlStatus.LATCH_BAD_DATA,))
    _relaunch(flight)
    return f"latch {took:.2f}s after the first of {sent} bad setpoints; control again after a disarm"


def fence_action_locks_the_companion_out(flight):
    """Vortex F-19 (S-81, EC-07): the fence action of the operator takes the vehicle from the companion.
    The stream of the companion continues and does not move the vehicle. The companion is locked out.

    The operator sets an altitude fence below the vehicle while the companion
    climbs. A companion cannot fly a guided velocity through a fence: the
    avoidance of the vehicle stops it there. So the fence comes to the vehicle."""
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
        companion.wait_latch(ControlStatus.LATCH_FAILSAFE, 2)
        companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_FAILSAFE_MODE_CHANGE)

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
        check(result == ControlStatus.RESULT_NO_AUTHORITY, f"the stream was refused with result {result}")
    finally:
        companion.stop_stream()
        flight.gcs.fence_enable(False)
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    wait_until(lambda: flight.gcs.fence_enabled() is False, 5, "fences reported as disabled")
    expect_locked_out(flight, (ControlStatus.LATCH_FAILSAFE,))
    _relaunch(flight)
    return f"fence action {took:.2f}s after the fence was enabled; {refused} setpoints refused after it"


def parachute_release_locks_the_companion_out(flight):
    """Vortex F-19 (S-103): a parachute release sets the crash latch. The disarm does not end this latch.

    This is the last scenario of the flight. The end of the crash latch (the
    arm by a person, or a boot) is in the unit tests: a vehicle with a
    released parachute needs a boot before it flies again."""
    companion = flight.companion
    _ensure_control(flight)
    wait_until(lambda: _relative_alt(flight) is not None, 3, "the height above home from the vehicle")
    # the parachute has a minimum height (CHUTE_ALT_MIN, 10 m). The companion climbs 8 m above the take-off height
    start = flight.gcs.local()
    higher = companion.trajectory(NED, position=(start.x, start.y, start.z - 8.0))
    for _ in range(3):
        companion.pub_traj.publish(higher)
        time.sleep(0.05)
    wait_until(lambda: (_relative_alt(flight) or 0) > 16.0, 30, "a height of 16 m above home")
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
    companion.wait_latch(ControlStatus.LATCH_CRASH, 3)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 3, ControlStatus.REASON_AUTOPILOT_DISARM)
    expect_locked_out(flight, (ControlStatus.LATCH_CRASH,))
    check(not companion.arm(True), "the companion could arm after a parachute release")
    check(not companion.set_mode(GUIDED), "the mode service accepted a companion that is locked out")
    # the vehicle is disarmed: the latch stays
    stays_true(
        lambda: _status(flight).latch_reason == ControlStatus.LATCH_CRASH and not flight.gcs.armed(),
        8,
        "the crash latch stays after the disarm",
    )
    response = companion.request_authority()
    check(not response.granted, "authority was granted after a parachute release")
    check(response.reason == ControlStatus.REASON_LATCHED, f"the request was refused with reason {response.reason}")
    return f"disarmed {took:.2f}s after the release command; the crash latch stayed after the disarm"


SCENARIOS = [
    copter.handshake,
    copter.takeoff,
    latch_after_bad_data,
    fence_action_locks_the_companion_out,
    parachute_release_locks_the_companion_out,
]

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
