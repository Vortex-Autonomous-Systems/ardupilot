#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""A failsafe takes the vehicle from the companion, on a Copter (Vortex F-24, owner rulings S-122 to S-124).

The companion is in control in GUIDED and streams setpoints. A failsafe of
the vehicle then selects its own mode. In each scenario this flight proves:

- the mode of the failsafe wins over GUIDED;
- the control status shows that the companion is not in control, with the
  reason FAILSAFE;
- each setpoint of the companion is refused (NOT_READY);
- the companion cannot select GUIDED in flight (DENIED), and it does not
  get the control back when the cause of the failsafe is gone;
- a choice of GUIDED by the station gives the control back (S-123).

The failsafe causes are: the loss of the RC link, the loss of the GPS, a
variance of the EKF over its limit, a breach of the circle fence, a low
battery and a critical battery.

The flight has its own parameter set. It has the failsafe values of the
SENTINEL and RANGER airframes. The battery voltages have the scale 0.5 of
the aircraft values, because a SITL battery has 12.6 V at most (S-77).
Source of each value: `drone-setup/autopilot-setup/params/ranger-cube.parm`.

The dead-reckoning action (`FS_DR_ENABLE`) is not tested here. The EKF
declares dead reckoning only with wind or drag fusion, and this flight
does not set `EK3_DRAG_BCOEF_X`. Thus a loss of the GPS in this flight
goes to the EKF failsafe.

The scenarios are not independent: each one ends in flight in GUIDED with
the companion in control, but the last one. The last scenario lands the
vehicle.
"""

import time

import scenarios_copter as copter
from harness import check, stays_true, wait_until
from helpers import stop_and_hold
from pymavlink import mavutil

from ardupilot_msgs.msg import ControlStatus

GUIDED, RTL, LAND, SMART_RTL = copter.GUIDED, copter.RTL, copter.LAND, copter.SMART_RTL
ALT_HOLD = 2
NED = copter.NED

# the modes that a failsafe of the vehicle selects, by cause
RETURN_MODES = (RTL, SMART_RTL, LAND)
EKF_MODES = (ALT_HOLD, LAND)

# the battery values of RANGER (ranger-cube.parm: 20.0 V and 19.0 V) with the scale 0.5
BATT_LOW_V = 10.0
BATT_CRT_V = 9.5
# a voltage below the low limit and above the critical limit, and one below the critical limit
BATT_LOW_SIM_V = 9.8
BATT_CRT_SIM_V = 9.2
# the voltage of a healthy SITL battery (the upstream tests use 12.5 V)
BATT_OK_SIM_V = 12.5

PARAMS = dict(copter.PARAMS)
PARAMS.update(
    {
        # the failsafe values of SENTINEL and RANGER (the same for both)
        "FS_OPTIONS": 24,
        "FS_EKF_ACTION": 2,
        "FS_DR_ENABLE": 4,
        "FS_DR_TIMEOUT": 30,
        "BATT_FS_LOW_ACT": 2,
        "BATT_FS_CRT_ACT": 1,
        "BATT_LOW_VOLT": BATT_LOW_V,
        "BATT_CRT_VOLT": BATT_CRT_V,
        "BATT_LOW_TIMER": 10,
        "SIM_BATT_VOLTAGE": BATT_OK_SIM_V,
        # the RC-loss scenario turns FS_THR_ENABLE on (copter.PARAMS keeps it off for the idle pilot)
        "FS_THR_ENABLE": 0,
    }
)

setup_pilot = copter.setup_pilot

_ensure_control = copter._ensure_control
_relative_alt = copter._relative_alt
_rejected = copter._rejected
_status = copter._status
_expect_last_result = copter._expect_last_result
_wait_stopped = copter._wait_stopped


def _mode_names(modes):
    names = {ALT_HOLD: "ALT_HOLD", RTL: "RTL", SMART_RTL: "SMART_RTL", LAND: "LAND"}
    return "/".join(names.get(mode, str(mode)) for mode in modes)


def _start_flying(flight):
    """The companion is in control in GUIDED, and it flies east at 1 m/s with a stream of setpoints."""
    companion = flight.companion
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 1, 0)))
    wait_until(lambda: flight.gcs.local().vy > 0.7, 10, "vehicle under companion control")


def _failsafe_wins(flight, modes, timeout, trigger):
    """Start the failsafe with trigger(). The failsafe mode wins, and the companion cannot fly the vehicle.

    The stream of the companion goes on. Returns the time from the trigger
    to the mode, and the mode."""
    companion = flight.companion
    since = time.monotonic()
    trigger()
    wait_until(lambda: flight.gcs.mode() in modes, timeout, f"the failsafe mode ({_mode_names(modes)})")
    took = time.monotonic() - since
    mode = flight.gcs.mode()
    companion.wait_control(False, 3, ControlStatus.REASON_FAILSAFE)
    # 30 setpoints at 20 Hz take 1.5 s
    before = _rejected(flight)
    wait_until(lambda: _rejected(flight) > before + 30, 5, "30 setpoints to be refused after the failsafe")
    result = _status(flight).last_result
    check(result == ControlStatus.RESULT_NOT_READY, f"the stream was refused with result {result}, expected NOT_READY")
    stays_true(
        lambda: flight.gcs.mode() in modes and not _status(flight).in_control,
        2,
        "the failsafe keeps the vehicle and the companion is not in control",
    )
    return took, mode


def _control_stays_away(flight):
    """The cause of the failsafe is gone. The companion does not get the control back by itself (S-122, S-124).

    The companion cannot select GUIDED in flight. A control request only
    sends a text to the stations (S-126): it gives no control."""
    companion = flight.companion
    stays_true(lambda: not _status(flight).in_control, 3, "the companion stays out of control")
    mode = flight.gcs.mode()
    check(mode != GUIDED, "the mode is GUIDED, with no choice of the station")
    before = _rejected(flight)
    check(not companion.set_mode(GUIDED), "the companion took the vehicle from the failsafe with GUIDED")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "GUIDED from the companion in a failsafe")
    response = companion.request_control()
    check(not response.in_control, f"the control request gave the control; {companion.describe()}")
    check(flight.gcs.mode() == mode, f"the mode changed from {mode} to {flight.gcs.mode()} with no choice of the station")


def _ekf_has_position(flight):
    """True if the EKF reports an absolute horizontal position."""
    report = flight.gcs.get("EKF_STATUS_REPORT")
    return report is not None and bool(report.flags & mavutil.mavlink.ESTIMATOR_POS_HORIZ_ABS)


def _station_gives_control_back(flight, timeout=60):
    """The station selects GUIDED (S-123). GUIDED needs an EKF position, so the station asks again each second.

    Then the companion flies the vehicle west, and the vehicle holds when the
    stream stops. Returns the time from the first choice to the control."""
    companion = flight.companion
    wait_until(lambda: _ekf_has_position(flight), 120, "an absolute position of the EKF")
    response = companion.request_control()
    check(response.result in (0, 1), f"the control request gave the result {response.result}")
    selected = time.monotonic()

    def station_selects():
        if flight.gcs.mode() != GUIDED:
            flight.gcs.set_mode(GUIDED)
        return flight.gcs.mode() == GUIDED

    wait_until(station_selects, timeout, "the choice of GUIDED by the station", period=1.0)
    companion.wait_control(True, 3)
    took = time.monotonic() - selected
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -1, 0)))
    wait_until(lambda: flight.gcs.local().vy < -0.7, 10, "vehicle under companion control again")
    stop_and_hold(flight)
    _wait_stopped(flight)
    return took


def rc_loss_takes_the_vehicle_from_the_companion(flight):
    """The RC link stops while the companion flies in GUIDED. The failsafe returns the vehicle (S-122).

    The values are the fleet values: `FS_THR_ENABLE` 1 and `FS_OPTIONS` 24.
    Bit 2 of FS_OPTIONS (continue in GUIDED) is not set, so GUIDED is not an
    exception. The receiver returns after the failsafe. The mode stays, and
    the companion has no control until the station selects GUIDED."""
    companion = flight.companion
    try:
        flight.gcs.param_set("FS_THR_ENABLE", 1)
        _start_flying(flight)
        took, mode = _failsafe_wins(flight, RETURN_MODES, 8, lambda: flight.gcs.param_set("SIM_RC_FAIL", 1))
    finally:
        # the receiver sends pulses again
        flight.gcs.param_set("SIM_RC_FAIL", 0)
        flight.gcs.param_set("FS_THR_ENABLE", 0)
    throttle = flight.pilot.pwm[2]
    wait_until(lambda: abs((flight.gcs.rc(3) or 0) - throttle) < 50, 5, "receiver input back")
    _control_stays_away(flight)
    companion.stop_stream()
    given = _station_gives_control_back(flight)
    return f"mode {mode} {took:.2f}s after the receiver went quiet; control again {given:.2f}s after GUIDED"


def gps_loss_takes_the_vehicle_from_the_companion(flight):
    """The GPS stops while the companion flies in GUIDED. The vehicle gives up the position mode (S-122).

    The EKF has no position, and the EKF failsafe selects ALT_HOLD
    (`FS_EKF_ACTION` 2), or LAND when ALT_HOLD is not possible. The GPS
    returns. The mode stays, and the companion has no control until the
    station selects GUIDED. The station can select GUIDED only when the EKF
    has a position again."""
    companion = flight.companion
    _start_flying(flight)
    try:
        took, mode = _failsafe_wins(flight, EKF_MODES, 90, lambda: flight.gcs.param_set("SIM_GPS1_ENABLE", 0))
    finally:
        flight.gcs.param_set("SIM_GPS1_ENABLE", 1)
    _control_stays_away(flight)
    companion.stop_stream()
    given = _station_gives_control_back(flight)
    return f"mode {mode} {took:.1f}s after the GPS stopped; control again {given:.1f}s after GUIDED"


def ekf_failsafe_takes_the_vehicle_from_the_companion(flight):
    """The EKF failsafe selects ALT_HOLD while the companion flies in GUIDED (S-122).

    The scenario sets `FS_EKF_THRESH` to 0.001, far below the variance of a
    steady hover. The check counts the variance of the EKF as too high after
    1 s (10 checks at 10 Hz), and the failsafe action is the one that a bad
    EKF gives. Only the threshold changes: the sensors are good, and the
    vehicle stays in control of its attitude. With `FS_EKF_ACTION` 2 the mode is
    ALT_HOLD, and the vehicle has the position, so ALT_HOLD is possible."""
    companion = flight.companion
    old = flight.gcs.param_get("FS_EKF_THRESH")
    _start_flying(flight)
    since = time.monotonic()
    try:
        took, mode = _failsafe_wins(flight, (ALT_HOLD,), 20, lambda: flight.gcs.param_set("FS_EKF_THRESH", 0.001))
        flight.gcs.wait_text("EKF Failsafe", since, "no text for the EKF failsafe", timeout=5)
    finally:
        flight.gcs.param_set("FS_EKF_THRESH", old)
    _control_stays_away(flight)
    companion.stop_stream()
    given = _station_gives_control_back(flight)
    return f"mode {_mode_names((mode,))} {took:.1f}s after the threshold change; control again {given:.1f}s after GUIDED"


def circle_fence_breach_takes_the_vehicle_from_the_companion(flight):
    """The vehicle is outside the circle fence when the operator enables it. The fence action wins (S-122).

    The companion flies 40 m north of home. The operator sets a circle of
    30 m (the smallest value of `FENCE_RADIUS`) with the action RTL or land,
    and enables the fence. The vehicle is 10 m outside: more than the
    margin of 2 m (`FENCE_MARGIN`)."""
    companion = flight.companion
    _ensure_control(flight)
    here = flight.gcs.local()
    target = companion.trajectory(NED, position=(40.0, 0.0, here.z))
    for _ in range(3):
        companion.pub_traj.publish(target)
        time.sleep(0.05)
    wait_until(lambda: flight.gcs.local().x > 38.0, 60, "the vehicle 40 m north of home")
    _wait_stopped(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 1, 0)))
    old = {name: flight.gcs.param_get(name) for name in ("FENCE_TYPE", "FENCE_RADIUS", "FENCE_ACTION")}
    try:
        flight.gcs.param_set("FENCE_TYPE", 2)
        flight.gcs.param_set("FENCE_RADIUS", 30)
        flight.gcs.param_set("FENCE_ACTION", 1)
        took, mode = _failsafe_wins(flight, RETURN_MODES, 10, lambda: flight.gcs.fence_enable(True))
    finally:
        flight.gcs.fence_enable(False)
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    wait_until(lambda: flight.gcs.fence_enabled() is False, 5, "fences reported as disabled")
    _control_stays_away(flight)
    companion.stop_stream()
    given = _station_gives_control_back(flight)
    return f"mode {_mode_names((mode,))} {took:.2f}s after the fence was enabled; control again {given:.2f}s after GUIDED"


def battery_low_takes_the_vehicle_from_the_companion(flight):
    """A low battery selects RTL while the companion flies in GUIDED (`BATT_FS_LOW_ACT` 2, S-122).

    The voltage is 9.8 V: below `BATT_LOW_VOLT` (10.0 V) and above
    `BATT_CRT_VOLT` (9.5 V). The failsafe starts after `BATT_LOW_TIMER`
    (10 s). The battery returns to a good voltage, and the mode stays."""
    companion = flight.companion
    _start_flying(flight)
    since = time.monotonic()
    try:
        took, mode = _failsafe_wins(
            flight, RETURN_MODES, 40, lambda: flight.gcs.param_set("SIM_BATT_VOLTAGE", BATT_LOW_SIM_V)
        )
        flight.gcs.wait_text("Battery 1 is low", since, "no text for the low battery", timeout=5)
    finally:
        flight.gcs.param_set("SIM_BATT_VOLTAGE", BATT_OK_SIM_V)
    _control_stays_away(flight)
    companion.stop_stream()
    given = _station_gives_control_back(flight)
    return f"mode {_mode_names((mode,))} {took:.1f}s after the voltage fell; control again {given:.1f}s after GUIDED"


def battery_critical_lands_the_vehicle_and_ends_the_companion_control(flight):
    """A critical battery selects LAND while the companion flies in GUIDED (`BATT_FS_CRT_ACT` 1, S-122).

    The voltage is 9.2 V, below `BATT_CRT_VOLT` (9.5 V). The failsafe starts
    after `BATT_LOW_TIMER` (10 s). The battery returns to a good voltage, and
    the landing continues: the companion cannot stop it with GUIDED. The
    vehicle lands and disarms. This is the last scenario of the flight."""
    companion = flight.companion
    _start_flying(flight)
    since = time.monotonic()
    try:
        took, mode = _failsafe_wins(
            flight, (LAND,), 40, lambda: flight.gcs.param_set("SIM_BATT_VOLTAGE", BATT_CRT_SIM_V)
        )
        flight.gcs.wait_text("Battery 1 is critical", since, "no text for the critical battery", timeout=5)
    finally:
        flight.gcs.param_set("SIM_BATT_VOLTAGE", BATT_OK_SIM_V)
    _control_stays_away(flight)
    companion.stop_stream()
    start = _relative_alt(flight) or 0
    wait_until(lambda: not flight.gcs.armed(), 150, "the vehicle to land and disarm")
    check(not _status(flight).in_control, f"the companion is in control after the landing; {companion.describe()}")
    return f"LAND {took:.1f}s after the voltage fell; the landing continued from {start:.1f} m to the disarm"


SCENARIOS = [
    copter.takeoff,
    rc_loss_takes_the_vehicle_from_the_companion,
    gps_loss_takes_the_vehicle_from_the_companion,
    ekf_failsafe_takes_the_vehicle_from_the_companion,
    circle_fence_breach_takes_the_vehicle_from_the_companion,
    battery_low_takes_the_vehicle_from_the_companion,
    battery_critical_lands_the_vehicle_and_ends_the_companion_control,
]

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
