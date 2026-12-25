#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""A failsafe takes the vehicle from the companion, on a Copter (Vortex F-24, owner rulings S-122, S-123, R2).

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

Three scenarios have two faults: the DDS link stops in the climb of the
take-off, and the companion and the RC link stop in each sequence.

The flight has its own parameter set. It has the failsafe values of the
SENTINEL and RANGER airframes. The battery voltages have the scale 0.5 of
the aircraft values, because a SITL battery has 12.6 V at most (S-77).
Source of each value: `drone-setup/autopilot-setup/params/ranger-cube.parm`.

The action of `FS_DR_ENABLE` is not tested here: the autotest
`VortexFaultDeadReckoning` has it. A loss of the GPS in this flight goes to
the EKF failsafe.

The scenarios are not independent: each one ends in flight in GUIDED with
the companion in control, but the first one and the last one. These two
land the vehicle.
"""

import time

import scenarios_copter as copter
from harness import check, stays_true, wait_until
from helpers import companion_selects_guided_on_the_ground, refusals_before, safety_modes_are_refused, stop_and_hold
from pymavlink import mavutil

from ardupilot_msgs.msg import ControlStatus
from ardupilot_msgs.srv import VehicleCommand

GUIDED, RTL, LAND, SMART_RTL = copter.GUIDED, copter.RTL, copter.LAND, copter.SMART_RTL
ALT_HOLD, BRAKE = 2, copter.BRAKE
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
    names = {ALT_HOLD: "ALT_HOLD", BRAKE: "BRAKE", RTL: "RTL", SMART_RTL: "SMART_RTL", LAND: "LAND"}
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
    """The cause of the failsafe is gone. The companion does not get the control back by itself (S-122, R2).

    The stream of the companion goes on for 3 s and gives no control. The
    companion cannot select GUIDED in flight. A control request only sends a
    text to the stations (S-126): it gives no control."""
    companion = flight.companion
    stays_true(lambda: not _status(flight).in_control, 3, "the companion stays out of control")
    # The status has only the last result. The stream is refused with NOT_READY 20 times in 1 s, and that
    # result replaces the DENIED of the mode service. So the stream stops before the mode requests
    companion.stop_stream()
    mode = flight.gcs.mode()
    check(mode != GUIDED, "the mode is GUIDED, with no choice of the station")
    before = refusals_before(flight)
    check(not companion.set_mode(GUIDED), "the companion took the vehicle from the failsafe with GUIDED")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "GUIDED from the companion in a failsafe")
    # R2: a hold, a return or a landing of the companion does not replace the failsafe
    safety_modes_are_refused(flight, copter.SAFETY_MODES, "the failsafe")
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
    # the return flies west also. The vehicle stops first, or its speed is no proof of the stream
    _wait_stopped(flight)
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


def dds_link_loss_in_the_takeoff_climb_holds(flight):
    """The DDS agent stops while the vehicle climbs in the take-off of the companion. The climb stops, and the
    vehicle holds in GUIDED below the target altitude (`DDS_LOSS_ACT` 0).

    Source: `AP_ExternalControl::update()` runs the loss action when the
    link or the heartbeat stops, and `hold()` of Copter gives a velocity of
    zero, which replaces the take-off. The target is 60 m: at the climb
    speed of this vehicle (2.5 m/s) the climb takes more than 20 s, and the
    loss is found in 8 s. The station then lands the vehicle."""
    companion = flight.companion
    target = 60.0
    wait_until(lambda: _status(flight).loss_action == 0, 3, "loss action hold")
    companion.heartbeat_enabled = True
    companion_selects_guided_on_the_ground(flight, GUIDED)
    flight.gcs.arm(120)
    companion.wait_control(True, 3)
    check(companion.takeoff(target), f"take-off was refused; {companion.describe()}")
    wait_until(lambda: (_relative_alt(flight) or 0) > 5.0, 20, "the climb of the take-off")
    stopped = time.monotonic()
    flight.agent.stop()
    try:
        flight.gcs.wait_text("companion lost, holding", stopped, "no text for the lost companion", timeout=8)
        took = time.monotonic() - stopped
        _wait_stopped(flight)
        held = _relative_alt(flight)
        check(held < target - 10, f"the vehicle climbed to {held:.1f} m: the climb did not stop")
        stays_true(
            lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed() and abs(_relative_alt(flight) - held) < 1.0,
            5,
            "the vehicle holds its altitude in GUIDED",
        )
    finally:
        flight.agent.start()
    count = companion.status_count
    wait_until(lambda: companion.status_count > count + 3, 60, "control status after the link came back")
    flight.gcs.set_mode(LAND)
    wait_until(lambda: not flight.gcs.armed(), 150, "the vehicle to land and disarm")
    return f"hold at {held:.1f} m of {target:.0f} m, {took:.1f}s after the link stopped"


def _heartbeat_returns_after_the_failsafe(flight):
    """The RC link is good again and the companion sends heartbeats and setpoints. The control stays away."""
    companion = flight.companion
    throttle = flight.pilot.pwm[2]
    wait_until(lambda: abs((flight.gcs.rc(3) or 0) - throttle) < 50, 5, "receiver input back")
    companion.heartbeat_enabled = True
    wait_until(lambda: _status(flight).heartbeat_age_ms < 500, 3, "new heartbeats to count")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 1, 0)))
    _control_stays_away(flight)
    companion.stop_stream()


def companion_loss_then_rc_loss_returns(flight):
    """The companion stops in GUIDED, and the vehicle holds (`DDS_LOSS_ACT` 0). Then the RC link stops: RTL.

    The hold is GUIDED, and `FS_OPTIONS` 24 does not have bit 2 (continue in
    GUIDED). So `failsafe_radio_on_event()` selects RTL. The companion that
    comes back does not get the vehicle; the station gives the control."""
    companion = flight.companion
    _start_flying(flight)
    stopped = time.monotonic()
    try:
        companion.stop_stream()
        companion.heartbeat_enabled = False
        flight.gcs.wait_text("companion lost, holding", stopped, "no text for the lost companion", timeout=10)
        companion.wait_control(False, 3, ControlStatus.REASON_HEARTBEAT_LOST)
        _wait_stopped(flight)
        check(flight.gcs.mode() == GUIDED, f"the hold of the loss action is not GUIDED but {flight.gcs.mode()}")
        flight.gcs.param_set("FS_THR_ENABLE", 1)
        since = time.monotonic()
        flight.gcs.param_set("SIM_RC_FAIL", 1)
        wait_until(lambda: flight.gcs.mode() in RETURN_MODES, 8, "the failsafe mode after the second fault")
        took = time.monotonic() - since
        mode = flight.gcs.mode()
        stays_true(lambda: flight.gcs.mode() == mode, 3, "the failsafe keeps the vehicle")
    finally:
        flight.gcs.param_set("SIM_RC_FAIL", 0)
        flight.gcs.param_set("FS_THR_ENABLE", 0)
        companion.heartbeat_enabled = True
    _heartbeat_returns_after_the_failsafe(flight)
    given = _station_gives_control_back(flight)
    return f"hold, then mode {_mode_names((mode,))} {took:.1f}s after the RC loss; control again {given:.1f}s after GUIDED"


def rc_loss_then_companion_loss_keeps_the_return(flight):
    """The RC link stops in GUIDED: RTL. Then the companion stops. The return continues, with no loss action.

    `AP_ExternalControl::update()` runs the watchdog only while the companion
    is in control, and the failsafe ended the control."""
    companion = flight.companion
    since = time.monotonic()
    limit_ms = 2000
    old_limit = flight.gcs.param_get("DDS_HB_TIMEOUT")
    try:
        # a short limit: the check ends before the landing of the return
        flight.gcs.param_set("DDS_HB_TIMEOUT", limit_ms)
        wait_until(lambda: _status(flight).heartbeat_timeout_ms == limit_ms, 3, "the new limit of the watchdog")
        flight.gcs.param_set("FS_THR_ENABLE", 1)
        _start_flying(flight)
        took, mode = _failsafe_wins(flight, RETURN_MODES, 8, lambda: flight.gcs.param_set("SIM_RC_FAIL", 1))
        companion.stop_stream()
        companion.heartbeat_enabled = False
        stays_true(lambda: flight.gcs.mode() == mode, limit_ms * 0.001 + 3, "the return continues with no companion")
        check(_status(flight).heartbeat_age_ms > limit_ms, "test error: the companion still sends heartbeats")
        check(not flight.gcs.saw_text("companion lost", since), "the loss action ran in the failsafe")
    finally:
        flight.gcs.param_set("DDS_HB_TIMEOUT", old_limit)
        flight.gcs.param_set("SIM_RC_FAIL", 0)
        flight.gcs.param_set("FS_THR_ENABLE", 0)
        companion.heartbeat_enabled = True
    _heartbeat_returns_after_the_failsafe(flight)
    given = _station_gives_control_back(flight)
    names = _mode_names((mode,))
    return f"mode {names} {took:.1f}s after the RC loss, no loss action; control again {given:.1f}s after GUIDED"


def _vehicle_holds_its_place(flight, mode):
    """The position is good again for 5 s, and no person acted: the vehicle changes from ALT_HOLD to BRAKE.

    `AP_Vehicle_WaitAgain` has the rule. The wait in BRAKE is 300 s
    (`FENCE_BRK_WAIT`), so no return comes in this scenario."""
    if mode == ALT_HOLD:
        wait_until(lambda: flight.gcs.mode() == BRAKE, 60, "BRAKE after the position is good again")


def gps_loss_takes_the_vehicle_from_the_companion(flight):
    """The GPS stops while the companion flies in GUIDED. The vehicle gives up the position mode (S-122).

    The EKF has no position, and the EKF failsafe selects ALT_HOLD
    (`FS_EKF_ACTION` 2), or LAND when ALT_HOLD is not possible. The GPS
    returns. The vehicle holds in BRAKE, and the companion has no control
    until the station selects GUIDED. The station can select GUIDED only when the EKF
    has a position again."""
    companion = flight.companion
    _start_flying(flight)
    try:
        took, mode = _failsafe_wins(flight, EKF_MODES, 90, lambda: flight.gcs.param_set("SIM_GPS1_ENABLE", 0))
    finally:
        flight.gcs.param_set("SIM_GPS1_ENABLE", 1)
    _vehicle_holds_its_place(flight, mode)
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
    ALT_HOLD, and the vehicle has the position, so ALT_HOLD is possible. The
    threshold gets its old value: 5 s later the vehicle holds in BRAKE."""
    companion = flight.companion
    old = flight.gcs.param_get("FS_EKF_THRESH")
    _start_flying(flight)
    since = time.monotonic()
    try:
        took, mode = _failsafe_wins(flight, (ALT_HOLD,), 20, lambda: flight.gcs.param_set("FS_EKF_THRESH", 0.001))
        flight.gcs.wait_text("EKF Failsafe", since, "no text for the EKF failsafe", timeout=5)
    finally:
        flight.gcs.param_set("FS_EKF_THRESH", old)
    _vehicle_holds_its_place(flight, mode)
    _control_stays_away(flight)
    companion.stop_stream()
    given = _station_gives_control_back(flight)
    return f"mode {_mode_names((mode,))} {took:.1f}s after the threshold change; control again {given:.1f}s after GUIDED"


def _north_of_home(flight):
    """The companion flies 40 m north of home, stops there, and then streams 1 m/s east."""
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


def circle_fence_breach_takes_the_vehicle_from_the_companion(flight):
    """The vehicle is outside the circle fence when the operator makes it smaller. The fence action wins (S-122).

    The fence is on for the full flight: the companion has no control
    without it. The companion flies 40 m north of home. The operator sets a
    circle of 30 m (the smallest value of `FENCE_RADIUS`) with the action
    RTL or land. The vehicle is 10 m outside: more than the
    margin of 2 m (`FENCE_MARGIN`)."""
    companion = flight.companion
    _north_of_home(flight)
    old = {name: flight.gcs.param_get(name) for name in ("FENCE_RADIUS", "FENCE_ACTION")}
    try:
        flight.gcs.param_set("FENCE_ACTION", 1)
        took, mode = _failsafe_wins(flight, RETURN_MODES, 10, lambda: flight.gcs.param_set("FENCE_RADIUS", 30))
    finally:
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    _control_stays_away(flight)
    companion.stop_stream()
    given = _station_gives_control_back(flight)
    return f"mode {_mode_names((mode,))} {took:.2f}s after the fence was smaller; control again {given:.2f}s after GUIDED"


def fence_wait_and_its_return_refuse_the_companion(flight):
    """`FENCE_ACTION` 4: the vehicle stops at the fence in BRAKE, waits, and returns. The companion changes nothing
    in the wait and in the return.

    In the two states these requests over DDS are refused: the stream of
    setpoints, GUIDED, each safety mode, a hold, a landing, a return, and a
    write of `FENCE_ENABLE`. The write is an operator-only parameter, and
    the station reads the old value. The return comes although the
    companion asked for other modes. After it the station gives the
    control, and the companion flies (positive control).

    The wait is 40 s: the requests need about 15 s. The fence is as in the
    scenario of the circle fence: 10 m inside the vehicle."""
    companion = flight.companion
    wait_s = 40
    request = VehicleCommand.Request
    _north_of_home(flight)

    def nothing_changes(modes, owner):
        before = _rejected(flight)
        wait_until(lambda: _rejected(flight) > before + 30, 5, f"30 setpoints to be refused in {owner}")
        companion.stop_stream()
        before = refusals_before(flight)
        check(not companion.set_mode(GUIDED), f"the companion selected GUIDED in {owner}")
        _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, f"GUIDED from the companion in {owner}")
        safety_modes_are_refused(flight, copter.SAFETY_MODES, owner)
        for name, command in (("hold", request.CMD_HOLD), ("land", request.CMD_LAND), ("return", request.CMD_RTL)):
            response = companion.command(command)
            check(not response.accepted, f"the command {name} of the companion was accepted in {owner}")
        result = companion.set_param("FENCE_ENABLE", 0)
        check(not result.successful, f"the companion switched the fence off in {owner}")
        check(flight.gcs.param_get("FENCE_ENABLE") == 1, f"FENCE_ENABLE changed in {owner}")
        mode = flight.gcs.mode()
        check(mode in modes, f"the mode is {mode} in {owner}, expected {_mode_names(modes)}")
        check(not _status(flight).in_control, f"the companion is in control in {owner}; {companion.describe()}")

    old = {name: flight.gcs.param_get(name) for name in ("FENCE_RADIUS", "FENCE_ACTION", "FENCE_BRK_WAIT")}
    try:
        flight.gcs.param_set("FENCE_ACTION", 4)
        flight.gcs.param_set("FENCE_BRK_WAIT", wait_s)
        since = time.monotonic()
        _failsafe_wins(flight, (BRAKE,), 10, lambda: flight.gcs.param_set("FENCE_RADIUS", 30))
        nothing_changes((BRAKE,), "the wait at the fence")
        asked = time.monotonic() - since
        wait_until(lambda: flight.gcs.mode() in (SMART_RTL, RTL), wait_s, "the return after the wait")
        took = time.monotonic() - since
        # the text and the mode come up to 1 s late, and the parameter write is before the breach
        check(wait_s - 2 < took < wait_s + 5, f"the return came after {took:.1f}s, expected {wait_s}s")
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 1, 0)))
        nothing_changes((SMART_RTL, RTL), "the return")
    finally:
        companion.stop_stream()
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    given = _station_gives_control_back(flight)
    return f"requests refused for {asked:.0f}s of the wait, return after {took:.1f}s; control again {given:.1f}s after GUIDED"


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
    dds_link_loss_in_the_takeoff_climb_holds,
    copter.takeoff,
    rc_loss_takes_the_vehicle_from_the_companion,
    companion_loss_then_rc_loss_returns,
    rc_loss_then_companion_loss_keeps_the_return,
    gps_loss_takes_the_vehicle_from_the_companion,
    ekf_failsafe_takes_the_vehicle_from_the_companion,
    circle_fence_breach_takes_the_vehicle_from_the_companion,
    fence_wait_and_its_return_refuse_the_companion,
    battery_low_takes_the_vehicle_from_the_companion,
    battery_critical_lands_the_vehicle_and_ends_the_companion_control,
]

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
