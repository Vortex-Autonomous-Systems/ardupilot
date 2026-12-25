#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight scenarios for the DDS companion control interface.

The scenarios run in order: the state on the ground, the control request,
the station's arm, the take-off, every setpoint type, every way control
ends and starts again, every watchdog stage, a loss of the DDS link, and a
landing.

Vortex F-19 (owner rulings S-122 to S-129, and R1 to R3 of 2026-12-23): the
flight mode is the authority. The companion is in control while the vehicle
is armed, in GUIDED, the RC cut-off is off and the companion was not lost.
Only the pilot or the station arms. The station gives the control with a
choice of GUIDED, and a mode change of the pilot or the station takes it
back. In flight the companion selects only a safety mode, and only while it
is in control or from its own safety mode (R2). There is no grant, no session
number, no latch and no waiting request. Thus no scenario needs a landing and
a new take-off to end a lock-out: the station selects GUIDED again in flight.
"""

import math
import time

from harness import NAN, REQUEST_TEXT, CheckFailed, Companion, check, critical, quaternion_from_euler, stays_true, wait_until
from helpers import (
    LOSS_WAIT_S,
    HOLD_TEXT,
    MODE_BLOCK_TEXT,
    check_arming_needs_the_cutoff,
    check_companion_writes_the_lease,
    check_control_request_text,
    check_fast_entry_ends_the_loss,
    check_loss_wait_returns,
    check_mode_block,
    check_mode_rule_in_flight,
    check_station_target_takes_control,
    companion_selects_guided_on_the_ground,
    ensure_control,
    expect_refused,
    lose_companion_with_a_wait,
    refusals_before,
    relaunch,
    safety_modes_are_refused,
    station_gives_control,
    station_target_ends_control,
    stop_and_hold,
    wait_hold,
)
from helpers import rejected as _rejected
from helpers import status as _status
from helpers import wait_stopped as _wait_stopped

from ardupilot_msgs.msg import AttitudeSetpoint, ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

# Copter flight mode numbers
STABILIZE, AUTO, GUIDED, LOITER, RTL, LAND, BRAKE, SMART_RTL = 0, 3, 4, 5, 6, 9, 17, 21
# Vortex F-18, F-19 (owner ruling R2): the modes that the companion can select in flight, while it is in control
# or from a safety mode of its own
SAFETY_MODES = (LOITER, RTL, LAND, BRAKE, SMART_RTL)

# RC channel used for the pilot's flight mode switch and its positions
MODE_CHANNEL = 5
PWM_STABILIZE = 1800
PWM_LOITER = 1650
# Vortex F-19: a switch position for GUIDED (FLTMODE1, set in PARAMS)
PWM_GUIDED = 1100

# RC channel configured as the pilot's cut-off switch
CUTOFF_CHANNEL = 10

TAKEOFF_ALT = 10.0

# owner ruling 2026-12-24: no tuning by the companion. A tuning parameter that only the station writes
TUNING_PARAMETER = "INS_GYRO_FILTER"
# one parameter or more of each group that the companion wrote before that ruling, with a value that it does not have
TUNING_WRITES = (
    (TUNING_PARAMETER, 25),
    ("INS_HNTCH_ENABLE", 1),
    ("ATC_INPUT_TC", 0.25),
    ("ATC_RAT_RLL_P", 0.3),
    ("PSC_NE_POS_P", 2),
    ("AUTOTUNE_AGGR", 0.06),
    ("FFT_ENABLE", 1),
    ("MOT_THST_EXPO", 0.3),
    ("MOT_HOVER_LEARN", 1),
)
# the largest mode number of Copter in this version (TURTLE)
LAST_MODE = 28

NED = TrajectorySetpoint.FRAME_LOCAL_NED
ENU = TrajectorySetpoint.FRAME_LOCAL_ENU

# more parameters of the safety functions. The scenario writes the present value plus 1 to each one, and it reads the
# value back from the station
SAFETY_PARAMETERS = (
    "FENCE_TYPE",
    "FENCE_RADIUS",
    "FENCE_ALT_MAX",
    "FENCE_MARGIN",
    "FENCE_OPTIONS",
    "FENCE_BRK_WAIT",
    "FS_OPTIONS",
    "FS_GCS_ENABLE",
    "FS_DR_ENABLE",
    "FS_EKF_THRESH",
    "FS_CRASH_CHECK",
    "BATT_FS_CRT_ACT",
    "BATT_LOW_VOLT",
    "BATT_CRT_VOLT",
    "RTL_ALT_M",
    "ARMING_RUDDER",
    "MAV_GCS_SYSID",
    "DDS_ENABLE",
    "DDS_OPTIONS",
    "DDS_SP_TIMEOUT",
    "DDS_HB_TIMEOUT",
    "DDS_LOSS_ACT",
    "DDS_SERVO_MASK",
    "DDS_ALT_MIN",
)
PARAMS = {
    # Vortex F-19 (S-90): companion control needs the cut-off channel, or the vehicle does not arm
    "DDS_RC_CUT_CH": CUTOFF_CHANNEL,
    # the lowest position of the pilot's mode switch selects GUIDED (EC-12)
    "FLTMODE1": GUIDED,
    # a pilot switch with a function, which the companion must not be able to override
    "RC8_OPTION": 9,
    # a spare servo output for the servo command tests
    "SERVO9_FUNCTION": 0,
    # keep the vehicle in guided when the simulated pilot is idle
    "FS_THR_ENABLE": 0,
    # bit 0: the sticks can arm in GUIDED. Only the owner of the mode then decides (R2)
    "GUID_OPTIONS": 1,
}


def _ensure_control(flight):
    """Get the companion in control in guided mode, as a scenario precondition."""
    ensure_control(flight, GUIDED)


def _relaunch(flight):
    """A new flight: the station lands the vehicle, then the station arms and the companion takes off."""
    relaunch(flight, GUIDED, LAND, TAKEOFF_ALT)


def _refused_command(flight, expected_result, description, command, **arguments):
    """Send a command that the vehicle must refuse. No pace is necessary: no count of refusals ends the control."""
    response = flight.companion.command(command, **arguments)
    check(
        not response.accepted and response.result == expected_result,
        f"{description} gave result {response.result}, expected {expected_result}",
    )


def _relative_alt(flight):
    """Height above home in m from the vehicle, None if unknown."""
    position = flight.gcs.get("GLOBAL_POSITION_INT")
    return None if position is None else position.relative_alt / 1000.0


def _tilt_deg(flight):
    """The tilt of the vehicle from level in degrees, 99 if unknown."""
    attitude = flight.gcs.get("ATTITUDE")
    if attitude is None:
        return 99.0
    return math.degrees(math.acos(max(-1.0, min(1.0, math.cos(attitude.roll) * math.cos(attitude.pitch)))))


def _expect_last_result(flight, before, expected, description):
    """Wait for one more refusal in the control status, and check its result."""
    wait_until(lambda: _rejected(flight) > before, 2, f"the refusal of {description} in the control status")
    result = _status(flight).last_result
    check(result == expected, f"{description} gave the result {result}, expected {expected}")


# ---------------------------------------------------------------------------


@critical
def not_in_control_on_the_ground(flight):
    """Owner rulings S-122, S-125: on the ground and disarmed the companion is not in control.

    The arm request of the companion is refused (DENIED): only the pilot or
    the station arms. Each setpoint and each flight command gets NOT_READY."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    message = _status(flight)
    check(not message.in_control, f"the companion is in control on the ground; {companion.describe()}")
    check(not message.rc_cutoff, "the cut-off is on at the start")

    before = refusals_before(flight)
    check(not companion.arm(True), "the companion armed the vehicle")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "the arm of the companion")
    check(not companion.takeoff(5), "take-off was accepted on the ground with no control")
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NOT_READY,
        f"hold with no control gave result {response.result}, expected NOT_READY",
    )

    not_ready = ControlStatus.RESULT_NOT_READY
    velocity = companion.trajectory(NED, velocity=(1, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(velocity), not_ready, "trajectory setpoint")
    attitude = companion.attitude(AttitudeSetpoint.FRAME_NED_FRD)
    expect_refused(flight, lambda: companion.pub_attitude.publish(attitude), not_ready, "attitude setpoint")
    twist = companion.twist("map", (1, 0, 0))
    expect_refused(flight, lambda: companion.pub_cmd_vel.publish(twist), not_ready, "cmd_vel")

    check(not flight.gcs.armed(), "vehicle armed")
    check(flight.gcs.mode() == STABILIZE, f"mode changed to {flight.gcs.mode()}")


def control_request_sends_a_text(flight):
    """Owner ruling S-126: the control request sends "Companion requests control" to the stations.

    At most one text in 10 s (TEMPORARILY_REJECTED inside the 10 s). The
    request changes no state: no mode and no control."""
    took = check_control_request_text(flight)
    check(flight.gcs.mode() == STABILIZE, f"the request changed the mode to {flight.gcs.mode()}")
    check(not _status(flight).in_control, "the request gave the control")
    return f"text {took:.1f}s after the first request; one text in 10 s"


def operator_only_parameters_are_refused(flight):
    """Owner ruling R1: the companion writes only the parameters of the permitted list, over DDS as over MAVLink.

    The failsafes, the fence, the arming checks, the links, the outputs, the
    switches of the pilot, the limits, the scripts and each tuning parameter
    (owner ruling 2026-12-24) are refused with the reason "Parameter is
    operator-only". The update lease is written. The value that the station
    reads back is the proof. FORMAT_VERSION is in the list: at the next boot
    the vehicle erases each stored parameter if this value is not correct."""
    companion = flight.companion
    refused = 0
    format_version = flight.gcs.param_get("FORMAT_VERSION")
    check(format_version != 0, "scenario expects a FORMAT_VERSION different from 0")
    for name, value in (
        ("FENCE_ENABLE", 0),
        ("FENCE_ACTION", 0),
        ("FS_THR_ENABLE", 1),
        ("FS_EKF_ACTION", 0),
        ("BATT_FS_LOW_ACT", 0),
        ("BATT2_FS_CRT_ACT", 0),
        ("ARMING_SKIPCHK", -1),
        ("MAV1_OPTIONS", 0),
        ("MAV3_OPTIONS", 1),
        ("SERIAL2_PROTOCOL", 2),
        ("MAV_CC_PORT", -1),
        ("MAV_PAY_PORTS", 0),
        ("MAV_ADSB_PORT", -1),
        # an output that follows an RC input, a motor output, an RC switch that arms, a Lua script, a limit
        ("SERVO9_FUNCTION", 51),
        ("SERVO10_FUNCTION", 33),
        ("RC9_OPTION", 153),
        ("RCMAP_THROTTLE", 4),
        ("MOT_SPIN_ARM", 0.3),
        ("SCR_ENABLE", 1),
        ("SCR_LD_CHECKSUM", 1),
        ("ATC_ANGLE_MAX", 60),
        ("GUID_TIMEOUT", 9),
        ("DDS_RC_CUT_CH", 0),
        ("DDS_LOSS_WAIT", 600),
        ("FORMAT_VERSION", 0),
        # parameter names are not case sensitive
        ("fs_thr_enable", 1),
        ("Arming_SkipChk", -1),
        ("serial1_baud", 57),
    ):
        result = companion.set_param(name, value)
        check(not result.successful, f"{name} could be changed over DDS")
        check("operator-only" in result.reason, f"{name} was refused for the wrong reason: {result.reason}")
        refused += 1
    # the proof is the value that the station reads back
    value = flight.gcs.param_get("FS_THR_ENABLE")
    check(value == PARAMS["FS_THR_ENABLE"], f"FS_THR_ENABLE changed to {value}")

    function = flight.gcs.param_get("SERVO9_FUNCTION")
    check(function == PARAMS["SERVO9_FUNCTION"], f"SERVO9_FUNCTION changed to {function}")
    cutoff = flight.gcs.param_get("DDS_RC_CUT_CH")
    check(cutoff == CUTOFF_CHANNEL, f"DDS_RC_CUT_CH changed to {cutoff}")
    after = flight.gcs.param_get("FORMAT_VERSION")
    check(after == format_version, f"FORMAT_VERSION changed from {format_version} to {after}")

    # owner ruling 2026-12-24: no tuning by the companion
    for name, value in TUNING_WRITES:
        before = flight.gcs.param_get(name)
        check(abs(before - value) > 1e-3, f"scenario expects {name} different from {value}")
        result = companion.set_param(name, value)
        check(not result.successful, f"the companion wrote the tuning parameter {name} over DDS")
        check("operator-only" in result.reason, f"{name} was refused for the wrong reason: {result.reason}")
        after = flight.gcs.param_get(name)
        check(after == before, f"{name} changed from {before} to {after}")
        refused += 1

    for name in SAFETY_PARAMETERS:
        before = flight.gcs.param_get(name)
        result = companion.set_param(name, before + 1)
        check(not result.successful, f"the companion wrote {name} over DDS")
        check("operator-only" in result.reason, f"{name} was refused for the wrong reason: {result.reason}")
        after = flight.gcs.param_get(name)
        check(after == before, f"{name} changed from {before} to {after}")
        refused += 1

    # positive control: the one parameter of the permitted list is written
    def write_lease(seconds):
        result = companion.set_param("DDS_UPD_LOCK", seconds)
        check(result.successful, f"the companion could not write {seconds} to DDS_UPD_LOCK: {result.reason}")

    def write_refused_lease(seconds):
        result = companion.set_param("DDS_UPD_LOCK", seconds)
        check(not result.successful, f"the companion replaced the update lock 30000 by {seconds} s over DDS")
        check("operator-only" in result.reason, f"the lease was refused for the wrong reason: {result.reason}")

    check_companion_writes_the_lease(flight, write_lease, "DDS", write_refused_lease)
    message = _status(flight)
    check(message.heartbeat_timeout_ms == 5000, f"heartbeat timeout is {message.heartbeat_timeout_ms}, expected 5000")
    return f"{refused} writes refused ({len(TUNING_WRITES)} of tuning parameters); the update lease written and ended"


def set_home_is_refused_on_the_ground(flight):
    """Owner decision A-53: the companion never sets home. On the ground each valid request is DENIED, and
    home stays where it is. The request check comes first: a location that is not possible is INVALID.

    The scenario vehicle_commands has the refusal in flight. This scenario
    runs after the first arm, when the vehicle has a position and a home: a
    vehicle with no position refuses each home, and that proves nothing."""
    request = VehicleCommand.Request
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")
    wait_until(lambda: flight.gcs.get("HOME_POSITION", max_age=600) is not None, 60, "the home of the vehicle")
    position = flight.gcs.get("GLOBAL_POSITION_INT")
    check(position is not None and position.lat != 0, "no global position from the vehicle")
    height = position.relative_alt / 1000.0
    denied = ControlStatus.RESULT_DENIED
    invalid = ControlStatus.RESULT_INVALID
    _refused_command(flight, denied, "set home to the current location", request.CMD_SET_HOME, param1=1)
    # 50 m below the vehicle: the height above home shows it if the vehicle accepts it
    _refused_command(
        flight,
        denied,
        "set home to a location",
        request.CMD_SET_HOME,
        latitude=position.lat / 1e7,
        longitude=position.lon / 1e7,
        altitude=position.alt / 1000.0 - 50.0,
    )
    for description, latitude in (("an impossible home", 200.0), ("a NaN home", float("nan"))):
        _refused_command(
            flight, invalid, description, request.CMD_SET_HOME, latitude=latitude, longitude=10.0, altitude=10.0
        )
    stays_true(lambda: abs((_relative_alt(flight) or 0) - height) < 5.0, 2, "home stays where it was")


def takeoff_needs_an_armed_vehicle(flight):
    """Vortex F-19 (EC-02): the take-off service refuses a disarmed vehicle with NOT_READY."""
    companion = flight.companion
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")
    mode = flight.gcs.mode()
    before = refusals_before(flight)
    check(not companion.takeoff(5), "take-off was accepted on a disarmed vehicle")
    _expect_last_result(flight, before, ControlStatus.RESULT_NOT_READY, "the take-off")
    stays_true(lambda: not flight.gcs.armed() and flight.gcs.mode() == mode, 2, "vehicle stays disarmed in its mode")


def arming_needs_the_cutoff_switch(flight):
    """Vortex F-19 (S-90, S-105): with no RC cut-off channel the vehicle does not arm.

    Owner ruling S-125: the station arms. The companion never arms, also
    when the vehicle is ready; it disarms on the ground."""
    check_arming_needs_the_cutoff(flight, GUIDED, CUTOFF_CHANNEL, PARAMS.get("DDS_OPTIONS", 0), 120)


def a_repeated_heartbeat_counter_does_not_count(flight):
    """Owner ruling S-122: a heartbeat counts only with a counter that is not the counter of the last heartbeat.

    A part of a companion process that hangs and sends the same message
    again is not a proof of life. On the ground the age of the last
    heartbeat in the control status shows it."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    wait_until(
        lambda: _status(flight).heartbeat_seen and _status(flight).heartbeat_age_ms < 500,
        3,
        "heartbeats with a new counter each time",
    )
    companion.heartbeat_counter_stuck = True
    try:
        took = wait_until(
            lambda: _status(flight).heartbeat_age_ms > 1500, 4, "the age of the last heartbeat to grow"
        )
    finally:
        companion.heartbeat_counter_stuck = False
    wait_until(lambda: _status(flight).heartbeat_age_ms < 500, 3, "heartbeats with a new counter to count again")
    return f"the age passed 1.5 s {took:.1f}s after the counter stopped"


def attitude_setpoint_cannot_take_off(flight):
    """Vortex F-19 (EC-09): on the ground an attitude setpoint with thrust is refused. Only the take-off
    service takes the vehicle into the air.

    The companion selects GUIDED on the ground (R2) and the station arms
    (S-125): the companion is then in control on the ground."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    companion_selects_guided_on_the_ground(flight, GUIDED)
    flight.gcs.arm(20)
    companion.wait_control(True, 3)
    wait_until(lambda: _relative_alt(flight) is not None, 3, "the height from the vehicle")
    before = _rejected(flight)
    companion.stream(
        companion.pub_attitude, companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, use_thrust=True, thrust=0.7)
    )
    try:
        stays_true(lambda: (_relative_alt(flight) or 0) < 0.3, 3, "vehicle stays on the ground", period=0.1)
        refused = _rejected(flight) - before
        # 3 s at 20 Hz are 60 setpoints
        check(refused > 30, f"only {refused} attitude setpoints were refused in 3 s")
        result = _status(flight).last_result
        check(result == ControlStatus.RESULT_NOT_READY, f"refused with result {result}, expected NOT_READY")
    finally:
        companion.stop_stream()
    check(_status(flight).in_control, f"the refusals ended the control; {companion.describe()}")
    # S-125: the companion disarms on the ground. A vehicle that stays
    # armed on the ground disarms by itself after DISARM_DELAY
    if flight.gcs.armed():
        check(companion.arm(False), "the companion could not disarm on the ground")
    wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")
    companion.wait_control(False, 3, ControlStatus.REASON_DISARMED)
    return f"{refused} setpoints refused, the vehicle stayed on the ground"


def mode_rule_on_the_ground(flight):
    """Owner ruling R2: on the ground the mode service accepts only the safety modes and GUIDED. Each other mode
    number, and the present mode, is refused (DENIED)."""
    companion = flight.companion
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")
    flight.gcs.set_mode(STABILIZE)
    wait_until(lambda: flight.gcs.mode() == STABILIZE, 3, "stabilize mode from the station")
    refused = 0
    for mode in range(0, LAST_MODE + 1):
        if mode in SAFETY_MODES or mode == GUIDED:
            continue
        before = refusals_before(flight)
        check(not companion.set_mode(mode), f"the mode service accepted mode {mode} on the ground")
        _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, f"mode {mode} on the ground")
        refused += 1
    stays_true(lambda: flight.gcs.mode() == STABILIZE, 2, "the refusals changed no mode")
    # SMART_RTL needs a stored path, which a vehicle on the ground does not have
    for mode in (LOITER, BRAKE, RTL, LAND, GUIDED):
        check(companion.set_mode(mode), f"the companion could not select mode {mode} on the ground")
        wait_until(lambda: flight.gcs.mode() == mode, 3, f"mode {mode} on the ground station")
    before = refusals_before(flight)
    check(not companion.set_mode(GUIDED), "a selection of the present mode was accepted")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "the present mode")
    check(not flight.gcs.armed(), "a mode selection armed the vehicle")
    return f"{refused} modes refused, 5 accepted"


def pilot_does_not_arm_in_the_guided_of_the_companion(flight):
    """Owner ruling R2: the sticks do not arm in a GUIDED that the companion selected: the pilot can think that he
    has the vehicle. When the station selected GUIDED the same sticks arm (positive control; GUID_OPTIONS bit 0
    permits it). The station arms also in the GUIDED of the companion: the scenario takeoff shows that."""
    companion = flight.companion
    # the companion selects GUIDED new: a selection of the present mode would be refused
    flight.gcs.set_mode(LOITER)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
    companion_selects_guided_on_the_ground(flight, GUIDED)
    flight.pilot.set(3, 1000)

    def sticks_arm(seconds):
        """The pilot holds the arm gesture. True if the vehicle armed"""
        flight.pilot.set(4, 2000)
        try:
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if flight.gcs.armed():
                    return True
                time.sleep(0.05)
            return False
        finally:
            flight.pilot.set(4, 1500)

    since = time.monotonic()
    # the vehicle needs the gesture for 2 s
    check(not sticks_arm(5), "the sticks armed the vehicle in the GUIDED of the companion")
    flight.gcs.wait_text(
        "Arm: Companion selected GUIDED", since, "the refusal of the arm by the sticks", timeout=3, at_start=True
    )
    stays_true(lambda: not flight.gcs.armed(), 2, "the vehicle stays disarmed")

    # the station selects GUIDED again: it is the owner of the mode, and the sticks arm
    flight.gcs.set_mode(LOITER)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
    flight.gcs.set_mode(GUIDED)
    wait_until(lambda: flight.gcs.mode() == GUIDED, 3, "guided mode from the station")
    wait_until(lambda: sticks_arm(5), 30, "the sticks to arm in the GUIDED of the station", period=1.0)
    companion.wait_control(True, 3)
    if flight.gcs.armed():
        check(companion.arm(False), "the companion could not disarm on the ground")
    wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")


@critical
def takeoff(flight):
    """The companion selects guided on the ground, the station arms, and the companion takes off.

    Owner rulings R2, S-125: on the ground the companion selects GUIDED, and
    only the pilot or the station arms. Armed in GUIDED, the companion is in
    control."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    companion_selects_guided_on_the_ground(flight, GUIDED)

    # arming is refused until the estimator and GPS are ready
    flight.gcs.arm(120)
    companion.wait_control(True, 3)

    check(companion.takeoff(TAKEOFF_ALT), f"take-off was refused; {companion.describe()}")
    wait_until(
        lambda: flight.gcs.local() is not None and flight.gcs.local().z < -(TAKEOFF_ALT - 1), 60, "take-off altitude"
    )
    # the pilot centres the throttle stick once airborne, so that a pilot mode holds height
    flight.pilot.set(3, 1500)
    _wait_stopped(flight)
    # nothing was streamed, so the watchdog must have stayed quiet
    check(_status(flight).in_control, f"the control ended during the take-off: {companion.describe()}")
    return f"reached {-flight.gcs.local().z:.1f} m"


def velocity_east_in_ros_axes(flight):
    """A velocity along ROS x (east) moves the vehicle east, not north."""
    companion = flight.companion
    companion.stream(companion.pub_traj, companion.trajectory(ENU, velocity=(3, 0, 0)))
    wait_until(lambda: flight.gcs.local().vy > 2.4, 10, "3 m/s east")
    local = flight.gcs.local()
    check(abs(local.vx) < 0.7, f"vehicle is also moving north/south at {local.vx:.2f} m/s")
    check(abs(local.vz) < 0.7, f"vehicle is climbing or descending at {local.vz:.2f} m/s")
    status = _status(flight)
    check(status.setpoint_type == ControlStatus.SETPOINT_VELOCITY, f"setpoint type reported as {status.setpoint_type}")
    stays_true(lambda: _status(flight).in_control, 2, "the companion stays in control while it streams")
    return f"vn={local.vx:.2f} ve={local.vy:.2f}"


def setpoint_timeout_holds(flight):
    """When the setpoint stream stops the vehicle stops and holds, and the companion stays in control (S-122)."""
    companion = flight.companion
    check(flight.gcs.speed() > 2, "vehicle was not moving at the start of the scenario")
    since = time.monotonic()
    companion.stop_stream()
    took = wait_hold(flight, since)
    check(took >= 0.3, f"hold was triggered after only {took:.2f}s, before the 0.5s timeout")
    stopped = _wait_stopped(flight)
    check(flight.gcs.mode() == GUIDED, f"mode changed to {flight.gcs.mode()}")
    check(flight.gcs.armed(), "vehicle disarmed")
    check(_status(flight).in_control, f"the hold ended the control; {companion.describe()}")
    return f"hold after {took:.2f}s, stopped {stopped:.1f}s later"


def setpoints_resume_after_hold(flight):
    """New setpoints take the vehicle straight out of the hold. The companion stayed in control."""
    companion = flight.companion
    accepted = _status(flight).accepted_count
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "2 m/s north")
    check(_status(flight).accepted_count > accepted, "no setpoint was counted as accepted")
    check(_status(flight).in_control, f"the companion is not in control; {companion.describe()}")
    stop_and_hold(flight)
    _wait_stopped(flight)


def invalid_setpoints_are_refused(flight):
    """Malformed setpoints never reach the flight controller and never wake the vehicle from a hold.

    Owner ruling S-122: the value checks come first (INVALID). There is no
    bad-data latch now: the refusals do not end the control, and they need
    no pace."""
    companion = flight.companion
    check(flight.gcs.speed() < 0.6, "scenario expects the vehicle to be holding")
    check(_status(flight).in_control, f"scenario expects the companion in control; {companion.describe()}")
    invalid = ControlStatus.RESULT_INVALID
    inf = float("inf")
    since = time.monotonic()

    cases = [
        ("trajectory with nothing commanded", companion.pub_traj, companion.trajectory(NED)),
        ("trajectory with infinite velocity", companion.pub_traj, companion.trajectory(NED, velocity=(inf, 0, 0))),
        (
            "trajectory with negative infinite position",
            companion.pub_traj,
            companion.trajectory(ENU, position=(0, -inf, 10)),
        ),
        ("trajectory with infinite yaw", companion.pub_traj, companion.trajectory(NED, velocity=(1, 0, 0), yaw=inf)),
        ("trajectory with unknown frame", companion.pub_traj, companion.trajectory(0, velocity=(1, 0, 0))),
        ("trajectory with a half filled velocity", companion.pub_traj, companion.trajectory(NED, velocity=(5, NAN, 0))),
        # Vortex F-19 (EC-17): the position is good, a part of the velocity is not a number
        (
            "trajectory with a position and a half filled velocity",
            companion.pub_traj,
            companion.trajectory(NED, position=(0, 0, -TAKEOFF_ALT), velocity=(1, NAN, 0)),
        ),
        ("cmd_vel with NaN", companion.pub_cmd_vel, companion.twist("map", (NAN, 1, 0))),
        ("cmd_vel with infinity", companion.pub_cmd_vel, companion.twist("map", (inf, 0, 0))),
        ("cmd_vel with infinite yaw rate", companion.pub_cmd_vel, companion.twist("map", (1, 0, 0), angular_z=inf)),
        ("cmd_vel in an unknown frame", companion.pub_cmd_vel, companion.twist("odom", (1, 0, 0))),
        (
            "attitude with thrust above 1",
            companion.pub_attitude,
            companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, use_thrust=True, thrust=1.5),
        ),
        (
            "attitude with negative thrust",
            companion.pub_attitude,
            companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, use_thrust=True, thrust=-0.1),
        ),
        (
            "attitude with a zero quaternion",
            companion.pub_attitude,
            companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, quaternion_wxyz=(0, 0, 0, 0)),
        ),
        (
            "attitude with a NaN quaternion",
            companion.pub_attitude,
            companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, quaternion_wxyz=(NAN, 0, 0, 0)),
        ),
        (
            "attitude with an unnormalised quaternion",
            companion.pub_attitude,
            companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, quaternion_wxyz=(5, 0, 0, 0)),
        ),
        (
            "attitude with NaN climb rate",
            companion.pub_attitude,
            companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, climb_rate=NAN),
        ),
        (
            "attitude with infinite body rate",
            companion.pub_attitude,
            companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, body_rates=(inf, 0, 0), use_body_rates=True),
        ),
        ("attitude with unknown frame", companion.pub_attitude, companion.attitude(9)),
    ]
    start = flight.gcs.local()
    for description, publisher, message in cases:
        expect_refused(flight, lambda p=publisher, m=message: p.publish(m), invalid, description)
        check(_status(flight).in_control, f"{description} ended the control")
        check(flight.gcs.speed() < 0.6, f"{description} moved the vehicle")

    end = flight.gcs.local()
    drift = math.sqrt((end.x - start.x) ** 2 + (end.y - start.y) ** 2 + (end.z - start.z) ** 2)
    check(drift < 1.0, f"vehicle moved {drift:.2f} m while only invalid setpoints were sent")
    check(not flight.gcs.saw_text("companion lost", since), "the invalid setpoints gave the loss action")
    return f"{len(cases)} malformed setpoints refused with no pace, drift {drift:.2f} m"


def position_target_is_flown_without_a_stream(flight):
    """A position target is sent once and flown to completion with no watchdog trip."""
    companion = flight.companion
    start = flight.gcs.local()
    since = time.monotonic()
    # 15 m east and 10 m north of here at the same height, in ROS axes
    target_enu = (start.y + 15, start.x + 10, -start.z)
    message = companion.trajectory(ENU, position=target_enu)
    for _ in range(3):
        companion.pub_traj.publish(message)
        time.sleep(0.05)

    def arrived():
        local = flight.gcs.local()
        return local is not None and math.hypot(local.x - (start.x + 10), local.y - (start.y + 15)) < 1.5

    took = wait_until(arrived, 40, "arrival at the position target")
    status = _status(flight)
    check(status.in_control, f"the control ended on a position target: {companion.describe()}")
    check(not flight.gcs.saw_text(HOLD_TEXT, since), "the setpoint watchdog tripped on a position target")
    check(
        status.setpoint_type == ControlStatus.SETPOINT_LOCAL_POSITION,
        f"setpoint type reported as {status.setpoint_type}",
    )
    check(abs(flight.gcs.local().z - start.z) < 1.5, "altitude changed during the position move")
    return f"arrived in {took:.1f}s"


def trajectory_with_yaw(flight):
    """Position, velocity and heading together; the heading is honoured in ROS axes."""
    companion = flight.companion
    start = flight.gcs.local()
    # hold this spot and face west: in ROS axes that is a yaw of pi
    target_enu = (start.y, start.x, -start.z)
    companion.stream(
        companion.pub_traj, companion.trajectory(ENU, position=target_enu, velocity=(0, 0, 0), yaw=math.pi)
    )

    def facing_west():
        yaw = flight.gcs.yaw()
        return yaw is not None and abs(abs(yaw) - math.pi / 2) < 0.15 and yaw < 0

    wait_until(facing_west, 20, "vehicle to face west")
    check(
        _status(flight).setpoint_type == ControlStatus.SETPOINT_TRAJECTORY, "setpoint type not reported as trajectory"
    )
    local = flight.gcs.local()
    check(math.hypot(local.x - start.x, local.y - start.y) < 1.5, "vehicle left its position while turning")

    # then face north again using a NED heading
    target_ned = (start.x, start.y, start.z)
    companion.stream(companion.pub_traj, companion.trajectory(NED, position=target_ned, velocity=(0, 0, 0), yaw=0.0))
    wait_until(lambda: abs(flight.gcs.yaw()) < 0.15, 20, "vehicle to face north")
    stop_and_hold(flight)


def acceleration_setpoint(flight):
    """An acceleration setpoint accelerates the vehicle in the commanded direction."""
    companion = flight.companion
    companion.stream(companion.pub_traj, companion.trajectory(NED, acceleration=(0, -1.0, 0)))
    wait_until(lambda: flight.gcs.local().vy < -1.5, 10, "westward speed from a westward acceleration")
    check(
        _status(flight).setpoint_type == ControlStatus.SETPOINT_ACCELERATION,
        "setpoint type not reported as acceleration",
    )
    stop_and_hold(flight)
    _wait_stopped(flight)


def attitude_setpoint_pitches_forward(flight):
    """An attitude setpoint with a climb rate of zero flies forward at a constant height."""
    companion = flight.companion
    start = flight.gcs.local()
    # nose down 10 degrees, facing north
    quaternion = quaternion_from_euler(0, math.radians(-10), 0)
    companion.stream(
        companion.pub_attitude, companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, quaternion_wxyz=quaternion)
    )
    wait_until(lambda: flight.gcs.local().vx > 2.0, 10, "forward speed from a nose down attitude")
    attitude = flight.gcs.get("ATTITUDE")
    check(abs(math.degrees(attitude.pitch) + 10) < 3, f"pitch is {math.degrees(attitude.pitch):.1f} deg, expected -10")
    check(abs(flight.gcs.local().z - start.z) < 2.0, "altitude was not held with a climb rate of zero")
    check(_status(flight).setpoint_type == ControlStatus.SETPOINT_ATTITUDE, "setpoint type not reported as attitude")

    stop_and_hold(flight)
    _wait_stopped(flight)
    check(flight.gcs.mode() == GUIDED, "mode changed")


def attitude_setpoint_in_ros_axes(flight):
    """An attitude sent in ROS axes rolls the vehicle the right way."""
    companion = flight.companion
    # In ROS axes: facing north is a yaw of +90 degrees, and a positive
    # rotation about the forward axis is right side down, as in ArduPilot.
    quaternion = quaternion_from_euler(math.radians(10), 0, math.pi / 2)
    companion.stream(
        companion.pub_attitude, companion.attitude(AttitudeSetpoint.FRAME_ENU_FLU, quaternion_wxyz=quaternion)
    )
    wait_until(lambda: flight.gcs.local().vy > 2.0, 10, "eastward speed from rolling right while facing north")
    attitude = flight.gcs.get("ATTITUDE")
    check(abs(math.degrees(attitude.roll) - 10) < 3, f"roll is {math.degrees(attitude.roll):.1f} deg, expected +10")
    check(abs(attitude.yaw) < 0.2, f"yaw is {math.degrees(attitude.yaw):.1f} deg, expected north")
    stop_and_hold(flight)
    _wait_stopped(flight)


def body_rate_setpoint_yaws(flight):
    """A body rate setpoint turns the vehicle at the commanded rate."""
    companion = flight.companion
    start_yaw = flight.gcs.yaw()
    rate = 0.6
    companion.stream(
        companion.pub_attitude,
        companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, body_rates=(0, 0, rate), use_body_rates=True),
    )
    time.sleep(3.0)
    check(_status(flight).setpoint_type == ControlStatus.SETPOINT_BODY_RATE, "setpoint type not reported as body rate")
    turned = (flight.gcs.yaw() - start_yaw + math.pi) % (2 * math.pi) - math.pi
    stop_and_hold(flight)
    check(1.0 < turned < 2.6, f"turned {turned:.2f} rad in 3 s at {rate} rad/s, expected about 1.8 clockwise")
    _wait_stopped(flight)
    return f"turned {math.degrees(turned):.0f} deg clockwise"


def thrust_setpoint_climbs(flight):
    """Level attitude with high thrust climbs; the vehicle recovers to a hold afterwards."""
    companion = flight.companion
    start = flight.gcs.local()
    companion.stream(
        companion.pub_attitude,
        companion.attitude(AttitudeSetpoint.FRAME_NED_FRD, use_thrust=True, thrust=0.75),
    )
    wait_until(lambda: flight.gcs.local().vz < -1.0, 6, "climb from high thrust")
    stop_and_hold(flight)
    _wait_stopped(flight, timeout=15)
    check(flight.gcs.local().z < start.z, "vehicle did not gain height")


def cmd_vel_body_frame(flight):
    """cmd_vel in base_link: +y is left, as ROS defines it."""
    companion = flight.companion
    wait_until(lambda: abs(flight.gcs.yaw()) < 3.2, 1, "attitude")
    yaw = flight.gcs.yaw()
    companion.stream(companion.pub_cmd_vel, companion.twist("base_link", (0, 2, 0)))

    def moving_left():
        local = flight.gcs.local()
        # velocity along the vehicle's left axis
        left = local.vx * math.sin(yaw) - local.vy * math.cos(yaw)
        return left > 1.5

    wait_until(moving_left, 10, "2 m/s to the vehicle's left")
    stop_and_hold(flight)
    _wait_stopped(flight)


def body_velocity_keeps_the_height(flight):
    """Vortex F-19 (EC-08): a velocity along the nose in base_link gives no climb and no descent.

    The frame turns by the yaw angle only. The vehicle flies forward with
    the nose down, then back with the nose up, and ends near its start."""
    companion = flight.companion
    _ensure_control(flight)
    start = flight.gcs.local()

    def level():
        local = flight.gcs.local()
        return local is not None and abs(local.z - start.z) < 1.0 and abs(local.vz) < 0.5

    stopped_at = None
    try:
        companion.stream(companion.pub_cmd_vel, companion.twist("base_link", (6, 0, 0)))
        wait_until(lambda: flight.gcs.ground_speed() > 4.5, 10, "forward speed from a body-frame velocity")
        # the vehicle is tilted forward for all of this time
        stays_true(level, 5, "vehicle keeps its height while it flies forward", period=0.1)
        companion.stream(companion.pub_cmd_vel, companion.twist("base_link", (-6, 0, 0)))
        wait_until(lambda: flight.gcs.ground_speed() < 1.5, 10, "vehicle to slow for the change of direction")
        wait_until(lambda: flight.gcs.ground_speed() > 4.5, 10, "backward speed from a body-frame velocity")
        stays_true(level, 5, "vehicle keeps its height while it flies backward", period=0.1)
        change = abs(flight.gcs.local().z - start.z)
    finally:
        stopped_at = time.monotonic()
        companion.stop_stream()
    wait_hold(flight, stopped_at)
    _wait_stopped(flight)
    return f"height changed by {change:.2f} m in two runs of 5 s at 6 m/s"


def attitude_setpoint_envelope(flight):
    """Vortex F-19 (EC-09): an attitude setpoint outside the envelope of the vehicle is refused."""
    companion = flight.companion
    frame = AttitudeSetpoint.FRAME_NED_FRD
    lean = quaternion_from_euler(math.radians(60), 0, 0)
    cases = [
        ("a lean angle of 60 deg", companion.attitude(frame, quaternion_wxyz=lean)),
        ("a roll rate of 10 rad/s", companion.attitude(frame, body_rates=(10, 0, 0), use_body_rates=True)),
        ("a thrust of 0.02", companion.attitude(frame, use_thrust=True, thrust=0.02)),
        ("a thrust of 0.95", companion.attitude(frame, use_thrust=True, thrust=0.95)),
        ("a climb rate of 20 m/s", companion.attitude(frame, climb_rate=20)),
    ]
    # The vehicle must be level before the first setpoint. The speed below 0.5 m/s of _wait_stopped() does not show
    # that: the vehicle still brakes. A tilt of 5.2 deg is a braking acceleration of g * tan(5.2 deg) = 0.9 m/s/s, and
    # with it the last 0.5 m/s take about 0.5 s
    wait_until(lambda: _tilt_deg(flight) < 2 and flight.gcs.speed() < 0.3, 10, "a level and stopped vehicle")
    refusals_before(flight)
    accepted = _status(flight).accepted_count
    start = flight.gcs.local()
    for description, message in cases:
        expect_refused(
            flight, lambda m=message: companion.pub_attitude.publish(m), ControlStatus.RESULT_INVALID, description
        )
        check(_status(flight).accepted_count == accepted, f"{description} was accepted")
        check(_tilt_deg(flight) < 5, f"{description} tilted the vehicle by {_tilt_deg(flight):.1f} deg")
    stays_true(lambda: _tilt_deg(flight) < 5 and flight.gcs.speed() < 0.6, 2, "vehicle stays level and stopped")
    check(abs(flight.gcs.local().z - start.z) < 1.0, "the refused setpoints changed the height")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "the refused setpoints changed the vehicle state")
    return f"{len(cases)} setpoints outside the envelope refused"


def velocity_above_the_vehicle_limit_is_refused(flight):
    """Vortex F-19 (EC-14): a velocity above the speed limits of the vehicle is refused, in each frame."""
    companion = flight.companion
    invalid = ControlStatus.RESULT_INVALID
    # 60 m/s is above the speed of the vehicle and below the 1000 m/s of the value check
    cases = [
        ("a trajectory velocity of 60 m/s", companion.pub_traj, companion.trajectory(NED, velocity=(60, 0, 0))),
        ("a climb of 30 m/s", companion.pub_traj, companion.trajectory(NED, velocity=(0, 0, -30))),
        ("cmd_vel of 60 m/s in map", companion.pub_cmd_vel, companion.twist("map", (60, 0, 0))),
        ("cmd_vel of 60 m/s in base_link", companion.pub_cmd_vel, companion.twist("base_link", (60, 0, 0))),
    ]
    for description, publisher, message in cases:
        expect_refused(flight, lambda p=publisher, m=message: p.publish(m), invalid, description)
        check(flight.gcs.speed() < 0.6, f"{description} moved the vehicle")
    stays_true(lambda: flight.gcs.speed() < 0.6, 2, "vehicle does not move")


def position_target_below_the_floor_is_refused(flight):
    """Vortex F-19 (S-102, EC-14): a position target below the altitude floor of the companion is refused."""
    companion = flight.companion
    here = flight.gcs.local()
    check(-here.z > 8.0, f"scenario expects the vehicle above 8 m, it is at {-here.z:.1f} m")
    # 1 m below the take-off point: 3 m below the default floor (DDS_ALT_MIN 2)
    low = companion.trajectory(NED, position=(here.x, here.y, 1.0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(low), ControlStatus.RESULT_INVALID, "a target below the floor"
    )
    stays_true(lambda: -flight.gcs.local().z > 8.0, 3, "vehicle keeps its height")


def takeoff_is_refused_in_flight(flight):
    """Vortex F-19 (EC-02): the take-off service refuses a vehicle that flies. It gave a descent before F-19."""
    companion = flight.companion
    _ensure_control(flight)
    start = flight.gcs.local()
    before = refusals_before(flight)
    check(not companion.takeoff(5), "take-off was accepted in flight")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "the take-off in flight")
    stays_true(
        lambda: abs(flight.gcs.local().z - start.z) < 0.5, 5, "vehicle keeps its height after the refused take-off"
    )


def arm_and_disarm_are_refused_in_flight(flight):
    """Owner ruling S-125: in flight the companion can neither arm nor disarm.

    The arm is always DENIED. The disarm is accepted only on the ground,
    and it is never forced. The refusals do not end the control."""
    companion = flight.companion
    _ensure_control(flight)
    before = refusals_before(flight)
    check(not companion.arm(True), "the arm service accepted an arm in flight")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "an arm in flight")
    before = refusals_before(flight)
    check(not companion.arm(False), "the companion disarmed the vehicle in flight")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "a disarm in flight")
    stays_true(
        lambda: flight.gcs.armed() and flight.gcs.mode() == GUIDED and _status(flight).in_control,
        2,
        "vehicle stays armed in guided with the companion in control",
    )


def mode_service_in_flight_accepts_only_safety_modes(flight):
    """Owner ruling R2: in flight the mode service refuses each mode that is not a safety mode.

    GUIDED and AUTO are refused too: in flight only the pilot or the station
    selects them. A safety mode that the operator stops with
    FLTMODE_GCSBLOCK is refused also."""
    _ensure_control(flight)
    result = check_mode_rule_in_flight(flight, GUIDED, SAFETY_MODES)
    # bit 5: LOITER. The next scenario selects it with no block
    check_mode_block(flight, 1 << 5, LOITER)
    return f"{result}; LOITER refused with FLTMODE_GCSBLOCK"


def companion_selects_a_safety_mode_in_flight(flight):
    """Owner rulings S-122, R2: the companion selects LOITER in flight. That ends its control with the
    reason COMPANION_MODE_CHANGE. It cannot select GUIDED again: it asks, and the station gives the control
    back with a choice of GUIDED (S-123)."""
    companion = flight.companion
    _ensure_control(flight)
    check(companion.set_mode(LOITER), f"the mode service refused LOITER in flight; {companion.describe()}")
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")
    companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)
    # the vehicle can still brake here if the scenario before this one failed in a movement
    _wait_stopped(flight)

    velocity = companion.trajectory(NED, velocity=(2, 0, 0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NOT_READY, "a velocity in LOITER"
    )
    before = refusals_before(flight)
    check(not companion.set_mode(GUIDED), "the companion selected GUIDED in flight")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "GUIDED from the companion in flight")
    stays_true(
        lambda: flight.gcs.mode() == LOITER and flight.gcs.speed() < 0.6, 2, "vehicle loiters where it was"
    )

    # R2: the present mode is a safety mode of the companion itself, so it can select a different one
    check(companion.set_mode(BRAKE), "the companion could not change its own LOITER to BRAKE")
    wait_until(lambda: flight.gcs.mode() == BRAKE, 3, "brake mode on the ground station")
    # the station selects LOITER: now the mode is not the mode of the companion
    flight.gcs.set_mode(LOITER)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
    safety_modes_are_refused(flight, SAFETY_MODES, "the station")

    took = station_gives_control(flight, GUIDED)
    return f"control again {took:.2f}s after the station selected GUIDED"


def loiter_of_the_companion_ignores_the_stick(flight):
    """Owner ruling 2026-12-25: after the companion selected LOITER, the throttle stick has no effect until it was in the
    middle one time. A low stick, a high stick, and no RC input with a low stick. Then the middle and low: the vehicle
    goes down. A stick with its effect gives 2.5 m/s (PILOT_SPD_UP), so 5 s give more than 5 m."""
    companion = flight.companion
    text = "Throttle ignored: move the stick to the middle"

    def height():
        return -flight.gcs.local().z

    def select_loiter(throttle):
        _ensure_control(flight)
        flight.pilot.set(3, throttle)
        # The RC input is slower than the mode service. If LOITER comes first, the vehicle sees the old stick in the
        # middle, and the new stick then acts correctly
        wait_until(lambda: abs((flight.gcs.rc(3) or 0) - throttle) < 5, 3, f"the stick {throttle} on the vehicle")
        _wait_stopped(flight)
        check(companion.set_mode(LOITER), f"the mode service refused LOITER in flight; {companion.describe()}")
        wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")

    def holds(what):
        start = height()
        stays_true(lambda: abs(height() - start) < 1.0, 5, f"the vehicle holds its height with {what}")

    try:
        select_loiter(1900)
        holds("a high stick")
        station_gives_control(flight, GUIDED)

        flight.pilot.set(3, 1000)
        select_loiter(1000)
        # FS_THR_ENABLE is 0 in this flight: the vehicle keeps the last value of the stick
        flight.gcs.param_set("SIM_RC_FAIL", 1)
        holds("no RC input")
        flight.gcs.param_set("SIM_RC_FAIL", 0)
        station_gives_control(flight, GUIDED)

        since = time.monotonic()
        select_loiter(1000)
        holds("a low stick")
        flight.gcs.wait_text(text, since, "the text for the pilot")
        flight.pilot.set(3, 1500)
        time.sleep(0.5)
        start = height()
        flight.pilot.set(3, 1300)
        took = wait_until(lambda: height() < start - 1.5, 10, "the vehicle to go down with the stick")
        # the next scenarios need the height
        flight.pilot.set(3, 1700)
        wait_until(lambda: height() > start, 20, "the vehicle to climb with the stick")
    finally:
        flight.pilot.set(3, 1500)
        flight.gcs.param_set("SIM_RC_FAIL", 0)
    station_gives_control(flight, GUIDED)
    return f"1.5 m down in {took:.1f}s after the stick was in the middle"


def vehicle_commands(flight):
    """The command service answers every command with a result code.

    Vortex F-19 (EC-03, A-53): the set-home part is inverted by design.
    Before F-19 the companion could move home in flight. Now it never can:
    set_home_is_refused_on_the_ground has the disarmed case."""
    companion = flight.companion
    request = VehicleCommand.Request
    denied = ControlStatus.RESULT_DENIED
    _ensure_control(flight)

    response = companion.command(request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")
    # the height above home is the proof below, so the vehicle must not climb after the scenario before this one
    _wait_stopped(flight)

    # inverted by design (EC-03, A-53): home is the centre of the fences and the
    # return point. The proof is the height above home from the vehicle
    position = flight.gcs.get("GLOBAL_POSITION_INT")
    check(position is not None, "no global position from the vehicle")
    height = position.relative_alt / 1000.0
    check(height > 5.0, f"scenario expects the vehicle more than 5 m above home, it is at {height:.1f} m")
    _refused_command(flight, denied, "set home to the current location in flight", request.CMD_SET_HOME, param1=1)
    _refused_command(
        flight,
        denied,
        "set home to a location in flight",
        request.CMD_SET_HOME,
        latitude=position.lat / 1e7,
        longitude=position.lon / 1e7,
        altitude=position.alt / 1000.0,
    )
    stays_true(lambda: abs((_relative_alt(flight) or 0) - height) < 1.0, 2, "home stays where it was")

    # only the station writes the fence (R1): the companion sets it neither to off nor to on
    _refused_command(flight, denied, "fence disable", request.CMD_FENCE_ENABLE, param1=0)
    _refused_command(flight, denied, "fence enable", request.CMD_FENCE_ENABLE, param1=1)
    stays_true(lambda: flight.gcs.fence_enabled() is not False, 2, "the refused command does not switch the fence off")
    # a position target outside the operator's fence is refused
    here = flight.gcs.local()
    outside = companion.trajectory(NED, position=(here.x + 5000, here.y, here.z))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(outside), ControlStatus.RESULT_DENIED, "target outside the fence"
    )

    _refused_command(flight, ControlStatus.RESULT_UNSUPPORTED, "an unknown command", 99)
    _refused_command(flight, ControlStatus.RESULT_INVALID, "a NaN parameter", request.CMD_HOLD, param1=float("nan"))
    # a segment command on a vehicle that has no companion segment (S-106)
    _refused_command(flight, ControlStatus.RESULT_NOT_READY, "end segment on a Copter", request.CMD_END_SEGMENT)
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "commands changed the vehicle state")
    check(_status(flight).in_control, f"the refusals ended the control; {companion.describe()}")


def a_burst_of_requests_is_all_answered(flight):
    """Service requests sent back to back, on top of the telemetry, each get their answer.

    Owner ruling S-126: a control request changes no state. In the burst
    only a request 10 s or more after the last text sends a text
    (ACCEPTED); each other request gets TEMPORARILY_REJECTED. Each response
    gives in_control true: the companion stays in control in GUIDED."""
    companion = flight.companion
    _ensure_control(flight)
    # One call at a time, as a companion makes them.  Overlapping calls on one
    # rclpy client from several threads lose about one response in 150 on the
    # client's side: the agent's log shows the autopilot answering every one.
    total = 300
    since = time.monotonic()
    results = {0: 0, 1: 0}
    for number in range(total):
        try:
            response = companion.request_control()
        except CheckFailed as error:
            raise CheckFailed(f"request {number + 1} of {total}: {error}") from None
        check(response.result in results, f"request {number + 1} of {total} gave the result {response.result}")
        check(response.in_control, f"request {number + 1} of {total} gave in_control false; {companion.describe()}")
        results[response.result] += 1
    took = time.monotonic() - since
    # at most one text in each 10 s
    allowed = int(took // 10) + 1
    check(results[0] <= allowed, f"{results[0]} requests sent the text in {took:.1f}s, at most {allowed} expected")
    time.sleep(1.0)
    texts = flight.gcs.count_text(REQUEST_TEXT, since)
    check(texts <= results[0], f"the stations got {texts} texts for {results[0]} accepted requests")
    check(not flight.gcs.saw_text("service reply dropped", since), "the autopilot reported a dropped reply")
    delayed = flight.gcs.count_text("service reply delayed", since)
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "the burst disturbed the flight")
    check(_status(flight).in_control, f"the burst ended the control; {companion.describe()}")
    return (
        f"{total} requests answered in {took:.1f}s ({results[0]} sent the text, {results[1]} too soon); "
        f"{delayed} replies had to wait for room in the output stream"
    )


def servo_command_is_limited_to_the_allowed_mask(flight):
    """Servo outputs can only be driven when allowed, and never when they fly the vehicle.

    A request below SERVO9_MIN or above SERVO9_MAX gives the limit of the
    output. The limits are 1200 and 1800, and not the default of 1100 and
    1900: only the parameters can give these values."""
    companion = flight.companion
    request = VehicleCommand.Request
    denied = ControlStatus.RESULT_DENIED

    _refused_command(flight, denied, "a servo outside the mask", request.CMD_SET_SERVO, param1=9, param2=1700)

    # the operator allows channel 9 and, by mistake, motor channel 1
    flight.gcs.param_set("DDS_SERVO_MASK", (1 << 8) | (1 << 0))
    limits = {name: flight.gcs.param_get(name) for name in ("SERVO9_MIN", "SERVO9_MAX")}
    try:
        flight.gcs.param_set("SERVO9_MIN", 1200)
        flight.gcs.param_set("SERVO9_MAX", 1800)
        response = companion.command(request.CMD_SET_SERVO, param1=9, param2=1700)
        check(response.accepted, f"allowed servo refused with result {response.result}")
        wait_until(lambda: flight.gcs.get("SERVO_OUTPUT_RAW").servo9_raw == 1700, 5, "servo 9 output of 1700")

        for wanted, limit in ((0, 1200), (9000, 1800)):
            response = companion.command(request.CMD_SET_SERVO, param1=9, param2=wanted)
            check(response.accepted, f"a PWM of {wanted} was refused instead of limited")
            wait_until(
                lambda: flight.gcs.get("SERVO_OUTPUT_RAW").servo9_raw == limit, 5, f"servo 9 output limited to {limit}"
            )

        _refused_command(flight, denied, "a motor output", request.CMD_SET_SERVO, param1=1, param2=1900)
        _refused_command(flight, denied, "a servo outside the mask", request.CMD_SET_SERVO, param1=12, param2=1500)
        for channel in (0, -3, 200, float("nan")):
            _refused_command(
                flight,
                ControlStatus.RESULT_INVALID,
                f"servo channel {channel}",
                request.CMD_SET_SERVO,
                param1=channel,
                param2=1500,
            )
    finally:
        flight.gcs.param_set("DDS_SERVO_MASK", 0)
        for name, value in limits.items():
            flight.gcs.param_set(name, value)
    check(flight.gcs.armed() and flight.gcs.mode() == GUIDED, "servo commands disturbed the flight")
    check(_status(flight).in_control, f"the refusals ended the control; {companion.describe()}")


def pilot_mode_switch_takes_control(flight):
    """The pilot's mode switch takes the vehicle away from the companion at once (S-122).

    The stream that continues is refused (NOT_READY). The companion cannot
    select GUIDED or a safety mode in the mode of the pilot (R2). A control request only sends a text:
    it changes no mode (S-126)."""
    companion = flight.companion
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")

    flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
    took = companion.wait_control(False, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")

    # the companion is still sending, and must now be ignored. 30 setpoints
    # at 20 Hz take 1.5 s
    before = _rejected(flight)
    wait_until(lambda: _rejected(flight) > before + 30, 4, "30 setpoints to be refused after the pilot took over")
    result = _status(flight).last_result
    check(result == ControlStatus.RESULT_NOT_READY, f"the stream was refused with result {result}, expected NOT_READY")
    stays_true(lambda: flight.gcs.mode() == LOITER, 2, "vehicle stays in the pilot's mode")
    check(not companion.set_mode(GUIDED), "companion could select GUIDED after the pilot took over")
    companion.stop_stream()
    safety_modes_are_refused(flight, SAFETY_MODES, "the pilot")
    _wait_stopped(flight)
    response = companion.request_control()
    check(not response.in_control, f"the request gave the control; {companion.describe()}")
    stays_true(lambda: flight.gcs.mode() == LOITER, 1, "a request changes no mode")
    return f"control ended {took:.2f}s after the switch"


def pilot_mode_switch_gives_control(flight):
    """Owner ruling S-123: the pilot gives the control with the mode switch at GUIDED, and takes it back
    with the switch at another mode.

    Before S-122 a selection of GUIDED by the pilot took the vehicle from the
    companion (EC-12, decision C-5). Now GUIDED is the control of the
    companion: inverted by design."""
    companion = flight.companion
    check(flight.gcs.mode() == LOITER, f"scenario expects the mode LOITER of the pilot, the mode is {flight.gcs.mode()}")
    check(not _status(flight).in_control, f"scenario expects no control; {companion.describe()}")
    companion.heartbeat_enabled = True
    companion.request_control()
    try:
        selected = time.monotonic()
        flight.pilot.set(MODE_CHANNEL, PWM_GUIDED)
        companion.wait_control(True, 2)
        given = time.monotonic() - selected
        wait_until(lambda: flight.gcs.mode() == GUIDED, 3, "guided mode on the ground station")
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(-2, 0, 0)))
        wait_until(lambda: flight.gcs.local().vx < -1.5, 10, "vehicle under companion control")

        # the pilot moves the switch away from GUIDED: the control ends
        flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
        taken = companion.wait_control(False, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
        wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")
        before = _rejected(flight)
        wait_until(lambda: _rejected(flight) > before + 10, 3, "the stream to be refused after the switch")
        result = _status(flight).last_result
        check(result == ControlStatus.RESULT_NOT_READY, f"the stream was refused with result {result}")
    finally:
        companion.stop_stream()
        # the pilot keeps the switch at LOITER
        flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
    _wait_stopped(flight)
    return f"control {given:.2f}s after the switch to GUIDED, ended {taken:.2f}s after the switch to LOITER"


def ground_station_mode_change_takes_control(flight):
    """A mode change from the ground station takes the vehicle away from the companion (S-122).

    The reason is PILOT_MODE_CHANGE: the pilot and the station are people."""
    companion = flight.companion
    _ensure_control(flight)
    flight.gcs.set_mode(LOITER)
    companion.wait_control(False, 3, ControlStatus.REASON_PILOT_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")


def not_in_control_refuses_the_companion(flight):
    """Owner rulings S-122, S-126, R2: after a mode selection of the station in flight the companion is not
    in control. The request sends the text to the stations, at most one time in 10 s. GUIDED from the
    companion is refused (DENIED), and each setpoint and each flight command gets NOT_READY.

    Before S-122 this state had the name "pilot has control", with a
    waiting request and a session number."""
    companion = flight.companion
    check(flight.gcs.mode() == LOITER, f"scenario expects the mode LOITER of the station, the mode is {flight.gcs.mode()}")
    check(not _status(flight).in_control, f"scenario expects no control; {companion.describe()}")
    took = check_control_request_text(flight)

    request = VehicleCommand.Request
    not_ready = ControlStatus.RESULT_NOT_READY
    before = refusals_before(flight)
    check(not companion.set_mode(GUIDED), "the mode service accepted GUIDED with no control in flight")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "GUIDED from the companion")
    for command in (request.CMD_HOLD, request.CMD_END_SEGMENT):
        _refused_command(flight, not_ready, f"command {command} with no control", command)
    # R2: the commands with a safety mode have the rule of the mode service
    for command in (request.CMD_RTL, request.CMD_LAND):
        _refused_command(flight, ControlStatus.RESULT_DENIED, f"command {command} with no control", command)
    before = refusals_before(flight)
    check(not companion.takeoff(5), "the take-off service was accepted with no control")
    _expect_last_result(flight, before, not_ready, "the take-off with no control")
    velocity = companion.trajectory(NED, velocity=(2, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(velocity), not_ready, "a velocity setpoint")
    stays_true(
        lambda: flight.gcs.mode() == LOITER and flight.gcs.speed() < 0.6, 2, "the vehicle obeys the station"
    )
    check(not _status(flight).in_control, f"the refusals gave the control; {companion.describe()}")
    return f"text {took:.1f}s after the first request; each command refused"


def station_guided_gives_control(flight):
    """Owner ruling S-123: the station shows the request to the pilot, the pilot confirms, and the station
    selects GUIDED. The companion is in control at once and flies. Its heartbeats keep the control."""
    companion = flight.companion
    check(not _status(flight).in_control, f"scenario expects no control; {companion.describe()}")
    selected = time.monotonic()
    flight.gcs.set_mode(GUIDED)
    companion.wait_control(True, 2)
    took = time.monotonic() - selected
    wait_until(lambda: flight.gcs.mode() == GUIDED, 3, "guided mode on the ground station")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control after the choice of GUIDED")
    stop_and_hold(flight)
    _wait_stopped(flight)
    # longer than the heartbeat time limit (DDS_HB_TIMEOUT 5000)
    stays_true(lambda: _status(flight).in_control, 6, "the heartbeats keep the control")
    return f"in control {took:.2f}s after the station selected GUIDED"


def station_guided_again_keeps_control(flight):
    """Owner ruling S-122: the mode is the authority. The station selects GUIDED while the companion flies
    in GUIDED: no mode changes, and the companion stays in control.

    Inverted by design: before S-122 this selection took the vehicle from
    the companion (EC-12, decision C-5)."""
    companion = flight.companion
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")
    flight.gcs.set_mode(GUIDED)
    stays_true(lambda: _status(flight).in_control, 3, "the companion stays in control")
    check(flight.gcs.local().vy > 1.5, "the vehicle stopped following the companion")
    stop_and_hold(flight)
    _wait_stopped(flight)


def station_target_takes_control(flight):
    """Owner ruling 2026-12-25: a guided target of the station ends the control of the companion, and the vehicle flies
    to it (check_station_target_takes_control). A yaw command of the station is no target: the control stays.

    Inverted by design: before this ruling the next setpoint of the
    companion replaced the target of the station (S-122)."""
    companion = flight.companion
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")
    flight.gcs.send_condition_yaw(0)
    stays_true(lambda: _status(flight).in_control, 2, "the control after a yaw command of the station")
    check(flight.gcs.local().vy > 1.5, "the vehicle stopped following the companion")
    companion.stop_stream()
    _wait_stopped(flight)

    # 2 m/s east: the vehicle needs less than 1 m to stop, and 3 m is far from the 30 m of the station
    took = check_station_target_takes_control(
        flight, GUIDED, SAFETY_MODES, companion.trajectory(NED, velocity=(0, 2, 0)), 30, 3, 40
    )
    _wait_stopped(flight)
    return f"30 m to the target of the station in {took:.1f}s against a stream of 20 Hz"


def station_targets_and_pause_end_control(flight):
    """Owner ruling 2026-12-25: a velocity, a "fly to here" and a pause of the station each end the control. After the
    pause the vehicle stays at its place. GUIDED of the station gives the control back each time, and the first
    setpoint of the companion also ends the pause."""
    companion = flight.companion
    velocity = companion.trajectory(NED, velocity=(0, 2, 0))
    for what, send in (
        ("a velocity", lambda: flight.gcs.send_guided_velocity(0, 0, 0)),
        ("a fly to here", flight.gcs.send_fly_to_here),
        ("a pause", flight.gcs.send_pause),
    ):
        _ensure_control(flight)
        companion.stream(companion.pub_traj, velocity)
        wait_until(lambda: flight.gcs.local().vy > 1.5, 10, f"vehicle under companion control before {what}")
        station_target_ends_control(flight, send)
        _wait_stopped(flight)
        # the stream has 2 m/s east
        stays_true(lambda: flight.gcs.local().vy < 1.0, 2, f"the vehicle does not follow the companion after {what}")
        companion.stop_stream()
        time.sleep(0.3)
        station_gives_control(flight, GUIDED, ask=False)
    companion.stream(companion.pub_traj, velocity)
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "the vehicle under companion control after the pause")
    stop_and_hold(flight)
    _wait_stopped(flight)


def station_target_stays_when_the_stream_ends(flight):
    """The companion streams a velocity and stops its stream, and the station sends a "go to" (DO_REPOSITION). The
    vehicle flies to the target of the station: the watchdog of the stream does not stop it.

    The watchdog holds the vehicle `DDS_SP_TIMEOUT` (0.5 s) after the last
    setpoint. The target of the station also ends the control (owner ruling
    2026-12-25), so the station gives the control back before the positive
    control."""
    companion = flight.companion
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")
    timeout = flight.gcs.param_get("DDS_SP_TIMEOUT") * 0.001
    since = time.monotonic()
    companion.stop_stream()
    # a setpoint that is on its way arrives before the target
    time.sleep(0.15)
    start = flight.gcs.local().x
    flight.gcs.send_reposition(north_m=30)
    sent = time.monotonic() - since
    check(sent < timeout, f"test error: the target went out {sent:.2f}s after the stream, the watchdog has {timeout}s")
    wait_until(lambda: flight.gcs.local().x - start > 27, 40, "the vehicle to reach the target of the station")
    took = time.monotonic() - since
    check(took > timeout + 2, f"the flight took only {took:.2f}s: it does not show the end of the watchdog")
    check(not flight.gcs.saw_text(HOLD_TEXT, since), "the watchdog of the stream held the vehicle")
    _wait_stopped(flight)
    companion.wait_control(False, 1, ControlStatus.REASON_OTHER_TARGET)

    # positive control: the watchdog still operates for the next stream
    station_gives_control(flight, GUIDED, ask=False)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -2, 0)))
    wait_until(lambda: flight.gcs.local().vy < -1.5, 10, "vehicle under companion control again")
    stop_and_hold(flight)
    _wait_stopped(flight)
    return f"30 m to the target of the station in {took:.2f}s"


def no_loss_action_after_a_station_target(flight):
    """Owner ruling 2026-12-25: after a target of the station a person flies. The companion then stops: no loss action
    (DDS_LOSS_ACT 1, the return) and no wait. A heartbeat that comes back does not give the control."""
    companion = flight.companion
    old = {name: flight.gcs.param_get(name) for name in ("DDS_LOSS_ACT", "DDS_HB_TIMEOUT")}
    flight.gcs.param_set("DDS_LOSS_ACT", 1)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    try:
        _ensure_control(flight)
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
        wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")
        start = flight.gcs.local().x
        since = time.monotonic()
        station_target_ends_control(flight, lambda: flight.gcs.send_reposition(north_m=-30))
        companion.stop_stream()
        companion.heartbeat_enabled = False
        # three times the heartbeat limit
        stays_true(lambda: flight.gcs.mode() == GUIDED, 6, "GUIDED of the station with no companion")
        wait_until(lambda: flight.gcs.local().x - start < -27, 30, "the vehicle to reach the target of the station")
        check(not flight.gcs.saw_text("companion lost", since), "a loss action came while a person flew")
        companion.heartbeat_enabled = True
        stays_true(
            lambda: not _status(flight).in_control and _status(flight).reason == ControlStatus.REASON_OTHER_TARGET,
            3,
            "a heartbeat does not give the control back",
        )
    finally:
        companion.stop_stream()
        companion.heartbeat_enabled = True
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    station_gives_control(flight, GUIDED, ask=False)
    _wait_stopped(flight)


def rc_cutoff_switch_locks_the_companion_out(flight):
    """The pilot's cut-off switch ends the control and refuses every command while it is on (RESULT_CUT_OFF).

    Owner ruling S-122: the end of the cut-off gives the control back at
    once when the vehicle is still in GUIDED. Inverted by design: before
    S-122 the companion had to ask again."""
    companion = flight.companion
    request = VehicleCommand.Request
    cut_off = ControlStatus.RESULT_CUT_OFF
    flight.pilot.set(CUTOFF_CHANNEL, 1100)
    flight.gcs.param_set("DDS_RC_CUT_CH", CUTOFF_CHANNEL)
    try:
        _ensure_control(flight)
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(-2, 0, 0)))
        wait_until(lambda: flight.gcs.local().vx < -1.5, 10, "vehicle under companion control")

        flight.pilot.set(CUTOFF_CHANNEL, 1900)
        took = companion.wait_control(False, 2, ControlStatus.REASON_CUT_OFF)
        check(_status(flight).rc_cutoff, "cut-off not reported in the control status")
        _wait_stopped(flight)
        check(flight.gcs.mode() == GUIDED, "mode changed")
        # the stream continues and is refused
        before = _rejected(flight)
        wait_until(lambda: _rejected(flight) > before + 10, 3, "the stream to be refused with the cut-off on")
        check(_status(flight).last_result == cut_off, f"the stream was refused with {_status(flight).last_result}")
        companion.stop_stream()

        response = companion.request_control()
        check(not response.in_control, "the request gave the control while the cut-off switch was on")
        before = refusals_before(flight)
        check(not companion.set_mode(LOITER), "mode change accepted while cut off")
        _expect_last_result(flight, before, cut_off, "a safety mode with the cut-off on")
        check(not companion.arm(False), "disarm accepted while cut off")
        for command, arguments in (
            (request.CMD_LAND, {}),
            (request.CMD_HOLD, {}),
            (request.CMD_SET_SERVO, {"param1": 9, "param2": 1500}),
        ):
            _refused_command(flight, cut_off, f"command {command} with the cut-off on", command, **arguments)
        stays_true(
            lambda: flight.gcs.speed() < 0.6 and flight.gcs.mode() == GUIDED, 2, "vehicle ignores the companion"
        )

        # the end of the cut-off: armed in GUIDED, the companion is in control again
        flight.pilot.set(CUTOFF_CHANNEL, 1100)
        wait_until(lambda: not _status(flight).rc_cutoff, 2, "cut-off to clear")
        companion.wait_control(True, 2)
        stays_true(lambda: flight.gcs.speed() < 0.6, 2, "the vehicle holds until the next setpoint")
        return f"control ended {took:.2f}s after the switch, and came back at the end of the cut-off"
    finally:
        companion.stop_stream()
        flight.pilot.set(CUTOFF_CHANNEL, 1100)


def losing_control_stops_a_position_target(flight):
    """A vehicle on its way to the companion's position target stops when the cut-off ends the control, and
    when the companion gives the vehicle up with a safety mode (R2)."""
    companion = flight.companion
    flight.gcs.param_set("DDS_RC_CUT_CH", CUTOFF_CHANNEL)
    try:
        _ensure_control(flight)
        start = flight.gcs.local()
        far = companion.trajectory(NED, position=(start.x + 200, start.y, start.z))
        for _ in range(3):
            companion.pub_traj.publish(far)
            time.sleep(0.05)
        wait_until(lambda: flight.gcs.local().vx > 3.0, 15, "vehicle on its way to a far target")

        flight.pilot.set(CUTOFF_CHANNEL, 1900)
        companion.wait_control(False, 2, ControlStatus.REASON_CUT_OFF)
        stopped = _wait_stopped(flight)
        travelled = flight.gcs.local().x - start.x
        check(
            travelled < 120,
            f"vehicle carried on for {travelled:.0f} m toward the companion's target after the cut-off",
        )
        stays_true(lambda: flight.gcs.speed() < 0.6, 3, "vehicle stays where the pilot stopped it")
        flight.pilot.set(CUTOFF_CHANNEL, 1100)
        wait_until(lambda: not _status(flight).rc_cutoff, 2, "cut-off to clear")

        # the same when the companion gives the vehicle up with LOITER
        _ensure_control(flight)
        back = companion.trajectory(NED, position=(start.x - 200, start.y, start.z))
        for _ in range(3):
            companion.pub_traj.publish(back)
            time.sleep(0.05)
        wait_until(lambda: flight.gcs.local().vx < -3.0, 15, "vehicle on its way to another far target")
        check(companion.set_mode(LOITER), "the companion could not select LOITER in flight")
        companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)
        _wait_stopped(flight)
        check(
            flight.gcs.local().x - start.x > -150,
            "vehicle carried on to the target after the companion gave up control",
        )
        stays_true(lambda: flight.gcs.speed() < 0.6, 2, "vehicle holds after the companion gave up control")
        return f"stopped {stopped:.1f}s after the cut-off, {travelled:.0f} m from where it set off"
    finally:
        flight.pilot.set(CUTOFF_CHANNEL, 1100)


def hold_stops_a_commanded_turn(flight):
    """When the stream stops, the vehicle stops turning as well as moving."""
    companion = flight.companion
    _ensure_control(flight)
    before = flight.gcs.yaw()
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 0, 0), yaw_rate=0.8))
    time.sleep(2.5)
    turned = (flight.gcs.yaw() - before + math.pi) % (2 * math.pi) - math.pi
    check(turned > 0.8, f"vehicle only turned {turned:.2f} rad in 2.5 s at 0.8 rad/s")

    stop_and_hold(flight)
    time.sleep(1.0)
    first = flight.gcs.yaw()
    time.sleep(1.5)
    drift = abs((flight.gcs.yaw() - first + math.pi) % (2 * math.pi) - math.pi)
    check(drift < 0.15, f"vehicle kept turning after the hold: {drift:.2f} rad in 1.5 s")
    return f"heading moved {math.degrees(drift):.1f} deg in the 1.5 s after the hold"


def the_companion_is_never_rc_input(flight):
    """The companion cannot override the receiver: the Vortex build has no /ap/joy (owner decision S-64)."""
    companion = flight.companion
    _ensure_control(flight)
    wait_until(lambda: flight.gcs.rc(1) is not None, 3, "receiver input from the vehicle")
    sticks = [flight.gcs.rc(channel) for channel in (1, 2, 3, 4)]
    # full roll, pitch, throttle and yaw on the old joystick topic
    companion.stream(companion.pub_joy, companion.joy([1.0, 1.0, 1.0, 1.0]))
    stays_true(
        lambda: all(abs((flight.gcs.rc(c) or 0) - v) < 15 for c, v in zip((1, 2, 3, 4), sticks)),
        3,
        "the receiver input stays the pilot's",
    )
    check(flight.gcs.mode() == GUIDED, f"mode changed to {flight.gcs.mode()}")
    companion.stop_stream()


def rc_loss_failsafe_while_the_companion_flies(flight):
    """The RC-loss failsafe still trips while the companion streams setpoints, and ends its control with the
    reason FAILSAFE (S-122).

    There is no latch now: after the failsafe the station gives the control
    back with a choice of GUIDED, in the same flight. Inverted by design:
    before S-122 the companion was locked out until the disarm (S-81)."""
    companion = flight.companion
    flight.gcs.param_set("FS_OPTIONS", 0)
    flight.gcs.param_set("FS_THR_ENABLE", 1)  # RTL on RC loss
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")

    lost = time.monotonic()
    flight.gcs.param_set("SIM_RC_FAIL", 1)  # the receiver stops sending pulses
    try:
        wait_until(lambda: flight.gcs.mode() in (RTL, SMART_RTL, LAND), 6, "RC-loss failsafe")
        took = time.monotonic() - lost
        companion.wait_control(False, 2, ControlStatus.REASON_FAILSAFE)
        # the companion keeps streaming, to no effect
        before = _rejected(flight)
        stays_true(lambda: flight.gcs.mode() in (RTL, SMART_RTL, LAND), 2, "the failsafe keeps the vehicle")
        check(_rejected(flight) > before + 10, "the stream was not refused after the failsafe")
        result = _status(flight).last_result
        check(result == ControlStatus.RESULT_NOT_READY, f"the stream was refused with result {result}")
        companion.stop_stream()
        # R2: a hold or a landing of the companion does not replace the failsafe
        safety_modes_are_refused(flight, SAFETY_MODES, "the failsafe")
    finally:
        companion.stop_stream()
        flight.gcs.param_set("SIM_RC_FAIL", 0)
        flight.gcs.param_set("FS_THR_ENABLE", 0)
    throttle = flight.pilot.pwm[2]
    wait_until(lambda: abs((flight.gcs.rc(3) or 0) - throttle) < 50, 5, "receiver input back")
    mode = flight.gcs.mode()
    check(not companion.set_mode(GUIDED), "the companion took the vehicle back from the failsafe with GUIDED")
    given = station_gives_control(flight, GUIDED)
    # the return flies west also. The vehicle stops first, or its speed is no proof of the stream
    _wait_stopped(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -2, 0)))
    wait_until(lambda: flight.gcs.local().vy < -1.5, 10, "vehicle under companion control again")
    stop_and_hold(flight)
    _wait_stopped(flight)
    return f"failsafe {took:.2f}s after the receiver went quiet (mode {mode}); control again {given:.2f}s after GUIDED"


def heartbeat_loss_holds(flight):
    """Companion dies while flying the vehicle: hold first, then the companion is lost (S-122)."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    _ensure_control(flight)
    wait_until(lambda: _status(flight).heartbeat_timeout_ms == 2000, 3, "new heartbeat timeout to take effect")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")

    # the companion process dies: no more setpoints and no more heartbeat
    died = time.monotonic()
    companion.stop_stream()
    companion.heartbeat_enabled = False

    hold = wait_hold(flight, died)
    companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
    released = time.monotonic() - died
    check(1.6 < released < 3.2, f"the control ended {released:.2f}s after the companion died, expected about 2s")
    _wait_stopped(flight)
    stays_true(
        lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed(), 3, "vehicle holds in guided and waits for the pilot"
    )
    flight.gcs.wait_text("companion lost, holding", died, "operator was not told the companion was lost")
    return f"hold at {hold:.2f}s, companion lost at {released:.2f}s"


def next_heartbeat_returns_control(flight):
    """Owner ruling S-122: the companion is lost until its next heartbeat. A stream with no heartbeat is
    refused. With the heartbeat back the companion is in control again, in GUIDED, with no request.

    Inverted by design: before S-122 the companion was locked out until the
    disarm (S-81)."""
    companion = flight.companion
    if _status(flight).in_control or flight.gcs.mode() != GUIDED:
        # heartbeat_loss_holds did not come to its end: this scenario loses the companion itself
        flight.gcs.param_set("DDS_LOSS_ACT", 0)
        flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
        _ensure_control(flight)
        companion.heartbeat_enabled = False
        companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
        _wait_stopped(flight)
    check(not _status(flight).in_control, f"scenario expects the companion lost; {companion.describe()}")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    try:
        before = _rejected(flight)
        wait_until(lambda: _rejected(flight) > before + 5, 3, "setpoints with no heartbeat to be refused")
        result = _status(flight).last_result
        check(result == ControlStatus.RESULT_NOT_READY, f"the stream was refused with result {result}")
        stays_true(lambda: flight.gcs.speed() < 0.6, 2, "vehicle keeps holding")

        back = time.monotonic()
        companion.heartbeat_enabled = True
        companion.wait_control(True, 2)
        took = time.monotonic() - back
        check(flight.gcs.mode() == GUIDED, f"the mode is {flight.gcs.mode()}, expected GUIDED")
        wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control again")
    finally:
        companion.heartbeat_enabled = True
    stop_and_hold(flight)
    _wait_stopped(flight)
    # the other end of the loss: a new choice of GUIDED
    check_fast_entry_ends_the_loss(flight, LOITER, GUIDED)
    return f"in control {took:.2f}s after the first new heartbeat"


def no_loss_action_without_a_companion(flight):
    """The companion stopped before the station selected GUIDED. The station flies to its own target, and the
    loss action does not stop it. Before the correction the vehicle held after DDS_HB_TIMEOUT."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    flight.gcs.set_mode(LOITER)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
    companion.heartbeat_enabled = False
    try:
        # the last heartbeat is older than the time limit
        time.sleep(3)
        since = time.monotonic()
        flight.gcs.set_mode(GUIDED)
        wait_until(lambda: flight.gcs.mode() == GUIDED, 3, "guided mode from the station")
        start = flight.gcs.local().x
        flight.gcs.send_fly_to_here(north_m=30)
        wait_until(lambda: flight.gcs.local().x - start > 27, 40, "the vehicle to reach the target of the station")
        took = time.monotonic() - since
        check(took > 3, f"the flight took only {took:.2f}s: it does not show that the watchdog stays quiet")
        _wait_stopped(flight)
        check(not flight.gcs.saw_text("companion lost", since), "a loss action occurred with no companion")
    finally:
        companion.heartbeat_enabled = True
    return f"30 m in {took:.2f}s with no companion"


def lost_companion_returns_after_the_wait(flight):
    """The action hold with DDS_LOSS_WAIT: the vehicle holds, and then it returns. A companion that starts and
    stops again does not change the time."""
    took = check_loss_wait_returns(flight, GUIDED, (RTL, SMART_RTL))
    return f"returning {took:.1f}s after the start of the wait (mode {flight.gcs.mode()})"


def an_act_ends_the_wait_after_a_loss(flight):
    """A setpoint of the companion that the vehicle accepts ends the wait: the flight continues. After a new loss
    a target of the station ends it: the vehicle flies to the target, and no return comes."""
    companion = flight.companion
    ended = "ExtCtrl: wait ended, no return"
    try:
        lost = lose_companion_with_a_wait(flight, GUIDED)
        companion.heartbeat_enabled = True
        companion.wait_control(True, 2)
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -1, 0)))
        flight.gcs.wait_text(ended, lost, "the setpoints did not end the wait")
        left = lost + LOSS_WAIT_S + 2 - time.monotonic()
        stays_true(lambda: flight.gcs.mode() == GUIDED, left, "the companion flies on with no return")
        stop_and_hold(flight)
        _wait_stopped(flight)

        lost = lose_companion_with_a_wait(flight, GUIDED)
        start = flight.gcs.local().x
        flight.gcs.send_fly_to_here(north_m=20)
        flight.gcs.wait_text(ended, lost, "the target of the station did not end the wait")
        left = lost + LOSS_WAIT_S + 2 - time.monotonic()
        stays_true(lambda: flight.gcs.mode() == GUIDED, left, "the station flies with no return")
        wait_until(lambda: flight.gcs.local().x - start > 17, 20, "the vehicle to reach the target of the station")
        check(not flight.gcs.saw_text("companion lost, returning", lost), "a return came after the wait ended")
        # owner ruling 2026-12-25: the target also ends the state "companion lost", and only a person gives the control
        companion.heartbeat_enabled = True
        stays_true(
            lambda: not _status(flight).in_control and _status(flight).reason == ControlStatus.REASON_OTHER_TARGET,
            2,
            "a heartbeat does not give the control back",
        )
    finally:
        companion.heartbeat_enabled = True
        flight.gcs.param_set("DDS_LOSS_WAIT", 0)
    station_gives_control(flight, GUIDED, ask=False)
    return "ended by a setpoint of the companion, and by a target of the station"


def heartbeat_loss_returns_home(flight):
    """With the loss action set to RTL the vehicle heads home when the companion dies. FLTMODE_GCSBLOCK stops
    SMART_RTL for the companion and the station. It has no effect on the loss action."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 1)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    _ensure_control(flight)
    wait_until(
        lambda: _status(flight).loss_action == 1 and _status(flight).heartbeat_timeout_ms == 2000,
        3,
        "new watchdog settings",
    )
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")

    # bit 16: SMART_RTL, the first choice of the loss action
    flight.gcs.param_set("FLTMODE_GCSBLOCK", 1 << 16)
    try:
        died = time.monotonic()
        companion.stop_stream()
        companion.heartbeat_enabled = False
        wait_until(lambda: flight.gcs.mode() in (RTL, SMART_RTL), 4, "return to launch")
        took = time.monotonic() - died
        companion.wait_control(False, 2, ControlStatus.REASON_HEARTBEAT_LOST)
        flight.gcs.wait_text("companion lost, returning", died, "operator was not told the vehicle is returning")
        check(not flight.gcs.saw_text(MODE_BLOCK_TEXT, died), "FLTMODE_GCSBLOCK stopped a mode of the loss action")
    finally:
        flight.gcs.param_set("FLTMODE_GCSBLOCK", 0)
    return f"returning {took:.2f}s after the companion died (mode {flight.gcs.mode()})"


def station_guided_ends_the_return(flight):
    """A companion that comes back cannot take the vehicle from the return of the loss action. The station
    can: its choice of GUIDED gives the control to the companion again (S-123).

    Owner ruling S-122: the heartbeat ends the state "companion lost", but
    the vehicle is in RTL. The companion cannot select GUIDED in flight, and
    a safety mode does not replace the loss action (R2)."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    stays_true(
        lambda: not _status(flight).in_control and flight.gcs.mode() in (RTL, SMART_RTL),
        2,
        "the companion stays out of control in the return",
    )
    before = refusals_before(flight)
    check(not companion.set_mode(GUIDED), "the companion took the vehicle from the return with GUIDED")
    _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "GUIDED from the companion in the return")
    safety_modes_are_refused(flight, SAFETY_MODES, "the loss action")
    _refused_command(flight, ControlStatus.RESULT_NOT_READY, "hold in the return", VehicleCommand.Request.CMD_HOLD)
    stays_true(lambda: flight.gcs.mode() in (RTL, SMART_RTL), 2, "the loss action keeps the vehicle")
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    took = station_gives_control(flight, GUIDED)
    # the return flies west also. The vehicle stops first, or its speed is no proof of the stream
    _wait_stopped(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -2, 0)))
    wait_until(lambda: flight.gcs.local().vy < -1.5, 10, "vehicle under companion control again")
    stop_and_hold(flight)
    _wait_stopped(flight)
    return f"control again {took:.2f}s after the station selected GUIDED"


def heartbeat_loss_lands(flight):
    """With the loss action set to Land the vehicle lands when the companion dies. The companion that comes
    back cannot stop the landing with GUIDED or LOITER (R2); the station can (S-123)."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 2)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    _ensure_control(flight)
    wait_until(
        lambda: _status(flight).loss_action == 2 and _status(flight).heartbeat_timeout_ms == 2000,
        3,
        "new watchdog settings",
    )
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -2, 0)))
    wait_until(lambda: flight.gcs.local().vy < -1.5, 10, "vehicle under companion control")

    died = time.monotonic()
    companion.stop_stream()
    companion.heartbeat_enabled = False
    try:
        wait_until(lambda: flight.gcs.mode() == LAND, 4, "land mode")
        took = time.monotonic() - died
        companion.wait_control(False, 2, ControlStatus.REASON_HEARTBEAT_LOST)
        flight.gcs.wait_text("companion lost, landing", died, "operator was not told the vehicle is landing")

        # the companion comes back. It cannot stop the landing with GUIDED
        companion.heartbeat_enabled = True
        before = refusals_before(flight)
        check(not companion.set_mode(GUIDED), "the companion stopped the landing with GUIDED")
        _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "GUIDED from the companion in the landing")
        before = refusals_before(flight)
        check(not companion.set_mode(LOITER), "the companion stopped the landing with LOITER")
        _expect_last_result(flight, before, ControlStatus.RESULT_DENIED, "LOITER from the companion in the landing")
        check(flight.gcs.mode() == LAND, f"the mode is {flight.gcs.mode()}, expected LAND")
    finally:
        companion.heartbeat_enabled = True
        flight.gcs.param_set("DDS_LOSS_ACT", 0)
    # the station stops the landing with GUIDED, and the companion holds and climbs again
    station_gives_control(flight, GUIDED)
    height = _relative_alt(flight) or 0
    check(height > 2.5, f"the vehicle is {height:.1f} m above home at the end of the landing")
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")
    _wait_stopped(flight)
    here = flight.gcs.local()
    climb = companion.trajectory(NED, position=(here.x, here.y, -TAKEOFF_ALT))
    for _ in range(3):
        companion.pub_traj.publish(climb)
        time.sleep(0.05)
    wait_until(lambda: (_relative_alt(flight) or 0) > TAKEOFF_ALT - 1, 30, "the climb back to the take-off height")
    _wait_stopped(flight)
    return f"landing {took:.2f}s after the companion died; the station stopped it at {height:.1f} m"


def dds_link_loss_and_recovery(flight):
    """The DDS agent dies in flight: the vehicle holds and the companion is lost. With the link back the next
    heartbeat gives the control back in GUIDED (S-122).

    Inverted by design: before S-122 the control came back only after a
    disarm (S-81)."""
    companion = flight.companion
    _ensure_control(flight)
    wait_until(lambda: _status(flight).loss_action == 0, 3, "loss action back to hold")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")

    died = time.monotonic()
    flight.agent.stop()
    wait_until(lambda: flight.gcs.saw_text(HOLD_TEXT, died), 3, "setpoint timeout reported to the operator")
    wait_until(
        lambda: flight.gcs.saw_text("companion lost, holding", died), 8, "companion loss reported to the operator"
    )
    _wait_stopped(flight)
    stays_true(
        lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed(), 3, "vehicle holds in guided with the link down"
    )
    companion.stop_stream()

    # the link comes back
    flight.agent.start()
    count = companion.status_count
    reconnect = wait_until(lambda: companion.status_count > count + 3, 60, "control status after the link came back")
    reason = _status(flight).reason
    check(
        reason in (ControlStatus.REASON_LINK_LOST, ControlStatus.REASON_HEARTBEAT_LOST),
        f"the loss gave the reason {reason}, expected LINK_LOST or HEARTBEAT_LOST",
    )
    companion.wait_control(True, 5)
    stays_true(lambda: flight.gcs.speed() < 0.6, 2, "the vehicle holds until the next setpoint")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(-2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx < -1.5, 10, "vehicle under companion control over the new link")
    stop_and_hold(flight)
    _wait_stopped(flight)
    return f"link back {reconnect:.1f}s after the agent restarted; control again with the next heartbeat"


def return_and_land(flight):
    """Return to launch by command, then land by command, and disarm on the ground.

    Owner rulings S-122, R2: RTL and LAND are safety modes. The companion
    selects RTL while it is in control. The choice of RTL ends the control
    with the reason COMPANION_MODE_CHANGE. The RTL is a safety mode of the
    companion itself, so it can change it to LAND with no control. On the
    ground the companion selects GUIDED again, and only the station arms
    (S-125)."""
    companion = flight.companion
    _ensure_control(flight)
    response = companion.command(VehicleCommand.Request.CMD_RTL)
    check(response.accepted, f"return to launch refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == RTL, 3, "RTL mode")
    companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)

    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.accepted, f"land from the RTL of the companion refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == LAND, 3, "land mode")
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    companion_selects_guided_on_the_ground(flight, GUIDED)
    check(not companion.arm(True), "the companion armed the vehicle (S-125)")
    stays_true(lambda: not flight.gcs.armed(), 2, "the vehicle stays disarmed")


# D-50: the IMU, time and clock topics at 10 Hz (DDS_IMU_MS, DDS_TIME_MS, DDS_CLK_MS). The harness sets the periods, as the
# setup of a model with a serial link does
D50_TOPICS = ("/ap/imu/experimental/data", "/ap/time", "/ap/clock")
# the vehicle state a companion controls with, at upstream's 33 ms
STATE_TOPICS = ("/ap/pose/filtered", "/ap/twist/filtered", "/ap/geopose/filtered")


def check_topic_rates(rates):
    """IMU, time and clock at about 10 Hz (D-50), the vehicle state at about 30 Hz; rates: topic -> (hz, bytes/s)."""
    for topic in D50_TOPICS + STATE_TOPICS:
        check(topic in rates, f"{topic} could not be measured: its message type is not installed")
    for topic in D50_TOPICS:
        check(8 <= rates[topic][0] <= 11, f"{topic} at {rates[topic][0]:.1f} Hz, expected about 10 (D-50)")
    for topic in STATE_TOPICS:
        check(20 <= rates[topic][0] <= 35, f"{topic} at {rates[topic][0]:.1f} Hz, expected about 30")


def published_topic_rates(flight):
    """IMU, time and clock arrive at about 10 Hz (D-50) while pose, twist and geopose stay at about 30 Hz."""
    companion = flight.companion
    meter = companion.start_topic_meter()
    time.sleep(3)  # let the subscriptions match
    companion.begin_topic_meter(meter)
    time.sleep(5)
    rates, _ = companion.stop_topic_meter(meter)
    check_topic_rates(rates)
    return ", ".join(f"{topic.split('/')[2]} {rates[topic][0]:.1f} Hz" for topic in D50_TOPICS + STATE_TOPICS)


SCENARIOS = [
    not_in_control_on_the_ground,
    control_request_sends_a_text,
    operator_only_parameters_are_refused,
    takeoff_needs_an_armed_vehicle,
    arming_needs_the_cutoff_switch,
    set_home_is_refused_on_the_ground,
    a_repeated_heartbeat_counter_does_not_count,
    attitude_setpoint_cannot_take_off,
    mode_rule_on_the_ground,
    pilot_does_not_arm_in_the_guided_of_the_companion,
    takeoff,
    published_topic_rates,
    velocity_east_in_ros_axes,
    setpoint_timeout_holds,
    setpoints_resume_after_hold,
    invalid_setpoints_are_refused,
    position_target_is_flown_without_a_stream,
    trajectory_with_yaw,
    acceleration_setpoint,
    attitude_setpoint_pitches_forward,
    attitude_setpoint_in_ros_axes,
    body_rate_setpoint_yaws,
    thrust_setpoint_climbs,
    cmd_vel_body_frame,
    body_velocity_keeps_the_height,
    attitude_setpoint_envelope,
    velocity_above_the_vehicle_limit_is_refused,
    position_target_below_the_floor_is_refused,
    takeoff_is_refused_in_flight,
    arm_and_disarm_are_refused_in_flight,
    mode_service_in_flight_accepts_only_safety_modes,
    companion_selects_a_safety_mode_in_flight,
    loiter_of_the_companion_ignores_the_stick,
    vehicle_commands,
    a_burst_of_requests_is_all_answered,
    servo_command_is_limited_to_the_allowed_mask,
    pilot_mode_switch_takes_control,
    pilot_mode_switch_gives_control,
    ground_station_mode_change_takes_control,
    not_in_control_refuses_the_companion,
    station_guided_gives_control,
    station_guided_again_keeps_control,
    station_target_takes_control,
    station_targets_and_pause_end_control,
    station_target_stays_when_the_stream_ends,
    no_loss_action_after_a_station_target,
    rc_cutoff_switch_locks_the_companion_out,
    losing_control_stops_a_position_target,
    hold_stops_a_commanded_turn,
    the_companion_is_never_rc_input,
    rc_loss_failsafe_while_the_companion_flies,
    heartbeat_loss_holds,
    next_heartbeat_returns_control,
    no_loss_action_without_a_companion,
    lost_companion_returns_after_the_wait,
    an_act_ends_the_wait_after_a_loss,
    heartbeat_loss_returns_home,
    station_guided_ends_the_return,
    heartbeat_loss_lands,
    dds_link_loss_and_recovery,
    return_and_land,
]


def setup_pilot(flight):
    """Put the simulated transmitter in a known state before the firmware reads it."""
    flight.pilot.set(MODE_CHANNEL, PWM_STABILIZE)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)


__all__ = ["PARAMS", "SCENARIOS", "setup_pilot", "Companion"]
