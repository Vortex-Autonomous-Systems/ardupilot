#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight scenarios for the DDS companion control interface.

The scenarios run in order: handshake, take-off, every setpoint type, every
way control can be taken away, every watchdog stage, a loss of the DDS link,
and a landing.

Vortex F-19 (owner ruling S-81): a companion failure, a failsafe action and
bad data set a trust latch that ends at the disarm. A scenario that sets a
latch ends with a landing by the station and a new take-off (helpers.relaunch).
The record is thus more than one flight.
"""

import math
import time

from harness import NAN, CheckFailed, Companion, check, critical, quaternion_from_euler, stays_true, wait_until
from helpers import (
    bad_data_gap,
    check_arming_needs_the_cutoff,
    check_mode_service_accepts_only,
    ensure_control,
    expect_locked_out,
    keep_pace,
    pace_mark,
    relaunch,
)
from helpers import expect_refused as _expect_refused
from helpers import rejected as _rejected
from helpers import status as _status
from helpers import wait_stopped as _wait_stopped

from ardupilot_msgs.msg import AttitudeSetpoint, ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

# Copter flight mode numbers
STABILIZE, AUTO, GUIDED, LOITER, RTL, LAND, SMART_RTL = 0, 3, 4, 5, 6, 9, 21

# RC channel used for the pilot's flight mode switch and its positions
MODE_CHANNEL = 5
PWM_STABILIZE = 1800
PWM_LOITER = 1650
# Vortex F-19: a switch position for GUIDED (FLTMODE1, set in PARAMS)
PWM_GUIDED = 1100

# RC channel configured as the pilot's cut-off switch
CUTOFF_CHANNEL = 10

TAKEOFF_ALT = 10.0

NED = TrajectorySetpoint.FRAME_LOCAL_NED
ENU = TrajectorySetpoint.FRAME_LOCAL_ENU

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
}


def _ensure_control(flight):
    """Get the companion back in control in guided mode, as a scenario precondition."""
    ensure_control(flight, GUIDED)


def _relaunch(flight):
    """Vortex F-19 (S-81): end a latch. The station lands the vehicle, then the companion takes off again."""
    relaunch(flight, GUIDED, LAND, TAKEOFF_ALT)


def _refused_command(flight, expected_result, description, command, **arguments):
    """Send a command that the vehicle must refuse, at the pace of the bad-data rule."""
    sent = pace_mark(flight)
    response = flight.companion.command(command, **arguments)
    check(
        not response.accepted and response.result == expected_result,
        f"{description} gave result {response.result}, expected {expected_result}",
    )
    keep_pace(flight, sent)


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


# ---------------------------------------------------------------------------


@critical
def no_authority_is_refused(flight):
    """Before the handshake the vehicle refuses everything the companion sends."""
    companion = flight.companion
    status = _status(flight)
    check(status.authority == ControlStatus.AUTHORITY_RELEASED, "vehicle did not start with authority released")

    check(not companion.arm(True), "arming was accepted without authority")
    check(not companion.set_mode(GUIDED), "mode change was accepted without authority")
    check(not companion.takeoff(5), "take-off was accepted without authority")
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NO_AUTHORITY,
        "command was accepted without authority",
    )

    velocity = companion.trajectory(NED, velocity=(1, 0, 0))
    _expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NO_AUTHORITY, "trajectory setpoint"
    )
    attitude = companion.attitude(AttitudeSetpoint.FRAME_NED_FRD)
    _expect_refused(
        flight, lambda: companion.pub_attitude.publish(attitude), ControlStatus.RESULT_NO_AUTHORITY, "attitude setpoint"
    )
    twist = companion.twist("map", (1, 0, 0))
    _expect_refused(flight, lambda: companion.pub_cmd_vel.publish(twist), ControlStatus.RESULT_NO_AUTHORITY, "cmd_vel")

    result = companion.set_param("GUID_TIMEOUT", 3.0)
    check(not result.successful, "parameter change was accepted without authority")

    check(not flight.gcs.armed(), "vehicle armed without authority")
    check(flight.gcs.mode() == STABILIZE, f"mode changed to {flight.gcs.mode()} without authority")


@critical
def handshake(flight):
    """Authority is granted on request, given up on release, and reported."""
    companion = flight.companion
    companion.heartbeat_enabled = True

    response = companion.request_authority()
    check(response.granted, f"authority was not granted, reason {response.reason}")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2, ControlStatus.REASON_GRANTED)

    response = companion.release_authority()
    check(not response.granted, "authority still held after release")
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_RELEASED_BY_COMPANION)

    response = companion.request_authority()
    check(response.granted, "authority was not granted the second time")
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2)


def safety_parameters_are_protected(flight):
    """The companion cannot change a parameter: not one that limits it, and not an ordinary one.

    Vortex F-19 (owner ruling S-89): the last part is inverted by design.
    Before F-19 the companion could change an ordinary parameter."""
    companion = flight.companion
    for name, value in (
        ("DDS_HB_TIMEOUT", 0),
        ("DDS_RC_CUT_CH", 0),
        ("DDS_SERVO_MASK", 65535),
        ("DDS_OPTIONS", 1),
        ("DDS_LOSS_ACT", 0),
        # the topic periods (D-50): a companion must not be able to flood the link
        ("DDS_IMU_MS", 5),
        ("DDS_TIME_MS", 10),
        ("DDS_CLK_MS", 10),
        # parameter names are not case sensitive
        ("dds_hb_timeout", 0),
        ("Dds_Rc_Cut_Ch", 0),
        # the pilot's controls, the failsafes, the fence, arming and the links
        ("FLTMODE_CH", 0),
        ("RC10_OPTION", 0),
        ("rc_override_time", -1),
        ("FS_THR_ENABLE", 1),
        ("BATT_FS_LOW_ACT", 0),
        ("FENCE_ENABLE", 0),
        ("ARMING_SKIPCHK", -1),
        ("SERIAL2_PROTOCOL", 2),
        # battery thresholds, motor outputs, scripts, the cloud arming lock,
        # the estimator, board options and the auto-disarm delay
        ("BATT_LOW_VOLT", 0),
        ("SERVO1_FUNCTION", 0),
        ("SCR_ENABLE", 0),
        ("VDCA_ENABLE", 0),
        ("EK3_SRC1_POSXY", 0),
        ("BRD_OPTIONS", 0),
        ("DISARM_DELAY", 0),
    ):
        result = companion.set_param(name, value)
        check(not result.successful, f"{name} could be changed over DDS")
        check("protected" in result.reason, f"{name} was refused for the wrong reason: {result.reason}")
    # inverted by design (S-89): an ordinary parameter is refused too. The
    # proof is the value that the station reads back
    before = flight.gcs.param_get("GUID_TIMEOUT")
    result = companion.set_param("GUID_TIMEOUT", before + 1.5)
    check(not result.successful, "an ordinary parameter could be changed over DDS")
    check("protected" in result.reason, f"GUID_TIMEOUT was refused for the wrong reason: {result.reason}")
    after = flight.gcs.param_get("GUID_TIMEOUT")
    check(abs(after - before) < 1e-4, f"GUID_TIMEOUT changed from {before} to {after}")
    status = _status(flight)
    check(status.heartbeat_timeout_ms == 5000, f"heartbeat timeout is {status.heartbeat_timeout_ms}, expected 5000")


def set_home_values_are_checked_on_the_ground(flight):
    """On the ground the set-home command refuses a location that is not possible."""
    companion = flight.companion
    request = VehicleCommand.Request
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")
    response = companion.command(request.CMD_SET_HOME, latitude=200.0, longitude=10.0, altitude=10.0)
    check(response.result == ControlStatus.RESULT_INVALID, f"impossible home accepted: result {response.result}")
    response = companion.command(request.CMD_SET_HOME, latitude=float("nan"), longitude=10.0, altitude=10.0)
    check(response.result == ControlStatus.RESULT_INVALID, f"NaN home accepted: result {response.result}")


def takeoff_needs_an_armed_vehicle(flight):
    """Vortex F-19 (EC-02): the take-off service refuses a disarmed vehicle with NOT_READY."""
    companion = flight.companion
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")
    mode = flight.gcs.mode()
    before = _rejected(flight)
    check(not companion.takeoff(5), "take-off was accepted on a disarmed vehicle")
    wait_until(lambda: _rejected(flight) > before, 2, "the refusal in the control status")
    result = _status(flight).last_result
    check(result == ControlStatus.RESULT_NOT_READY, f"take-off was refused with result {result}, expected NOT_READY")
    stays_true(lambda: not flight.gcs.armed() and flight.gcs.mode() == mode, 2, "vehicle stays disarmed in its mode")


def arming_needs_the_cutoff_switch(flight):
    """Vortex F-19 (S-90, S-105): with no RC cut-off channel the vehicle does not arm, by any method."""
    check_arming_needs_the_cutoff(flight, GUIDED, CUTOFF_CHANNEL, PARAMS.get("DDS_OPTIONS", 0), 120)


def restarted_companion_cannot_continue_an_old_grant(flight):
    """Vortex F-19 (EC-18): heartbeats with the session number of an old grant do not keep a new grant alive.

    On the ground and disarmed: the heartbeat loss then sets no latch (decision Q-13)."""
    companion = flight.companion
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    try:
        companion.heartbeat_enabled = True
        first = companion.request_authority()
        check(first.granted, f"authority was not granted, reason {first.reason}")
        wait_until(
            lambda: _status(flight).heartbeat_timeout_ms == 2000 and _status(flight).heartbeat_seen,
            3,
            "heartbeats with the session number to be seen",
        )
        # with the correct session number the authority stays longer than the time limit
        stays_true(
            lambda: _status(flight).authority != ControlStatus.AUTHORITY_RELEASED, 3, "authority with heartbeats"
        )

        # The companion process starts again and asks for authority. A part
        # of the old process continues to send heartbeats with the old number
        companion.heartbeat_session = first.session
        second = companion.request_authority()
        restarted = time.monotonic()
        check(second.granted, f"authority was not granted the second time, reason {second.reason}")
        check(second.session != first.session, f"the two grants have the same session number {first.session}")
        check(second.session != 0, "the session number of a grant is zero")
        companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 4, ControlStatus.REASON_HEARTBEAT_TIMEOUT)
        took = time.monotonic() - restarted
        check(1.6 < took < 3.2, f"authority released {took:.2f}s after the new grant, expected about 2s")
        latch = _status(flight).latch_reason
        check(latch == ControlStatus.LATCH_NONE, f"a heartbeat loss on a disarmed vehicle set the latch {latch}")
    finally:
        companion.heartbeat_session = None
        flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    response = companion.request_authority()
    check(response.granted, f"authority was not granted after the test, reason {response.reason}")
    return f"released {took:.2f}s after the new grant"


def attitude_setpoint_cannot_take_off(flight):
    """Vortex F-19 (EC-09): on the ground an attitude setpoint with thrust is refused. Only the take-off
    service takes the vehicle into the air."""
    companion = flight.companion
    check(companion.set_mode(GUIDED), "could not switch to guided")
    wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "guided mode")
    wait_until(lambda: companion.arm(True), 20, "vehicle to arm", period=2.0)
    wait_until(flight.gcs.armed, 5, "armed state on the ground station")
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
    latch = _status(flight).latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"NOT_READY results set the latch {latch}")
    # the take-off scenario arms again. A vehicle that stays armed on the
    # ground disarms by itself after DISARM_DELAY
    if flight.gcs.armed():
        check(companion.arm(False), "the companion could not disarm on the ground")
    wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")
    return f"{refused} setpoints refused, the vehicle stayed on the ground"


@critical
def takeoff(flight):
    """Guided mode, arm and take off, all over DDS."""
    companion = flight.companion
    check(companion.set_mode(GUIDED), "could not switch to guided")
    wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "guided mode")

    # arming is refused until the estimator and GPS are ready
    wait_until(lambda: companion.arm(True), 120, "vehicle to arm", period=2.0)
    check(flight.gcs.armed() or wait_until(flight.gcs.armed, 5, "armed state on the ground station") >= 0, "not armed")

    check(companion.takeoff(TAKEOFF_ALT), "take-off was refused")
    wait_until(
        lambda: flight.gcs.local() is not None and flight.gcs.local().z < -(TAKEOFF_ALT - 1), 60, "take-off altitude"
    )
    # the pilot centres the throttle stick once airborne, so that taking over in a pilot mode holds height
    flight.pilot.set(3, 1500)
    _wait_stopped(flight)
    # nothing was streamed, so the watchdog must have stayed quiet
    check(
        _status(flight).authority == ControlStatus.AUTHORITY_ACTIVE,
        f"authority changed during take-off: {companion.describe()}",
    )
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
    stays_true(
        lambda: _status(flight).authority == ControlStatus.AUTHORITY_ACTIVE, 2, "authority stays active while streaming"
    )
    return f"vn={local.vx:.2f} ve={local.vy:.2f}"


def setpoint_timeout_holds(flight):
    """When the setpoint stream stops the vehicle stops and holds, and the companion keeps authority."""
    companion = flight.companion
    check((flight.gcs.speed() or 0) > 2, "vehicle was not moving at the start of the scenario")
    companion.stop_stream()
    took = companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2, ControlStatus.REASON_SETPOINT_TIMEOUT)
    check(took >= 0.3, f"hold was triggered after only {took:.2f}s, before the 0.5s timeout")
    stopped = _wait_stopped(flight)
    check(flight.gcs.mode() == GUIDED, f"mode changed to {flight.gcs.mode()}")
    check(flight.gcs.armed(), "vehicle disarmed")
    # Vortex F-19 (S-81): a stream that stops is normal use. It sets no latch
    latch = _status(flight).latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"a setpoint timeout set the latch {latch}")
    return f"hold after {took:.2f}s, stopped {stopped:.1f}s later"


def setpoints_resume_after_hold(flight):
    """New setpoints take the vehicle straight out of the hold."""
    companion = flight.companion
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2, ControlStatus.REASON_SETPOINT_RESUMED)
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "2 m/s north")
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    _wait_stopped(flight)


def invalid_setpoints_are_refused(flight):
    """Malformed setpoints never reach the flight controller and never wake the vehicle from a hold.

    Vortex F-19: one message for each case, at the pace of the bad-data rule
    (helpers.BAD_DATA_PACE, in vehicle time), so that this scenario sets no latch."""
    companion = flight.companion
    check(_status(flight).authority == ControlStatus.AUTHORITY_HOLD, "scenario expects the vehicle to be holding")
    invalid = ControlStatus.RESULT_INVALID
    inf = float("inf")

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
        _expect_refused(flight, lambda p=publisher, m=message: p.publish(m), invalid, description)
        check(
            _status(flight).authority == ControlStatus.AUTHORITY_HOLD, f"{description} took the vehicle out of its hold"
        )
        check((flight.gcs.speed() or 0) < 0.6, f"{description} moved the vehicle")

    end = flight.gcs.local()
    drift = math.sqrt((end.x - start.x) ** 2 + (end.y - start.y) ** 2 + (end.z - start.z) ** 2)
    check(drift < 1.0, f"vehicle moved {drift:.2f} m while only invalid setpoints were sent")
    latch = _status(flight).latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"the paced invalid setpoints set the latch {latch}")
    return f"{len(cases)} malformed setpoints refused, drift {drift:.2f} m"


def position_target_is_flown_without_a_stream(flight):
    """A position target is sent once and flown to completion with no watchdog trip."""
    companion = flight.companion
    start = flight.gcs.local()
    # 15 m east and 10 m north of here at the same height, in ROS axes
    target_enu = (start.y + 15, start.x + 10, -start.z)
    message = companion.trajectory(ENU, position=target_enu)
    for _ in range(3):
        companion.pub_traj.publish(message)
        time.sleep(0.05)
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2)

    def arrived():
        local = flight.gcs.local()
        return local is not None and math.hypot(local.x - (start.x + 10), local.y - (start.y + 15)) < 1.5

    took = wait_until(arrived, 40, "arrival at the position target")
    status = _status(flight)
    check(
        status.authority == ControlStatus.AUTHORITY_ACTIVE,
        f"watchdog tripped on a position target: {companion.describe()}",
    )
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
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)


def acceleration_setpoint(flight):
    """An acceleration setpoint accelerates the vehicle in the commanded direction."""
    companion = flight.companion
    companion.stream(companion.pub_traj, companion.trajectory(NED, acceleration=(0, -1.0, 0)))
    wait_until(lambda: flight.gcs.local().vy < -1.5, 10, "westward speed from a westward acceleration")
    check(
        _status(flight).setpoint_type == ControlStatus.SETPOINT_ACCELERATION,
        "setpoint type not reported as acceleration",
    )
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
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

    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2, ControlStatus.REASON_SETPOINT_TIMEOUT)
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
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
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
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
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
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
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
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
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

    try:
        companion.stream(companion.pub_cmd_vel, companion.twist("base_link", (6, 0, 0)))
        wait_until(lambda: (flight.gcs.ground_speed() or 0) > 4.5, 10, "forward speed from a body-frame velocity")
        # the vehicle is tilted forward for all of this time
        stays_true(level, 5, "vehicle keeps its height while it flies forward", period=0.1)
        companion.stream(companion.pub_cmd_vel, companion.twist("base_link", (-6, 0, 0)))
        wait_until(lambda: (flight.gcs.ground_speed() or 99) < 1.5, 10, "vehicle to slow for the change of direction")
        wait_until(lambda: (flight.gcs.ground_speed() or 0) > 4.5, 10, "backward speed from a body-frame velocity")
        stays_true(level, 5, "vehicle keeps its height while it flies backward", period=0.1)
        change = abs(flight.gcs.local().z - start.z)
    finally:
        companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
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
    start = flight.gcs.local()
    for description, message in cases:
        _expect_refused(
            flight, lambda m=message: companion.pub_attitude.publish(m), ControlStatus.RESULT_INVALID, description
        )
        check(_tilt_deg(flight) < 5, f"{description} tilted the vehicle by {_tilt_deg(flight):.1f} deg")
    stays_true(lambda: _tilt_deg(flight) < 5 and (flight.gcs.speed() or 0) < 0.6, 2, "vehicle stays level and stopped")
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
        _expect_refused(flight, lambda p=publisher, m=message: p.publish(m), invalid, description)
        check((flight.gcs.speed() or 0) < 0.6, f"{description} moved the vehicle")
    stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 2, "vehicle does not move")


def position_target_below_the_floor_is_refused(flight):
    """Vortex F-19 (S-102, EC-14): a position target below the altitude floor of the companion is refused."""
    companion = flight.companion
    here = flight.gcs.local()
    check(-here.z > 8.0, f"scenario expects the vehicle above 8 m, it is at {-here.z:.1f} m")
    # 1 m below the take-off point: 3 m below the default floor (DDS_ALT_MIN 2)
    low = companion.trajectory(NED, position=(here.x, here.y, 1.0))
    _expect_refused(
        flight, lambda: companion.pub_traj.publish(low), ControlStatus.RESULT_INVALID, "a target below the floor"
    )
    stays_true(lambda: -flight.gcs.local().z > 8.0, 3, "vehicle keeps its height")


def takeoff_is_refused_in_flight(flight):
    """Vortex F-19 (EC-02): the take-off service refuses a vehicle that flies. It gave a descent before F-19."""
    companion = flight.companion
    _ensure_control(flight)
    start = flight.gcs.local()
    before = _rejected(flight)
    sent = pace_mark(flight)
    check(not companion.takeoff(5), "take-off was accepted in flight")
    wait_until(lambda: _rejected(flight) > before, 2, "the refusal in the control status")
    result = _status(flight).last_result
    check(result == ControlStatus.RESULT_DENIED, f"take-off was refused with result {result}, expected DENIED")
    stays_true(
        lambda: abs(flight.gcs.local().z - start.z) < 0.5, 5, "vehicle keeps its height after the refused take-off"
    )
    keep_pace(flight, sent)


def mode_service_accepts_only_guided(flight):
    """Vortex F-19 (S-88, EC-01): the mode service refuses each mode that is not GUIDED."""
    _ensure_control(flight)
    return check_mode_service_accepts_only(flight, GUIDED)


def vehicle_commands(flight):
    """The command service answers every command with a result code.

    Vortex F-19 (EC-03): the set-home part is inverted by design. Before
    F-19 the companion could move home in flight."""
    companion = flight.companion
    request = VehicleCommand.Request
    denied = ControlStatus.RESULT_DENIED

    response = companion.command(request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")

    # inverted by design (EC-03): home is the centre of the fences and the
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

    # the companion may switch the operator's fence on, but not off
    _refused_command(flight, denied, "fence disable", request.CMD_FENCE_ENABLE, param1=0)
    response = companion.command(request.CMD_FENCE_ENABLE, param1=1)
    check(response.accepted, f"fence enable refused with result {response.result}")
    wait_until(lambda: flight.gcs.fence_enabled(), 5, "fences reported as enabled")
    # a position target outside the operator's fence is refused
    here = flight.gcs.local()
    outside = companion.trajectory(NED, position=(here.x + 5000, here.y, here.z))
    _expect_refused(
        flight, lambda: companion.pub_traj.publish(outside), ControlStatus.RESULT_DENIED, "target outside the fence"
    )
    # the operator switches the fence off again for the rest of the flight
    flight.gcs.fence_enable(False)
    wait_until(lambda: flight.gcs.fence_enabled() is False, 5, "fences reported as disabled")

    _refused_command(flight, ControlStatus.RESULT_UNSUPPORTED, "an unknown command", 99)
    _refused_command(flight, ControlStatus.RESULT_INVALID, "a NaN parameter", request.CMD_HOLD, param1=float("nan"))
    # a segment command on a vehicle that has no companion segment (S-106)
    response = companion.command(request.CMD_END_SEGMENT)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NOT_READY,
        f"end segment on a Copter gave result {response.result}, expected NOT_READY",
    )
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "commands changed the vehicle state")
    latch = _status(flight).latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"the paced refusals set the latch {latch}")


# Vortex F-19 (watchdog fault): in the burst, a heartbeat with the session
# of the last response after each BURST_BEAT_EVERY requests, and a pause of
# BURST_BEAT_PAUSE s with no request in the air, so that the heartbeat
# arrives before the next request makes a new session
BURST_BEAT_EVERY = 20
BURST_BEAT_PAUSE = 0.2


def a_burst_of_requests_is_all_answered(flight):
    """Service requests sent back to back, on top of the telemetry, each get their answer.

    Vortex F-19 (watchdog fault): a request does not move the time of the
    heartbeat watchdog now. Before the change, the requests of a burst kept
    the authority with no heartbeat. Now the companion sends heartbeats with
    the session number of its last response in the burst, as a companion
    must. The heartbeats of the timer can carry a session number that a
    request in the air makes old: they do not count."""
    companion = flight.companion
    _ensure_control(flight)
    # One call at a time, as a companion makes them.  Overlapping calls on one
    # rclpy client from several threads lose about one response in 150 on the
    # client's side: the agent's log shows the autopilot answering every one.
    total = 300
    since = time.monotonic()
    sessions = set()
    for number in range(total):
        try:
            response = companion.request_authority()
        except CheckFailed as error:
            raise CheckFailed(f"request {number + 1} of {total}: {error}") from None
        check(response.granted, f"request {number + 1} of {total} was refused; {companion.describe()}")
        sessions.add(response.session)
        if (number + 1) % BURST_BEAT_EVERY == 0:
            companion.send_heartbeat()
            time.sleep(BURST_BEAT_PAUSE)
    took = time.monotonic() - since
    # Vortex F-19: each grant has its own session number, never zero
    check(len(sessions) == total, f"{total} grants gave only {len(sessions)} different session numbers")
    check(0 not in sessions, "a grant gave the session number zero")
    # the heartbeats carry the number of the last grant: they keep the
    # authority for longer than the heartbeat time limit (5 s)
    stays_true(
        lambda: _status(flight).authority != ControlStatus.AUTHORITY_RELEASED,
        6,
        "the session of the last grant feeds the heartbeat watchdog",
    )
    time.sleep(0.5)
    check(not flight.gcs.saw_text("service reply dropped", since), "the autopilot reported a dropped reply")
    delayed = flight.gcs.count_text("service reply delayed", since)
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "the burst disturbed the flight")
    return f"{total} requests answered in {took:.1f}s; {delayed} replies had to wait for room in the output stream"


def servo_command_is_limited_to_the_allowed_mask(flight):
    """Servo outputs can only be driven when allowed, and never when they fly the vehicle."""
    companion = flight.companion
    request = VehicleCommand.Request
    denied = ControlStatus.RESULT_DENIED
    # Vortex F-19: this scenario has 7 refusals. They are paced, and they
    # start after the refusals of the scenarios before this one are old
    bad_data_gap()

    _refused_command(flight, denied, "a servo outside the mask", request.CMD_SET_SERVO, param1=9, param2=1700)

    # the operator allows channel 9 and, by mistake, motor channel 1
    flight.gcs.param_set("DDS_SERVO_MASK", (1 << 8) | (1 << 0))
    response = companion.command(request.CMD_SET_SERVO, param1=9, param2=1700)
    check(response.accepted, f"allowed servo refused with result {response.result}")
    wait_until(lambda: flight.gcs.get("SERVO_OUTPUT_RAW").servo9_raw == 1700, 5, "servo 9 output of 1700")

    response = companion.command(request.CMD_SET_SERVO, param1=9, param2=9000)
    check(response.accepted, "out of range PWM was refused instead of limited")
    wait_until(
        lambda: flight.gcs.get("SERVO_OUTPUT_RAW").servo9_raw <= 2200, 5, "servo 9 output limited to its maximum"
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
    check(flight.gcs.armed() and flight.gcs.mode() == GUIDED, "servo commands disturbed the flight")
    latch = _status(flight).latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"the paced refusals set the latch {latch}")
    flight.gcs.param_set("DDS_SERVO_MASK", 0)


def pilot_mode_switch_takes_control(flight):
    """The pilot's mode switch takes the vehicle away from the companion at once."""
    companion = flight.companion
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")

    flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
    took = companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")

    # the companion is still sending, and must now be ignored. 30 setpoints
    # at 20 Hz take 1.5 s
    before = _rejected(flight)
    wait_until(lambda: _rejected(flight) > before + 30, 4, "30 setpoints to be refused after the pilot took over")
    check(
        _status(flight).last_result == ControlStatus.RESULT_NO_AUTHORITY, "setpoints not refused for lack of authority"
    )
    stays_true(lambda: flight.gcs.mode() == LOITER, 2, "vehicle stays in the pilot's mode")
    check(not companion.set_mode(GUIDED), "companion could change mode after the pilot took over")
    companion.stop_stream()
    _wait_stopped(flight)
    # Vortex F-19 (S-81): a pilot takeover sets no latch, and a stream that
    # continues is not bad data
    latch = _status(flight).latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"a pilot takeover set the latch {latch}")
    # Vortex F-19 (owner ruling S-112): inverted by design (S-112). Before
    # S-112 a new request gave the authority back at once. Now the pilot has
    # control: the request is refused, and it waits for the handover
    response = companion.request_authority()
    check(not response.granted, f"authority was granted after a pilot takeover; {companion.describe()}")
    check(
        response.reason == ControlStatus.REASON_PILOT_HAS_CONTROL,
        f"the request was refused with reason {response.reason}, expected PILOT_HAS_CONTROL",
    )
    stays_true(lambda: flight.gcs.mode() == LOITER, 1, "a refused request changes no mode")
    return f"authority released {took:.2f}s after the switch"


def ground_station_mode_change_takes_control(flight):
    """A mode change from the ground station takes the vehicle away from the companion."""
    companion = flight.companion
    _ensure_control(flight)
    flight.gcs.set_mode(LOITER)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 3, ControlStatus.REASON_GCS_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")


def a_pilot_change_to_guided_takes_control(flight):
    """Vortex F-19 (EC-12, decision C-5): the pilot selects GUIDED with the mode switch while the companion
    flies the vehicle in GUIDED. The pilot has the vehicle then: it stops. No latch is set.

    Before F-19 this request changed nothing, and the companion kept the vehicle.

    Owner ruling S-112: the last part is inverted by design (S-112). The
    request of the companion is refused (PILOT_HAS_CONTROL) and waits. The
    pilot moves the mode switch away from GUIDED and back: that selection of
    GUIDED grants the waiting request at once (HANDOVER_GRANTED)."""
    companion = flight.companion
    check(flight.gcs.mode() == LOITER, f"scenario expects the mode LOITER of the pilot, the mode is {flight.gcs.mode()}")
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(-2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx < -1.5, 10, "vehicle under companion control")
    try:
        flight.pilot.set(MODE_CHANNEL, PWM_GUIDED)
        took = companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
        check(flight.gcs.mode() == GUIDED, f"mode changed to {flight.gcs.mode()}")
        # the stream of the companion continues, to no effect
        _wait_stopped(flight)
        before = _rejected(flight)
        stays_true(
            lambda: flight.gcs.mode() == GUIDED and (flight.gcs.speed() or 0) < 0.6,
            3,
            "vehicle obeys the pilot, not the stream",
        )
        check(_rejected(flight) > before + 30, "the stream of the companion was not refused for 3 s")
        result = _status(flight).last_result
        check(result == ControlStatus.RESULT_NO_AUTHORITY, f"the stream was refused with result {result}")
        latch = _status(flight).latch_reason
        check(latch == ControlStatus.LATCH_NONE, f"a mode change by the pilot set the latch {latch}")
        companion.stop_stream()

        # inverted by design (S-112): the pilot selected GUIDED before the
        # request, so the request waits
        response = companion.request_authority()
        check(
            not response.granted and response.reason == ControlStatus.REASON_PILOT_HAS_CONTROL,
            f"the request after the pilot selected GUIDED gave granted={response.granted} reason={response.reason}",
        )
        stays_true(
            lambda: _status(flight).authority == ControlStatus.AUTHORITY_RELEASED, 2, "the request waits"
        )
        # the pilot moves the switch away and back to GUIDED: the handover
        flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
        wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")
        check(_status(flight).request_waiting, f"the pilot's loiter ended the waiting request; {companion.describe()}")
        selected = time.monotonic()
        flight.pilot.set(MODE_CHANNEL, PWM_GUIDED)
        companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2, ControlStatus.REASON_HANDOVER_GRANTED)
        handed = time.monotonic() - selected
        check(_status(flight).session == response.session, "the handover did not keep the session of the request")
    finally:
        companion.stop_stream()
        # the pilot puts the switch back: the pilot has control again
        flight.pilot.set(MODE_CHANNEL, PWM_LOITER)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")
    return f"authority released {took:.2f}s after the switch; handover {handed:.2f}s after the switch to GUIDED"


def a_station_change_to_guided_takes_control(flight):
    """Vortex F-19 (EC-12, decision C-5): the station selects GUIDED while the companion has the vehicle
    in GUIDED. The station has the vehicle then. No latch is set.

    Owner ruling S-112: the station has control. A request of the companion
    after the selection is refused (PILOT_HAS_CONTROL): a selection before
    the request does not grant it."""
    companion = flight.companion
    _ensure_control(flight)
    flight.gcs.set_mode(GUIDED)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 3, ControlStatus.REASON_GCS_MODE_CHANGE)
    check(flight.gcs.mode() == GUIDED, f"mode changed to {flight.gcs.mode()}")
    latch = _status(flight).latch_reason
    check(latch == ControlStatus.LATCH_NONE, f"a mode change by the station set the latch {latch}")
    check(_status(flight).pilot_has_control, f"the station selection gave no pilot has control; {companion.describe()}")
    response = companion.request_authority()
    check(
        not response.granted and response.reason == ControlStatus.REASON_PILOT_HAS_CONTROL,
        f"the request after the station selected GUIDED gave granted={response.granted} reason={response.reason}",
    )
    stays_true(
        lambda: _status(flight).authority == ControlStatus.AUTHORITY_RELEASED, 2, "authority stays with the station"
    )


REQUEST_TEXT = "Companion requests control"


def pilot_has_control_refuses_the_companion(flight):
    """Vortex F-19 (owner ruling S-112): after a mode selection of the station in flight the station has
    control. The request of the companion is refused with the reason PILOT_HAS_CONTROL and waits. Each
    command that changes the mode or moves the vehicle is refused. The stations get the text
    "Companion requests control", at most one time in 10 s. No latch is set."""
    companion = flight.companion
    check(flight.gcs.mode() == LOITER, f"scenario expects the mode LOITER of the station, the mode is {flight.gcs.mode()}")
    check(_status(flight).pilot_has_control, f"scenario expects the state pilot has control; {companion.describe()}")
    since = time.monotonic()
    response = companion.request_authority()
    check(not response.granted, f"authority was granted while the station has control; {companion.describe()}")
    check(
        response.reason == ControlStatus.REASON_PILOT_HAS_CONTROL,
        f"the request was refused with reason {response.reason}, expected PILOT_HAS_CONTROL",
    )
    check(response.session != 0, "the refusal gave no session number for the waiting request")
    wait_until(
        lambda: _status(flight).request_waiting and _status(flight).reason == ControlStatus.REASON_PILOT_HAS_CONTROL,
        2,
        "the waiting request in the control status",
    )

    # the text. An earlier request in the last 10 s can delay it: ask again each 2 s
    def text_seen():
        if flight.gcs.saw_text(REQUEST_TEXT, since):
            return True
        companion.request_authority()
        return False

    wait_until(text_seen, 12, f"the text '{REQUEST_TEXT}' to the stations", period=2.0)
    first_text = time.monotonic()

    # the commands that change the mode or move the vehicle
    request = VehicleCommand.Request
    check(not companion.set_mode(GUIDED), "the mode service accepted GUIDED while the station has control")
    for command in (request.CMD_HOLD, request.CMD_LAND, request.CMD_RTL):
        result = companion.command(command)
        check(
            not result.accepted and result.result == ControlStatus.RESULT_NO_AUTHORITY,
            f"command {command} gave accepted={result.accepted} result={result.result}",
        )
    check(not companion.takeoff(5), "the take-off service was accepted while the station has control")
    velocity = companion.trajectory(NED, velocity=(2, 0, 0))
    _expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NO_AUTHORITY, "a velocity setpoint"
    )
    stays_true(
        lambda: flight.gcs.mode() == LOITER and (flight.gcs.speed() or 0) < 0.6, 2, "the vehicle obeys the station"
    )

    # a second request in 10 s: the same waiting request, and no second text
    check(time.monotonic() - first_text < 8, "the scenario took too long for the check of the text interval")
    again = companion.request_authority()
    check(again.session == response.session, f"a second request gave the session {again.session}, not {response.session}")
    time.sleep(1.0)
    texts = flight.gcs.count_text(REQUEST_TEXT, since)
    check(texts == 1, f"the stations got the text {texts} times in less than 10 s")
    message = _status(flight)
    check(message.latch_reason == ControlStatus.LATCH_NONE, f"the refusals set the latch {message.latch_reason}")
    check(message.request_waiting, f"the commands ended the waiting request; {companion.describe()}")
    return f"refused with PILOT_HAS_CONTROL, text {first_text - since:.1f}s after the first request"


def station_guided_grants_the_waiting_request(flight):
    """Vortex F-19 (owner ruling S-112): the station shows the request to the pilot, the pilot confirms, and
    the station selects GUIDED. The vehicle grants the waiting request at once, with the session number of
    the request (HANDOVER_GRANTED). The companion flies at once."""
    companion = flight.companion
    message = _status(flight)
    check(message.request_waiting, f"scenario expects a waiting request; {companion.describe()}")
    session = companion.session
    check(session == message.session, f"the heartbeats carry {session}, the waiting request has {message.session}")
    selected = time.monotonic()
    flight.gcs.set_mode(GUIDED)
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 2, ControlStatus.REASON_HANDOVER_GRANTED)
    took = time.monotonic() - selected
    message = _status(flight)
    check(message.session == session, f"the handover gave the session {message.session}, not {session}")
    check(not message.pilot_has_control and not message.request_waiting, f"the state continues; {companion.describe()}")
    check(flight.gcs.mode() == GUIDED, f"the mode is {flight.gcs.mode()}, expected GUIDED")
    # the companion flies with no new request, and its heartbeats keep the authority
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control after the handover")
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    _wait_stopped(flight)
    stays_true(
        lambda: _status(flight).authority != ControlStatus.AUTHORITY_RELEASED,
        6,
        "the heartbeats with the session of the request keep the authority",
    )
    return f"granted {took:.2f}s after the station selected GUIDED"


def pilot_has_control_ends_at_the_disarm(flight):
    """Vortex F-19 (owner ruling S-112): the state "pilot has control" ends at the disarm. The station lands
    the vehicle. On the ground the companion gets the authority with a normal request, and flies again."""
    companion = flight.companion
    check(_status(flight).pilot_has_control, f"scenario expects the state pilot has control; {companion.describe()}")
    flight.gcs.set_mode(LAND)
    wait_until(lambda: flight.gcs.mode() == LAND, 5, "the land mode from the station")
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    wait_until(
        lambda: not _status(flight).pilot_has_control and not _status(flight).request_waiting,
        3,
        "the end of the state at the disarm",
    )
    response = companion.request_authority()
    check(response.granted, f"authority was not granted on the ground after the disarm, reason {response.reason}")
    check(response.reason == ControlStatus.REASON_GRANTED, f"the grant gave the reason {response.reason}")
    # the take-off again, as after a latch
    relaunch(flight, GUIDED, LAND, TAKEOFF_ALT)
    return "the state ended at the disarm; control again on the ground"


def ground_station_guided_target_takes_control(flight):
    """A guided target from the ground station outranks the companion."""
    companion = flight.companion
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")

    flight.gcs.send_guided_velocity(0, 0, 0)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_GCS_OVERRIDE)
    check(flight.gcs.mode() == GUIDED, "mode changed")
    _wait_stopped(flight)
    before = _rejected(flight)
    wait_until(lambda: _rejected(flight) > before + 5, 3, "companion setpoints to be refused")
    companion.stop_stream()
    stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 2, "vehicle obeys the ground station, not the companion")


def rc_cutoff_switch_locks_the_companion_out(flight):
    """The pilot's cut-off switch removes authority and refuses every request while it is on."""
    companion = flight.companion
    flight.pilot.set(CUTOFF_CHANNEL, 1100)
    flight.gcs.param_set("DDS_RC_CUT_CH", CUTOFF_CHANNEL)
    try:
        _ensure_control(flight)
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(-2, 0, 0)))
        wait_until(lambda: flight.gcs.local().vx < -1.5, 10, "vehicle under companion control")

        flight.pilot.set(CUTOFF_CHANNEL, 1900)
        took = companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_RC_CUTOFF)
        check(_status(flight).rc_cutoff, "cut-off not reported in the control status")
        _wait_stopped(flight)
        check(flight.gcs.mode() == GUIDED, "mode changed")

        response = companion.request_authority()
        check(not response.granted, "authority granted while the cut-off switch was on")
        check(response.reason == ControlStatus.REASON_RC_CUTOFF, f"refusal reason was {response.reason}")
        check(not companion.set_mode(LOITER), "mode change accepted while cut off")
        check(not companion.arm(False), "disarm accepted while cut off")
        response = companion.command(VehicleCommand.Request.CMD_LAND)
        check(not response.accepted, "command accepted while cut off")
        stays_true(
            lambda: (flight.gcs.speed() or 0) < 0.6 and flight.gcs.mode() == GUIDED, 2, "vehicle ignores the companion"
        )
        companion.stop_stream()

        # switching the cut-off back off does not return control by itself
        flight.pilot.set(CUTOFF_CHANNEL, 1100)
        wait_until(lambda: not _status(flight).rc_cutoff, 2, "cut-off to clear")
        check(_status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "authority came back without a request")
        response = companion.request_authority()
        check(response.granted, "authority not granted after the cut-off was cleared")
        return f"authority released {took:.2f}s after the switch"
    finally:
        companion.stop_stream()
        flight.pilot.set(CUTOFF_CHANNEL, 1100)


def losing_control_stops_a_position_target(flight):
    """A vehicle on its way to the companion's position target stops when the companion loses or gives up control."""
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
        companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_RC_CUTOFF)
        stopped = _wait_stopped(flight)
        travelled = flight.gcs.local().x - start.x
        check(
            travelled < 120,
            f"vehicle carried on for {travelled:.0f} m toward the companion's target after the cut-off",
        )
        stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 3, "vehicle stays where the pilot stopped it")
        flight.pilot.set(CUTOFF_CHANNEL, 1100)
        wait_until(lambda: not _status(flight).rc_cutoff, 2, "cut-off to clear")

        # the same when the companion gives the vehicle up by itself
        _ensure_control(flight)
        back = companion.trajectory(NED, position=(start.x - 200, start.y, start.z))
        for _ in range(3):
            companion.pub_traj.publish(back)
            time.sleep(0.05)
        wait_until(lambda: flight.gcs.local().vx < -3.0, 15, "vehicle on its way to another far target")
        response = companion.release_authority()
        check(not response.granted, "authority still held after release")
        _wait_stopped(flight)
        check(
            flight.gcs.local().x - start.x > -150,
            "vehicle carried on to the target after the companion gave up control",
        )
        stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 2, "vehicle holds after the companion gave up control")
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

    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2, ControlStatus.REASON_SETPOINT_TIMEOUT)
    time.sleep(1.0)
    first = flight.gcs.yaw()
    time.sleep(1.5)
    drift = abs((flight.gcs.yaw() - first + math.pi) % (2 * math.pi) - math.pi)
    check(drift < 0.15, f"vehicle kept turning after the hold: {drift:.2f} rad in 1.5 s")
    return f"heading moved {math.degrees(drift):.1f} deg in the 1.5 s after the hold"


def ground_station_fly_to_and_commands_take_control(flight):
    """Every way a ground station directs a vehicle in guided mode outranks the companion."""
    companion = flight.companion
    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")
    # "fly to here", as a guided mission item
    here = flight.gcs.local()
    flight.gcs.send_fly_to_here()
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_GCS_OVERRIDE)

    def back_at_the_fly_to_point():
        local = flight.gcs.local()
        return math.hypot(local.x - here.x, local.y - here.y) < 0.8 and (flight.gcs.speed() or 99) < 0.3

    # the vehicle overshoots while it brakes, and then goes back to where the operator sent it
    wait_until(back_at_the_fly_to_point, 30, "vehicle at the ground station's fly-to point")
    stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 2, "vehicle obeys the ground station's fly-to")
    companion.stop_stream()

    _ensure_control(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")
    # a guided command sent as COMMAND_LONG
    flight.gcs.send_condition_yaw(90)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_GCS_OVERRIDE)
    _wait_stopped(flight)
    stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 2, "vehicle obeys the ground station's command")
    companion.stop_stream()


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
    """The RC-loss failsafe still trips while the companion streams setpoints, and takes control from it.

    Vortex F-19 (S-81): the failsafe also sets the latch. The scenario ends with a new take-off."""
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
        companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_FAILSAFE_MODE_CHANGE)
        # the companion keeps streaming, to no effect
        stays_true(lambda: flight.gcs.mode() in (RTL, SMART_RTL, LAND), 2, "the failsafe keeps the vehicle")
    finally:
        companion.stop_stream()
        flight.gcs.param_set("SIM_RC_FAIL", 0)
        flight.gcs.param_set("FS_THR_ENABLE", 0)
    throttle = flight.pilot.pwm[2]
    wait_until(lambda: abs((flight.gcs.rc(3) or 0) - throttle) < 50, 5, "receiver input back")
    mode = flight.gcs.mode()
    # Vortex F-19 (S-81): the companion gets no authority before the disarm
    expect_locked_out(flight, (ControlStatus.LATCH_FAILSAFE,))
    _relaunch(flight)
    return f"failsafe {took:.2f}s after the receiver went quiet (mode {mode}); control again after a disarm"


def heartbeat_loss_holds(flight):
    """Companion dies while flying the vehicle: hold first, then authority is removed."""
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

    hold = companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2, ControlStatus.REASON_SETPOINT_TIMEOUT)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 4, ControlStatus.REASON_HEARTBEAT_TIMEOUT)
    released = time.monotonic() - died
    check(1.6 < released < 3.2, f"authority released {released:.2f}s after the companion died, expected about 2s")
    _wait_stopped(flight)
    stays_true(
        lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed(), 3, "vehicle holds in guided and waits for the pilot"
    )
    check(flight.gcs.saw_text("companion lost, holding", died), "operator was not told the companion was lost")
    # Vortex F-19 (S-81): the vehicle is armed, so the heartbeat loss sets the latch
    companion.wait_latch(ControlStatus.LATCH_HEARTBEAT_TIMEOUT, 2)
    return f"hold at {hold:.2f}s, released at {released:.2f}s"


def companion_must_ask_again_after_heartbeat_loss(flight):
    """A companion that comes back gets no control in this flight, not by a stream and not by a request.

    Vortex F-19 (S-81): inverted by design. Before F-19 a new request gave
    the control back at once. Now the request is refused until the disarm."""
    companion = flight.companion
    check(_status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "scenario expects authority to be released")
    companion.heartbeat_enabled = True
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    before = _rejected(flight)
    wait_until(lambda: _rejected(flight) > before + 5, 3, "setpoints from the returned companion to be refused")
    stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 2, "vehicle keeps holding")
    check(_status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "authority came back without a request")
    companion.stop_stream()

    # inverted by design (S-81): the request is refused
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    stays_true(
        lambda: flight.gcs.mode() == GUIDED and (flight.gcs.speed() or 0) < 0.6, 2, "vehicle keeps holding"
    )

    # after a landing and a disarm the companion flies the vehicle again
    _relaunch(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control again")
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    _wait_stopped(flight)


def heartbeat_loss_returns_home(flight):
    """With the loss action set to RTL the vehicle heads home when the companion dies."""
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

    died = time.monotonic()
    companion.stop_stream()
    companion.heartbeat_enabled = False
    wait_until(lambda: flight.gcs.mode() in (RTL, SMART_RTL), 4, "return to launch")
    took = time.monotonic() - died
    check(
        _status(flight).reason == ControlStatus.REASON_HEARTBEAT_TIMEOUT
        or companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 2, ControlStatus.REASON_HEARTBEAT_TIMEOUT) >= 0,
        "authority not released for heartbeat loss",
    )
    flight.gcs.wait_text("companion lost, returning", died, "operator was not told the vehicle is returning")
    return f"returning {took:.2f}s after the companion died (mode {flight.gcs.mode()})"


def companion_stays_locked_out_after_heartbeat_loss(flight):
    """A companion that comes back cannot take the vehicle from the return of the loss action.

    Vortex F-19 (S-81): inverted by design. Before F-19 this scenario had
    the name companion_takes_the_vehicle_back_from_rtl: a request and a mode
    change gave the vehicle back to the companion in the same flight."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    check(not companion.set_mode(GUIDED), "the mode service accepted a companion that is locked out")
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NO_AUTHORITY,
        f"hold from a companion that is locked out gave result {response.result}",
    )
    stays_true(lambda: flight.gcs.mode() in (RTL, SMART_RTL, LAND), 5, "the loss action keeps the vehicle")
    _relaunch(flight)


def heartbeat_loss_lands(flight):
    """With the loss action set to Land the vehicle lands when the companion dies."""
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
    wait_until(lambda: flight.gcs.mode() == LAND, 4, "land mode")
    took = time.monotonic() - died
    flight.gcs.wait_text("companion lost, landing", died, "operator was not told the vehicle is landing")

    # Vortex F-19 (S-81): inverted by design. Before F-19 the companion took
    # the vehicle back before it reached the ground. Now it cannot: the
    # vehicle lands and disarms, and the disarm ends the latch
    companion.heartbeat_enabled = True
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT,))
    landed = wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    companion.wait_latch(ControlStatus.LATCH_NONE, 2)
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    _relaunch(flight)
    return f"landing {took:.2f}s after the companion died, on the ground {landed:.0f}s later"


def dds_link_loss_and_recovery(flight):
    """The DDS agent dies in flight: the vehicle holds. With the link back, control works again after a disarm.

    Vortex F-19 (S-81): inverted by design. Before F-19 the control came
    back in the same flight when the link was back."""
    companion = flight.companion
    _ensure_control(flight)
    wait_until(lambda: _status(flight).loss_action == 0, 3, "loss action back to hold")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")

    died = time.monotonic()
    flight.agent.stop()
    wait_until(
        lambda: flight.gcs.saw_text("setpoint timeout, holding", died), 3, "setpoint timeout reported to the operator"
    )
    wait_until(
        lambda: flight.gcs.saw_text("companion lost, holding", died), 5, "companion loss reported to the operator"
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
    check(_status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "authority survived the link loss")

    # inverted by design (S-81): the heartbeat time limit or the lost link set the latch
    expect_locked_out(flight, (ControlStatus.LATCH_HEARTBEAT_TIMEOUT, ControlStatus.LATCH_LINK_LOST))
    _relaunch(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(-2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx < -1.5, 10, "vehicle under companion control over the new link")
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    _wait_stopped(flight)
    return f"link back {reconnect:.1f}s after the agent restarted"


def return_and_land(flight):
    """Return to launch by command, then land by command, and disarm on the ground."""
    companion = flight.companion
    _ensure_control(flight)
    response = companion.command(VehicleCommand.Request.CMD_RTL)
    check(response.accepted, f"return to launch refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == RTL, 3, "RTL mode")
    # the companion asked for this itself, so it keeps authority
    stays_true(
        lambda: _status(flight).authority != ControlStatus.AUTHORITY_RELEASED,
        2,
        "authority kept through the companion's own mode change",
    )

    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.accepted, f"land refused with result {response.result}")
    wait_until(lambda: flight.gcs.mode() == LAND, 3, "land mode")
    wait_until(lambda: not flight.gcs.armed(), 90, "vehicle to land and disarm")
    check(
        _status(flight).authority != ControlStatus.AUTHORITY_RELEASED,
        f"authority lost during landing: {companion.describe()}",
    )


# D-50: the IMU, time and clock topics at 10 Hz (DDS_IMU_MS, DDS_TIME_MS, DDS_CLK_MS)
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
    no_authority_is_refused,
    handshake,
    safety_parameters_are_protected,
    set_home_values_are_checked_on_the_ground,
    takeoff_needs_an_armed_vehicle,
    arming_needs_the_cutoff_switch,
    restarted_companion_cannot_continue_an_old_grant,
    attitude_setpoint_cannot_take_off,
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
    mode_service_accepts_only_guided,
    vehicle_commands,
    a_burst_of_requests_is_all_answered,
    servo_command_is_limited_to_the_allowed_mask,
    pilot_mode_switch_takes_control,
    a_pilot_change_to_guided_takes_control,
    ground_station_mode_change_takes_control,
    pilot_has_control_refuses_the_companion,
    station_guided_grants_the_waiting_request,
    a_station_change_to_guided_takes_control,
    pilot_has_control_ends_at_the_disarm,
    ground_station_guided_target_takes_control,
    rc_cutoff_switch_locks_the_companion_out,
    losing_control_stops_a_position_target,
    hold_stops_a_commanded_turn,
    ground_station_fly_to_and_commands_take_control,
    the_companion_is_never_rc_input,
    rc_loss_failsafe_while_the_companion_flies,
    heartbeat_loss_holds,
    companion_must_ask_again_after_heartbeat_loss,
    heartbeat_loss_returns_home,
    companion_stays_locked_out_after_heartbeat_loss,
    heartbeat_loss_lands,
    dds_link_loss_and_recovery,
    return_and_land,
]


def setup_pilot(flight):
    """Put the simulated transmitter in a known state before the firmware reads it."""
    flight.pilot.set(MODE_CHANNEL, PWM_STABILIZE)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)


__all__ = ["PARAMS", "SCENARIOS", "setup_pilot", "Companion"]
