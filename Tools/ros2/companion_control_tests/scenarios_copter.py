#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight scenarios for the DDS companion control interface.

The scenarios run in order on one continuous flight: handshake, take-off,
every setpoint type, every way control can be taken away, every watchdog
stage, a loss of the DDS link, and a landing.
"""

import math
import time

from harness import NAN, CheckFailed, Companion, check, critical, quaternion_from_euler, stays_true, wait_until
from helpers import ensure_control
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

# RC channel configured as the pilot's cut-off switch
CUTOFF_CHANNEL = 10

TAKEOFF_ALT = 10.0

NED = TrajectorySetpoint.FRAME_LOCAL_NED
ENU = TrajectorySetpoint.FRAME_LOCAL_ENU

PARAMS = {
    # the operator lets the companion change parameters
    "DDS_OPTIONS": 2,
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
    """The companion cannot change the parameters that limit it or that the pilot relies on."""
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
    result = companion.set_param("GUID_TIMEOUT", 3.0)
    check(result.successful, f"an ordinary parameter was refused: {result.reason}")
    status = _status(flight)
    check(status.heartbeat_timeout_ms == 5000, f"heartbeat timeout is {status.heartbeat_timeout_ms}, expected 5000")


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
    """Malformed setpoints never reach the flight controller and never wake the vehicle from a hold."""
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


def vehicle_commands(flight):
    """The command service answers every command with a result code."""
    companion = flight.companion
    request = VehicleCommand.Request

    response = companion.command(request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")

    response = companion.command(request.CMD_SET_HOME, param1=1)
    check(response.accepted, f"set home to current location refused with result {response.result}")
    response = companion.command(request.CMD_SET_HOME, latitude=200.0, longitude=10.0, altitude=10.0)
    check(response.result == ControlStatus.RESULT_INVALID, f"impossible home accepted: result {response.result}")
    response = companion.command(request.CMD_SET_HOME, latitude=float("nan"), longitude=10.0, altitude=10.0)
    check(response.result == ControlStatus.RESULT_INVALID, f"NaN home accepted: result {response.result}")

    # the companion may switch the operator's fence on, but not off
    response = companion.command(request.CMD_FENCE_ENABLE, param1=0)
    check(response.result == ControlStatus.RESULT_DENIED, f"fence disable gave result {response.result}")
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

    response = companion.command(99)
    check(response.result == ControlStatus.RESULT_UNSUPPORTED, f"unknown command gave result {response.result}")
    response = companion.command(request.CMD_HOLD, param1=float("nan"))
    check(response.result == ControlStatus.RESULT_INVALID, f"NaN parameter gave result {response.result}")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "commands changed the vehicle state")


def a_burst_of_requests_is_all_answered(flight):
    """Service requests sent back to back, on top of the telemetry, each get their answer."""
    companion = flight.companion
    _ensure_control(flight)
    # One call at a time, as a companion makes them.  Overlapping calls on one
    # rclpy client from several threads lose about one response in 150 on the
    # client's side: the agent's log shows the autopilot answering every one.
    total = 300
    since = time.monotonic()
    for number in range(total):
        try:
            response = companion.request_authority()
        except CheckFailed as error:
            raise CheckFailed(f"request {number + 1} of {total}: {error}") from None
        check(response.granted, f"request {number + 1} of {total} was refused")
    took = time.monotonic() - since
    time.sleep(0.5)
    check(not flight.gcs.saw_text("service reply dropped", since), "the autopilot reported a dropped reply")
    delayed = flight.gcs.count_text("service reply delayed", since)
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "the burst disturbed the flight")
    return f"{total} requests answered in {took:.1f}s; {delayed} replies had to wait for room in the output stream"


def servo_command_is_limited_to_the_allowed_mask(flight):
    """Servo outputs can only be driven when allowed, and never when they fly the vehicle."""
    companion = flight.companion
    request = VehicleCommand.Request

    response = companion.command(request.CMD_SET_SERVO, param1=9, param2=1700)
    check(response.result == ControlStatus.RESULT_DENIED, f"servo outside the mask gave result {response.result}")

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

    response = companion.command(request.CMD_SET_SERVO, param1=1, param2=1900)
    check(response.result == ControlStatus.RESULT_DENIED, f"motor output could be driven: result {response.result}")
    response = companion.command(request.CMD_SET_SERVO, param1=12, param2=1500)
    check(response.result == ControlStatus.RESULT_DENIED, f"servo outside the mask gave result {response.result}")
    for channel in (0, -3, 200, float("nan")):
        response = companion.command(request.CMD_SET_SERVO, param1=channel, param2=1500)
        check(response.result == ControlStatus.RESULT_INVALID, f"servo channel {channel} gave result {response.result}")
    check(flight.gcs.armed() and flight.gcs.mode() == GUIDED, "servo commands disturbed the flight")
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

    # the companion is still sending, and must now be ignored
    before = _rejected(flight)
    wait_until(lambda: _rejected(flight) > before + 5, 3, "setpoints to be refused after the pilot took over")
    check(
        _status(flight).last_result == ControlStatus.RESULT_NO_AUTHORITY, "setpoints not refused for lack of authority"
    )
    stays_true(lambda: flight.gcs.mode() == LOITER, 2, "vehicle stays in the pilot's mode")
    check(not companion.set_mode(GUIDED), "companion could change mode after the pilot took over")
    companion.stop_stream()
    _wait_stopped(flight)
    return f"authority released {took:.2f}s after the switch"


def ground_station_mode_change_takes_control(flight):
    """A mode change from the ground station takes the vehicle away from the companion."""
    companion = flight.companion
    _ensure_control(flight)
    flight.gcs.set_mode(LOITER)
    companion.wait_authority(ControlStatus.AUTHORITY_RELEASED, 3, ControlStatus.REASON_GCS_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")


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
    """The RC-loss failsafe still trips while the companion streams setpoints, and takes control from it."""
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
    return f"failsafe {took:.2f}s after the receiver went quiet (mode {flight.gcs.mode()})"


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
    return f"hold at {hold:.2f}s, released at {released:.2f}s"


def companion_must_ask_again_after_heartbeat_loss(flight):
    """A companion that comes back does not get control back without asking."""
    companion = flight.companion
    check(_status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "scenario expects authority to be released")
    companion.heartbeat_enabled = True
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    before = _rejected(flight)
    wait_until(lambda: _rejected(flight) > before + 5, 3, "setpoints from the returned companion to be refused")
    stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 2, "vehicle keeps holding")
    check(_status(flight).authority == ControlStatus.AUTHORITY_RELEASED, "authority came back without a request")

    response = companion.request_authority()
    check(response.granted, "authority not granted to the returned companion")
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
    check(flight.gcs.saw_text("companion lost, returning", died), "operator was not told the vehicle is returning")
    return f"returning {took:.2f}s after the companion died (mode {flight.gcs.mode()})"


def companion_takes_the_vehicle_back_from_rtl(flight):
    """A healthy companion can take the vehicle back by asking and changing mode."""
    _ensure_control(flight)
    wait_until(lambda: flight.gcs.mode() == GUIDED, 5, "vehicle back in guided")
    _wait_stopped(flight, timeout=15)
    stays_true(
        lambda: _status(flight).authority == ControlStatus.AUTHORITY_ACTIVE, 2, "companion keeps authority after RTL"
    )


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
    check(flight.gcs.saw_text("companion lost, landing", died), "operator was not told the vehicle is landing")

    # take it back before it reaches the ground so the flight can continue
    _ensure_control(flight)
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    _wait_stopped(flight, timeout=15)
    return f"landing {took:.2f}s after the companion died"


def dds_link_loss_and_recovery(flight):
    """The DDS agent dies in flight: the vehicle holds, and control works again once the link is back."""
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

    _ensure_control(flight)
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
    vehicle_commands,
    a_burst_of_requests_is_all_answered,
    servo_command_is_limited_to_the_allowed_mask,
    pilot_mode_switch_takes_control,
    ground_station_mode_change_takes_control,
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
    companion_takes_the_vehicle_back_from_rtl,
    heartbeat_loss_lands,
    dds_link_loss_and_recovery,
    return_and_land,
]


def setup_pilot(flight):
    """Put the simulated transmitter in a known state before the firmware reads it."""
    flight.pilot.set(MODE_CHANNEL, PWM_STABILIZE)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)


__all__ = ["PARAMS", "SCENARIOS", "setup_pilot", "Companion"]
