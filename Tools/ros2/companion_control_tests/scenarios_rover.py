#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Rover scenarios for the DDS companion control interface.

Vortex F-19 (owner rulings S-122 to S-129, R1, R2): the flight mode is the
authority. The station arms, and GUIDED gives the control to the
companion. In GUIDED the companion selects only a safety mode (HOLD, RTL,
SMART_RTL) while the rover is armed. After a loss of the companion there
is no latch: the next heartbeat or a choice of GUIDED by the station gives
the control back.
"""

import math
import time

from harness import SKIP_TEXT, check, critical, stays_true, wait_until
from helpers import (
    check_arming_needs_the_cutoff,
    check_fast_entry_ends_the_loss,
    check_fence_off_ends_control,
    check_fence_refuses_a_far_target,
    check_loss_wait_returns,
    check_mode_block,
    check_mode_rule_in_flight,
    check_station_target_takes_control,
    companion_selects_guided_on_the_ground,
    east,
    ensure_control,
    expect_refused,
    north,
    refusals_before,
    rejected,
    safety_modes_are_refused,
    station_gives_control,
    status,
    stop_and_hold,
    wait_stopped,
)
from pymavlink import mavutil

from ardupilot_msgs.msg import AttitudeSetpoint, ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand

# Rover mode numbers
MANUAL, HOLD, AUTO, RTL, SMART_RTL, GUIDED = 0, 4, 10, 11, 12, 15
# Vortex F-18, F-19 (owner ruling R2): the modes that the companion can select while the rover is armed
SAFETY_MODES = (HOLD, RTL, SMART_RTL)

# RC channel used for the pilot's mode switch and its positions
MODE_CHANNEL = 8
PWM_MANUAL = 1100
PWM_HOLD = 1900

NED = TrajectorySetpoint.FRAME_LOCAL_NED
ENU = TrajectorySetpoint.FRAME_LOCAL_ENU

# RC channel of the pilot's cut-off switch
CUTOFF_CHANNEL = 10

PARAMS = {
    # Vortex F-19 (S-90): companion control needs the cut-off channel, or the vehicle does not arm
    "DDS_RC_CUT_CH": CUTOFF_CHANNEL,
    "MODE_CH": MODE_CHANNEL,
    "MODE1": MANUAL,
    "MODE6": HOLD,
    "FS_THR_ENABLE": 0,
}


def setup_pilot(flight):
    flight.pilot.set(MODE_CHANNEL, PWM_MANUAL)
    flight.pilot.set(CUTOFF_CHANNEL, 1100)
    # throttle and steering sticks centred
    flight.pilot.set(3, 1500)
    flight.pilot.set(1, 1500)


@critical
def not_in_control_on_the_ground(flight):
    """Owner rulings S-122, S-125: disarmed, the companion is not in control. Its arm request is refused
    (DENIED): only the pilot or the station arms. A setpoint gets NOT_READY."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    check(not status(flight).in_control, f"the companion is in control at the start; {companion.describe()}")
    before = refusals_before(flight)
    check(not companion.arm(True), "the companion armed the vehicle")
    wait_until(lambda: rejected(flight) > before, 2, "the refusal of the arm in the control status")
    check(status(flight).last_result == ControlStatus.RESULT_DENIED, "the arm of the companion was not DENIED")
    velocity = companion.trajectory(NED, velocity=(1, 0, 0))
    expect_refused(
        flight, lambda: companion.pub_traj.publish(velocity), ControlStatus.RESULT_NOT_READY, "trajectory setpoint"
    )
    check(not flight.gcs.armed(), "vehicle armed")


@critical
def station_arms_in_guided(flight):
    """The companion selects guided while disarmed (R2), and the station arms (S-125). Armed in GUIDED the
    companion is in control."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    companion_selects_guided_on_the_ground(flight, GUIDED)
    flight.gcs.arm(120)
    companion.wait_control(True, 3)


def arming_needs_the_cutoff_switch(flight):
    """Vortex F-19 (S-90, S-105): with no RC cut-off channel the vehicle does not arm.

    Owner ruling S-125: the station arms. The companion never arms, also
    when the vehicle is ready; it disarms the rover."""
    check_arming_needs_the_cutoff(flight, GUIDED, CUTOFF_CHANNEL, PARAMS.get("DDS_OPTIONS", 0), 120, leave_armed=True)


def velocity_setpoint_drives_east(flight):
    """A velocity to the east turns the rover east and drives it."""
    companion = flight.companion
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: east(flight) > 1.4, 25, "2 m/s east")
    check(abs(north(flight)) < 0.8, f"rover is also moving north/south at {north(flight):.2f} m/s")
    check(status(flight).setpoint_type == ControlStatus.SETPOINT_VELOCITY, "setpoint type not reported as velocity")
    return f"vn={north(flight):.2f} ve={east(flight):.2f}"


def setpoint_timeout_stops(flight):
    """When the setpoint stream stops the rover stops, and the companion stays in control (S-122)."""
    took = stop_and_hold(flight)
    stopped = wait_stopped(flight, limit=0.3, horizontal=True)
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")
    return f"hold after {took:.2f}s, stopped {stopped:.1f}s later"


def velocity_in_ros_axes_drives_north(flight):
    """A velocity along ROS y (north) drives the rover north."""
    companion = flight.companion
    companion.stream(companion.pub_traj, companion.trajectory(ENU, velocity=(0, 2, 0)))
    wait_until(lambda: north(flight) > 1.4, 25, "2 m/s north")
    check(status(flight).in_control, f"the companion is not in control; {companion.describe()}")
    stop_and_hold(flight)
    wait_stopped(flight, limit=0.3, horizontal=True)


def heading_setpoint(flight):
    """A velocity with a heading drives along that heading."""
    companion = flight.companion
    # west, in NED axes
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -1.5, 0), yaw=-math.pi / 2))
    wait_until(lambda: east(flight) < -1.0, 25, "1.5 m/s west")
    stop_and_hold(flight)
    wait_stopped(flight, limit=0.3, horizontal=True)


def turn_rate_setpoint(flight):
    """A velocity with a yaw rate drives forward while turning."""
    companion = flight.companion
    yaw = flight.gcs.yaw()
    forward = (1.5 * math.cos(yaw), 1.5 * math.sin(yaw), 0)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=forward, yaw_rate=0.4))
    time.sleep(5.0)
    turned = (flight.gcs.yaw() - yaw + math.pi) % (2 * math.pi) - math.pi
    stop_and_hold(flight)
    check(0.6 < turned < 2.8, f"turned {turned:.2f} rad in 5 s at 0.4 rad/s, expected a clockwise turn of about 2")
    wait_stopped(flight, limit=0.3, horizontal=True)
    return f"turned {math.degrees(turned):.0f} deg clockwise"


def unsupported_setpoints_are_refused(flight):
    """Setpoints a rover cannot follow are refused and reported."""
    companion = flight.companion
    denied = ControlStatus.RESULT_DENIED
    acceleration = companion.trajectory(NED, acceleration=(1, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(acceleration), denied, "acceleration setpoint")
    both = companion.trajectory(NED, position=(10, 10, 0), velocity=(1, 0, 0))
    expect_refused(flight, lambda: companion.pub_traj.publish(both), denied, "position with velocity")
    attitude = companion.attitude(AttitudeSetpoint.FRAME_NED_FRD)
    expect_refused(flight, lambda: companion.pub_attitude.publish(attitude), denied, "attitude setpoint")
    response = companion.command(VehicleCommand.Request.CMD_LAND)
    check(response.result == denied, f"land on a rover gave result {response.result}")
    stays_true(lambda: flight.gcs.ground_speed() < 0.4, 2, "rover stays stopped")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")


def position_target_is_driven_without_a_stream(flight):
    """A position target is sent once and driven to completion with no watchdog trip."""
    companion = flight.companion
    start = flight.gcs.local()
    target_north, target_east = start.x + 15, start.y + 20
    message = companion.trajectory(ENU, position=(target_east, target_north, 0))
    for _ in range(3):
        companion.pub_traj.publish(message)
        time.sleep(0.05)

    def arrived():
        local = flight.gcs.local()
        return local is not None and math.hypot(local.x - target_north, local.y - target_east) < 3.0

    took = wait_until(arrived, 90, "arrival at the position target")
    check(status(flight).in_control, f"the control ended on a position target: {companion.describe()}")
    return f"arrived in {took:.1f}s"


def position_target_outside_the_fence_is_refused(flight):
    """Vortex F-19 (EC-07): a position target outside the fence of the operator is refused. Before F-19
    only Copter made this check."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    # the scenario before this one ends 3 m from its target, and the rover still drives to it
    wait_stopped(flight, limit=0.3, horizontal=True, timeout=20)
    start = flight.gcs.local()
    # 3 km north: outside a circle fence of 1 km around home
    far = companion.trajectory(NED, position=(start.x + 3000, start.y, 0))
    check_fence_refuses_a_far_target(flight, lambda: companion.pub_traj.publish(far))
    stays_true(lambda: flight.gcs.ground_speed() < 0.4, 3, "rover does not drive to the target")
    check(flight.gcs.mode() == GUIDED and flight.gcs.armed(), "mode or arming changed")


def fence_off_ends_control(flight):
    """Owner ruling 2026-12-24: the station switches the fence off on the way to a position target. The control
    ends with the reason FENCE_OFF, and the vehicle stops. With the fence on the companion has control again."""
    ended, again = check_fence_off_ends_control(flight, GUIDED, distance_m=60, moving=1.0, stopped=0.4)
    return f"control ended {ended:.2f}s after the fence went off, and came back {again:.2f}s after it was on"


def segment_with_no_fence_always_ends(flight):
    """Owner ruling 2026-12-24: a companion segment of a mission with no time limit has an end when the fence is off.

    The mission has the segment and a waypoint 15 m north. First the fence is
    off at the start, and no companion sends a heartbeat: the rover skips the
    segment with one text and drives to the waypoint. Then the fence goes off
    in the segment, while the companion drives and sends its heartbeat: the
    rover stops, and after DDS_HB_TIMEOUT (3 s here) it returns
    (DDS_LOSS_ACT 1)."""
    companion, gcs = flight.companion, flight.gcs
    ensure_control(flight, GUIDED)
    here = gcs.get("GLOBAL_POSITION_INT", max_age=5)
    check(here is not None, "no position for the mission")
    m = mavutil.mavlink
    relative = m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
    # 15 m north: 1 degree of latitude is 111.3 km
    north_of_here = here.lat + int(15 / 111300 * 1e7)
    mission = [
        # item 0 is the home item
        (m.MAV_FRAME_GLOBAL, m.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, here.lat, here.lon, here.alt / 1000.0),
        (relative, m.MAV_CMD_NAV_GUIDED_ENABLE, 1, 0, 0, 0, 0, 0, 0),
        (relative, m.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, north_of_here, here.lon, 0),
    ]
    start = gcs.local()
    old = {name: gcs.param_get(name) for name in ("DDS_LOSS_ACT", "DDS_HB_TIMEOUT", "MIS_RESTART")}
    try:
        # each choice of AUTO starts the mission at its first item
        gcs.param_set("MIS_RESTART", 1)
        gcs.param_set("DDS_LOSS_ACT", 1)
        gcs.param_set("DDS_HB_TIMEOUT", 3000)
        result = gcs.mission_upload(mission)
        check(result == m.MAV_MISSION_ACCEPTED, f"the mission upload gave the result {result}")

        # the fence is off at the start of the segment
        gcs.fence_enable(False)
        companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)
        companion.heartbeat_enabled = False
        since = time.monotonic()
        gcs.set_mode(AUTO)
        gcs.wait_text(SKIP_TEXT, since, "no text for the skipped segment", timeout=5)
        wait_until(lambda: gcs.local().x - start.x > 11, 60, "the waypoint after the skipped segment")
        check(gcs.mode() == AUTO, f"the mode is {gcs.mode()} after the skipped segment, expected AUTO")
        texts = gcs.count_text(SKIP_TEXT, since)
        check(texts == 1, f"the stations got the text of the skip {texts} times")

        # the fence goes off in the segment
        gcs.fence_enable(True)
        companion.heartbeat_enabled = True
        station_gives_control(flight, GUIDED)
        gcs.set_mode(AUTO)
        wait_until(
            lambda: status(flight).segment and status(flight).in_control, 5, "control in the segment with the fence on"
        )
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
        wait_until(lambda: gcs.ground_speed() > 1.2, 25, "rover under companion control in the segment")
        off = time.monotonic()
        gcs.fence_enable(False)
        companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)
        check(gcs.mode() == AUTO, "the fence off changed the mode at once")
        gcs.wait_text("ExtCtrl: fence off, returning", off, "no loss action in the segment with no fence", timeout=8)
        took = time.monotonic() - off
        check(took > 2.5, f"the loss action came {took:.1f}s after the fence went off, before its time")
        wait_until(lambda: gcs.mode() in (RTL, SMART_RTL), 3, "the return of the loss action")
    finally:
        companion.stop_stream()
        companion.heartbeat_enabled = True
        gcs.fence_enable(True)
        for name, value in old.items():
            gcs.param_set(name, value)
    station_gives_control(flight, GUIDED)
    wait_stopped(flight, limit=0.3, horizontal=True, timeout=20)
    return f"segment skipped at its start; return {took:.1f}s after the fence went off in the segment"


def station_target_takes_control(flight):
    """Owner ruling 2026-12-25: a "go to" of the station ends the control of the companion, and the rover drives to it
    against a stream of 20 Hz. A choice of GUIDED by the station gives the control back."""
    # the rover stops 2 m from its target (WP_RADIUS) at 1.2 m/s or more
    took = check_station_target_takes_control(
        flight, GUIDED, SAFETY_MODES, flight.companion.trajectory(NED, velocity=(0, 2, 0)), 20, 4, 60
    )
    wait_stopped(flight, limit=0.3, horizontal=True, timeout=20)
    return f"20 m to the target of the station in {took:.1f}s"


def mode_service_accepts_only_safety_modes(flight):
    """Owner ruling R2: while the rover is armed the mode service refuses each mode that is not a safety
    mode, GUIDED and AUTO included. A safety mode that the operator stops with FLTMODE_GCSBLOCK is refused also."""
    ensure_control(flight, GUIDED)
    result = check_mode_rule_in_flight(flight, GUIDED, SAFETY_MODES, last_mode=16)
    # bit 8: RTL
    check_mode_block(flight, 1 << 8, RTL)
    return f"{result}; RTL refused with FLTMODE_GCSBLOCK"


def pilot_mode_switch_takes_control(flight):
    """The pilot's mode switch takes the rover away from the companion at once."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.ground_speed() > 1.2, 25, "rover under companion control")

    flight.pilot.set(MODE_CHANNEL, PWM_HOLD)
    took = companion.wait_control(False, 2, ControlStatus.REASON_PILOT_MODE_CHANGE)
    wait_until(lambda: flight.gcs.mode() == HOLD, 3, "hold mode on the ground station")
    before = rejected(flight)
    wait_until(lambda: rejected(flight) > before + 5, 3, "setpoints to be refused after the pilot took over")
    check(status(flight).last_result == ControlStatus.RESULT_NOT_READY, "the stream was not refused with NOT_READY")
    check(not companion.set_mode(GUIDED), "companion could select GUIDED after the pilot took over")
    companion.stop_stream()
    wait_stopped(flight, limit=0.3, horizontal=True)
    return f"control ended {took:.2f}s after the switch"


def heartbeat_loss_holds(flight):
    """Companion dies while driving the rover: it stops and waits. The next heartbeat gives the control back
    in GUIDED (S-122).

    Inverted by design: before S-122 the companion was locked out until the
    station disarmed the rover (S-81)."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    ensure_control(flight, GUIDED)
    wait_until(lambda: status(flight).heartbeat_timeout_ms == 2000, 3, "new heartbeat timeout to take effect")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.ground_speed() > 1.2, 25, "rover under companion control")

    died = time.monotonic()
    companion.stop_stream()
    companion.heartbeat_enabled = False
    try:
        companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
        released = time.monotonic() - died
        wait_stopped(flight, limit=0.3, horizontal=True)
        stays_true(lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed(), 3, "rover waits in guided")
        flight.gcs.wait_text("companion lost, holding", died, "operator was not told the companion was lost")
    finally:
        companion.heartbeat_enabled = True
    companion.wait_control(True, 2)
    check_fast_entry_ends_the_loss(flight, HOLD, GUIDED)
    return f"companion lost {released:.2f}s after it died; control again with the next heartbeat"


def lost_companion_returns_after_the_wait(flight):
    """The action hold with DDS_LOSS_WAIT: the rover stops and waits, and then it drives home."""
    took = check_loss_wait_returns(flight, GUIDED, (RTL, SMART_RTL))
    return f"returning {took:.1f}s after the start of the wait (mode {flight.gcs.mode()})"


def heartbeat_loss_returns_home(flight):
    """With the loss action set to RTL the rover drives home when the companion dies. FLTMODE_GCSBLOCK stops RTL
    and SMART_RTL for the companion and the station. It has no effect on the loss action."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 1)
    ensure_control(flight, GUIDED)
    wait_until(lambda: status(flight).loss_action == 1, 3, "new loss action to take effect")
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.ground_speed() > 1.2, 25, "rover under companion control")

    # bits 8 and 9: RTL and SMART_RTL
    flight.gcs.param_set("FLTMODE_GCSBLOCK", 3 << 8)
    try:
        died = time.monotonic()
        companion.stop_stream()
        companion.heartbeat_enabled = False
        wait_until(lambda: flight.gcs.mode() in (RTL, SMART_RTL), 4, "return to launch")
        took = time.monotonic() - died
        companion.wait_control(False, 2, ControlStatus.REASON_HEARTBEAT_LOST)
    finally:
        flight.gcs.param_set("FLTMODE_GCSBLOCK", 0)
    return f"returning {took:.2f}s after the companion died (mode {flight.gcs.mode()})"


def stop_and_disarm(flight):
    """The companion that comes back cannot take the rover from the return of the loss action, with GUIDED or
    with a safety mode (R2). The station gives the control back with GUIDED (S-123). In control, the companion
    selects HOLD. It drives again: a disarm of the rover that drives gets DENIED. Then it stops the rover by command,
    and disarms it (S-125).

    Inverted by design: before S-122 the companion was locked out until the
    station disarmed the rover (S-81)."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    check(not companion.set_mode(GUIDED), "the companion took the rover from the return with GUIDED")
    safety_modes_are_refused(flight, SAFETY_MODES, "the loss action")
    station_gives_control(flight, GUIDED)
    check(companion.set_mode(HOLD), "the companion in control could not select HOLD (R2)")
    wait_until(lambda: flight.gcs.mode() == HOLD, 3, "hold mode")
    wait_stopped(flight, limit=0.3, horizontal=True, timeout=20)
    # the mode of the station link can come before the control status
    companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)
    station_gives_control(flight, GUIDED)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.ground_speed() > 1.2, 25, "rover under companion control again")
    check(not companion.arm(False), "the companion disarmed a rover that drives")
    stays_true(lambda: flight.gcs.armed() and flight.gcs.ground_speed() > 1.0, 1, "the rover drives on after the refusal")
    companion.stop_stream()
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"hold refused with result {response.result}")
    wait_stopped(flight, limit=0.3, horizontal=True, timeout=20)
    wait_until(lambda: companion.arm(False), 15, "rover to disarm", period=1.0)
    wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")
    companion.wait_control(False, 3, ControlStatus.REASON_DISARMED)


SCENARIOS = [
    not_in_control_on_the_ground,
    station_arms_in_guided,
    arming_needs_the_cutoff_switch,
    velocity_setpoint_drives_east,
    setpoint_timeout_stops,
    velocity_in_ros_axes_drives_north,
    heading_setpoint,
    turn_rate_setpoint,
    unsupported_setpoints_are_refused,
    position_target_is_driven_without_a_stream,
    position_target_outside_the_fence_is_refused,
    fence_off_ends_control,
    segment_with_no_fence_always_ends,
    station_target_takes_control,
    mode_service_accepts_only_safety_modes,
    pilot_mode_switch_takes_control,
    heartbeat_loss_holds,
    lost_companion_returns_after_the_wait,
    heartbeat_loss_returns_home,
    stop_and_disarm,
]
