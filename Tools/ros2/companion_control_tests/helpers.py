#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Checks shared by the vehicle scenario files."""

import time

from ardupilot_msgs.msg import ControlStatus
from harness import LATCH, CheckFailed, check, stays_true, wait_until

# Vortex F-19 (owner rulings S-81 and S-113, risk B-2): 10 results INVALID in
# 5 s, while the vehicle is armed, set the bad-data latch. Since S-113 the
# results DENIED, NOT_READY and UNSUPPORTED do not count. A scenario that
# sends things that the vehicle must refuse as INVALID sends at most one of
# them in each BAD_DATA_PACE seconds of VEHICLE time, because the rule of
# the vehicle uses its own clock. A slow simulation thus gets no latch.
#
# The vehicle time is the stamp of the ControlStatus header. The vehicle
# sends the status at least each 0.2 s, so a stamp can be 0.2 s old at the
# moment of a send. With a pace of 0.8 s the time between two refusals is
# 0.6 s or more, and ten refusals take 9 * 0.6 s = 5.4 s or more: more
# than the 5 s of the rule. With no stamp the pace is BAD_DATA_PACE_WALL
# seconds of wall time.
BAD_DATA_PACE = 0.8
BAD_DATA_PACE_WALL = 1.0
# the time of the bad-data rule, and a margin
BAD_DATA_WINDOW = 5.0


def status(flight):
    """The latest control status from the vehicle."""
    message = flight.companion.fresh_status()
    check(message is not None, "no control status from the vehicle")
    return message


def rejected(flight):
    return status(flight).rejected_count


def bad_data_gap():
    """Wait until the results of the scenario before this one are out of the time of the bad-data rule."""
    time.sleep(BAD_DATA_WINDOW + 0.5)


def vehicle_time(flight):
    """The vehicle time in s from the stamp of the latest control status, None if there is no status."""
    message = flight.companion.fresh_status()
    if message is None:
        return None
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def pace_mark(flight):
    """The moment of a send, for keep_pace(): the wall time and the vehicle time."""
    return (time.monotonic(), vehicle_time(flight))


def keep_pace(flight, mark):
    """Wait until BAD_DATA_PACE seconds of vehicle time after the send at `mark`.

    Vortex F-19 (test defect): before this change the pace was 0.7 s of wall
    time, and the rule of the vehicle uses the vehicle time."""
    sent_wall, sent_vehicle = mark
    if sent_vehicle is not None:
        deadline = time.monotonic() + 10 * BAD_DATA_PACE
        while time.monotonic() < deadline:
            now = vehicle_time(flight)
            if now is not None and now - sent_vehicle >= BAD_DATA_PACE:
                return
            time.sleep(0.05)
    # no stamp, or a stamp that did not move: wall time
    remaining = BAD_DATA_PACE_WALL - (time.monotonic() - sent_wall)
    if remaining > 0:
        time.sleep(remaining)


def expect_refused(flight, publish, expected_result, description):
    """Publish something the vehicle must refuse and check how it was refused.

    Vortex F-19: one message, not three, and at most one each BAD_DATA_PACE
    seconds of vehicle time. If the status shows no refusal in 1.5 s the
    message was lost, and it is sent again (two more times at most)."""
    before = rejected(flight)
    sent = pace_mark(flight)
    for attempt in range(3):
        sent = pace_mark(flight)
        publish()
        try:
            wait_until(lambda: rejected(flight) > before, 1.5, f"{description} to be refused")
            break
        except CheckFailed as error:
            if attempt == 2:
                raise CheckFailed(f"{error} (3 messages sent); {flight.companion.describe()}") from None
    message = status(flight)
    check(
        message.last_result == expected_result,
        f"{description}: expected result {expected_result}, got {message.last_result}; {flight.companion.describe()}",
    )
    keep_pace(flight, sent)


def handover(flight, guided_mode, response):
    """Vortex F-19 (owner ruling S-112): the request of the companion was refused for "pilot has control".

    The station shows the request to the pilot, the pilot confirms, and the
    station selects GUIDED. The vehicle grants the waiting request at once,
    with the session number of the request. Returns the time from the
    selection to the grant in the control status."""
    companion = flight.companion
    check(
        response.reason == ControlStatus.REASON_PILOT_HAS_CONTROL,
        f"the request was refused with reason {response.reason}; {companion.describe()}",
    )
    check(response.session != 0, "a refusal for pilot has control gave no session number")
    check(companion.session == response.session, "the heartbeats do not carry the session of the waiting request")
    wait_until(lambda: getattr(companion.fresh_status(), "request_waiting", False), 2, "the waiting request")
    selected = time.monotonic()
    flight.gcs.set_mode(guided_mode)
    companion.wait_authority(ControlStatus.AUTHORITY_ACTIVE, 3, ControlStatus.REASON_HANDOVER_GRANTED)
    took = time.monotonic() - selected
    message = status(flight)
    check(
        message.session == response.session,
        f"the handover gave the session {message.session}, not {response.session}",
    )
    check(
        not message.pilot_has_control and not message.request_waiting,
        f"the handover did not end the state; {companion.describe()}",
    )
    return took


def ensure_control(flight, guided_mode):
    """Get the companion back in control in guided mode, as a scenario precondition.

    Vortex F-19 (owner ruling S-112): after a mode selection of the pilot or
    the station in flight, the request waits. Then the station selects GUIDED
    (the handover), as the operator does when the companion asks."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    response = companion.request_authority()
    if not response.granted and response.reason == ControlStatus.REASON_PILOT_HAS_CONTROL:
        handover(flight, guided_mode, response)
    else:
        check(response.granted, f"authority not granted: reason {response.reason}; {companion.describe()}")
    # The grant is in the service reply; the control status saying so arrives
    # a moment later, and a scenario reading it straight away must not see
    # the RELEASED status from before the grant. Held authority is ACTIVE, or
    # HOLD when the companion already had it and its last stream went stale.
    held = (ControlStatus.AUTHORITY_ACTIVE, ControlStatus.AUTHORITY_HOLD)
    try:
        wait_until(lambda: getattr(companion.fresh_status(), "authority", None) in held, 2, "authority held")
    except CheckFailed as error:
        raise CheckFailed(f"{error}; {companion.describe()}") from None
    # ask for the mode even if the last heartbeat said guided: it can be up to
    # a second old, from before a failsafe changed the mode
    check(companion.set_mode(guided_mode), "could not switch to guided")
    wait_until(lambda: flight.gcs.mode() == guided_mode, 5, "guided mode")


def expect_locked_out(flight, latches):
    """Vortex F-19 (S-81): a trust latch is set, and the companion gets no authority.

    latches: the latch reasons that the scenario permits. Returns the reason."""
    companion = flight.companion
    try:
        wait_until(lambda: companion.latch() in latches, 3, "latch " + " or ".join(LATCH[latch] for latch in latches))
    except CheckFailed as error:
        raise CheckFailed(f"{error}; {companion.describe()}") from None
    response = companion.request_authority()
    check(not response.granted, f"authority was granted while a latch was set; {companion.describe()}")
    check(
        response.reason == ControlStatus.REASON_LATCHED,
        f"the request was refused with reason {response.reason}, expected {ControlStatus.REASON_LATCHED}",
    )
    check(response.session == 0, f"a refused request gave the session number {response.session}")
    check(
        status(flight).authority == ControlStatus.AUTHORITY_RELEASED,
        f"authority is not released while a latch is set; {companion.describe()}",
    )
    return companion.latch()


def relaunch(
    flight, guided_mode, land_mode, takeoff_alt, altitude_margin=1.0, arm_timeout=120, land_timeout=150, settle=True
):
    """Vortex F-19 (S-81, risk B-5): end a latch and fly again.

    A latch ends at the disarm. The companion cannot land the vehicle while
    the latch is set, so the station lands it. Then the companion asks for
    authority, selects guided, arms and takes off, as at the start of the
    flight. If the vehicle is on the ground already, only the second part
    is done."""
    companion = flight.companion
    companion.stop_stream()
    companion.heartbeat_session = None
    companion.heartbeat_enabled = True
    if flight.gcs.armed():
        flight.gcs.set_mode(land_mode)
        wait_until(lambda: flight.gcs.mode() == land_mode, 5, "the land mode from the station")
        wait_until(lambda: not flight.gcs.armed(), land_timeout, "vehicle to land and disarm")
    try:
        companion.wait_latch(ControlStatus.LATCH_NONE, 3)
    except CheckFailed as error:
        raise CheckFailed(f"the latch did not end at the disarm: {error}") from None
    # throttle stick low for the arm, as at the start of the flight
    flight.pilot.set(3, 1000)
    ensure_control(flight, guided_mode)
    wait_until(lambda: companion.arm(True), arm_timeout, "vehicle to arm again", period=2.0)
    wait_until(flight.gcs.armed, 5, "armed state on the ground station")
    ground = flight.gcs.local()
    check(ground is not None, "no local position from the vehicle")
    check(companion.takeoff(takeoff_alt), "take-off was refused")
    wait_until(
        lambda: flight.gcs.local() is not None and ground.z - flight.gcs.local().z > takeoff_alt - altitude_margin,
        90,
        "take-off altitude",
    )
    # the pilot centres the throttle stick once airborne
    flight.pilot.set(3, 1500)
    if settle:
        wait_stopped(flight)
    check(
        status(flight).authority != ControlStatus.AUTHORITY_RELEASED,
        f"authority was lost during the take-off; {companion.describe()}",
    )


def check_arming_needs_the_cutoff(flight, guided_mode, cutoff_channel, options, arm_timeout, leave_armed=False):
    """Vortex F-19 (S-90, S-105): with companion control on and no RC cut-off channel the vehicle does not arm.

    The companion must have authority, and the vehicle must be on the ground.
    options is the value of DDS_OPTIONS in this flight."""
    companion = flight.companion
    check(companion.set_mode(guided_mode), "could not switch to guided")
    wait_until(lambda: flight.gcs.mode() == guided_mode, 5, "guided mode")
    if flight.gcs.armed():
        check(companion.arm(False), "the companion could not disarm on the ground")
        wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")

    def arm_then_disarm(what, timeout):
        wait_until(lambda: companion.arm(True), timeout, f"vehicle to arm {what}", period=2.0)
        wait_until(flight.gcs.armed, 5, "armed state on the ground station")
        check(companion.arm(False), f"the companion could not disarm on the ground ({what})")
        wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")

    # positive control: with the channel set, the vehicle arms. The first
    # arm waits for the estimator and the GPS
    arm_then_disarm("with the cut-off channel set", arm_timeout)
    try:
        flight.gcs.param_set("DDS_RC_CUT_CH", 0)
        # the autopilot reads the parameter 20 times in a second
        time.sleep(0.5)
        since = time.monotonic()
        for _ in range(3):
            check(not companion.arm(True), "the vehicle armed with companion control on and no cut-off channel")
            time.sleep(0.5)
        flight.gcs.wait_text("Companion cut-off not set", since, "no pre-arm text for the cut-off channel", timeout=5)
        # the check is for each arm method: the station cannot arm either
        flight.gcs.arm_disarm(True)
        stays_true(lambda: not flight.gcs.armed(), 3, "vehicle stays disarmed with no cut-off channel")

        # an airframe with no RC receiver by design: DDS_OPTIONS bit 2
        flight.gcs.param_set("DDS_OPTIONS", options | 4)
        time.sleep(0.5)
        arm_then_disarm("with the option for no RC by design", 20)
        flight.gcs.param_set("DDS_OPTIONS", options)
        time.sleep(0.5)
        check(not companion.arm(True), "the vehicle armed after the option was removed")
    finally:
        flight.gcs.param_set("DDS_OPTIONS", options)
        flight.gcs.param_set("DDS_RC_CUT_CH", cutoff_channel)
    time.sleep(0.5)
    # with the channel set again the vehicle arms
    wait_until(lambda: companion.arm(True), 20, "vehicle to arm with the cut-off channel set again", period=2.0)
    wait_until(flight.gcs.armed, 5, "armed state on the ground station")
    if not leave_armed:
        check(companion.arm(False), "the companion could not disarm on the ground")
        wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")


def check_mode_service_accepts_only(flight, guided_mode, last_mode=28):
    """Vortex F-19 (S-88, EC-01): the mode service refuses each mode that is not the guided mode.

    Owner ruling S-113: the refusals are DENIED, a refusal from the state of
    the vehicle, and they are not bad data. They are sent with no pace: more
    than 10 in 5 s. Before S-113 this scenario had a pace, and it set no
    latch only because of the pace. Now it proves that DENIED sets no latch."""
    companion = flight.companion
    check(flight.gcs.mode() == guided_mode, f"scenario expects the guided mode, the mode is {flight.gcs.mode()}")
    refused = 0
    since = time.monotonic()
    for mode in range(0, last_mode + 1):
        if mode == guided_mode:
            continue
        before = rejected(flight)
        check(not companion.set_mode(mode), f"the mode service accepted mode {mode}")
        try:
            wait_until(lambda: rejected(flight) > before, 2, f"the refusal of mode {mode} in the control status")
        except CheckFailed as error:
            raise CheckFailed(f"{error}; {companion.describe()}") from None
        message = status(flight)
        check(
            message.last_result == ControlStatus.RESULT_DENIED,
            f"mode {mode} was refused with result {message.last_result}, expected {ControlStatus.RESULT_DENIED}",
        )
        check(flight.gcs.mode() == guided_mode, f"the mode changed to {flight.gcs.mode()} after a request for {mode}")
        refused += 1
    took = time.monotonic() - since
    # the mode in the heartbeat of the vehicle can be 1 s old
    stays_true(lambda: flight.gcs.mode() == guided_mode, 2, "vehicle stays in the guided mode")
    check(companion.set_mode(guided_mode), "the mode service refused the guided mode")
    message = status(flight)
    check(message.latch_reason == ControlStatus.LATCH_NONE, f"the paced refusals set a latch; {companion.describe()}")
    check(
        message.authority != ControlStatus.AUTHORITY_RELEASED, f"the refusals removed authority; {companion.describe()}"
    )
    return f"{refused} modes refused in {took:.1f}s with no latch (S-113), guided accepted"


def check_fence_refuses_a_far_target(flight, far_target, radius_m=1000):
    """Vortex F-19 (EC-07): a position target outside the fence of the operator is refused, for each vehicle.

    far_target: a function that publishes a position target more than radius_m from home."""
    old = {name: flight.gcs.param_get(name) for name in ("FENCE_TYPE", "FENCE_RADIUS")}
    # a circle fence with home at its centre. The vehicle is inside it
    flight.gcs.param_set("FENCE_TYPE", 2)
    flight.gcs.param_set("FENCE_RADIUS", radius_m)
    flight.gcs.fence_enable(True)
    try:
        wait_until(lambda: flight.gcs.fence_enabled(), 5, "fences reported as enabled")
        expect_refused(flight, far_target, ControlStatus.RESULT_DENIED, "target outside the fence")
    finally:
        # the operator switches the fence off again for the rest of the flight
        flight.gcs.fence_enable(False)
        for name, value in old.items():
            flight.gcs.param_set(name, value)
    wait_until(lambda: flight.gcs.fence_enabled() is False, 5, "fences reported as disabled")


def wait_stopped(flight, timeout=12, limit=0.5, horizontal=False):
    """Wait for the vehicle to come to rest."""
    speed = flight.gcs.ground_speed if horizontal else flight.gcs.speed
    return wait_until(lambda: (speed() or 99) < limit, timeout, f"vehicle to slow below {limit} m/s")


def north(flight):
    """Velocity north in m/s, 0 if unknown."""
    local = flight.gcs.local()
    return 0.0 if local is None else local.vx


def east(flight):
    """Velocity east in m/s, 0 if unknown."""
    local = flight.gcs.local()
    return 0.0 if local is None else local.vy
