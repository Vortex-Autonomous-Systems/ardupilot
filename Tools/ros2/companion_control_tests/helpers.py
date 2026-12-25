#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Checks shared by the vehicle scenario files.

Vortex F-19 (owner rulings S-122 to S-129, R1, R2): the flight mode is the
authority. The companion is in control while the vehicle is armed, in
GUIDED or in a companion segment of a mission, the RC cut-off is off and
the companion was not lost. There is no grant, no session number and no
latch. Thus a refusal needs no pace: no count of refusals changes the
control.

Owner rulings R1 and R2 (2026-12-23) and "no tuning by the companion"
(2026-12-24): the companion writes only the update lease DDS_UPD_LOCK, and
only while the vehicle is disarmed (but the value 0 at each time). In flight
it selects a safety mode only while it is in control, or from a safety mode
that it selected itself. On the ground it selects a safety mode or GUIDED. A
selection of the present mode is refused.
"""

import time

from ardupilot_msgs.msg import ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import VehicleCommand
from harness import FENCE_TEXT, REQUEST_TEXT, CheckFailed, check, stays_true, wait_until

# the text of the vehicle when a stale stream makes it hold
HOLD_TEXT = "setpoint timeout, holding"
# a part of the text of the vehicle when FLTMODE_GCSBLOCK stops a mode
MODE_BLOCK_TEXT = "GCS entry"


def status(flight):
    """The latest control status from the vehicle."""
    message = flight.companion.fresh_status()
    check(message is not None, "no control status from the vehicle")
    return message


def rejected(flight):
    return status(flight).rejected_count


def refusals_before(flight):
    """The count of refusals before a request, with each earlier refusal in it.

    A refusal does not publish the control status at once: it comes in the
    next status, up to 200 ms later (AP_DDS_DELAY_CONTROL_STATUS_TOPIC_MS).
    A count from the last status can thus miss the refusal before this
    request, and a check then reads the result of that one. The vehicle
    fills the second new status after this call."""
    count = flight.companion.status_count
    wait_until(lambda: flight.companion.status_count >= count + 2, 2, "two new control status messages", period=0.02)
    return rejected(flight)


def expect_refused(flight, publish, expected_result, description):
    """Publish something the vehicle must refuse and check how it was refused.

    One message. If the status shows no refusal in 1.5 s the message was
    lost, and it is sent again (two more times at most)."""
    before = refusals_before(flight)
    for attempt in range(3):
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


def wait_hold(flight, since, timeout=2.0):
    """Owner ruling S-122: a stale stream makes the vehicle hold, and the companion stays in control.

    The reason SETPOINT_TIMEOUT stays in the status from the last timeout,
    so the proof of a new hold is the text of the vehicle after `since`.
    The text (MAVLink) and the status (DDS) come on two links. The text can
    come first: the last status is then from before the hold, up to 200 ms
    old. So the check of the reason waits for the status, 1 s at most.
    Returns the time from `since` to the text."""
    flight.gcs.wait_text(HOLD_TEXT, since, "the hold of a stale stream", timeout=timeout)
    took = time.monotonic() - since
    try:
        wait_until(
            lambda: status(flight).reason == ControlStatus.REASON_SETPOINT_TIMEOUT, 1.0, "the reason SETPOINT_TIMEOUT"
        )
    except CheckFailed as error:
        raise CheckFailed(f"{error} after the hold; {flight.companion.describe()}") from None
    check(status(flight).in_control, f"the companion is not in control after the hold; {flight.companion.describe()}")
    return took


# the value of DDS_UPD_LOCK with no end by time (S-150)
UPDATE_LOCK_HOLD = 30000


def check_companion_writes_the_lease(flight, write, where, try_write=None):
    """The positive control of the refused parameter writes: the one parameter that the companion writes is the
    update lease DDS_UPD_LOCK (owner ruling 2026-12-24). The companion starts a lease and ends it. The station
    reads each value. The vehicle must be disarmed.

    write: a function that writes a value to DDS_UPD_LOCK over the link where. The vehicle counts the lease down
    by 1 each second, so the station can read a smaller value. The value 30000 has no count, and the companion
    cannot replace it by a time.
    try_write: the same as write, for a value that the vehicle must refuse. The default is write."""
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")

    def lease():
        return flight.gcs.param_get("DDS_UPD_LOCK")

    check(lease() == 0, "scenario expects no update lease")
    try:
        write(600)
        wait_until(lambda: 590 <= lease() <= 600, 5, f"the lease of 600 s that the companion wrote over {where}")
        write(0)
        wait_until(lambda: lease() == 0, 5, f"the end of the lease that the companion wrote over {where}")
        write(UPDATE_LOCK_HOLD)
        wait_until(lambda: lease() == UPDATE_LOCK_HOLD, 5, f"the lock with no end that the companion wrote over {where}")
        for value in (600, 1800):
            (try_write or write)(value)
            stays_true(lambda: lease() == UPDATE_LOCK_HOLD, 2, f"the lock with no end stays after a write of {value}")
        write(0)
        wait_until(lambda: lease() == 0, 5, f"the end of the lock that the companion wrote over {where}")
    except CheckFailed:
        # a lease stops each arm: the next scenarios need none
        flight.gcs.param_set("DDS_UPD_LOCK", 0)
        raise


def stop_and_hold(flight):
    """The companion stops its stream, and the vehicle holds (S-122)."""
    since = time.monotonic()
    flight.companion.stop_stream()
    return wait_hold(flight, since)


def station_gives_control(flight, guided_mode, ask=True):
    """Owner ruling S-123: the companion asks for control, and the station confirms with a choice of GUIDED.

    The request only sends a text to the stations (at most one in 10 s).
    The choice of GUIDED by the station gives the control. Returns the time
    from the choice to the control in the status."""
    companion = flight.companion
    if ask:
        response = companion.request_control()
        check(response.result in (0, 1), f"the control request gave the result {response.result}")
    selected = time.monotonic()
    flight.gcs.set_mode(guided_mode)
    companion.wait_control(True, 3)
    wait_until(lambda: flight.gcs.mode() == guided_mode, 3, "guided mode on the ground station")
    return time.monotonic() - selected


def ensure_control(flight, guided_mode):
    """Get the companion in control in guided mode, in flight, as a scenario precondition.

    The heartbeats go on (they also end the state "companion lost"). If the
    companion is not in control, the station gives it the control with a
    choice of GUIDED (S-123)."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    check(flight.gcs.armed(), "scenario expects an armed vehicle: only the station arms (S-125)")
    if flight.gcs.mode() == guided_mode:
        # in GUIDED the next heartbeat also ends the state "companion lost"
        try:
            companion.wait_control(True, 1.0)
            return
        except CheckFailed:
            pass
    station_gives_control(flight, guided_mode)


# the wait of the flights in s. The companion stops a second time in it: 2 s and 4 s of flight, two times the
# heartbeat limit of 2 s, and 5 s for slow texts
LOSS_WAIT_S = 15


def lose_companion_with_a_wait(flight, guided_mode):
    """The loss action is hold with a wait (DDS_LOSS_WAIT). The companion in control stops. Returns the time of the
    start text. The caller sets DDS_LOSS_WAIT to 0 and starts the heartbeats again."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    flight.gcs.param_set("DDS_LOSS_WAIT", LOSS_WAIT_S)
    ensure_control(flight, guided_mode)
    wait_until(
        lambda: status(flight).loss_action == 0 and status(flight).heartbeat_timeout_ms == 2000,
        3,
        "new watchdog settings",
    )
    died = time.monotonic()
    companion.stop_stream()
    companion.heartbeat_enabled = False
    text = f"ExtCtrl: companion lost, holding, home in {LOSS_WAIT_S} s"
    flight.gcs.wait_text(text, died, "no text for the start of the wait", timeout=5)
    return time.monotonic()


def check_loss_wait_returns(flight, guided_mode, return_modes, holds=lambda: True):
    """Owner ruling 2026-12-24: after a loss with the action hold the vehicle holds for DDS_LOSS_WAIT, and then it
    returns. A companion that comes back with its heartbeat only, and stops again, does not change the time.

    holds: a check of the vehicle in the wait. Returns the time from the start text to the return."""
    companion = flight.companion
    try:
        lost = lose_companion_with_a_wait(flight, guided_mode)
        time.sleep(2)
        companion.heartbeat_enabled = True
        companion.wait_control(True, 2)
        stays_true(lambda: flight.gcs.mode() == guided_mode and holds(), 4, "the vehicle holds in the wait")
        again = time.monotonic()
        companion.heartbeat_enabled = False
        flight.gcs.wait_text("companion lost, holding, home in", again, "no text for the second loss", timeout=5)
        wait_until(lambda: flight.gcs.mode() in return_modes, LOSS_WAIT_S, "the return at the end of the wait")
        took = time.monotonic() - lost
        # the start text and the new mode come 1 s late at most
        check(LOSS_WAIT_S - 1.5 < took < LOSS_WAIT_S + 2, f"the return came after {took:.1f}s, not {LOSS_WAIT_S}s")
        flight.gcs.wait_text("companion lost, returning", again, "the station got no text for the return")
    finally:
        companion.heartbeat_enabled = True
        flight.gcs.param_set("DDS_LOSS_WAIT", 0)
    return took


def check_fast_entry_ends_the_loss(flight, other_mode, guided_mode):
    """The companion in control stops. The station then selects a different mode and guided_mode, with no time
    between the two commands. This is a new choice of GUIDED: it ends the state "companion lost" (S-122), also when
    the control never saw the other mode. The heartbeats stay off until the end of the check.

    The precondition is DDS_LOSS_ACT 0 and DDS_HB_TIMEOUT 2000."""
    companion = flight.companion
    ensure_control(flight, guided_mode)
    companion.stop_stream()
    companion.heartbeat_enabled = False
    try:
        companion.wait_control(False, 4, ControlStatus.REASON_HEARTBEAT_LOST)
        # the last heartbeat gets older than the time limit: the new control has no companion that can be lost
        time.sleep(0.5)
        flight.gcs.set_mode(other_mode)
        flight.gcs.set_mode(guided_mode)
        companion.wait_control(True, 3)
        stays_true(
            lambda: status(flight).in_control and flight.gcs.mode() == guided_mode, 3, "the control after the new choice"
        )
    finally:
        companion.heartbeat_enabled = True


def companion_selects_guided_on_the_ground(flight, guided_mode):
    """R2: on the ground the companion selects GUIDED. The selection of the present mode is refused, so there
    is nothing to select when the vehicle is in GUIDED."""
    check(not flight.gcs.armed(), "scenario expects a disarmed vehicle")
    if flight.gcs.mode() == guided_mode:
        return
    check(flight.companion.set_mode(guided_mode), "the companion could not select guided on the ground (R2)")
    wait_until(lambda: flight.gcs.mode() == guided_mode, 5, "guided mode")


def safety_modes_are_refused(flight, safety_modes, owner):
    """R2: in flight the companion does not replace a mode that it did not select. Each safety mode is refused
    (DENIED) and the mode stays. owner: who selected the present mode."""
    companion = flight.companion
    mode = flight.gcs.mode()
    for wanted in safety_modes:
        before = refusals_before(flight)
        check(not companion.set_mode(wanted), f"mode {wanted} of the companion replaced the mode {mode} of {owner}")
        wait_until(lambda: rejected(flight) > before, 2, f"the refusal of mode {wanted} in the control status")
        result = status(flight).last_result
        check(result == ControlStatus.RESULT_DENIED, f"mode {wanted} gave the result {result}, expected DENIED")
    # the mode in the heartbeat of the vehicle can be 1 s old
    stays_true(lambda: flight.gcs.mode() == mode, 1.5, f"the mode {mode} of {owner} stays")


def relaunch(
    flight, guided_mode, land_mode, takeoff_alt, altitude_margin=1.0, arm_timeout=120, land_timeout=150, settle=True
):
    """Owner ruling S-125: a new flight. Only the station arms.

    If the vehicle is armed, the station lands it. On the ground the
    companion selects GUIDED (R2), the station arms, and the companion takes
    off."""
    companion = flight.companion
    companion.stop_stream()
    companion.heartbeat_enabled = True
    if flight.gcs.armed():
        flight.gcs.set_mode(land_mode)
        wait_until(lambda: flight.gcs.mode() == land_mode, 5, "the land mode from the station")
        wait_until(lambda: not flight.gcs.armed(), land_timeout, "vehicle to land and disarm")
    # throttle stick low for the arm, as at the start of the flight
    flight.pilot.set(3, 1000)
    companion_selects_guided_on_the_ground(flight, guided_mode)
    flight.gcs.arm(arm_timeout, "the station to arm again")
    companion.wait_control(True, 3)
    ground = flight.gcs.local()
    check(ground is not None, "no local position from the vehicle")
    check(companion.takeoff(takeoff_alt), f"take-off was refused; {companion.describe()}")
    wait_until(
        lambda: flight.gcs.local() is not None and ground.z - flight.gcs.local().z > takeoff_alt - altitude_margin,
        90,
        "take-off altitude",
    )
    # the pilot centres the throttle stick once airborne
    flight.pilot.set(3, 1500)
    if settle:
        wait_stopped(flight)
    check(status(flight).in_control, f"the control ended during the take-off; {companion.describe()}")


def check_arming_needs_the_cutoff(flight, guided_mode, cutoff_channel, options, arm_timeout, leave_armed=False):
    """Vortex F-19 (S-90, S-105): with companion control on and no RC cut-off channel the vehicle does not arm.

    Owner ruling S-125: only the pilot or the station arms. The arm request
    of the companion is always refused (DENIED). The companion can disarm
    on the ground, with the disarm checks. The vehicle must be on the
    ground. options is the value of DDS_OPTIONS in this flight."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    if flight.gcs.armed():
        check(companion.arm(False), "the companion could not disarm on the ground")
        wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")
    companion_selects_guided_on_the_ground(flight, guided_mode)

    def arm_then_disarm(what, timeout):
        flight.gcs.arm(timeout, f"the station to arm {what}")
        # S-125: the disarm of the companion on the ground is accepted
        check(companion.arm(False), f"the companion could not disarm on the ground ({what})")
        wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")

    # positive control: with the channel set, the station arms. The first
    # arm waits for the estimator and the GPS
    arm_then_disarm("with the cut-off channel set", arm_timeout)
    # S-125: the vehicle is ready to arm, and the companion still cannot arm it
    before = refusals_before(flight)
    check(not companion.arm(True), "the companion armed the vehicle (S-125: only the pilot or the station arms)")
    wait_until(lambda: rejected(flight) > before, 2, "the refusal of the arm in the control status")
    result = status(flight).last_result
    check(result == ControlStatus.RESULT_DENIED, f"the arm of the companion gave the result {result}, expected DENIED")
    stays_true(lambda: not flight.gcs.armed(), 2, "vehicle stays disarmed after the arm request of the companion")
    try:
        flight.gcs.param_set("DDS_RC_CUT_CH", 0)
        # the autopilot reads the parameter 20 times in a second
        time.sleep(0.5)
        since = time.monotonic()
        for _ in range(3):
            flight.gcs.arm_disarm(True)
            time.sleep(0.5)
        # "Arm: " is the answer to an arm command. The text of the periodic check starts with "PreArm: "
        refusal = "Arm: Companion cut-off not set"
        flight.gcs.wait_text(refusal, since, "the refusal with no cut-off channel", timeout=5, at_start=True)
        stays_true(lambda: not flight.gcs.armed(), 3, "vehicle stays disarmed with no cut-off channel")

        # an airframe with no RC receiver by design: DDS_OPTIONS bit 2
        flight.gcs.param_set("DDS_OPTIONS", options | 4)
        time.sleep(0.5)
        arm_then_disarm("with the option for no RC by design", 20)
        flight.gcs.param_set("DDS_OPTIONS", options)
        time.sleep(0.5)
        since = time.monotonic()
        flight.gcs.arm_disarm(True)
        flight.gcs.wait_text(refusal, since, "the refusal after the option was removed", timeout=5, at_start=True)
        stays_true(lambda: not flight.gcs.armed(), 3, "vehicle stays disarmed after the option was removed")
    finally:
        flight.gcs.param_set("DDS_OPTIONS", options)
        flight.gcs.param_set("DDS_RC_CUT_CH", cutoff_channel)
    time.sleep(0.5)
    # with the channel set again the station arms
    flight.gcs.arm(20, "the station to arm with the cut-off channel set again")
    if not leave_armed:
        check(companion.arm(False), "the companion could not disarm on the ground")
        wait_until(lambda: not flight.gcs.armed(), 5, "disarmed state on the ground station")


def station_target_ends_control(flight, send):
    """The station gives a guided target with `send` while the companion is in control (owner ruling 2026-12-25). The
    control ends with the reason OTHER_TARGET and one count. Returns the count of the changes before the target."""
    companion = flight.companion
    before = status(flight)
    check(before.in_control, f"scenario expects the companion in control; {companion.describe()}")
    send()
    companion.wait_control(False, 2, ControlStatus.REASON_OTHER_TARGET)
    after = status(flight)
    check(
        after.change_count == (before.change_count + 1) & 0xFFFF,
        f"the change count was {before.change_count} before the target; {companion.describe()}",
    )
    check(after.target_owner == ControlStatus.TARGET_OTHER, f"the owner is not the station; {companion.describe()}")
    return before.change_count


def check_station_target_takes_control(flight, guided_mode, safety_modes, target, distance_m, margin_m, timeout):
    """Owner ruling 2026-12-25: the operator wins. The companion streams `target` at 20 Hz, and the station sends a
    "go to" distance_m north. The vehicle flies to the place of the station and stays there, and each setpoint of the
    stream is refused (NOT_READY).

    The companion then has no right: a hold gets NOT_READY, and each safety
    mode gets DENIED. Its heartbeat does not give the control back. The
    station selects GUIDED again, with GUIDED as the present mode: the
    companion is in control, and the vehicle stays at the place until the
    first setpoint.

    margin_m is the distance from the place that counts as an arrival. The
    target of the companion must be east or west: a vehicle that follows it
    never gets distance_m north. Returns the time of the flight."""
    companion = flight.companion
    ensure_control(flight, guided_mode)
    companion.stream(companion.pub_traj, target)
    wait_until(
        lambda: status(flight).target_owner == ControlStatus.TARGET_COMPANION, 3, "the companion as the owner of the target"
    )
    time.sleep(2)
    start = flight.gcs.local()
    changes = station_target_ends_control(flight, lambda: flight.gcs.send_reposition(north_m=distance_m))
    since = time.monotonic()
    refused = rejected(flight)
    wait_until(lambda: rejected(flight) > refused + 60, 6, "60 setpoints of the stream to be refused")
    result = status(flight).last_result
    check(result == ControlStatus.RESULT_NOT_READY, f"the stream was refused with result {result}, expected NOT_READY")

    def arrived():
        local = flight.gcs.local()
        return local is not None and abs(local.x - start.x - distance_m) < margin_m

    wait_until(arrived, timeout, "the vehicle at the place of the station")
    took = time.monotonic() - since
    stays_true(arrived, 4, "the vehicle stays at the place of the station")
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(
        not response.accepted and response.result == ControlStatus.RESULT_NOT_READY,
        f"a hold after the target of the station gave the result {response.result}, expected NOT_READY",
    )
    companion.stop_stream()
    # a setpoint that is on its way arrives before the modes
    time.sleep(0.3)
    safety_modes_are_refused(flight, safety_modes, "the station")
    message = status(flight)
    check(
        not message.in_control
        and message.reason == ControlStatus.REASON_OTHER_TARGET
        and message.change_count == (changes + 1) & 0xFFFF,
        f"the state changed with no act of the station; {companion.describe()}",
    )

    # GUIDED is the present mode, and the station selects it again
    station_gives_control(flight, guided_mode, ask=False)
    message = status(flight)
    check(
        message.change_count == (changes + 2) & 0xFFFF and message.setpoint_type == ControlStatus.SETPOINT_NONE,
        f"the new control has more than one count, or an old setpoint; {companion.describe()}",
    )
    stays_true(
        lambda: arrived() and status(flight).in_control and status(flight).target_owner == ControlStatus.TARGET_OTHER,
        3,
        "the vehicle stays at the place of the station until the first setpoint",
    )
    companion.pub_traj.publish(target)
    wait_until(
        lambda: status(flight).target_owner == ControlStatus.TARGET_COMPANION, 3, "the companion as the owner again"
    )
    response = companion.command(VehicleCommand.Request.CMD_HOLD)
    check(response.accepted, f"a hold in control gave the result {response.result}")
    return took


def check_mode_rule_in_flight(flight, guided_mode, safety_modes, last_mode=28):
    """Owner ruling R2: in flight the mode service accepts only a safety mode of the vehicle.

    Each other mode number from 0 to last_mode is refused (DENIED), GUIDED
    and AUTO too: in flight only the pilot or the station selects them. A
    refusal changes no mode and does not end the control."""
    companion = flight.companion
    check(flight.gcs.mode() == guided_mode, f"scenario expects the guided mode, the mode is {flight.gcs.mode()}")
    check(status(flight).in_control, f"scenario expects the companion in control; {companion.describe()}")
    refused = 0
    since = time.monotonic()
    for mode in range(0, last_mode + 1):
        if mode in safety_modes:
            continue
        before = refusals_before(flight)
        check(not companion.set_mode(mode), f"the mode service accepted mode {mode} in flight")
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
    check(status(flight).in_control, f"the refusals ended the control; {companion.describe()}")
    return f"{refused} modes refused in {took:.1f}s (GUIDED included), the companion stayed in control"


def check_mode_block(flight, block, mode):
    """Owner ruling R2, one mode rule for the two links: FLTMODE_GCSBLOCK also stops a mode that the companion
    selects over DDS (DENIED). The present mode and the control stay.

    mode: a safety mode that the mode rule permits now. block: its bit in
    FLTMODE_GCSBLOCK for this vehicle. The text of the vehicle shows that
    the refusal comes from the block and not from the mode rule."""
    companion = flight.companion
    present = flight.gcs.mode()
    control = status(flight).in_control
    check(present != mode, f"scenario expects a mode different from {mode}")
    flight.gcs.param_set("FLTMODE_GCSBLOCK", block)
    try:
        before = refusals_before(flight)
        since = time.monotonic()
        check(not companion.set_mode(mode), f"the mode service accepted mode {mode}, which FLTMODE_GCSBLOCK stops")
        wait_until(lambda: rejected(flight) > before, 2, f"the refusal of mode {mode} in the control status")
        result = status(flight).last_result
        check(result == ControlStatus.RESULT_DENIED, f"mode {mode} gave the result {result}, expected DENIED")
        flight.gcs.wait_text(MODE_BLOCK_TEXT, since, "the text of the refused mode")
        # the mode in the heartbeat of the vehicle can be 1 s old
        stays_true(lambda: flight.gcs.mode() == present, 1.5, f"the mode {present} stays")
        check(status(flight).in_control == control, f"the refusal changed the control; {companion.describe()}")
    finally:
        flight.gcs.param_set("FLTMODE_GCSBLOCK", 0)


def check_control_request_text(flight):
    """Owner ruling S-126: the control request sends the text to the stations, at most one time in 10 s.

    It changes no state. The function asks each 2 s until the text comes
    (an earlier request can be less than 10 s old), then asks again at once:
    TEMPORARILY_REJECTED, and no second text. Returns the time from the
    first request to the text."""
    companion = flight.companion
    before = status(flight)
    since = time.monotonic()

    def text_seen():
        if flight.gcs.saw_text(REQUEST_TEXT, since):
            return True
        response = companion.request_control()
        check(response.result in (0, 1), f"the control request gave the result {response.result}")
        check(
            response.in_control == before.in_control,
            f"the response gives in_control={response.in_control}, the status {before.in_control}",
        )
        return False

    wait_until(text_seen, 14, f"the text '{REQUEST_TEXT}' to the stations", period=2.0)
    first = time.monotonic()
    again = companion.request_control()
    check(again.result == 1, f"a second request in 10 s gave the result {again.result}, expected TEMPORARILY_REJECTED")
    # acquire false has no effect
    release = companion.request_control(acquire=False)
    check(release.result == 0, f"a request with acquire false gave the result {release.result}, expected ACCEPTED")
    time.sleep(1.0)
    texts = flight.gcs.count_text(REQUEST_TEXT, since)
    check(texts == 1, f"the stations got the text {texts} times in less than 10 s")
    after = status(flight)
    check(
        after.in_control == before.in_control and flight.gcs.mode() == before.mode,
        f"the request changed the state; {companion.describe()}",
    )
    return first - since


def check_fence_refuses_a_far_target(flight, far_target, radius_m=1000):
    """Vortex F-19 (EC-07): a position target outside the fence of the operator is refused, for each vehicle.

    far_target: a function that publishes a position target more than radius_m from home."""
    old = flight.gcs.param_get("FENCE_RADIUS")
    # the circle fence of the flight, with home at its centre. The vehicle is inside it. The fence stays on:
    # the companion has no control without it
    wait_until(lambda: flight.gcs.fence_enabled(), 5, "the fence of the flight reported as enabled")
    flight.gcs.param_set("FENCE_RADIUS", radius_m)
    try:
        expect_refused(flight, far_target, ControlStatus.RESULT_DENIED, "target outside the fence")
    finally:
        flight.gcs.param_set("FENCE_RADIUS", old)


def wait_at_rest(flight, limit, duration=2.0, timeout=40):
    """Wait until the horizontal speed stays below limit m/s for the duration, with no break.

    The hold of a QuadPlane is a position: the place where the hold came. The
    vehicle flies past it, turns and comes back. At the turn the speed is
    near zero for a moment, so one low speed is no proof of the rest."""
    start = time.monotonic()
    slow_since = None
    while time.monotonic() - start < timeout:
        now = time.monotonic()
        if flight.gcs.ground_speed() >= limit:
            slow_since = None
        elif slow_since is None:
            slow_since = now
        elif now - slow_since >= duration:
            return
        time.sleep(0.05)
    check(False, f"the vehicle did not stay below {limit} m/s for {duration:.0f}s in {timeout}s")


def check_fence_off_ends_control(flight, guided_mode, distance_m, moving, stopped):
    """Owner ruling 2026-12-24: the companion has control only while a fence limits the distance.

    The companion sends one position target distance_m north (no stream, so
    the setpoint watchdog has no part in this). The station switches the
    fence off while the vehicle moves faster than `moving` m/s. The control
    ends with the reason FENCE_OFF and one text, and the vehicle comes to rest
    (slower than `stopped` m/s for 2 s) before the target. A new target gets
    NOT_READY, and a hold of the companion is accepted. The station switches
    the fence on: the companion has control, and the old target does not
    start again. The proof: from rest, the target gave the speed `moving` in a
    time that the scenario measures. With the fence on, the vehicle stays
    slower for that time and 1 s more, 4 s at least.

    The vehicle counts the fence as off after 0.5 s, and the status comes
    each 0.2 s: 3 s is sufficient for the end of the control. Returns the
    time to the end of the control and to the new start."""
    companion = flight.companion
    ensure_control(flight, guided_mode)
    wait_until(lambda: flight.gcs.fence_enabled(), 5, "the fence of the flight reported as enabled")
    wait_at_rest(flight, stopped)
    start = flight.gcs.local()
    target = companion.trajectory(TrajectorySetpoint.FRAME_LOCAL_NED, position=(start.x + distance_m, start.y, start.z))
    sent = time.monotonic()
    for _ in range(3):
        companion.pub_traj.publish(target)
        time.sleep(0.05)
    wait_until(lambda: flight.gcs.ground_speed() > moving, 30, "the vehicle on its way to the target")
    speed_up = time.monotonic() - sent
    check(status(flight).in_control, f"the control ended with the fence on; {companion.describe()}")

    since = time.monotonic()
    try:
        flight.gcs.fence_enable(False)
        ended = companion.wait_control(False, 3, ControlStatus.REASON_FENCE_OFF)
        flight.gcs.wait_text(FENCE_TEXT, since, "no text for the fence")
        wait_at_rest(flight, stopped)
        gone = flight.gcs.local().x - start.x
        check(gone < 0.8 * distance_m, f"the vehicle went {gone:.0f} m of {distance_m} m to the target")
        check(flight.gcs.mode() == guided_mode and flight.gcs.armed(), "the fence off changed the mode or the arm")
        expect_refused(
            flight,
            lambda: companion.pub_traj.publish(target),
            ControlStatus.RESULT_NOT_READY,
            "a position target with the fence off",
        )
        response = companion.command(VehicleCommand.Request.CMD_HOLD)
        check(response.accepted, f"a hold with the fence off gave the result {response.result}")
        check(not status(flight).in_control, f"the hold gave control; {companion.describe()}")
    finally:
        flight.gcs.fence_enable(True)
    again = companion.wait_control(True, 3)
    # the message gives the direction: the old target is north
    place = flight.gcs.local().x
    fence_on = time.monotonic()
    while time.monotonic() - fence_on < max(4.0, speed_up + 1.0):
        check(status(flight).in_control, f"the control ended with the fence on; {companion.describe()}")
        speed, moved = flight.gcs.ground_speed(), flight.gcs.local().x - place
        check(
            speed < stopped + 0.5 and moved < 3,
            f"the vehicle moved with the fence on and no new target: {speed:.1f} m/s, "
            f"{north(flight):.1f} m/s north, {moved:.1f} m north, the old target is {distance_m} m north of the start",
        )
        time.sleep(0.05)
    check(status(flight).setpoint_type == ControlStatus.SETPOINT_NONE, "the status still gives a setpoint")
    texts = flight.gcs.count_text(FENCE_TEXT, since)
    check(texts == 1, f"the stations got the text of the fence {texts} times")
    return ended, again


def wait_stopped(flight, timeout=12, limit=0.5, horizontal=False):
    """Wait for the vehicle to come to rest."""
    speed = flight.gcs.ground_speed if horizontal else flight.gcs.speed
    return wait_until(lambda: speed() < limit, timeout, f"vehicle to slow below {limit} m/s")


def north(flight):
    """Velocity north in m/s, 0 if unknown."""
    local = flight.gcs.local()
    return 0.0 if local is None else local.vx


def east(flight):
    """Velocity east in m/s, 0 if unknown."""
    local = flight.gcs.local()
    return 0.0 if local is None else local.vy
