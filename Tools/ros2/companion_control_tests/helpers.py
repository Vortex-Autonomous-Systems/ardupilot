#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Checks shared by the vehicle scenario files."""

import time

from ardupilot_msgs.msg import ControlStatus
from harness import CheckFailed, check, wait_until


def status(flight):
    """The latest control status from the vehicle."""
    message = flight.companion.fresh_status()
    check(message is not None, "no control status from the vehicle")
    return message


def rejected(flight):
    return status(flight).rejected_count


def expect_refused(flight, publish, expected_result, description):
    """Publish something the vehicle must refuse and check how it was refused."""
    before = rejected(flight)
    for _ in range(3):
        publish()
        time.sleep(0.05)
    try:
        wait_until(lambda: rejected(flight) > before, 3, f"{description} to be refused")
    except CheckFailed as error:
        raise CheckFailed(f"{error}; {flight.companion.describe()}") from None
    message = status(flight)
    check(
        message.last_result == expected_result,
        f"{description}: expected result {expected_result}, got {message.last_result}; {flight.companion.describe()}",
    )


def ensure_control(flight, guided_mode):
    """Get the companion back in control in guided mode, as a scenario precondition."""
    companion = flight.companion
    companion.heartbeat_enabled = True
    response = companion.request_authority()
    check(response.granted, f"authority not granted: reason {response.reason}")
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
