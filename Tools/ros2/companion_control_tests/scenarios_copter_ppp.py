#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight with DDS and MAVLink sharing one PPP serial link.

This is the single cable setup of a real vehicle: the autopilot runs PPP on
one serial port, the companion runs pppd on the other end, and both the DDS
control lane and MAVLink travel over the resulting network link.

The whole Copter flight is flown over that link, then the link itself is
tested: MAVLink has to work beside DDS, and the vehicle has to cope with the
cable being pulled in flight and plugged back in.
"""

import time

import scenarios_copter as copter
from harness import check, stays_true, wait_until
from helpers import ensure_control
from helpers import status as _status
from helpers import wait_stopped as _wait_stopped
from pymavlink import mavutil

from ardupilot_msgs.msg import ControlStatus

PARAMS = dict(copter.PARAMS)
# F-5: the companion's MAVLink link over PPP (NET_P1, port 21) is the one
# signing exemption. In this SITL setup SERIAL0 is MAV1, SERIAL1 MAV2 and
# NET_P1 MAV3 (SERIAL2 carries PPP), so MAV3 gets bit 0 (accept unsigned)
# and bit 14 (never RC input). If the numbering differs, the pre-arm check
# refuses the takeoff, which is the point of the check.
PARAMS.update({"MAV_CC_PORT": 21, "MAV3_OPTIONS": 16385})

# a signing key, provisioned as the station would at pairing
SIGNING_KEY = bytes(range(101, 133))

NED = copter.NED
GUIDED = copter.GUIDED


def _mavlink_over_ppp(flight, timeout=30):
    """Listen where the autopilot sends MAVLink over the PPP link; returns the connection once a heartbeat arrives."""
    link = mavutil.mavlink_connection(
        f"udpin:{flight.PPP_COMPANION_IP}:{flight.PPP_MAVLINK_PORT}", source_system=254, source_component=191
    )
    heartbeat = link.wait_heartbeat(timeout=timeout)
    if heartbeat is None:
        link.close()
        check(False, f"no MAVLink heartbeat arrived over the PPP link within {timeout}s")
    return link


def _station_answers(signed, seconds=3):
    """Does the vehicle answer a parameter read on SERIAL1 (TCP 5762), which stands for the station's radio link?"""
    conn = mavutil.mavlink_connection("tcp:127.0.0.1:5762", source_system=250, source_component=190)
    try:
        if signed:
            conn.setup_signing(SIGNING_KEY, sign_outgoing=True)
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            conn.mav.param_request_read_send(1, 1, b"MAV_SYSID", -1)
            answer = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if answer is not None and answer.param_id == "MAV_SYSID":
                return True
        return False
    finally:
        conn.close()


def signing_on_with_the_companion_exempt(flight):
    """With signing provisioned the station's link drops unsigned MAVLink, the companion's PPP link stays exempt,
    and the pre-arm check accepts the declared exemption (F-5). Runs before the takeoff, which arms with the key."""
    since = time.monotonic()
    timestamp = int((time.time() - 1420070400) * 100000)  # 10 us units since 2015-01-01
    flight.gcs.mav.mav.setup_signing_send(flight.gcs.mav.target_system, 1, SIGNING_KEY, timestamp)
    time.sleep(1)
    check(not _station_answers(signed=False), "unsigned MAVLink was answered on the station's link (SERIAL1)")
    check(_station_answers(signed=True), "signed MAVLink was not answered on the station's link (SERIAL1)")
    link = _mavlink_over_ppp(flight)
    try:
        answer = None
        deadline = time.monotonic() + 10
        while answer is None and time.monotonic() < deadline:
            link.mav.param_request_read_send(link.target_system, link.target_component, b"MAV_CC_PORT", -1)
            answer = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        check(answer is not None, "unsigned MAVLink over the companion's PPP link was not answered")
        check(int(answer.param_value) == 21, f"MAV_CC_PORT is {answer.param_value}")
    finally:
        link.close()
    check(not flight.gcs.saw_text("not exempt port", since), "the pre-arm check refused the declared exemption")
    return "station link signed, companion PPP link exempt"


def mavlink_shares_the_link(flight):
    """MAVLink works in both directions over the same link while DDS flies the vehicle."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")

    link = _mavlink_over_ppp(flight)
    try:
        check(
            link.target_system == flight.gcs.mav.target_system,
            f"heartbeat over PPP came from system {link.target_system}",
        )
        # a request sent over the link is answered over the link
        answer = None
        deadline = time.monotonic() + 10
        while answer is None and time.monotonic() < deadline:
            link.mav.param_request_read_send(link.target_system, link.target_component, b"DDS_HB_TIMEOUT", -1)
            answer = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        check(answer is not None, "a MAVLink parameter request over the PPP link was not answered")
        check(answer.param_id == "DDS_HB_TIMEOUT", f"unexpected parameter answer {answer.param_id}")

        # both lanes keep flowing side by side
        status_before = companion.status_count
        heartbeats = 0
        began = time.monotonic()
        while time.monotonic() - began < 5:
            if link.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5) is not None:
                heartbeats += 1
        status_rate = (companion.status_count - status_before) / 5.0
        check(heartbeats >= 3, f"only {heartbeats} MAVLink heartbeats in 5 s over the PPP link")
        check(status_rate >= 4, f"control status arrived at only {status_rate:.1f} Hz while MAVLink shared the link")
        check(
            _status(flight).authority == ControlStatus.AUTHORITY_ACTIVE,
            f"companion lost control while MAVLink shared the link: {companion.describe()}",
        )
        check(flight.gcs.local().vx > 1.5, "vehicle stopped following the companion")
    finally:
        link.close()
        companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    _wait_stopped(flight)
    return f"{heartbeats} MAVLink heartbeats, control status at {status_rate:.1f} Hz"


def _fly_east_under_companion_control(flight):
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 2000)
    ensure_control(flight, GUIDED)
    wait_until(
        lambda: _status(flight).loss_action == 0 and _status(flight).heartbeat_timeout_ms == 2000,
        3,
        "watchdog settings",
    )
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, 2, 0)))
    wait_until(lambda: flight.gcs.local().vy > 1.5, 10, "vehicle under companion control")


def _vehicle_holds_without_the_link(flight, since):
    """The watchdog stages as seen by the operator, with the DDS link gone."""
    wait_until(
        lambda: flight.gcs.saw_text("setpoint timeout, holding", since), 3, "setpoint timeout reported to the operator"
    )
    held = time.monotonic() - since
    wait_until(
        lambda: flight.gcs.saw_text("companion lost, holding", since), 5, "companion loss reported to the operator"
    )
    released = time.monotonic() - since
    _wait_stopped(flight)
    stays_true(
        lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed() and (flight.gcs.speed() or 0) < 0.6,
        5,
        "vehicle holds in guided with the link down",
    )
    return held, released


def _control_works_again(flight):
    """With the link back the companion has to ask again, and then flies the vehicle."""
    companion = flight.companion
    count = companion.status_count
    back = wait_until(lambda: companion.status_count > count + 3, 90, "control status after the link came back")
    check(
        _status(flight).authority == ControlStatus.AUTHORITY_RELEASED,
        f"authority survived the link loss: {companion.describe()}",
    )
    stays_true(lambda: (flight.gcs.speed() or 0) < 0.6, 2, "vehicle does not move when the link returns")

    # MAVLink is back as well
    link = _mavlink_over_ppp(flight, timeout=60)
    link.close()

    ensure_control(flight, GUIDED)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -2, 0)))
    wait_until(lambda: flight.gcs.local().vy < -1.5, 10, "vehicle under companion control over the new link")
    companion.stop_stream()
    companion.wait_authority(ControlStatus.AUTHORITY_HOLD, 2)
    _wait_stopped(flight)
    return back


def cable_unplugged_in_flight_and_plugged_back(flight):
    """The connector comes out in flight and goes back in: nobody restarts anything, and control returns."""
    companion = flight.companion
    _fly_east_under_companion_control(flight)

    cut = time.monotonic()
    flight.ppp_cable.unplug()
    held, released = _vehicle_holds_without_the_link(flight, cut)
    # pppd notices the dead link by itself
    wait_until(lambda: not flight.ppp.up(), 20, "pppd to notice the dead link")
    noticed = time.monotonic() - cut
    companion.stop_stream()

    # the connector goes back in; pppd is still running and brings the link up again
    plugged = time.monotonic()
    flight.ppp_cable.plug()
    check(flight.ppp.running(), "pppd gave up while the cable was out")
    flight.ppp.wait_up(90)
    negotiated = time.monotonic() - plugged
    back = _control_works_again(flight)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    return (
        f"hold {held:.2f}s and release {released:.2f}s after the cut; pppd had dropped the link within {noticed:.0f}s; "
        f"PPP back {negotiated:.1f}s after plugging in, DDS {back:.1f}s after that"
    )


def pppd_restarts_in_flight(flight):
    """pppd is killed in flight and started again, as its service does: the vehicle holds, and control returns."""
    companion = flight.companion
    _fly_east_under_companion_control(flight)

    cut = time.monotonic()
    flight.ppp.kill()
    held, released = _vehicle_holds_without_the_link(flight, cut)
    companion.stop_stream()

    negotiated = flight.ppp.start()
    back = _control_works_again(flight)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    return (
        f"hold {held:.2f}s and release {released:.2f}s after pppd died; "
        f"PPP renegotiated in {negotiated:.1f}s, DDS back {back:.1f}s later"
    )


# the whole Copter flight over the PPP link, with the link scenarios before the landing
SCENARIOS = [signing_on_with_the_companion_exempt] + copter.SCENARIOS[:-1] + [
    mavlink_shares_the_link,
    cable_unplugged_in_flight_and_plugged_back,
    pppd_restarts_in_flight,
    copter.SCENARIOS[-1],
]

setup_pilot = copter.setup_pilot

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
