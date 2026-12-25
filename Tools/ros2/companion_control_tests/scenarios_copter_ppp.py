#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Copter flight with DDS and MAVLink sharing one PPP serial link.

This is the single cable setup of a real vehicle: the autopilot runs PPP on
one serial port, the companion runs pppd on the other end, and both the DDS
control lane and MAVLink travel over the resulting network link.

The whole Copter flight is flown over that link, then the link itself is
tested: MAVLink has to work beside DDS, and the vehicle has to cope with the
cable being pulled in flight and plugged back in.

Vortex F-18, F-19 (owner rulings S-122 to S-129, R1 to R3 of 2026-12-23, and
"no tuning by the companion" of 2026-12-24): the companion's MAVLink link has
a permitted list. The companion writes the update lease DDS_UPD_LOCK while
the vehicle is disarmed and no other parameter, uploads a mission with
permitted items, commands the gripper, and selects a mode that the mode rule
permits. It also sends the position of the landing pad (O4). Everything else
is refused: each other parameter, the fence, the
signing key, the arm, RC input and flight setpoints. After a loss of the link the next heartbeat gives the control
back in GUIDED: there is no latch.
"""

import json
import math
import os
import time

import scenarios_copter as copter
from harness import CheckFailed, check, stays_true, wait_until
from helpers import (
    HOLD_TEXT,
    check_companion_writes_the_lease,
    ensure_control,
    refusals_before,
    station_gives_control,
    stop_and_hold,
    wait_hold,
)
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
# Vortex F-18, F-19 (S-101): a servo gripper on output 8, as the autotest
# VortexCompanionGripper has it
GRIPPER_OUTPUT = 8
GRIPPER_GRAB_PWM = 2000
GRIPPER_RELEASE_PWM = 1000
PARAMS.update(
    {
        "GRIP_ENABLE": 1,
        "GRIP_TYPE": 1,
        "GRIP_GRAB": GRIPPER_GRAB_PWM,
        "GRIP_RELEASE": GRIPPER_RELEASE_PWM,
        f"SERVO{GRIPPER_OUTPUT}_FUNCTION": 28,
        f"SERVO{GRIPPER_OUTPUT}_MIN": 1000,
        f"SERVO{GRIPPER_OUTPUT}_MAX": 2000,
    }
)

# O4: the landing pad of the companion, with the values of a model for a
# lost pad. The function is off in the fleet: each other scenario of this
# flight shows that a vehicle with no pad data lands as before
PARAMS.update({"PLND_ENABLED": 1, "PLND_TYPE": 1, "PLND_STRICT": 0, "PLND_RET_MAX": 0})
# the pad needs a downward rangefinder: the analog sensor of SITL, as in the autotest
PARAMS.update({"RNGFND1_TYPE": 1, "RNGFND1_MIN": 0, "RNGFND1_MAX": 40, "RNGFND1_SCALING": 12.12, "RNGFND1_PIN": 0})

# a signing key, provisioned as the station would at pairing
SIGNING_KEY = bytes(range(101, 133))

NED = copter.NED
GUIDED, AUTO, LOITER = copter.GUIDED, copter.AUTO, copter.LOITER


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


def _param_answer(link, name, send, timeout):
    """Send a request and wait for the PARAM_VALUE of the name; send it again only after 1 s with no answer.

    The answers that wait on the link are from before the request, and they
    do not count."""
    while link.recv_match(type="PARAM_VALUE", blocking=False) is not None:
        pass
    deadline = time.monotonic() + timeout
    sent = None
    while time.monotonic() < deadline:
        if sent is None or time.monotonic() - sent > 1.0:
            send()
            sent = time.monotonic()
        answer = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
        if answer is not None and answer.param_id == name:
            return answer.param_value
    return None


def _param_set_over(link, name, value, timeout=5):
    """Set a parameter over link; returns the value the vehicle reports back (None if no answer).

    The vehicle sends a saved parameter to each link, also a parameter that
    it saves itself. Thus a PARAM_VALUE with a different name is no reason
    to send the write again: each write has its own answer, and the second
    answer would go to the next call."""

    def send():
        link.mav.param_set_send(
            link.target_system, link.target_component, name.encode(), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32
        )

    return _param_answer(link, name, send, timeout)


def _param_read_over(link, name, timeout=5):
    """Read a parameter over link; returns its value (None if no answer)."""

    def send():
        link.mav.param_request_read_send(link.target_system, link.target_component, name.encode(), -1)

    return _param_answer(link, name, send, timeout)


def _command_over(link, command, *params, timeout=5):
    """Send COMMAND_LONG over link; returns the COMMAND_ACK result (None if no answer)."""
    p = list(params) + [0] * (7 - len(params))
    deadline = time.monotonic() + timeout
    link.mav.command_long_send(link.target_system, link.target_component, command, 0, *p)
    while time.monotonic() < deadline:
        ack = link.recv_match(type="COMMAND_ACK", blocking=True, timeout=1)
        if ack is not None and ack.command == command:
            return ack.result
    return None


def _command_int_over(link, command, x, y, z, timeout=5):
    """Send COMMAND_INT with a location over link; returns the COMMAND_ACK result (None if no answer)."""
    deadline = time.monotonic() + timeout
    link.mav.command_int_send(
        link.target_system, link.target_component, mavutil.mavlink.MAV_FRAME_GLOBAL, command, 0, 0, 0, 0, 0, 0, x, y, z
    )
    while time.monotonic() < deadline:
        ack = link.recv_match(type="COMMAND_ACK", blocking=True, timeout=1)
        if ack is not None and ack.command == command:
            return ack.result
    return None


FENCE = mavutil.mavlink.MAV_MISSION_TYPE_FENCE

# S-120: AP_DDS_COMPANION_INTERFACE_VERSION of the firmware under test
# (6: owner rulings of 2026-12-25: the target of the station, ControlStatus with target_owner, segment_limit_ms and boot_id)
IF_VER = 6


def _envelope_fence(flight, half_side_deg=0.005):
    """An inclusion polygon of four vertices around the vehicle, the shape of an envelope's fence."""
    here = flight.gcs.get("GLOBAL_POSITION_INT", max_age=5)
    check(here is not None, "no position to build a fence around")
    lat, lon = here.lat / 1e7, here.lon / 1e7
    corners = ((-1, -1), (-1, 1), (1, 1), (1, -1))
    return [(int((lat + dy * half_side_deg) * 1e7), int((lon + dx * half_side_deg) * 1e7)) for dy, dx in corners]


def _fence_upload(link, vertices, timeout=15):
    """Upload vertices as one inclusion polygon over link; returns the MISSION_ACK type (None if none)."""
    link.mav.mission_count_send(link.target_system, link.target_component, len(vertices), FENCE)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        m = link.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"], blocking=True, timeout=1)
        if m is None or m.mission_type != FENCE:
            continue
        if m.get_type() == "MISSION_ACK":
            return m.type
        lat, lon = vertices[m.seq]
        link.mav.mission_item_int_send(
            link.target_system,
            link.target_component,
            m.seq,
            mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            0,
            1,
            len(vertices),
            0,
            0,
            0,
            lat,
            lon,
            0,
            FENCE,
        )
    return None


def _fence_download(link, timeout=15):
    """Read the fence back over link; returns the vertices (lat, lon), or None."""
    link.mav.mission_request_list_send(link.target_system, link.target_component, FENCE)
    count = link.recv_match(type="MISSION_COUNT", blocking=True, timeout=5)
    if count is None:
        return None
    vertices = []
    deadline = time.monotonic() + timeout
    while len(vertices) < count.count and time.monotonic() < deadline:
        link.mav.mission_request_int_send(link.target_system, link.target_component, len(vertices), FENCE)
        item = link.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=1)
        if item is not None and item.mission_type == FENCE and item.seq == len(vertices):
            vertices.append((item.x, item.y))
    link.mav.mission_ack_send(link.target_system, link.target_component, mavutil.mavlink.MAV_MISSION_ACCEPTED, FENCE)
    return vertices if len(vertices) == count.count else None


def _fence_clear(link, timeout=5, mission_type=FENCE):
    """Clear the fence (or the mission) over link; returns the MISSION_ACK type (None if none)."""
    link.mav.mission_clear_all_send(link.target_system, link.target_component, mission_type)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        m = link.recv_match(type="MISSION_ACK", blocking=True, timeout=1)
        if m is not None and m.mission_type == mission_type:
            return m.type
    return None


MISSION = mavutil.mavlink.MAV_MISSION_TYPE_MISSION


def _mission_upload_over(link, items, timeout=15):
    """Upload a mission over link; returns the MISSION_ACK type (None if none).

    items: one (frame, command, x, y, z) for each item. Item 0 is the home item."""
    link.mav.mission_count_send(link.target_system, link.target_component, len(items), MISSION)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        m = link.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT", "MISSION_ACK"], blocking=True, timeout=1)
        if m is None or m.mission_type != MISSION:
            continue
        if m.get_type() == "MISSION_ACK":
            return m.type
        frame, command, x, y, z = items[m.seq]
        link.mav.mission_item_int_send(
            link.target_system, link.target_component, m.seq, frame, command, 0, 1, 0, 0, 0, 0, x, y, z, MISSION
        )
    return None


def companion_mavlink_link_is_restricted(flight):
    """Owner ruling R1: the companion's unsigned MAVLink over PPP has the permitted list. Runs before the
    takeoff, with the key provisioned.

    Refused: the signing key, a parameter that is not on the list
    (ARMING_SKIPCHK, SERVO9_FUNCTION, SCR_ENABLE, FORMAT_VERSION, the tuning parameters), the
    fence disable, the arm (S-125), the flight termination, the home position,
    and a mission with a servo item. Accepted: the update lease and a mission
    upload (R3).

    The vehicle sends no text for each refusal, so each refusal is proved by
    the state of the vehicle or the answer of the protocol."""
    link = _mavlink_over_ppp(flight)
    m = mavutil.mavlink
    try:
        link.mav.setup_signing_send(link.target_system, link.target_component, bytes(32), 0)
        # time for the vehicle to act on the message, if it acts
        time.sleep(1.0)
        check(not _station_answers(signed=False), "the companion removed the signing key")
        check(_station_answers(signed=True), "the station's key stopped working")

        # ARMING_SKIPCHK -1 would skip every arming check that is not mandatory
        before = flight.gcs.param_get("ARMING_SKIPCHK")
        reported = _param_set_over(link, "ARMING_SKIPCHK", -1)
        check(reported is not None, "no answer to a parameter set over the PPP link")
        check(reported != -1, "the companion changed ARMING_SKIPCHK over MAVLink")
        after = flight.gcs.param_get("ARMING_SKIPCHK")
        check(abs(after - before) < 1e-4, f"ARMING_SKIPCHK changed from {before} to {after}")

        writes = (
            ("SERVO9_FUNCTION", 51),
            ("SCR_ENABLE", 1),
            ("SCR_LD_CHECKSUM", 1),
            ("FORMAT_VERSION", 0),
        ) + copter.TUNING_WRITES
        for name, value in writes:
            before = flight.gcs.param_get(name)
            reported = _param_set_over(link, name, value)
            check(reported is not None, f"no answer to the write of {name} over the PPP link")
            after = flight.gcs.param_get(name)
            check(before != value and after == before, f"{name} changed from {before} to {after}, the write asked {value}")

        # positive control: the one parameter of the permitted list
        def write_lease(seconds):
            answer = _param_set_over(link, "DDS_UPD_LOCK", seconds)
            check(answer is not None, "no answer to the write of DDS_UPD_LOCK over the PPP link")

        check_companion_writes_the_lease(flight, write_lease, "MAVLink")
        # the companion reads each parameter
        check(_param_read_over(link, "GUID_TIMEOUT") is not None, "the companion could not read a parameter")

        result = _command_over(link, m.MAV_CMD_DO_FENCE_ENABLE, 0)
        check(result == m.MAV_RESULT_DENIED, f"fence disable from the companion: result {result}")
        # S-125: only the pilot or the station arms
        result = _command_over(link, m.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        check(result == m.MAV_RESULT_DENIED, f"arm from the companion: result {result}")
        stays_true(lambda: not flight.gcs.armed(), 1, "vehicle stays disarmed")
        # param1 0 ends no flight: the refusal is the gate (S-125)
        result = _command_over(link, m.MAV_CMD_DO_FLIGHTTERMINATION, 0)
        check(result == m.MAV_RESULT_DENIED, f"flight termination from the companion: result {result}")

        here = flight.gcs.get("GLOBAL_POSITION_INT", max_age=5)
        check(here is not None, "no position for the mission")
        # home is not for the companion: a location 0.01 degree to the north
        result = _command_int_over(link, m.MAV_CMD_DO_SET_HOME, here.lat + 100000, here.lon, here.alt / 1000.0)
        check(result == m.MAV_RESULT_DENIED, f"set home from the companion: result {result}")

        # R3: the companion uploads a mission, and clears it
        mission = [
            (m.MAV_FRAME_GLOBAL, m.MAV_CMD_NAV_WAYPOINT, here.lat, here.lon, here.alt / 1000.0),
            (m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_NAV_WAYPOINT, here.lat, here.lon, 20),
        ]
        servo_item = (m.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, m.MAV_CMD_DO_SET_SERVO, 0, 0, 0)
        result = _mission_upload_over(link, mission + [servo_item])
        check(result == m.MAV_MISSION_DENIED, f"a mission with a servo item from the companion answered {result}")
        result = _mission_upload_over(link, mission)
        check(result == m.MAV_MISSION_ACCEPTED, f"the mission upload from the companion answered {result}")
        result = _fence_clear(link, mission_type=MISSION)
        check(result == m.MAV_MISSION_ACCEPTED, f"the mission clear from the companion answered {result}")
    finally:
        link.close()
    return "signing key, parameters, fence, arm, termination, home and servo item refused; lease and a mission accepted"


# the fence parameters and values a companion could use to mirror its
# envelope into the fence; F-11 refuses each one from the companion
_FENCE_WRITES = (("FENCE_ENABLE", 0), ("FENCE_ACTION", 4), ("FENCE_TYPE", 7), ("FENCE_ALT_MAX", 80), ("FENCE_MARGIN", 3))


def _assert_companion_cannot_write_the_fence(flight, link, where):
    """F-11: the companion may neither upload nor clear the fence, nor change a fence parameter (MAVLink, DDS).

    Vortex F-18: the vehicle sends no text for each refusal. The proof is
    the answer of the protocol and the fence and the values read back."""
    stored = _fence_download(link)
    check(stored is not None, f"{where}: the fence could not be read before the test")
    result = _fence_upload(link, _envelope_fence(flight))
    check(result == mavutil.mavlink.MAV_MISSION_DENIED, f"{where}: fence upload answered {result}, want DENIED")
    check(_fence_download(link) == stored, f"{where}: the fence changed after the refused upload")
    result = _fence_clear(link)
    check(result == mavutil.mavlink.MAV_MISSION_DENIED, f"{where}: fence clear answered {result}, want DENIED")
    check(_fence_download(link) == stored, f"{where}: the fence changed after the refused clear")
    for name, value in _FENCE_WRITES:
        before = _param_read_over(link, name)
        check(before is not None, f"{where}: {name} could not be read")
        check(before != value, f"{where}: test error: {name} has the value {value} already")
        reported = _param_set_over(link, name, value)
        check(reported is not None, f"{where}: no answer to the MAVLink write of {name}")
        check(_param_read_over(link, name) == before, f"{where}: {name} changed over MAVLink")
        result = flight.companion.set_param(name, value)
        check(not result.successful, f"{where}: {name} could be changed over DDS")
        check("operator-only" in result.reason, f"{where}: DDS refused {name} for the wrong reason: {result.reason}")
        check(_param_read_over(link, name) == before, f"{where}: {name} changed over DDS")


def companion_cannot_write_the_fence_on_the_ground(flight):
    """F-11: the station is the only fence writer (D-97, R1). On the ground the companion may read the fence
    back, but it can neither upload nor clear it, nor change a fence parameter, over MAVLink or DDS."""
    check(not flight.gcs.armed(), "the vehicle is armed")
    companion = flight.companion
    companion.heartbeat_enabled = True
    link = _mavlink_over_ppp(flight)
    try:
        back = _fence_download(link)
        check(back is not None, "the companion could not read the fence back")
        _assert_companion_cannot_write_the_fence(flight, link, "on the ground")
    finally:
        link.close()
    check(not _status(flight).in_control, "the companion is in control on the ground")
    return "fence read back; upload, clear and fence parameter writes refused over MAVLink and DDS"


def companion_cannot_change_the_fence_in_flight(flight):
    """F-11: armed, the companion can neither upload nor clear a fence, nor change a fence parameter."""
    check(flight.gcs.armed(), "the vehicle is not armed")
    link = _mavlink_over_ppp(flight)
    try:
        _assert_companion_cannot_write_the_fence(flight, link, "in flight")
    finally:
        link.close()
    return "fence upload, clear and fence parameter writes refused in flight over MAVLink and DDS"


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

        # S-120: the companion reads the interface version on its own link,
        # and no link can change it
        version = _param_read_over(link, "DDS_IF_VER")
        check(version == IF_VER, f"DDS_IF_VER over the companion's link is {version}, want {IF_VER}")
        after = _param_set_over(link, "DDS_IF_VER", IF_VER + 1)
        check(after == IF_VER, f"a write of DDS_IF_VER from the companion's link gave {after}, want {IF_VER}")
        station = flight.gcs.mav
        station.mav.param_set_send(station.target_system, station.target_component, b"DDS_IF_VER",
                                   float(IF_VER + 1), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        after = flight.gcs.param_get("DDS_IF_VER")
        check(after == IF_VER, f"a write of DDS_IF_VER from the station gave {after}, want {IF_VER}")
        result = companion.set_param("DDS_IF_VER", IF_VER + 1)
        check(not result.successful, "the DDS parameter service accepted a write of DDS_IF_VER")
        after = flight.gcs.param_get("DDS_IF_VER")
        check(after == IF_VER, f"a write of DDS_IF_VER over DDS gave {after}, want {IF_VER}")

        # the new fields of version 6
        message = _status(flight)
        check(message.boot_id != 0, "the control status has no number of the boot")
        check(message.target_owner == ControlStatus.TARGET_COMPANION, f"wrong owner; {companion.describe()}")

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
            _status(flight).in_control,
            f"companion lost control while MAVLink shared the link: {companion.describe()}",
        )
        check(flight.gcs.local().vx > 1.5, "vehicle stopped following the companion")
    finally:
        link.close()
    stop_and_hold(flight)
    _wait_stopped(flight)
    return f"{heartbeats} MAVLink heartbeats, control status at {status_rate:.1f} Hz"


# The PPP link: 921600 baud, 8N1, so 10 bits a byte.
LINK_BYTES_PER_S = 921600 / 10
# The autopilot's share of it that the check allows. On SENTINEL the whole
# link ran at 21 % with the D-50 rates; DDS alone took 64 % at upstream's.
LINK_LIMIT = 0.40
UPSTREAM_PERIODS = (("DDS_IMU_MS", 5), ("DDS_TIME_MS", 10), ("DDS_CLK_MS", 10))


def _measure_link(flight, seconds):
    """Topic rates, the bytes on the serial cable each way, and the autopilot's load, over a window."""
    companion = flight.companion
    cable = flight.ppp_cable
    meter = companion.start_topic_meter()
    time.sleep(3)  # let the subscriptions match
    companion.begin_topic_meter(meter)
    to_companion, to_autopilot = cable.bytes_to_companion, cable.bytes_to_autopilot
    loads = []
    began = time.monotonic()
    while time.monotonic() - began < seconds:
        sys_status = flight.gcs.get("SYS_STATUS")
        if sys_status is not None:
            loads.append(sys_status.load / 10.0)  # per mille to percent
        time.sleep(0.5)
    rates, elapsed = companion.stop_topic_meter(meter)
    return {
        "seconds": round(elapsed, 2),
        "to_companion_bytes_per_s": round((cable.bytes_to_companion - to_companion) / elapsed),
        "to_autopilot_bytes_per_s": round((cable.bytes_to_autopilot - to_autopilot) / elapsed),
        "link_bytes_per_s": LINK_BYTES_PER_S,
        "autopilot_load_percent": {
            "mean": round(sum(loads) / len(loads), 1) if loads else None,
            "max": max(loads) if loads else None,
            "note": "SITL's SYS_STATUS load does not reflect processor use; it is no evidence of CPU headroom, "
            "which needs the flight controller (@SYS/threads.txt) or hardware in the loop",
        },
        "topics": {
            topic: {"hz": round(hz, 2), "serialized_bytes_per_s": round(size)} for topic, (hz, size) in rates.items()
        },
        "message_type_not_installed": meter["missing"],
    }


def _hz(report, topic):
    entry = report["topics"].get(topic)
    check(entry is not None, f"{topic} could not be measured (message type not installed)")
    return entry["hz"]


def link_budget_and_topic_rates(flight):
    """While the companion flies the vehicle the PPP link keeps room (D-50): the topic rates hold over the link,
    the autopilot sends well under the link's capacity and its load stays normal.
    The harness sets the periods of 100 ms, as the setup of the model does. The defaults of the image are upstream's
    periods. Set for a moment, they load the link far more: the overflow D-50 prevents."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(2, 0, 0)))
    reports = {}
    stopped = None
    try:
        wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")
        d50 = reports["d50_defaults"] = _measure_link(flight, 10)
        share = d50["to_companion_bytes_per_s"] / LINK_BYTES_PER_S

        for name, value in UPSTREAM_PERIODS:
            flight.gcs.param_set(name, value)
        upstream = reports["upstream_periods"] = _measure_link(flight, 5)
    finally:
        for name, _ in UPSTREAM_PERIODS:
            flight.gcs.param_set(name, 100)
        stopped = time.monotonic()
        companion.stop_stream()
        with open(os.path.join(flight.log_dir, "link_budget.json"), "w") as fh:
            json.dump(reports, fh, indent=2)

    # the rates hold over the link, and with MAVLink beside DDS
    copter.check_topic_rates({topic: (entry["hz"], 0) for topic, entry in d50["topics"].items()})
    check(_hz(d50, "/ap/control_status") >= 4, "control status below 4 Hz")
    check(
        share < LINK_LIMIT,
        f"the autopilot sent {d50['to_companion_bytes_per_s']} B/s, {share:.0%} of the link (limit {LINK_LIMIT:.0%})",
    )
    load = d50["autopilot_load_percent"]
    check(load["max"] is not None and load["max"] < 80, f"autopilot load reached {load['max']} %")
    imu = "/ap/imu/experimental/data"
    check(_hz(upstream, imu) > 5 * _hz(d50, imu), f"DDS_IMU_MS 5 left the IMU topic at {_hz(upstream, imu):.1f} Hz")
    check(
        upstream["to_companion_bytes_per_s"] > d50["to_companion_bytes_per_s"],
        "upstream's periods did not load the link more than D-50's",
    )
    wait_hold(flight, stopped, timeout=5)
    _wait_stopped(flight)
    return (
        f"link {share:.0%} at D-50 ({d50['to_companion_bytes_per_s']} B/s), "
        f"{upstream['to_companion_bytes_per_s'] / LINK_BYTES_PER_S:.0%} at upstream periods; "
        f"IMU {_hz(d50, imu):.1f} Hz, pose {_hz(d50, '/ap/pose/filtered'):.1f} Hz; load max {load['max']} %"
    )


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
        lambda: flight.gcs.mode() == GUIDED and flight.gcs.armed() and flight.gcs.speed() < 0.6,
        5,
        "vehicle holds in guided with the link down",
    )
    return held, released


def _control_works_again(flight, since):
    """With the link back the next heartbeat ends the state "companion lost". The vehicle is still in
    GUIDED, so the companion is in control again and flies (S-122).

    since: the time when the link was repaired. The companion sent no
    setpoint after it, and its stream stopped before it. So a hold of a
    stale stream after `since` proves that the vehicle accepted a setpoint
    from before the loss: the agent keeps such messages while the link is
    down.

    Inverted by design: before S-122 the companion was locked out until the
    disarm (S-81), and the station landed the vehicle for a new take-off."""
    companion = flight.companion
    count = companion.status_count
    back = wait_until(lambda: companion.status_count > count + 3, 90, "control status after the link came back")
    stays_true(lambda: flight.gcs.speed() < 0.6, 2, "vehicle does not move when the link returns")

    # MAVLink is back as well
    link = _mavlink_over_ppp(flight, timeout=60)
    link.close()

    reason = _status(flight).reason
    check(
        reason in (ControlStatus.REASON_LINK_LOST, ControlStatus.REASON_HEARTBEAT_LOST),
        f"the loss of the link gave the reason {reason}, expected LINK_LOST or HEARTBEAT_LOST",
    )
    companion.wait_control(True, 5)
    check(
        not flight.gcs.saw_text(HOLD_TEXT, since),
        "the vehicle accepted a setpoint from before the loss of the link, after the link came back",
    )
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, -2, 0)))
    wait_until(lambda: flight.gcs.local().vy < -1.5, 10, "vehicle under companion control over the new link")
    stop_and_hold(flight)
    _wait_stopped(flight)
    return back


def companion_mavlink_mode_rule_in_flight(flight):
    """Owner ruling R2: in flight the companion's MAVLink link selects only a safety mode. GUIDED and AUTO are
    refused (DENIED), and so is the arm. A flight setpoint and RC input over MAVLink are refused with no
    answer: the companion flies through DDS only (S-104). LOITER is accepted while the companion is in
    control, and it ends the control with the reason COMPANION_MODE_CHANGE. In a LOITER of the station the
    companion changes no mode. The station then gives the control back with a choice of GUIDED."""
    companion = flight.companion
    m = mavutil.mavlink
    ensure_control(flight, GUIDED)
    _wait_stopped(flight)
    link = _mavlink_over_ppp(flight)
    try:
        for mode in (GUIDED, AUTO):
            result = _command_over(link, m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
            check(result == m.MAV_RESULT_DENIED, f"mode {mode} from the companion's MAVLink in flight: result {result}")
        result = _command_over(link, m.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        check(result == m.MAV_RESULT_DENIED, f"arm from the companion's MAVLink in flight: result {result}")

        # a velocity target and RC input over MAVLink: refused with no answer
        throttle = flight.gcs.rc(3)
        check(throttle is not None, "no receiver input from the vehicle")
        for _ in range(10):
            link.mav.set_position_target_local_ned_send(
                0,
                link.target_system,
                link.target_component,
                m.MAV_FRAME_LOCAL_NED,
                0b0000_1101_1100_0111,
                0,
                0,
                0,
                3,
                0,
                0,
                0,
                0,
                0,
                0,
                0,
            )
            link.mav.rc_channels_override_send(
                link.target_system, link.target_component, 2000, 2000, 2000, 2000, 0, 0, 0, 0
            )
            time.sleep(0.1)
        stays_true(
            lambda: flight.gcs.speed() < 0.6 and abs((flight.gcs.rc(3) or 0) - throttle) < 15,
            2,
            "the vehicle ignores the MAVLink setpoint and the RC input of the companion",
        )
        check(flight.gcs.mode() == GUIDED and _status(flight).in_control, "the refusals changed the control state")

        result = _command_over(link, m.MAV_CMD_DO_SET_MODE, m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, LOITER)
        check(result == m.MAV_RESULT_ACCEPTED, f"LOITER from the companion's MAVLink in flight: result {result}")
        wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode on the ground station")
        companion.wait_control(False, 2, ControlStatus.REASON_COMPANION_MODE_CHANGE)

        # the station selects LOITER new: the mode is not the mode of the companion now
        flight.gcs.set_mode(copter.BRAKE)
        wait_until(lambda: flight.gcs.mode() == copter.BRAKE, 3, "brake mode from the station")
        flight.gcs.set_mode(LOITER)
        wait_until(lambda: flight.gcs.mode() == LOITER, 3, "loiter mode from the station")
        for command, mode in ((m.MAV_CMD_NAV_LAND, "LAND"), (m.MAV_CMD_NAV_RETURN_TO_LAUNCH, "RTL")):
            result = _command_over(link, command)
            check(result == m.MAV_RESULT_DENIED, f"{mode} of the companion in the LOITER of the station: result {result}")
        stays_true(lambda: flight.gcs.mode() == LOITER, 1.5, "the mode of the station stays")
    finally:
        link.close()
    took = station_gives_control(flight, GUIDED)
    return f"GUIDED, AUTO and the arm refused, LOITER accepted; control again {took:.2f}s after GUIDED"


def gripper_command_obeys_the_cutoff(flight):
    """Vortex F-18, F-19 (S-101): the companion commands the gripper over its MAVLink link. The command is
    refused for the moment (TEMPORARILY_REJECTED) while the RC cut-off is on. Only the cut-off refuses it:
    the gripper also works while the companion is not in control.

    Before S-122 a latch also refused the command. There is no latch now."""
    companion = flight.companion
    mav = mavutil.mavlink
    accepted = mav.MAV_RESULT_ACCEPTED
    not_now = mav.MAV_RESULT_TEMPORARILY_REJECTED

    def output():
        message = flight.gcs.get("SERVO_OUTPUT_RAW")
        return None if message is None else getattr(message, f"servo{GRIPPER_OUTPUT}_raw")

    def gripper(link, action, want, when):
        result = _command_over(link, mav.MAV_CMD_DO_GRIPPER, 1, action)
        check(result == want, f"{when}: the gripper command gave the result {result}, expected {want}")

    ensure_control(flight, GUIDED)
    link = _mavlink_over_ppp(flight)
    try:
        # no cut-off: accepted
        gripper(link, mav.GRIPPER_ACTION_GRAB, accepted, "with no cut-off")
        wait_until(lambda: output() == GRIPPER_GRAB_PWM, 5, "the gripper output at the grab value")

        # the pilot's cut-off switch is on
        flight.pilot.set(copter.CUTOFF_CHANNEL, 1900)
        wait_until(lambda: _status(flight).rc_cutoff, 2, "cut-off in the control status")
        gripper(link, mav.GRIPPER_ACTION_RELEASE, not_now, "with the cut-off on")
        stays_true(lambda: output() == GRIPPER_GRAB_PWM, 2, "the gripper does not move with the cut-off on")
        flight.pilot.set(copter.CUTOFF_CHANNEL, 1100)
        wait_until(lambda: not _status(flight).rc_cutoff, 2, "cut-off to clear")
        gripper(link, mav.GRIPPER_ACTION_RELEASE, accepted, "after the cut-off was cleared")
        wait_until(lambda: output() == GRIPPER_RELEASE_PWM, 5, "the gripper output at the release value")

        # the companion is not in control: the station selected LOITER
        flight.gcs.set_mode(LOITER)
        companion.wait_control(False, 3, ControlStatus.REASON_PILOT_MODE_CHANGE)
        gripper(link, mav.GRIPPER_ACTION_GRAB, accepted, "with no control")
        wait_until(lambda: output() == GRIPPER_GRAB_PWM, 5, "the gripper output at the grab value")
        gripper(link, mav.GRIPPER_ACTION_RELEASE, accepted, "at the end")
        wait_until(lambda: output() == GRIPPER_RELEASE_PWM, 5, "the gripper output at the release value")
    finally:
        flight.pilot.set(copter.CUTOFF_CHANNEL, 1100)
        link.close()
    station_gives_control(flight, GUIDED)
    return "accepted with no cut-off and with no control; refused for the moment with the cut-off on"


def cable_unplugged_in_flight_and_plugged_back(flight):
    """The connector comes out in flight and goes back in: nobody restarts anything. The vehicle holds, and the
    companion is lost. With the link back the next heartbeat gives the control back in GUIDED (S-122)."""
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
    back = _control_works_again(flight, plugged)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    return (
        f"hold {held:.2f}s and loss {released:.2f}s after the cut; pppd had dropped the link within {noticed:.0f}s; "
        f"PPP back {negotiated:.1f}s after plugging in, DDS {back:.1f}s after that"
    )


# The short loss of the link. The vehicle ends the session when three pings in a row have no answer
# (AP_DDS_Client.cpp, main_loop(): one ping each 0.5 s, DELAY_PING_MS), 1.5 s to 2.0 s after the cut. In a loss
# shorter than 1.0 s two pings at most have no answer, at each phase of the pings. So the session stays.
SHORT_LOSS_S = 0.9
SHORT_LOSS_MAX_S = 1.0
# the companion stops its stream this time after the cut: 0.3 s before the repair, so each setpoint is old then
SHORT_LOSS_STREAM_S = 0.6
OLD_SPEED_MS = 2.0
# The calculated time from the repair to the last hold is 1.0 s: 0.2 s to the next heartbeat of the agent, which
# starts the repeat (UAGENT_CONFIG_HEARTBEAT_PERIOD), 0.2 s for one lost frame, 0.5 s of DDS_SP_TIMEOUT, 0.05 s for
# the 20 Hz watchdog, and 0.05 s for the text. 1.5 s permits two more lost frames
OLD_HOLD_LIMIT_S = 1.5
# The calculated time from the repair to the next control status is 0.65 s: 0.2 s to the next request of the vehicle
# for an acknowledge (AP_DDS_Stream_Watch), 0.2 s for one lost frame, 0.2 s of status period, and 0.05 s for the
# poll. 1.0 s permits one more lost frame
STATUS_BACK_LIMIT_S = 1.0
# the demanded speed and 25 % for the overshoot of the speed controller
OLD_SPEED_LIMIT_MS = OLD_SPEED_MS * 1.25
# full speed until the hold, then the braking distance v * v / (2 * a) + v * a / (2 * j) with the default
# acceleration a of 2.5 m/s/s (WP_ACC) and jerk j of 5 m/s/s/s (PSC_NE_JERK): 3.0 m + 0.8 m + 0.5 m
OLD_DISTANCE_LIMIT_M = OLD_SPEED_MS * OLD_HOLD_LIMIT_S + OLD_SPEED_MS ** 2 / 5.0 + OLD_SPEED_MS * 2.5 / 10.0
# each of these texts shows that the session or the control ended
SESSION_END_TEXTS = ("No ping response", "No acknowledge", "Init complete", "Initialization passed", "companion lost")
# the distance to the old position target
OLD_TARGET_M = 10.0


def short_link_loss_bounds_an_old_setpoint(flight):
    """The link stops for 0.9 s in flight, and the companion stops its stream in that time. The DDS session stays.

    The vehicle asks the agent for each topic on a reliable stream. So the
    agent keeps the setpoints of the loss and sends them after it: 16
    messages of the stream (UAGENT_CONFIG_RELIABLE_STREAM_DEPTH), one that
    waits in each reader, and 5 in the DDS history of each reader. The
    vehicle has no knowledge of their age, and it flies them. This scenario
    proves that DDS_SP_TIMEOUT bounds the effect.

    In the other direction the loss takes all messages of the output stream
    of the vehicle (8). The vehicle must ask the agent for an acknowledge,
    or no control status and no service answer comes again in this session.
    So the control status must come back soon after the repair.

    Before the loss the stream is north. In the loss it is east. So each
    movement to the east after the repair comes from an old setpoint. The
    stamp of each setpoint is 0, so the vehicle does not check the age
    (CR-0023). The next scenario has a position target with a stamp."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    timeout = flight.gcs.param_get("DDS_SP_TIMEOUT") * 0.001
    check(abs(timeout - 0.5) < 0.01, f"scenario expects DDS_SP_TIMEOUT 500, it is {timeout * 1000:.0f}")
    ensure_control(flight, GUIDED)
    _wait_stopped(flight)
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(OLD_SPEED_MS, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx > 1.5, 10, "vehicle under companion control")
    accepted = _status(flight).accepted_count

    try:
        cut = time.monotonic()
        flight.ppp_cable.unplug()
        # a byte that the cable already carries arrives before the first setpoint to the east
        time.sleep(0.05)
        companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(0, OLD_SPEED_MS, 0)))
        time.sleep(max(0.0, cut + SHORT_LOSS_STREAM_S - time.monotonic()))
        companion.stop_stream()
        time.sleep(max(0.0, cut + SHORT_LOSS_S - time.monotonic()))
        held_in_the_loss = flight.gcs.saw_text(HOLD_TEXT, cut)
        start = flight.gcs.local()
    finally:
        companion.stop_stream()
        flight.ppp_cable.plug()
    repaired = time.monotonic()
    count = companion.status_count
    loss = repaired - cut
    check(loss < SHORT_LOSS_MAX_S, f"test error: the loss took {loss:.2f}s, and the session can end after 1.5 s")
    check(held_in_the_loss, f"no hold in the {loss:.2f}s with no setpoint")

    # what the old setpoints do: 6 s are more than the hold limit and the time to brake from 2 m/s (1.3 s)
    held = back = None
    fastest = furthest = 0.0
    while time.monotonic() - repaired < 6.0:
        local = flight.gcs.local()
        fastest = max(fastest, local.vy)
        furthest = max(furthest, local.y - start.y)
        if held is None and flight.gcs.saw_text(HOLD_TEXT, repaired):
            held = time.monotonic() - repaired
        if back is None and companion.status_count > count:
            back = time.monotonic() - repaired
        time.sleep(0.05)

    for text in SESSION_END_TEXTS:
        check(not flight.gcs.saw_text(text, cut), f"the session or the control ended in a loss of {loss:.2f}s: '{text}'")
    check(back is not None, "no control status came in 6 s after the repair, and the session stays: the stream stopped")
    check(back < STATUS_BACK_LIMIT_S, f"the control status came {back:.2f}s after the repair, limit {STATUS_BACK_LIMIT_S}s")
    refusals_before(flight)
    check(_status(flight).in_control, f"the short loss ended the control; {companion.describe()}")
    arrived = _status(flight).accepted_count - accepted
    seen = f"largest speed east {fastest:.2f} m/s, distance east {furthest:.2f} m"
    if held is None:
        check(fastest < 0.5 and furthest < 1.0, f"the vehicle flew an old setpoint, and no hold came: {seen}")
        result = f"NO OLD SETPOINT ARRIVED, so this flight does not show the bound; {seen}"
    else:
        check(held < OLD_HOLD_LIMIT_S, f"the hold came {held:.2f}s after the repair, limit {OLD_HOLD_LIMIT_S}s; {seen}")
        check(fastest < OLD_SPEED_LIMIT_MS, f"{seen}, limit {OLD_SPEED_LIMIT_MS:.1f} m/s")
        check(furthest < OLD_DISTANCE_LIMIT_M, f"{seen}, limit {OLD_DISTANCE_LIMIT_M:.1f} m")
        result = f"old setpoints flew the vehicle until the hold {held:.2f}s after the repair; {seen}"
    stays_true(lambda: flight.gcs.speed() < 0.6, 2, "the vehicle holds after the old setpoints")

    # the stream operates again in the same session
    companion.stream(companion.pub_traj, companion.trajectory(NED, velocity=(-OLD_SPEED_MS, 0, 0)))
    wait_until(lambda: flight.gcs.local().vx < -1.5, 10, "vehicle under companion control in the same session")
    stop_and_hold(flight)
    _wait_stopped(flight)
    # the count can have 5 setpoints from the 0.2 s between the last status and the cut
    return (
        f"loss {loss:.2f}s, session kept, control status back after {back:.2f}s, "
        f"{arrived} setpoints accepted from the last status; {result}"
    )


def short_link_loss_refuses_a_late_target(flight):
    """The link stops for 0.9 s in flight, and the companion sends a position target in that time (CR-0023).

    The DDS session stays, so the agent sends the target after the loss. The
    target has the vehicle time in its stamp. It is older than 0.5 s then
    (AP_DDS_Stamp_Check), and the vehicle refuses it with DENIED: it does not
    move. The companion then sends the same target with a new stamp, and the
    vehicle flies to it. So only the age was the cause of the refusal."""
    companion = flight.companion
    flight.gcs.param_set("DDS_LOSS_ACT", 0)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    ensure_control(flight, GUIDED)
    companion.stop_stream()
    _wait_stopped(flight)
    start = flight.gcs.local()
    target = companion.trajectory(NED, position=(start.x, start.y + OLD_TARGET_M, start.z))
    refused = refusals_before(flight)
    accepted = _status(flight).accepted_count

    try:
        cut = time.monotonic()
        flight.ppp_cable.unplug()
        # a byte that the cable already carries arrives before the target
        time.sleep(0.05)
        target.header.stamp = companion.vehicle_stamp()
        companion.pub_traj.publish(target)
        time.sleep(max(0.0, cut + SHORT_LOSS_S - time.monotonic()))
    finally:
        flight.ppp_cable.plug()
    repaired = time.monotonic()
    loss = repaired - cut
    check(loss < SHORT_LOSS_MAX_S, f"test error: the loss took {loss:.2f}s, and the session can end after 1.5 s")

    # the old target arrives in this time (the scenario above: 0.7 s at most)
    furthest = 0.0
    while time.monotonic() - repaired < 4.0:
        local = flight.gcs.local()
        furthest = max(furthest, math.hypot(local.x - start.x, local.y - start.y))
        time.sleep(0.05)
    for text in SESSION_END_TEXTS:
        check(not flight.gcs.saw_text(text, cut), f"the session or the control ended in a loss of {loss:.2f}s: '{text}'")
    after = refusals_before(flight)
    status = _status(flight)
    check(status.accepted_count == accepted, f"the vehicle accepted the late target; {companion.describe()}")
    check(furthest < 1.0, f"the vehicle moved {furthest:.2f} m after the repair: it flew to the late target")
    # with no refusal the target did not arrive, and this flight proves nothing
    check(after > refused, f"no refusal: the late target did not arrive; {companion.describe()}")
    check(status.last_result == ControlStatus.RESULT_DENIED, f"the late target is not DENIED; {companion.describe()}")
    check(status.in_control, f"the late target ended the control; {companion.describe()}")

    # the same target with a new stamp
    target.header.stamp = companion.vehicle_stamp()
    companion.pub_traj.publish(target)
    took = wait_until(lambda: abs(flight.gcs.local().y - start.y - OLD_TARGET_M) < 1.0, 20, "vehicle at the new target")
    refusals_before(flight)
    check(_status(flight).accepted_count > accepted, f"no accepted target; {companion.describe()}")
    _wait_stopped(flight)
    return (
        f"loss {loss:.2f}s, session kept, late target refused ({after - refused}), moved {furthest:.2f} m; "
        f"the same target with a new stamp flown in {took:.1f}s"
    )


# the height of the hover before each landing. The descent has 0.5 m/s
PAD_ALT_M = 8.0
# the end of the text of a refusal. ArduPilot also sends "PrecLand: Target Lost" and "PrecLand: Target Found": they are the
# state of the sensor, also with no landing
PAD_REFUSED = ", straight down"
# a vehicle that lands straight down holds its place within 1 m
PAD_HOLD_M = 1.0


class _Pad:
    """A landing pad east of the vehicle, seen by the companion: LANDING_TARGET over the PPP link at 20 Hz, with the
    vehicle time in time_usec (O4, CR-0023)."""

    def __init__(self, flight, link, east_m):
        self.flight = flight
        self.link = link
        start = flight.gcs.local()
        self.start = (start.x, start.y)
        self.pad = (start.x, start.y + east_m)

    def moved(self):
        """The distance to the east of the start place."""
        return self.flight.gcs.local().y - self.start[1]

    def error(self):
        local = self.flight.gcs.local()
        return math.hypot(self.pad[0] - local.x, self.pad[1] - local.y)

    def height(self):
        return -self.flight.gcs.local().z

    def send(self):
        local = self.flight.gcs.local()
        yaw = self.flight.gcs.yaw()
        north, east, down = self.pad[0] - local.x, self.pad[1] - local.y, max(-local.z, 0.05)
        stamp = self.flight.companion.vehicle_stamp()
        self.link.mav.landing_target_send(
            stamp.sec * 1000000 + stamp.nanosec // 1000,
            0,
            mavutil.mavlink.MAV_FRAME_LOCAL_FRD,
            0,
            0,
            math.sqrt(north * north + east * east + down * down),
            0,
            0,
            math.cos(yaw) * north + math.sin(yaw) * east,
            -math.sin(yaw) * north + math.cos(yaw) * east,
            down,
            [1, 0, 0, 0],
            mavutil.mavlink.LANDING_TARGET_TYPE_VISION_OTHER,
            1,
        )

    def send_until(self, condition, timeout, description):
        """Send until the condition is true. Returns the time."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            self.send()
            if condition():
                return time.monotonic() - start
            time.sleep(0.05)
        raise CheckFailed(f"{description}: not in {timeout}s; height {self.height():.1f} m, moved {self.moved():.1f} m")

    def send_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.send()
            time.sleep(0.05)


def _hover_for_a_landing(flight):
    """The companion holds the vehicle at PAD_ALT_M above its present place."""
    companion = flight.companion
    ensure_control(flight, GUIDED)
    companion.stop_stream()
    _wait_stopped(flight)
    here = flight.gcs.local()
    companion.pub_traj.publish(companion.trajectory(NED, position=(here.x, here.y, -PAD_ALT_M)))
    wait_until(lambda: abs(flight.gcs.local().z + PAD_ALT_M) < 0.4, 40, f"height of {PAD_ALT_M} m")
    _wait_stopped(flight, limit=0.2)


def _station_lands(flight):
    """The data never starts a landing: the station selects LAND. Returns the time."""
    since = time.monotonic()
    flight.gcs.set_mode(copter.LAND)
    wait_until(lambda: flight.gcs.mode() == copter.LAND, 3, "land mode")
    return since


def landing_pad_of_the_companion_is_used(flight):
    """O4: with the pad in view the vehicle stays in GUIDED at its place. After the station selects LAND, the
    vehicle goes 3 m to the pad."""
    _hover_for_a_landing(flight)
    link = _mavlink_over_ppp(flight)
    try:
        pad = _Pad(flight, link, 3.0)
        pad.send_for(4)
        check(abs(pad.moved()) < PAD_HOLD_M, f"the pad data moved the vehicle {pad.moved():.1f} m in GUIDED")
        check(flight.gcs.mode() == GUIDED, "the pad data changed the mode")
        since = _station_lands(flight)
        # 3 m at 1 m/s (PLND_LIM_SPD), with the acceleration
        took = pad.send_until(lambda: pad.error() < 0.5, 12, "vehicle above the pad")
        check(not flight.gcs.saw_text(PAD_REFUSED, since), "the vehicle refused a good pad")
    finally:
        link.close()
    station_gives_control(flight, GUIDED)
    return f"{took:.1f}s to a pad at 3 m"


def cut_off_stops_the_landing_pad(flight):
    """O4: the cut-off switch of the pilot stops the correction at once, and the vehicle lands straight down."""
    _hover_for_a_landing(flight)
    link = _mavlink_over_ppp(flight)
    try:
        pad = _Pad(flight, link, 4.5)
        pad.send_for(4)
        since = _station_lands(flight)
        pad.send_until(lambda: pad.moved() > 1.0, 10, "correction to the pad")
        flight.pilot.set(copter.CUTOFF_CHANNEL, 1900)
        told = flight.gcs.wait_text("PrecLand: pad cut off, straight down", since, "the cut-off did not stop the pad")
        stopped = pad.moved()
        pad.send_for(5)
        after = pad.moved() - stopped
        # from 1 m/s the stop needs 0.75 m: 0.45 m for the target, and the vehicle is 0.3 s behind it
        check(abs(after) < PAD_HOLD_M, f"the vehicle moved {after:.1f} m to the pad after the cut-off")
        check(pad.height() < PAD_ALT_M - 1, f"no descent after the cut-off: {pad.height():.1f} m")
    finally:
        flight.pilot.set(copter.CUTOFF_CHANNEL, 1100)
        link.close()
    wait_until(lambda: not _status(flight).rc_cutoff, 3, "cut-off to clear")
    station_gives_control(flight, GUIDED)
    return f"text after {told:.2f}s, {after:.2f} m of movement after it"


def landing_pad_data_stops(flight):
    """O3, D7: the data of the pad stops in the landing. One text comes, and the vehicle lands straight down: no
    climb, no hold, and no use of the pad when the data comes back."""
    _hover_for_a_landing(flight)
    link = _mavlink_over_ppp(flight)
    try:
        pad = _Pad(flight, link, 4.5)
        pad.send_for(4)
        since = _station_lands(flight)
        pad.send_until(lambda: pad.moved() > 1.0, 10, "correction to the pad")
        # the last data is too old after 2 s
        told = flight.gcs.wait_text("PrecLand: pad lost, straight down", since, "no text for the lost pad", timeout=6)
        stopped, height = pad.moved(), pad.height()
        pad.send_for(5)
        after = pad.moved() - stopped
        check(abs(after) < PAD_HOLD_M, f"the vehicle moved {after:.1f} m to a pad that came back")
        check(pad.height() < height - 1, f"no descent after the loss: {height:.1f} m to {pad.height():.1f} m")
        count = flight.gcs.count_text(PAD_REFUSED, since)
        check(count == 1, f"{count} texts for one lost pad, want 1")
    finally:
        link.close()
    station_gives_control(flight, GUIDED)
    return f"text {told:.1f}s after the last data, {after:.2f} m of movement after it"


def pppd_restarts_in_flight(flight):
    """pppd is killed in flight and started again, as its service does: the vehicle holds, and the companion
    is lost. With the link back the next heartbeat gives the control back in GUIDED (S-122)."""
    companion = flight.companion
    _fly_east_under_companion_control(flight)

    cut = time.monotonic()
    flight.ppp.kill()
    held, released = _vehicle_holds_without_the_link(flight, cut)
    companion.stop_stream()

    restarted = time.monotonic()
    negotiated = flight.ppp.start()
    back = _control_works_again(flight, restarted)
    flight.gcs.param_set("DDS_HB_TIMEOUT", 5000)
    return (
        f"hold {held:.2f}s and loss {released:.2f}s after pppd died; "
        f"PPP renegotiated in {negotiated:.1f}s, DDS back {back:.1f}s later"
    )


# the whole Copter flight over the PPP link, with the link scenarios before the landing
SCENARIOS = [
    signing_on_with_the_companion_exempt,
    companion_mavlink_link_is_restricted,
    companion_cannot_write_the_fence_on_the_ground,
] + copter.SCENARIOS[:-1] + [
    mavlink_shares_the_link,
    companion_cannot_change_the_fence_in_flight,
    companion_mavlink_mode_rule_in_flight,
    link_budget_and_topic_rates,
    gripper_command_obeys_the_cutoff,
    landing_pad_of_the_companion_is_used,
    cut_off_stops_the_landing_pad,
    landing_pad_data_stops,
    short_link_loss_bounds_an_old_setpoint,
    short_link_loss_refuses_a_late_target,
    cable_unplugged_in_flight_and_plugged_back,
    pppd_restarts_in_flight,
    copter.SCENARIOS[-1],
]

setup_pilot = copter.setup_pilot

__all__ = ["PARAMS", "SCENARIOS", "setup_pilot"]
