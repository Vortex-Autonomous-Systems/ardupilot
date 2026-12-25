'''
Tests of the values VX_MODE, VX_FSAFE and VX_FWAIT, and of VX_FENCE on the
signed link of the station (Vortex CR-0022). Also VX_POS (the state of the
position), VX_FSUM (the checksum of the fence) and VX_GRIP (the gripper), with
the texts about the position, and the Continue command.

The test suites of Copter, Plane, QuadPlane and Rover use the class
VortexStatusTests as a mixin. The Copter tests use the helpers of
vortex_access_tests.py, vortex_fault_tests.py and vortex_fence_wait_tests.py.

The numbers of the classes and of the bits are the contract
(autopilot-mavlink-profile). They are here as values.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import re
import struct
import zlib

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

CUSTOM_MODE = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED

# the classes: bits 0 to 7 of VX_MODE
BATTERY_LOW = 1
BATTERY_CRITICAL = 2
FENCE = 3
RC_LOST = 5
STATION_LINK_LOST = 6
PILOT_SWITCH = 8
STATION_COMMAND = 9
COMPANION = 10
MISSION = 11
OTHER = 14

# the reasons of the autopilot (ModeReason.h): bits 24 to 30 of VX_MODE
RAW_RC_COMMAND = 1
RAW_GCS_COMMAND = 2
RAW_RADIO_FAILSAFE = 3
RAW_BATTERY_FAILSAFE = 4
RAW_GCS_FAILSAFE = 5
RAW_FENCE_BREACHED = 10
RAW_FAILSAFE = 25
RAW_QRTL_INSTEAD_OF_RTL = 44
RAW_AUTO_RTL_EXIT = 45
RAW_AUX_FUNCTION = 53
RAW_COMPANION_COMMAND = 56

# the bits of VX_FSAFE
BIT_BATTERY_LOW = 0x01
BIT_BATTERY_CRITICAL = 0x02
BIT_FENCE = 0x04
BIT_NAVIGATION = 0x08
BIT_RC_LOST = 0x10
BIT_STATION_LINK_LOST = 0x20

# the values that each link with a VX_ value always gets
ALWAYS = ["VX_FENCE", "VX_FSAFE", "VX_FSUM", "VX_MODE", "VX_POS"]

# the bits of VX_POS
POS_ESTIMATED = 1
POS_MOVED = 2
POS_NOT_EKF3 = 4

# the start of each text about the position
POSITION_TEXTS = ("Position moved", "Position only estimated", "Position measured again", "Backup estimator", "active again")

# VX_GRIP: the states and the sources
GRIP_NOT_KNOWN = 0
GRIP_GRABBING = 1
GRIP_GRABBED = 2
GRIP_RELEASING = 3
GRIP_RELEASED = 4
BY_PILOT = 1
BY_STATION = 2
BY_COMPANION = 3
BY_MISSION = 4
BY_SCRIPT = 5
BY_AUTOPILOT = 6

# The examples of VX_FSUM in docs/vortex/developer-guide/03-9-companion-events.md
SQUARE = ((-353650000, 1491630000), (-353650000, 1491670000), (-353610000, 1491670000), (-353610000, 1491630000))
ZONE = ((-353640000, 1491640000), (-353640000, 1491645000), (-353636000, 1491642000))
CIRCLE = (-353620000, 1491660000, 25.5)
EXAMPLE_1 = 0x6D115018      # the maximum altitude
EXAMPLE_2 = 0x758AFD7E      # and the square
EXAMPLE_3 = 0x106D24A9      # each fence type, the square, the zone and the circle


def fence_sum(settings, types, items=()):
    '''the checksum of a fence, as a station calculates it: the rule of the developer guide, section 3.9. settings are the
    parameters. An item is (command, points) for a polygon and (command, (lat, lng, radius)) for a circle'''
    inclusion = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
    exclusion = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
    data = struct.pack("<BBff", 1, types, settings["FENCE_MARGIN"], settings["FENCE_MARGIN_XY"])
    if types & 1:
        data += struct.pack("<fB", settings["FENCE_ALT_MAX"], settings["FENCE_ALT_MAX_TP"])
    if types & 2:
        data += struct.pack("<f", settings["FENCE_RADIUS"])
    if types & 8:
        data += struct.pack("<fB", settings["FENCE_ALT_MIN"], settings["FENCE_ALT_MIN_TP"])
    if types & 4:
        data += struct.pack("<B", (settings["FENCE_OPTIONS"] >> 1) & 1)
        for (command, points) in items:
            data += struct.pack("<H", command)
            if command in (inclusion, exclusion):
                data += struct.pack("<B", len(points))
                for point in points:
                    data += struct.pack("<ii", *point)
            else:
                data += struct.pack("<iif", *points)
    return max(zlib.crc32(data) & 0x7FFFFFFF, 1)


class StatusLinks:
    '''The VX_ values that each link gets. A hook of the autotest's own link reads the other links all the time, so no
    message is lost and no buffer is full. The hook keeps an error, and the next check raises it: a hook also runs in the
    clean-up of a test'''

    def __init__(self, suite, signed=(), **conns):
        self.suite = suite
        self.sysid = suite.sysid_thismav()
        self.signed = signed    # the names of the links that must have a signature
        self.conns = conns
        self.got = {name: [] for name in conns}     # (name, value, time_boot_ms) in the sequence of the link
        self.start = {name: 0 for name in conns}    # the first entry after the last mark
        self.messages = {name: 0 for name in conns}
        self.errors = []
        suite.install_message_hook_context(self.hook)

    def hook(self, mav, m):
        if m.get_type() == "NAMED_VALUE_INT" and m.name.startswith("VX_"):
            self.errors.append("%s on the autotest's own link (channel 0)" % m.name)
        for (link, conn) in self.conns.items():
            while True:
                m = conn.recv_match(blocking=False)
                if m is None:
                    break
                self.messages[link] += 1
                if m.get_type() != "NAMED_VALUE_INT" or not m.name.startswith("VX_"):
                    continue
                if m.get_srcSystem() != self.sysid or m.get_srcComponent() != 1:
                    self.errors.append("%s from %u/%u on the link %s" %
                                       (m.name, m.get_srcSystem(), m.get_srcComponent(), link))
                if link in self.signed and not m.get_signed():
                    self.errors.append("%s with no signature on the link %s" % (m.name, link))
                if m.value < 0:
                    self.errors.append("%s is negative: %d" % (m.name, m.value))
                self.got[link].append((m.name, m.value, m.time_boot_ms))

    def close(self):
        '''the end of the links, also before a reboot'''
        conns = self.conns
        self.conns = {}
        for conn in conns.values():
            conn.close()

    def check(self):
        if self.errors:
            raise NotAchievedException("; ".join(self.errors[:5]))

    def mark(self):
        '''forget what came before'''
        self.suite.drain_mav()
        for link in self.got:
            self.start[link] = len(self.got[link])

    def values(self, link, name):
        '''the list of (value, time_boot_ms) since the mark'''
        return [(value, time_ms) for (n, value, time_ms) in self.got[link][self.start[link]:] if n == name]

    def expect(self, name, value, timeout=5):
        '''each link gets this value. The mark goes to the first message with the value. Returns its time_boot_ms'''
        found = {}
        tstart = self.suite.get_sim_time()
        while True:
            self.check()
            for link in self.got:
                for i in range(self.start[link], len(self.got[link])):
                    (n, v, time_ms) = self.got[link][i]
                    if link not in found and n == name and v == value:
                        found[link] = (i, time_ms)
            if len(found) == len(self.got):
                break
            if self.suite.get_sim_time() - tstart > timeout:
                raise NotAchievedException("no %s=%#010x in %u s, the links have %s" % (
                    name, value, timeout,
                    {link: ["%#010x at %u" % entry for entry in self.values(link, name)[-5:]] for link in self.got}))
        for (link, (i, _)) in found.items():
            self.start[link] = i
        self.suite.progress("%s=%#010x at %s ms" % (name, value, {link: t for (link, (_, t)) in found.items()}))
        return min(time_ms for (_, time_ms) in found.values())

    def expect_mode(self, cls, before, now, raw, timeout=5):
        '''each link gets this VX_MODE, with the same start of the reason. Returns the start in ms'''
        numbers = [m if isinstance(m, int) else self.suite.get_mode_from_mode_mapping(m) for m in (before, now)]
        value = cls | numbers[0] << 8 | numbers[1] << 16 | raw << 24
        start_ms = self.expect("VX_MODE", value, timeout)
        starts = [self.values(link, "VX_MODE")[0] for link in self.got]
        if any(entry != (value, start_ms) for entry in starts):
            raise NotAchievedException("the links do not have the same VX_MODE: %s" % starts)
        return start_ms

    def expect_stays(self, name, value, seconds):
        '''from the mark on, for seconds of vehicle time, each link gets only this value, and it gets it each second'''
        self.suite.delay_sim_time(seconds)
        self.check()
        for link in self.got:
            values = [v for (v, _) in self.values(link, name)]
            if any(v != value for v in values) or len(values) < seconds - 1:
                raise NotAchievedException("%s on the link %s: %s, want only %#010x, %u times or more" %
                                           (name, link, ["%#010x" % v for v in values], value, seconds - 1))


class VortexStatusTests:
    '''mixin for the test suites'''

    # ---- helpers ----

    def vortex_status_open(self, parameters=None):
        '''the link of the companion (SERIAL2) and the signed link of the station (SERIAL1). It reboots the vehicle'''
        companion = self.vortex_access_open(parameters)
        station = None
        try:
            self.vortex_set_signing_key(self.VORTEX_SIGNING_KEY)
            station = self.vortex_signed_station()
        except Exception:
            companion.close()
            raise
        return StatusLinks(self, signed=("station",), companion=companion, station=station)

    def vortex_status_close(self, links, clear=None, mission=False):
        '''the end of a test, for a finally block. The vehicle accepts no signing key while it is armed'''
        if links is not None:
            links.close()
        try:
            if clear is not None:
                self.set_parameters(clear)
            self.disarm_vehicle(force=True)
            self.vortex_set_signing_key(bytes(32))
        finally:
            self.vortex_access_close(mission=mission)

    def vortex_status_select_mode(self, mode):
        '''the station selects a mode. It does not wait for the mode: the vehicle can select a different one'''
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, p1=CUSTOM_MODE, p2=self.get_mode_from_mode_mapping(mode))

    # ---- Copter ----

    def VortexStatusLinks(self):
        '''CR-0022: which link gets VX_MODE, VX_FSAFE, VX_FENCE, VX_POS and VX_FSUM, and how often.
        1. No signing key: only the link of the companion gets them. The unsigned link of the station gets none.
        2. With the key: the signed link of the station gets them too, with a signature.
        3. With the key, but SERIAL1 accepts unsigned messages (MAV2_OPTIONS bit 0): the link gets none.
        The autotest's own link (channel 0) never gets one. The vehicle is disarmed.

        Each value comes at 1 Hz. All but VX_MODE have the time of the send. The limits are the limits of
        VortexCompanionFenceMask: 950 ms to 1200 ms. A value that changes comes at once, but 100 ms after the last one or
        later (GCS_MAVLINK::send_vortex_state()). VX_FSUM has no such rule. VX_POS changes in stage 1 and 3: after a boot
        DCM is active (4), and some seconds later EKF3 (0).

        Expected vehicle time: 90 s, 3 reboots'''
        names = ALWAYS
        links = None
        self.context_push()

        def assert_links(want):
            '''want: the links that get the values. Each link must send something: it is the positive control'''
            links.mark()
            before = dict(links.messages)
            self.delay_sim_time(8)
            links.check()
            for link in links.got:
                if links.messages[link] == before[link]:
                    raise NotAchievedException("test error: no message on the link %s" % link)
                got = sorted(set(n for (n, _, _) in links.got[link][links.start[link]:]))
                if got != (names if link in want else []):
                    raise NotAchievedException("the link %s got %s" % (link, got))
                if link not in want:
                    continue
                for name in names:
                    values = links.values(link, name)
                    if len(values) < 7 or len(values) > 10:
                        raise NotAchievedException("%u %s in 8 s on the link %s, want 1 Hz" % (len(values), name, link))
                for name in ("VX_FENCE", "VX_FSAFE", "VX_FSUM", "VX_POS"):
                    values = links.values(link, name)
                    for ((before_value, before_ms), (value, time_ms)) in zip(values, values[1:]):
                        shortest = 100 if value != before_value and name != "VX_FSUM" else 950
                        if time_ms - before_ms < shortest or time_ms - before_ms > 1200:
                            raise NotAchievedException("a gap of %u ms, want %u ms to 1200 ms: %s on the link %s is %s" % (
                                time_ms - before_ms, shortest, name, link, values))

        try:
            self.start_subtest("no signing key")
            companion = self.vortex_access_open({"FENCE_ENABLE": 0})
            links = StatusLinks(self, companion=companion, station=self.vortex_station_link(signed=False))
            assert_links(("companion",))
            # no failsafe is active after a boot. The link of the station has no value in this stage
            values = [value for (value, _) in links.values("companion", "VX_FSAFE")]
            if any(values):
                raise NotAchievedException("VX_FSAFE after a boot is %s, want 0" % values)

            self.start_subtest("a signing key")
            links.close()
            self.vortex_set_signing_key(self.VORTEX_SIGNING_KEY)
            links = StatusLinks(self, signed=("station",), companion=self.vortex_link(5763),
                                station=self.vortex_signed_station())
            assert_links(("companion", "station"))
            self.change_mode("ALT_HOLD")
            self.change_mode("LOITER")
            links.expect_mode(STATION_COMMAND, "ALT_HOLD", "LOITER", RAW_GCS_COMMAND)

            self.start_subtest("a signing key, but the link accepts unsigned messages")
            links.close()
            self.set_parameter("MAV2_OPTIONS", 1)
            self.reboot_sitl()
            links = StatusLinks(self, companion=self.vortex_link(5763), station=self.vortex_station_link(signed=False))
            assert_links(("companion",))
        finally:
            self.vortex_status_close(links)

    def VortexStatusOtherLinks(self):
        '''CR-0022: the links that must not get a value.
        1. SERIAL2 is a second signed link of the station: it gets the values. This is the control for stages 2 to 4.
        2. SERIAL2 is the port of a payload board (MAV_PAY_PORTS).
        3. SERIAL2 is the port of the ADS-B receiver (MAV_ADSB_PORT).
        4. SERIAL2 is a high latency link (SERIAL2_PROTOCOL 43), and the station switched its messages on.
        5. A crash: the link of the companion gets VX_CRASH, the signed link of the station does not.

        In stages 2 to 4 the port makes signatures (MAV3_OPTIONS 0), so only the class of the link stops the values. The
        link must send a signed message in each stage, and the signed station on SERIAL1 gets the values at the same time.
        A stage lasts 8 s: a high latency link sends one message each 5 s. The crash is the crash of
        VortexCompanionCrashEvent. The event has 3 messages in 2 s, and the test reads for 5 s after the disarm.

        Expected vehicle time: 120 s, 6 reboots'''
        names = ALWAYS
        links = None
        self.context_push()
        self.context_collect("STATUSTEXT")

        def names_on(link):
            return sorted(set(n for (n, _, _) in links.got[link][links.start[link]:]))

        try:
            self.set_parameters({"MAV_CC_PORT": -1, "MAV3_OPTIONS": 0, "FENCE_ENABLE": 0})
            self.vortex_set_signing_key(self.VORTEX_SIGNING_KEY)
            for (what, parameters, want) in (
                    ("a second link of the station", {}, names),
                    ("a payload board", {"MAV_PAY_PORTS": 1 << 2}, []),
                    ("the ADS-B receiver", {"MAV_PAY_PORTS": 0, "MAV_ADSB_PORT": 2}, []),
                    ("a high latency link", {"MAV_ADSB_PORT": -1, "SERIAL2_PROTOCOL": 43}, []),
            ):
                self.start_subtest("SERIAL2 is %s" % what)
                if links is not None:
                    links.close()
                self.set_parameters(parameters)
                self.reboot_sitl()
                links = StatusLinks(self, signed=("station",), station=self.vortex_signed_station(),
                                    other=self.vortex_link(5763))
                # with the key, a message with no signature is BAD_DATA
                self.vortex_sign(links.conns["other"])
                types = []

                def keep_type(conn, m, types=types):
                    types.append(m.get_type())
                links.conns["other"].message_hooks.append(keep_type)
                if "SERIAL2_PROTOCOL" in parameters:
                    self.run_cmd_enable_high_latency(True)
                links.mark()
                del types[:]
                self.delay_sim_time(8)
                links.check()
                if not any(t != "BAD_DATA" for t in types):
                    raise NotAchievedException("test error: no signed message on the link of %s" % what)
                self.progress("the link of %s has %s" % (what, sorted(set(types))))
                if names_on("station") != names:
                    raise NotAchievedException("test error: the station got %s" % names_on("station"))
                if names_on("other") != want:
                    raise NotAchievedException("the link of %s got %s, want %s" % (what, names_on("other"), want))

            self.start_subtest("a crash")
            links.close()
            links = self.vortex_status_open({"FENCE_ENABLE": 0, "SERIAL2_PROTOCOL": 2, "AHRS_EKF_TYPE": 10})
            self.vortex_hold_on_tail()
            links.mark()
            self.vortex_crash_check_disarm()
            self.delay_sim_time(5)
            links.check()
            events = [value for (value, _) in links.values("companion", "VX_CRASH")]
            # cause 1 is the crash check, and this is the first event after the boot
            if len(events) < 3 or any(value != (1 << 24 | 1) for value in events):
                raise NotAchievedException("the companion got the crash events %s, want 3 times 0x01000001" % events)
            if names_on("station") != names:
                raise NotAchievedException("the station got %s after a crash, want %s" % (names_on("station"), names))
        finally:
            self.set_rc(3, 1000)
            self.vortex_status_close(links)

    def VortexStatusModes(self):
        '''CR-0022: VX_MODE and VX_FSAFE on the two links in one flight: the station, two switches of the pilot, the
        companion, the mission, an RC loss, a station loss, a low and a critical battery, and the end of each link loss.

        FS_OPTIONS is 0, so that each failsafe gives its action. The return is 200 m long, so that it does not land in the
        stage of the links. The battery failsafe comes 2 s (BATT_LOW_TIMER) after the change of the voltage.

        Expected vehicle time: 200 s'''
        mav = mavutil.mavlink
        clear = {"SIM_RC_FAIL": 0, "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V}
        parameters = self.vortex_fault_airframe_params()
        parameters.update(self.vortex_fault_battery_params())
        parameters.update(clear)
        parameters.update({"FLTMODE%u" % n: 5 for n in range(1, 7)})    # each position is LOITER
        parameters.update({
            "FS_OPTIONS": 0,
            "BATT_LOW_TIMER": 2,
            "FENCE_ENABLE": 0,
            "RC9_OPTION": 70,       # ALT_HOLD
            "RC10_OPTION": 16,      # AUTO
        })
        links = None
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_rc(9, 1000)
            self.set_rc(10, 1000)
            links = self.vortex_status_open(parameters)
            self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
            self.upload_simple_relhome_mission([
                (mav.MAV_CMD_NAV_WAYPOINT, 500, 0, 20),
                self.create_MISSION_ITEM_INT(mav.MAV_CMD_DO_LAND_START),
                (mav.MAV_CMD_NAV_WAYPOINT, 600, 0, 20),
                (mav.MAV_CMD_NAV_LAND, 0, 0, 0),
            ])
            self.vortex_fault_fly_away(20, 200)

            self.start_subtest("the station")
            links.mark()
            links.expect("VX_FSAFE", 0)
            now_ms = self.get_sim_time() * 1000
            self.change_mode("LOITER")
            start_ms = links.expect_mode(STATION_COMMAND, "GUIDED", "LOITER", RAW_GCS_COMMAND)
            if start_ms < now_ms - 100 or start_ms > self.get_sim_time() * 1000 + 100:
                raise NotAchievedException("the reason started at %u ms, the command was at %u ms" % (start_ms, now_ms))

            self.start_subtest("the pilot: an RC switch, then the mode switch")
            self.set_rc(9, 2000)
            links.expect_mode(PILOT_SWITCH, "LOITER", "ALT_HOLD", RAW_AUX_FUNCTION)
            self.set_rc(9, 1000)
            links.expect_mode(PILOT_SWITCH, "ALT_HOLD", "LOITER", RAW_RC_COMMAND)

            self.start_subtest("the companion")
            self.change_mode("GUIDED")
            links.expect_mode(STATION_COMMAND, "LOITER", "GUIDED", RAW_GCS_COMMAND)
            links.conns["companion"].mav.command_long_send(
                self.sysid_thismav(), 1, mav.MAV_CMD_DO_SET_MODE, 0,
                CUSTOM_MODE, self.get_mode_from_mode_mapping("LOITER"), 0, 0, 0, 0, 0)
            links.expect_mode(COMPANION, "GUIDED", "LOITER", RAW_COMPANION_COMMAND)

            self.start_subtest("AUTO of the pilot, AUTO_RTL of the station, and the mission leaves AUTO_RTL")
            self.set_rc(10, 2000)
            links.expect_mode(PILOT_SWITCH, "LOITER", "AUTO", RAW_AUX_FUNCTION)
            self.run_cmd(mav.MAV_CMD_DO_LAND_START)
            links.expect_mode(STATION_COMMAND, "AUTO", "AUTO_RTL", RAW_GCS_COMMAND)
            self.set_current_waypoint(1)
            links.expect_mode(MISSION, "AUTO_RTL", "AUTO", RAW_AUTO_RTL_EXIT)
            self.set_rc(10, 1000)
            links.expect_mode(PILOT_SWITCH, "AUTO", "LOITER", RAW_RC_COMMAND)

            self.start_subtest("an RC loss and its end")
            self.set_parameter("SIM_RC_FAIL", 1)
            links.expect("VX_FSAFE", BIT_RC_LOST, timeout=10)
            links.expect_mode(RC_LOST, "LOITER", "RTL", RAW_RADIO_FAILSAFE)
            self.set_parameter("SIM_RC_FAIL", 0)
            links.expect("VX_FSAFE", 0, timeout=10)
            # the return goes on, for the same reason
            self.vortex_status_assert_last(links, RC_LOST, "LOITER", "RTL", RAW_RADIO_FAILSAFE)

            self.start_subtest("a station loss, then an RC loss, which is more serious")
            self.change_mode("GUIDED")
            links.expect_mode(STATION_COMMAND, "RTL", "GUIDED", RAW_GCS_COMMAND)
            self.setGCSfailsafe(1)
            self.set_heartbeat_rate(0)
            links.expect("VX_FSAFE", BIT_STATION_LINK_LOST, timeout=20)
            links.expect_mode(STATION_LINK_LOST, "GUIDED", "RTL", RAW_GCS_FAILSAFE)
            self.set_parameter("SIM_RC_FAIL", 1)
            links.expect("VX_FSAFE", BIT_STATION_LINK_LOST | BIT_RC_LOST, timeout=10)
            links.expect_mode(RC_LOST, "GUIDED", "RTL", RAW_RADIO_FAILSAFE)
            self.set_heartbeat_rate(self.speedup)
            links.expect("VX_FSAFE", BIT_RC_LOST, timeout=60)
            self.set_parameter("SIM_RC_FAIL", 0)
            links.expect("VX_FSAFE", 0, timeout=10)
            self.setGCSfailsafe(0)

            self.start_subtest("a low battery, the station selects the same mode, then a critical battery")
            self.change_mode("LOITER")
            links.expect_mode(STATION_COMMAND, "RTL", "LOITER", RAW_GCS_COMMAND)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            links.expect("VX_FSAFE", BIT_BATTERY_LOW, timeout=20)
            start_ms = links.expect_mode(BATTERY_LOW, "LOITER", "RTL", RAW_BATTERY_FAILSAFE)
            self.vortex_status_select_mode("RTL")
            if links.expect_mode(BATTERY_LOW, "LOITER", "RTL", RAW_GCS_COMMAND) != start_ms:
                raise NotAchievedException("the same mode of the station started the reason again")
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            links.expect("VX_FSAFE", BIT_BATTERY_CRITICAL, timeout=20)
            links.expect_mode(BATTERY_CRITICAL, "RTL", "LAND", RAW_BATTERY_FAILSAFE)
        finally:
            self.set_heartbeat_rate(self.speedup)
            # the RC link must come back before a channel can change
            self.set_parameters(clear)
            self.set_rc(9, 1000)
            self.set_rc(10, 1000)
            self.set_rc(3, 1000)
            clear.update({"FS_GCS_ENABLE": 0})
            self.vortex_status_close(links, clear, mission=True)

    def vortex_status_assert_last(self, links, cls, before, now, raw):
        '''VX_MODE does not change for 3 s'''
        links.expect_mode(cls, before, now, raw)
        value = links.values("station", "VX_MODE")[0][0]
        links.mark()
        links.expect_stays("VX_MODE", value, 3)

    def VortexStatusFence(self):
        '''CR-0022 and the wait at a fence: VX_MODE, VX_FSAFE and VX_FWAIT.
        1. The pilot flies into the zone: BRAKE with the class fence. VX_FWAIT counts from 20 s to 0. The return has the
           same class and the same start. The bit of the fence goes to 0 outside the zone. VX_FWAIT stops.
        2. In the wait, an RC loss with the action LAND: the class is rc_lost and VX_FWAIT is 0. The landing must not look
           like the return after the wait.
        3. A low battery gives RTL, and RTL goes across the zone. The class stays battery_low, and the last reason of the
           autopilot is the fence.

        Expected vehicle time: 220 s'''
        links = None
        (home, _) = self.vortex_fence_wait_open()
        # vortex_fence_wait_open() made a context: vortex_status_close() removes it

        def back_to_start():
            '''the way to the start place can go across the zone, so the fence is off on it. A mode change in a breach
            starts the manual recovery of the fence, which ignores each breach for 10 s: wait until it ends'''
            tstart = self.get_sim_time()
            self.set_parameter("FENCE_ENABLE", 0)
            self.change_mode("GUIDED")
            self.fly_guided_move_local(self.VX_ZONE_NORTH + self.VX_ZONE_GAP, 0, self.VX_ZONE_ALT, timeout=60)
            self.wait_groundspeed(0, 1, timeout=30)
            self.guided_achieve_heading(0)
            self.vortex_fault_zone_assert_at_start(home)
            left = tstart + 12 - self.get_sim_time()
            if left > 0:
                self.delay_sim_time(left)
            self.set_parameter("FENCE_ENABLE", 1)
            self.delay_sim_time(1)

        try:
            links = self.vortex_status_open()
            self.vortex_fault_zone_fly_to_start(home)

            self.start_subtest("a fence stop, the wait and the return")
            links.mark()
            links.expect("VX_FSAFE", 0)
            self.vortex_fence_wait_brake(home)
            links.expect("VX_FSAFE", BIT_FENCE)
            stop_ms = links.expect_mode(FENCE, "LOITER", "BRAKE", RAW_FENCE_BREACHED)
            # the polygon fence is there, and it is on
            links.expect("VX_FENCE", 0x0404)
            return_ms = links.expect_mode(FENCE, "BRAKE", "SMART_RTL", RAW_FENCE_BREACHED, timeout=self.VX_WAIT_S + 10)
            if return_ms != stop_ms:
                raise NotAchievedException("the reason of the return started at %u ms, the stop was at %u ms" %
                                           (return_ms, stop_ms))
            # the value 0 comes one time. It can come before VX_MODE
            self.delay_sim_time(1)
            links.check()
            for link in links.got:
                waits = [v for (n, v, _) in links.got[link] if n == "VX_FWAIT"]
                self.progress("VX_FWAIT on the link %s: %s" % (link, waits))
                if (not waits or waits[0] not in (self.VX_WAIT_S, self.VX_WAIT_S - 1) or waits[-1] != 0 or
                        waits.count(0) != 1 or waits != sorted(waits, reverse=True) or
                        len(set(waits)) < self.VX_WAIT_S - 1):
                    raise NotAchievedException("the wait of %u s on the link %s is %s" % (self.VX_WAIT_S, link, waits))
            links.expect("VX_FSAFE", 0, timeout=20)
            links.mark()
            self.delay_sim_time(3)
            for link in links.got:
                if links.values(link, "VX_FWAIT"):
                    raise NotAchievedException("VX_FWAIT with no wait on the link %s" % link)

            self.start_subtest("an RC loss with the action LAND ends the wait")
            back_to_start()
            fs_thr_enable = self.get_parameter("FS_THR_ENABLE")
            self.set_parameter("FS_THR_ENABLE", 3)
            links.mark()
            self.vortex_fence_wait_brake(home)
            stop_ms = links.expect_mode(FENCE, "LOITER", "BRAKE", RAW_FENCE_BREACHED)
            self.set_parameter("SIM_RC_FAIL", 1)
            if links.expect_mode(RC_LOST, "BRAKE", "LAND", RAW_RADIO_FAILSAFE, timeout=10) <= stop_ms:
                raise NotAchievedException("the landing has the start of the fence stop")
            links.expect("VX_FSAFE", BIT_FENCE | BIT_RC_LOST)
            # the value 0 comes one time. It can come before VX_MODE
            self.delay_sim_time(1)
            links.check()
            for link in links.got:
                last = [v for (n, v, _) in links.got[link] if n == "VX_FWAIT"][-1]
                if last != 0:
                    raise NotAchievedException("the wait goes on in the landing: %u s on the link %s" % (last, link))
            self.set_parameters({"SIM_RC_FAIL": 0, "FS_THR_ENABLE": fs_thr_enable})
            links.expect("VX_FSAFE", BIT_FENCE, timeout=10)

            self.start_subtest("a low battery return goes across the zone")
            back_to_start()
            links.mark()
            links.expect_mode(STATION_COMMAND, "LAND", "GUIDED", RAW_GCS_COMMAND)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            links.expect("VX_FSAFE", BIT_BATTERY_LOW, timeout=20)
            start_ms = links.expect_mode(BATTERY_LOW, "GUIDED", "RTL", RAW_BATTERY_FAILSAFE)
            links.expect("VX_FSAFE", BIT_BATTERY_LOW | BIT_FENCE, timeout=30)
            if links.expect_mode(BATTERY_LOW, "GUIDED", "RTL", RAW_FENCE_BREACHED) != start_ms:
                raise NotAchievedException("the breach started the reason again")
            links.expect("VX_FSAFE", BIT_BATTERY_LOW, timeout=30)
            for link in links.got:
                if links.values(link, "VX_FWAIT"):
                    raise NotAchievedException("a wait in the return of a low battery on the link %s" % link)
        finally:
            self.set_rc(2, 1500)
            self.set_rc(3, 1000)
            self.vortex_status_close(links, self.VX_WAIT_CLEAR)
            self.clear_fence()

    # ---- the position (Copter) ----

    def vortex_status_position_error(self):
        '''the position of the estimator minus the true position, in metres to the north. No stream has SIM_STATE, so the
        test asks for each one'''
        estimate = self.assert_receive_message("GLOBAL_POSITION_INT", timeout=5)
        true = self.poll_message("SIM_STATE", quiet=True)
        return (estimate.lat - true.lat_int) * 1.0e-7 * 111319.5

    def vortex_status_moved_texts(self):
        '''the distances of the texts "Position moved" since the last mark of the texts'''
        found = [re.match(r"Position moved (\d+) m$", text) for text in self.vortex_fault_texts()]
        return [int(m.group(1)) for m in found if m is not None]

    def VortexPositionJump(self):
        '''A GPS position jumps by 200 m in LOITER, and later it jumps back. The GPS velocity stays correct.

        The EKF refuses the new position. The first text and the bit "estimated" come 1 s after the last accepted
        position. After 10 s the EKF resets its position to the GPS (posRetryTimeUseVel_ms): one text with the distance,
        and the bit "moved" for 10 s. Then the position is measured again.

        Limits. The start: 1 s, the GPS interval of 0.2 s, its delay of 0.2 s and the 0.2 s of the checks are 1.6 s
        together. The limit is 3 s. The distance: 0.0018 degrees are 200.4 m. In the 10 s the EKF flies on the GPS
        velocity, so the error is below 1 m, and the limit is 10 m. The time of the bit: 10 s, and 1.2 s for the two sends.

        Expected vehicle time: 100 s, 2 reboots'''
        links = None
        clear = {"SIM_GPS1_GLTCH_X": 0}
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            links = self.vortex_status_open(clear)
            self.takeoff(20, mode="LOITER")
            self.delay_sim_time(5, reason="the vehicle holds its position")
            links.mark()
            links.expect("VX_POS", 0)

            for (what, glitch) in (("the GPS position jumps by 200 m", 0.0018), ("it jumps back", 0)):
                self.start_subtest(what)
                self.vortex_fault_mark()
                links.mark()
                self.set_parameter("SIM_GPS1_GLTCH_X", glitch)
                jump_ms = self.get_sim_time() * 1000
                estimated_ms = links.expect("VX_POS", POS_ESTIMATED)
                if estimated_ms > jump_ms + 3000:
                    raise NotAchievedException("the bit came %.1f s after the jump" % ((estimated_ms - jump_ms) * 0.001))
                self.vortex_fault_wait_text("Position only estimated", 5)
                moved_ms = links.expect("VX_POS", POS_MOVED, timeout=15)
                end_ms = links.expect("VX_POS", 0, timeout=15)
                self.progress("estimated for %u ms, moved for %u ms" % (moved_ms - estimated_ms, end_ms - moved_ms))
                if abs(end_ms - moved_ms - 10000) > 1200:
                    raise NotAchievedException("the bit of the move stayed for %u ms, want 10 s" % (end_ms - moved_ms))
                self.vortex_fault_wait_text("Position measured again", 5)
                distances = self.vortex_status_moved_texts()
                if len(distances) != 1 or abs(distances[0] - 200) > 10:
                    raise NotAchievedException("the texts have the distances %s m, want one text with 200 m" % distances)
                # the next warning of the same type comes 30 s after the last one at the earliest
                self.delay_sim_time(15)
            links.check()
        finally:
            self.set_rc(3, 1000)
            self.vortex_status_close(links, clear)

    def VortexPositionLoss(self):
        '''The GPS has no 3D fix for a short time in LOITER, and later it gives no data at all.

        1. A fix of the type 2D: the bit "estimated" and the warning, also in the first seconds. The fix comes back after
           3 s: the bit goes, and the end text comes. No failsafe acts (the EKF keeps its position for 7 s), and the
           position does not move by 10 m.
        2. No data: the bit and the text come 4 s or more before the EKF failsafe. The EKF loses its position 7 s after
           the last data, and the failsafe needs 1 s more. The bit comes after 1 s, so the usual time is 7 s.

        Expected vehicle time: 110 s, 2 reboots'''
        links = None
        clear = {"SIM_GPS1_ENABLE": 1, "SIM_GPS1_FIXTYPE": 0}
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(clear)
            links = self.vortex_status_open(parameters)
            self.takeoff(20, mode="LOITER")
            self.delay_sim_time(5, reason="the vehicle holds its position")

            self.start_subtest("no 3D fix for 3 s")
            self.vortex_fault_mark()
            links.mark()
            links.expect("VX_POS", 0)
            self.set_parameter("SIM_GPS1_FIXTYPE", 2)
            loss_ms = self.get_sim_time() * 1000
            estimated_ms = links.expect("VX_POS", POS_ESTIMATED)
            if estimated_ms > loss_ms + 3000:
                raise NotAchievedException("the bit came %.1f s after the loss" % ((estimated_ms - loss_ms) * 0.001))
            self.vortex_fault_wait_text("Position only estimated", 3)
            self.set_parameter("SIM_GPS1_FIXTYPE", 0)
            links.expect("VX_POS", 0)
            self.vortex_fault_wait_text("Position measured again", 10)
            self.vortex_fault_assert_no_text("Position moved", "Failsafe")

            self.start_subtest("no data")
            self.delay_sim_time(30, reason="the time between two warnings")
            self.vortex_fault_mark()
            links.mark()
            links.expect("VX_FSAFE", 0)
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            estimated_ms = links.expect("VX_POS", POS_ESTIMATED, timeout=10)
            self.vortex_fault_wait_text("Position only estimated", 3)
            self.vortex_fault_assert_no_text("EKF Failsafe")
            failsafe_ms = links.expect("VX_FSAFE", BIT_NAVIGATION, timeout=30)
            self.progress("the bit came %u ms before the failsafe" % (failsafe_ms - estimated_ms))
            if failsafe_ms - estimated_ms < 4000:
                raise NotAchievedException("the bit came %u ms before the failsafe" % (failsafe_ms - estimated_ms))
        finally:
            self.set_rc(3, 1000)
            self.vortex_status_close(links, clear)

    def VortexPositionUsualFlight(self):
        '''A flight with two GPS receivers and two lanes of the EKF: no text about the position comes, and VX_POS stays 0
        from the arm to the disarm. The positions of the receivers have a difference of 4.5 m, and each lane has its own
        receiver (EK3_AFFINITY 1). So a change of the lane and a change of the receiver move the position.

        1. The lane changes to 1 and back: EK3_PRIMARY with EK3_OPTIONS 2.
        2. The receiver of the lane 0 has only a 2D fix for some seconds: the lane takes the other receiver, and then its own
           receiver again.
        3. A flight of 60 m, RTL and the landing.

        The control: each change moves the position of the estimator by 2 m or more, against the 4.5 m of the receivers. The
        limit for a text is 10 m. Expected vehicle time: 150 s, 2 reboots'''
        links = None
        clear = {"EK3_PRIMARY": 0, "SIM_GPS1_FIXTYPE": 0}
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            parameters = {
                "GPS2_TYPE": 1,
                "SIM_GPS2_TYPE": 1,
                "SIM_GPS2_ENABLE": 1,
                "SIM_GPS2_GLTCH_X": 0.00004,    # 4.5 m
                "SIM_GPS2_FIXTYPE": 4,          # not so good as the first receiver
                "GPS_AUTO_SWITCH": 1,
                "EK3_AFFINITY": 1,
                "EK3_IMU_MASK": 3,
                "EK3_OPTIONS": 2,
            }
            parameters.update(clear)
            links = self.vortex_status_open(parameters)
            self.wait_ready_to_arm()
            self.delay_sim_time(10, reason="the two lanes start")
            self.vortex_fault_mark()
            links.mark()
            self.vortex_fault_fly_away(20, 60)

            for (what, name, value, back) in (
                    ("the lane of the EKF", "EK3_PRIMARY", 1, 0),
                    ("the GPS receiver", "SIM_GPS1_FIXTYPE", 2, 0),
            ):
                self.start_subtest("a change of %s" % what)
                before = self.vortex_status_position_error()
                self.set_parameter(name, value)
                self.delay_sim_time(5)
                other = self.vortex_status_position_error()
                self.set_parameter(name, back)
                self.delay_sim_time(5)
                after = self.vortex_status_position_error()
                self.progress("the error of the position: %.1f m, %.1f m, %.1f m" % (before, other, after))
                if other - before < 2 or other - after < 2:
                    raise NotAchievedException("test error: the change of %s did not move the position" % what)

            self.start_subtest("the return and the landing")
            self.do_RTL()
            links.check()
            self.vortex_fault_assert_no_text(*POSITION_TEXTS)
            for link in links.got:
                values = [value for (value, _) in links.values(link, "VX_POS")]
                if len(values) < 30 or any(values):
                    raise NotAchievedException("VX_POS on the link %s: %s" % (link, values))
        finally:
            self.set_rc(3, 1000)
            self.vortex_status_close(links, clear)

    # ---- the checksum of the fence (Copter) ----

    def vortex_status_upload_fence(self, *polygons, circle=None):
        '''upload polygons, each (command, points), and an exclusion circle. The numbers are exact: a conversion from
        degrees can change the last digit'''
        mav = mavutil.mavlink
        entries = [(command, len(points), point) for (command, points) in polygons for point in points]
        if circle is not None:
            entries.append((mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, circle[2], circle[:2]))
        self.upload_using_mission_protocol(mav.MAV_MISSION_TYPE_FENCE, [
            self.mav.mav.mission_item_int_encode(1, 1, seq, mav.MAV_FRAME_GLOBAL_INT, command, 0, 0, p1, 0, 0, 0, lat, lng, 0,
                                                 mav.MAV_MISSION_TYPE_FENCE)
            for (seq, (command, p1, (lat, lng))) in enumerate(entries)])

    def VortexFenceChecksum(self):
        '''VX_FSUM: the checksum of the active fence, on the two links. The vehicle is disarmed.
        1. The three examples of the developer guide. The test also calculates them, as a station does.
        2. Fences with the same number of points: a different first point, one point that is 1e-7 degrees away, and an
           exclusion in place of an inclusion. FENCE_TOTAL stays the same, and each checksum is different.
        3. A margin and an altitude change it, and their old values give the old checksum.
        4. The fence off gives 0. The same fence has the same checksum after a reboot.
        5. An upload that starts and stops gives 0 while it runs (8 s), and then the old checksum.
        6. With no fence items only the altitude is in it.

        VX_FSUM comes at 1 Hz and the vehicle looks at the fence at 10 Hz: a new value comes in 1.2 s or less. The limit
        is 5 s. Expected vehicle time: 110 s, 2 reboots'''
        mav = mavutil.mavlink
        INCLUSION = mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
        EXCLUSION = mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
        ALL = 1 | 2 | 4 | 8
        settings = {
            "FENCE_ALT_MAX": 120,
            "FENCE_ALT_MAX_TP": 1,
            "FENCE_ALT_MIN": -10,
            "FENCE_ALT_MIN_TP": 1,
            "FENCE_RADIUS": 300,
            "FENCE_MARGIN": 2,
            "FENCE_MARGIN_XY": 0,
            "FENCE_OPTIONS": 0,
        }
        links = None
        self.context_push()
        try:
            parameters = {"FENCE_ENABLE": 1, "FENCE_TYPE": 1, "FENCE_AUTOENABLE": 0}
            parameters.update(settings)
            links = self.vortex_status_open(parameters)
            self.clear_fence()
            self.wait_ready_to_arm()

            def expect(want, types, items=()):
                links.expect("VX_FSUM", fence_sum(settings, types, items))
                if want is not None and fence_sum(settings, types, items) != want:
                    raise NotAchievedException("test error: the calculation is not the example %#010x" % want)

            self.start_subtest("the examples of the developer guide")
            links.mark()
            expect(EXAMPLE_1, 1)
            settings["FENCE_MARGIN_XY"] = 5
            self.set_parameters({"FENCE_MARGIN_XY": 5, "FENCE_TYPE": 5})
            square = [(INCLUSION, SQUARE)]
            self.vortex_status_upload_fence(*square)
            expect(EXAMPLE_2, 5, square)
            self.set_parameter("FENCE_TYPE", ALL)
            self.vortex_status_upload_fence((INCLUSION, SQUARE), (EXCLUSION, ZONE), circle=CIRCLE)
            # the floor is not on before a flight, but a command can switch it on
            self.run_cmd(mav.MAV_CMD_DO_FENCE_ENABLE, p1=1, p2=0)
            expect(EXAMPLE_3, ALL, [(INCLUSION, SQUARE), (EXCLUSION, ZONE), (mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, CIRCLE)])

            self.start_subtest("the same number of points in a different fence")
            self.set_parameter("FENCE_TYPE", 5)
            one_step = ((SQUARE[0][0], SQUARE[0][1] + 1),) + SQUARE[1:]
            for fence in ([(INCLUSION, SQUARE[1:] + SQUARE[:1])], [(INCLUSION, one_step)], [(EXCLUSION, SQUARE)], square):
                self.vortex_status_upload_fence(*fence)
                expect(None, 5, fence)
                self.assert_parameter_value("FENCE_TOTAL", 6)
                if fence != square and fence_sum(settings, 5, fence) == EXAMPLE_2:
                    raise NotAchievedException("two fences have the same checksum")

            self.start_subtest("a margin and an altitude")
            for (name, value) in (("FENCE_MARGIN", 3), ("FENCE_ALT_MAX", 120.5)):
                before = settings[name]
                for v in (value, before):
                    settings[name] = v
                    self.set_parameter(name, v)
                    expect(None, 5, square)

            self.start_subtest("the fence off, and a reboot")
            self.set_parameter("FENCE_ENABLE", 0)
            links.expect("VX_FSUM", 0)
            self.set_parameter("FENCE_ENABLE", 1)
            expect(EXAMPLE_2, 5, square)
            links.close()
            self.reboot_sitl()
            links = StatusLinks(self, signed=("station",), companion=self.vortex_link(5763),
                                station=self.vortex_signed_station())
            # the autopilot loads the polygons when the EKF has its origin
            links.expect("VX_FSUM", EXAMPLE_2, timeout=60)

            self.start_subtest("an upload that stops")
            links.mark()
            self.mav.mav.mission_count_send(1, 1, 4, mav.MAV_MISSION_TYPE_FENCE)
            links.expect("VX_FSUM", 0)
            links.expect("VX_FSUM", EXAMPLE_2, timeout=20)

            self.start_subtest("no fence items")
            self.clear_fence()
            expect(None, 1)
        finally:
            self.vortex_status_close(links)
            self.clear_fence()

    # ---- the gripper (Copter) ----

    def vortex_status_expect_gripper(self, links, number, state, source, timeout=5):
        '''each link gets the change with this number. Returns its time'''
        return links.expect("VX_GRIP", state | source << 4 | 1 << 8 | number << 16, timeout)

    def vortex_status_gripper_mission(self):
        '''start a mission that releases the gripper at 10 m, and lands'''
        mav = mavutil.mavlink
        self.upload_simple_relhome_mission([
            (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 10),
            self.create_MISSION_ITEM_INT(mav.MAV_CMD_DO_GRIPPER, p1=1, p2=mav.GRIPPER_ACTION_RELEASE),
            (mav.MAV_CMD_NAV_LAND, 0, 0, 0),
        ])
        self.change_mode("AUTO")
        self.wait_ready_to_arm()
        self.arm_vehicle()

    def VortexStatusGripper(self):
        '''VX_GRIP with a servo gripper, on the two links: a command of the pilot, the station, the companion, a script, a
        mission item and the autopilot itself (GRIP_AUTOCLOSE), each with its source. The movement of the servo takes 0.5 s,
        so each command gives two changes.

        Nothing comes before the first change. A change comes at once, 3 times at 1 Hz, and then each 10 s: 5 times in 27 s
        (0 s, 1 s, 2 s, 12 s and 22 s). A release of a released gripper is no change.

        Expected vehicle time: 130 s, 2 reboots'''
        mav = mavutil.mavlink
        RELEASE = mav.GRIPPER_ACTION_RELEASE
        GRAB = mav.GRIPPER_ACTION_GRAB
        links = None
        number = 0
        self.context_push()
        self.context_collect("STATUSTEXT")

        def send(link, action):
            links.conns[link].mav.command_long_send(self.sysid_thismav(), 1, mav.MAV_CMD_DO_GRIPPER, 0,
                                                    1, action, 0, 0, 0, 0, 0)

        def expect_movement(action, source, timeout=5):
            nonlocal number
            states = (GRIP_GRABBING, GRIP_GRABBED) if action == GRAB else (GRIP_RELEASING, GRIP_RELEASED)
            for state in states:
                number += 1
                time_ms = self.vortex_status_expect_gripper(links, number, state, source, timeout)
            return time_ms

        try:
            self.install_test_script_context("vortex_gripper_lua.lua")
            self.set_rc(9, 1500)
            links = self.vortex_status_open({
                "GRIP_ENABLE": 1,
                "GRIP_TYPE": 1,
                "GRIP_GRAB": 2000,
                "GRIP_RELEASE": 1000,
                "SERVO8_FUNCTION": 28,
                "SERVO8_MIN": 1000,
                "SERVO8_MAX": 2000,
                "RC9_OPTION": 19,       # the gripper
                "SCR_ENABLE": 1,
                "SCR_LD_CHECKSUM": self.vortex_script_checksum([self.installed_script_path("vortex_gripper_lua.lua")]),
                "AUTO_OPTIONS": 3,
            })
            self.delay_sim_time(10, reason="the script starts")
            links.check()
            if any(n == "VX_GRIP" for link in links.got for (n, _, _) in links.got[link]):
                raise NotAchievedException("VX_GRIP before the first change")

            self.start_subtest("the pilot, the companion and the station")
            self.set_rc(9, 2000)
            expect_movement(GRAB, BY_PILOT)
            send("companion", RELEASE)
            expect_movement(RELEASE, BY_COMPANION)
            send("station", GRAB)
            expect_movement(GRAB, BY_STATION)
            self.set_rc(9, 1000)
            expect_movement(RELEASE, BY_PILOT)

            self.start_subtest("the auxiliary function of the station")
            self.run_cmd(mav.MAV_CMD_DO_AUX_FUNCTION, p1=19, p2=2)
            expect_movement(GRAB, BY_STATION)

            self.start_subtest("a script, and the repeats")
            # no read-back: the script sets SCR_USER1 to 0 at once
            self.send_set_parameter_direct("SCR_USER1", 2)
            change_ms = expect_movement(RELEASE, BY_SCRIPT)
            send("station", RELEASE)
            self.delay_sim_time(change_ms * 0.001 + 27 - self.get_sim_time())
            links.check()
            for link in links.got:
                values = links.values(link, "VX_GRIP")
                if len(values) != 5 or len(set(values)) != 1:
                    raise NotAchievedException("the changes on the link %s in 27 s: %s, want 5 equal ones" %
                                               (link, ["%#010x at %u" % entry for entry in values]))

            self.start_subtest("a mission item")
            send("station", GRAB)
            expect_movement(GRAB, BY_STATION)
            self.vortex_status_gripper_mission()
            expect_movement(RELEASE, BY_MISSION, timeout=60)
            self.wait_disarmed(timeout=120)

            self.start_subtest("the autopilot itself: a grab by time")
            self.set_parameter("GRIP_AUTOCLOSE", 2)
            expect_movement(GRAB, BY_AUTOPILOT)
        finally:
            self.set_rc(9, 1500)
            self.vortex_status_close(links, mission=True)

    def VortexStatusGripperBoard(self):
        '''VX_GRIP with a payload board as the gripper (GRIP_TYPE 3), on the signed link of the station: a release of the
        station, the pilot, an onboard computer on the link of the station and a mission item. A release that the board
        refuses, and one with no answer in 3 s, give the state "not known" with the source of the command.

        The board answers at once, so the change to "releasing" can have no send of its own: the test wants only the last
        change of each command. The number of the change counts the two. Expected vehicle time: 120 s, 2 reboots'''
        mav = mavutil.mavlink
        RELEASE = mav.GRIPPER_ACTION_RELEASE
        GRAB = mav.GRIPPER_ACTION_GRAB
        links = None
        board = None
        number = 0
        self.context_push()
        self.context_collect("STATUSTEXT")

        def send(action, compid=190):
            station = links.conns["station"]
            before = station.mav.srcComponent
            station.mav.srcComponent = compid
            station.mav.command_long_send(self.sysid_thismav(), 1, mav.MAV_CMD_DO_GRIPPER, 0, 1, action, 0, 0, 0, 0, 0)
            station.mav.srcComponent = before

        def expect_answer(state, source, seconds=3, **answer):
            nonlocal number
            self.vortex_payload_pump(board, seconds, **answer)
            number += 2
            self.vortex_status_expect_gripper(links, number, state, source)

        try:
            self.set_rc(9, 1500)
            self.set_parameters({"MAV_CC_PORT": -1, "RC9_OPTION": 19, "AUTO_OPTIONS": 3})
            self.vortex_payload_setup(gripper=True)
            self.vortex_set_signing_key(self.VORTEX_SIGNING_KEY)
            board = self.vortex_payload_board()
            links = StatusLinks(self, signed=("station",), station=self.vortex_signed_station())
            self.vortex_payload_pump(board, 5)

            self.start_subtest("the station, the pilot and an onboard computer")
            send(RELEASE)
            expect_answer(GRIP_RELEASED, BY_STATION)
            self.set_rc(9, 2000)
            expect_answer(GRIP_GRABBED, BY_PILOT)
            send(RELEASE, compid=191)
            expect_answer(GRIP_RELEASED, BY_COMPANION)

            self.start_subtest("a release that the board refuses, and one with no answer")
            send(GRAB)
            expect_answer(GRIP_GRABBED, BY_STATION)
            send(RELEASE)
            expect_answer(GRIP_NOT_KNOWN, BY_STATION, answer_result=mav.MAV_RESULT_DENIED)
            self.set_rc(9, 1000)
            expect_answer(GRIP_NOT_KNOWN, BY_PILOT, seconds=5, answer_gripper=False)

            self.start_subtest("a mission item")
            send(GRAB)
            expect_answer(GRIP_GRABBED, BY_STATION)
            self.vortex_payload_pump(board, 1)
            self.vortex_status_gripper_mission()
            before = len(links.got["station"])
            tstart = self.get_sim_time()
            while not any(n == "VX_GRIP" and v & 0x0F == GRIP_RELEASED for (n, v, _) in links.got["station"][before:]):
                if self.get_sim_time_cached() - tstart > 60:
                    raise NotAchievedException("no release by the mission item")
                self.vortex_payload_pump(board, 1)
            expect_answer(GRIP_RELEASED, BY_MISSION, seconds=0)
            self.wait_disarmed(timeout=120)
        finally:
            for conns in (links, board):
                if conns is not None:
                    conns.close()
            self.set_rc(9, 1500)
            self.disarm_vehicle(force=True)
            self.vortex_set_signing_key(bytes(32))
            self.clear_mission(mav.MAV_MISSION_TYPE_MISSION)
            self.context_pop()
            self.reboot_sitl()

    # ---- the Continue command (Copter) ----

    def VortexContinueNeedsPause(self):
        '''MAV_CMD_DO_PAUSE_CONTINUE with param1 1 gets DENIED when nothing is paused: in AUTO, in GUIDED and in BRAKE. The
        flight does not change. Pause and Continue operate, and a second Continue gets DENIED.

        The vehicle flies with 5 m/s or more on each leg. A Pause gives less than 1 m/s. Expected vehicle time: 120 s'''
        DENIED = mavutil.mavlink.MAV_RESULT_DENIED
        self.context_push()

        def assert_pause_and_continue():
            self.send_resume_command(want_result=DENIED)
            self.delay_sim_time(2)
            self.wait_groundspeed(5, 100, timeout=1)
            self.send_pause_command()
            self.wait_groundspeed(0, 1, timeout=20)
            self.send_resume_command()
            self.wait_groundspeed(5, 100, timeout=20)
            self.send_resume_command(want_result=DENIED)

        try:
            self.vortex_mission_start_copter([(600, 0), (600, 100)])
            self.wait_groundspeed(5, 100, timeout=30)
            self.start_subtest("AUTO")
            assert_pause_and_continue()
            self.assert_mode_is("AUTO")

            self.start_subtest("GUIDED")
            self.change_mode("GUIDED")
            self.wait_groundspeed(0, 1, timeout=30)
            self.send_resume_command(want_result=DENIED)
            target = self.home_relative_loc_ne(-600, 0)
            self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_REPOSITION, p1=-1, x=int(target.lat * 1e7), y=int(target.lng * 1e7),
                             z=20, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT)
            self.wait_groundspeed(5, 100, timeout=30)
            assert_pause_and_continue()

            self.start_subtest("BRAKE")
            self.change_mode("BRAKE")
            self.send_resume_command(want_result=DENIED)
            self.vortex_mission_end_copter()
        finally:
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    # ---- Plane, QuadPlane and Rover ----

    def VortexPositionPlane(self):
        '''The GPS position jumps by 200 m in LOITER of a Plane. The EKF refuses it. 4 s later the EKF tells that it uses no
        GPS, and the vehicle takes the position of the backup estimator (DCM), which follows the GPS. After 10 s the EKF
        resets its position, and it is active again.

        The texts: only estimated, the backup estimator, and a step of 200 m. Then "EKF3 active again" and "Position measured
        again". The limit for the step is 25 m: DCM has the position of the last GPS message, and the plane flies with
        22 m/s, so a delay of 0.4 s gives 9 m. Expected vehicle time: 90 s, 2 reboots'''
        links = None
        clear = {"SIM_GPS1_GLTCH_X": 0}
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            links = self.vortex_status_open(clear)
            self.takeoff(50, mode="TAKEOFF", timeout=60)
            self.change_mode("LOITER")
            self.delay_sim_time(10)
            self.context_clear_collection("STATUSTEXT")
            links.mark()
            links.expect("VX_POS", 0)
            self.set_parameter("SIM_GPS1_GLTCH_X", 0.0018)
            links.expect("VX_POS", POS_ESTIMATED)
            links.expect("VX_POS", POS_NOT_EKF3 | POS_MOVED, timeout=10)
            links.expect("VX_POS", 0, timeout=30)
            for text in ("Position only estimated", "Backup estimator active: DCM", "EKF3 active again",
                         "Position measured again"):
                self.wait_statustext(text, timeout=10, check_context=True)
            texts = [m.text for m in self.context_collection("STATUSTEXT")]
            steps = [int(text.split()[2]) for text in texts if text.startswith("Position moved")]
            if len(steps) != 1 or abs(steps[0] - 200) > 25:
                raise NotAchievedException("the texts have the steps %s m, want one step of 200 m" % steps)
        finally:
            self.set_rc(3, 1000)
            self.vortex_status_close(links, clear)

    def VortexStatusPlane(self):
        '''CR-0022: an RC loss in FBWA gives CIRCLE and then RTL. The two have one reason, with one start. Then the battery
        is low in RTL: the vehicle keeps its older reason, but VX_MODE has the more serious failsafe.

        CIRCLE comes at the loss, and RTL 5 s after it (FS_LONG_TIMEOUT). Expected vehicle time: 60 s'''
        links = None
        clear = {"SIM_RC_FAIL": 0, "SIM_BATT_VOLTAGE": 12.6}
        self.context_push()
        try:
            parameters = {
                "BATT_LOW_VOLT": 10.0,
                "BATT_LOW_TIMER": 2,
                "BATT_FS_LOW_ACT": 1,   # RTL
                "FS_SHORT_ACTN": 0,
                "FS_LONG_ACTN": 1,
                "RTL_AUTOLAND": 0,
            }
            parameters.update(clear)
            links = self.vortex_status_open(parameters)
            self.takeoff(50, mode="TAKEOFF", timeout=60)
            self.set_rc(3, 1500)
            self.change_mode("FBWA")
            links.expect_mode(STATION_COMMAND, "TAKEOFF", "FBWA", RAW_GCS_COMMAND)

            self.set_parameter("SIM_RC_FAIL", 1)
            links.expect("VX_FSAFE", BIT_RC_LOST, timeout=10)
            start_ms = links.expect_mode(RC_LOST, "FBWA", "CIRCLE", RAW_RADIO_FAILSAFE)
            if links.expect_mode(RC_LOST, "CIRCLE", "RTL", RAW_RADIO_FAILSAFE, timeout=10) != start_ms:
                raise NotAchievedException("the long failsafe started the reason again")

            self.set_parameter("SIM_BATT_VOLTAGE", 9.8)
            links.expect("VX_FSAFE", BIT_RC_LOST | BIT_BATTERY_LOW, timeout=20)
            links.expect_mode(BATTERY_LOW, "CIRCLE", "RTL", RAW_BATTERY_FAILSAFE)
            self.set_parameter("SIM_RC_FAIL", 0)
            links.expect("VX_FSAFE", BIT_BATTERY_LOW, timeout=10)
        finally:
            # the RC link must come back before the stick can move
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.vortex_status_close(links, clear)

    def VortexStatusQuadPlane(self):
        '''CR-0022: with Q_RTL_MODE 3, RTL selects QRTL when it starts. The class is the station, which selected RTL, and
        not the source of the mode before. The vehicle is disarmed. Expected vehicle time: 30 s'''
        links = None
        self.context_push()
        try:
            # each position of the mode switch is QLOITER (19)
            parameters = {"FLTMODE%u" % n: 19 for n in range(1, 7)}
            parameters.update({"Q_RTL_MODE": 3, "RTL_AUTOLAND": 0})
            links = self.vortex_status_open(parameters)
            self.wait_ready_to_arm()
            self.assert_mode_is("QLOITER")
            links.mark()
            self.vortex_status_select_mode("RTL")
            links.expect_mode(STATION_COMMAND, "RTL", "QRTL", RAW_QRTL_INSTEAD_OF_RTL)
        finally:
            self.vortex_status_close(links)

    def VortexStatusRover(self):
        '''CR-0022: Rover has one reason (FAILSAFE) for a lost RC link and a lost station. VX_MODE tells them apart. The
        vehicle is disarmed. Expected vehicle time: 60 s'''
        links = None
        clear = {"SIM_RC_FAIL": 0}
        self.context_push()
        try:
            parameters = {"FS_ACTION": 2, "FS_THR_ENABLE": 1, "FS_TIMEOUT": 1.5, "FS_GCS_ENABLE": 0}
            parameters.update(clear)
            links = self.vortex_status_open(parameters)
            self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
            self.wait_ready_to_arm()
            self.change_mode("STEERING")
            links.mark()
            links.expect("VX_FSAFE", 0)

            self.set_parameter("SIM_RC_FAIL", 1)
            links.expect("VX_FSAFE", BIT_RC_LOST, timeout=10)
            links.expect_mode(RC_LOST, "STEERING", "HOLD", RAW_FAILSAFE)
            self.set_parameter("SIM_RC_FAIL", 0)
            links.expect("VX_FSAFE", 0, timeout=10)

            self.change_mode("STEERING")
            links.expect_mode(STATION_COMMAND, "HOLD", "STEERING", RAW_GCS_COMMAND)
            self.setGCSfailsafe(1)
            self.set_heartbeat_rate(0)
            links.expect("VX_FSAFE", BIT_STATION_LINK_LOST, timeout=20)
            links.expect_mode(STATION_LINK_LOST, "STEERING", "HOLD", RAW_FAILSAFE)
            self.set_heartbeat_rate(self.speedup)
            links.expect("VX_FSAFE", 0, timeout=60)
        finally:
            self.set_heartbeat_rate(self.speedup)
            clear.update({"FS_GCS_ENABLE": 0})
            self.vortex_status_close(links, clear)

    # ---- the lists for the test suites ----

    def vortex_status_tests_copter(self):
        '''the time limits are in vehicle time. At speedup 10 the delay of the computer is a small part of them'''
        return [
            Test(self.VortexStatusLinks, speedup=10),
            Test(self.VortexStatusOtherLinks, speedup=10),
            Test(self.VortexStatusModes, speedup=10),
            Test(self.VortexStatusFence, speedup=10),
            Test(self.VortexPositionJump, speedup=10),
            Test(self.VortexPositionLoss, speedup=10),
            Test(self.VortexPositionUsualFlight, speedup=10),
            Test(self.VortexFenceChecksum, speedup=10),
            Test(self.VortexStatusGripper, speedup=10),
            Test(self.VortexStatusGripperBoard, speedup=10),
            Test(self.VortexContinueNeedsPause, speedup=10),
        ]

    def vortex_status_tests_plane(self):
        return [
            Test(self.VortexStatusPlane, speedup=10),
            Test(self.VortexPositionPlane, speedup=10),
        ]

    def vortex_status_tests_quadplane(self):
        return [
            Test(self.VortexStatusQuadPlane, speedup=10),
        ]

    def vortex_status_tests_rover(self):
        return [
            Test(self.VortexStatusRover, speedup=10),
        ]
