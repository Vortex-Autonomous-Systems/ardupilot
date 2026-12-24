'''
Tests of the values VX_MODE, VX_FSAFE and VX_FWAIT, and of VX_FENCE on the
signed link of the station (Vortex CR-0022).

The test suites of Copter, Plane, QuadPlane and Rover use the class
VortexStatusTests as a mixin. The Copter tests use the helpers of
vortex_access_tests.py, vortex_fault_tests.py and vortex_fence_wait_tests.py.

The numbers of the classes and of the bits are the contract
(autopilot-mavlink-profile). They are here as values.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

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
BIT_RC_LOST = 0x10
BIT_STATION_LINK_LOST = 0x20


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
        '''CR-0022: which link gets VX_MODE, VX_FSAFE and VX_FENCE, and how often.
        1. No signing key: only the link of the companion gets them. The unsigned link of the station gets none.
        2. With the key: the signed link of the station gets them too, with a signature.
        3. With the key, but SERIAL1 accepts unsigned messages (MAV2_OPTIONS bit 0): the link gets none.
        The autotest's own link (channel 0) never gets one. The vehicle is disarmed.

        Each value comes at 1 Hz. VX_FSAFE and VX_FENCE have the time of the send. The limits are the limits of
        VortexCompanionFenceMask: 950 ms to 1200 ms.

        Expected vehicle time: 90 s, 3 reboots'''
        names = ["VX_FENCE", "VX_FSAFE", "VX_MODE"]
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
                for name in ("VX_FENCE", "VX_FSAFE"):
                    times = [t for (_, t) in links.values(link, name)]
                    gaps = [b - a for (a, b) in zip(times, times[1:])]
                    if min(gaps) < 950 or max(gaps) > 1200:
                        raise NotAchievedException("the gaps of %s on the link %s are %s ms" % (name, link, gaps))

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
        1. SERIAL2 is a second signed link of the station: it gets the three values. This is the control for stages 2 to 4.
        2. SERIAL2 is the port of a payload board (MAV_PAY_PORTS).
        3. SERIAL2 is the port of the ADS-B receiver (MAV_ADSB_PORT).
        4. SERIAL2 is a high latency link (SERIAL2_PROTOCOL 43), and the station switched its messages on.
        5. A crash: the link of the companion gets VX_CRASH, the signed link of the station does not.

        In stages 2 to 4 the port makes signatures (MAV3_OPTIONS 0), so only the class of the link stops the values. The
        link must send a signed message in each stage, and the signed station on SERIAL1 gets the values at the same time.
        A stage lasts 8 s: a high latency link sends one message each 5 s. The crash is the crash of
        VortexCompanionCrashEvent. The event has 3 messages in 2 s, and the test reads for 5 s after the disarm.

        Expected vehicle time: 120 s, 6 reboots'''
        names = ["VX_FENCE", "VX_FSAFE", "VX_MODE"]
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

    # ---- Plane, QuadPlane and Rover ----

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
        ]

    def vortex_status_tests_plane(self):
        return [
            Test(self.VortexStatusPlane, speedup=10),
        ]

    def vortex_status_tests_quadplane(self):
        return [
            Test(self.VortexStatusQuadPlane, speedup=10),
        ]

    def vortex_status_tests_rover(self):
        return [
            Test(self.VortexStatusRover, speedup=10),
        ]
