'''
Tests of Remote ID (owner ruling O6 of 2026-12-24): off by default, on with a
warning only, on with a refusal of the arm, and only texts in flight.

SITL has no Remote ID module. The class RemoteIdPlayer takes the place of a
MAVLink module on SERIAL2, and of the station on the link of the autotest. The
DroneCAN code (AP_OpenDroneID_DroneCAN.cpp) does not run here: only a bench test
with a real module proves it.

The Copter test suite uses the class VortexRemoteIdTests as a mixin. It uses
the helpers of vehicle_test_suite.py, arducopter.py (vortex_fault_*),
vortex_access_tests.py and vortex_fence_wait_tests.py.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import os
import signal

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

FORCE_ARM = 2989

# the values of MAVLink. They are the contract with the module and the station
ID_TYPE_NONE = 0
ID_TYPE_SERIAL_NUMBER = 1
UA_TYPE_MULTIROTOR = 2
ARM_STATUS_GOOD = 0
ARM_STATUS_FAIL = 1
STATUS_AIRBORNE = 2
STATUS_EMERGENCY = 3
COMPID_MODULE = 236         # MAV_COMP_ID_ODID_TXRX_1

UAS_ID = b"VORTEXTEST0000000001"
# the operator: 100 m or less from the start of the SITL vehicle
OPERATOR = (-353629000, 1491650000)

# DID_OPTIONS
ENFORCE_ARM = 1
PERMANENT_ID = 4


class RemoteIdPlayer:
    '''plays the station on the link of the autotest and the module on a different link. It operates in vehicle time:
    each SYSTEM_TIME of the autotest link calls it. It also reads the link of the module, so that the buffer of the
    vehicle does not become full'''

    def __init__(self, suite, module=None):
        self.suite = suite
        self.module = module
        self.station_on = False
        self.module_on = False
        self.module_error = None
        self.position = OPERATOR
        self.id_type = ID_TYPE_SERIAL_NUMBER
        self.last_update = None
        self.last_static = None
        self.got = []       # what the module received

    def station_link(self):
        return self.suite.mav

    def send_id(self, conn=None):
        conn = self.station_link() if conn is None else conn
        conn.mav.open_drone_id_basic_id_send(
            self.suite.sysid_thismav(), 1, [0] * 20, self.id_type, UA_TYPE_MULTIROTOR, list(UAS_ID))

    def send_system(self, conn=None):
        conn = self.station_link() if conn is None else conn
        conn.mav.open_drone_id_system_send(
            self.suite.sysid_thismav(), 1, [0] * 20,
            1,              # MAV_ODID_OPERATOR_LOCATION_TYPE_LIVE_GNSS
            0,              # MAV_ODID_CLASSIFICATION_TYPE_UNDECLARED
            self.position[0], self.position[1],
            1, 0, -1000, -1000,     # one aircraft, no area
            0, 0, 584, 100)

    def send_system_update(self, conn=None):
        conn = self.station_link() if conn is None else conn
        conn.mav.open_drone_id_system_update_send(
            self.suite.sysid_thismav(), 1, self.position[0], self.position[1], 584, 100)

    def send_texts(self, conn=None):
        conn = self.station_link() if conn is None else conn
        conn.mav.open_drone_id_self_id_send(self.suite.sysid_thismav(), 1, [0] * 20, 0, b"TEST FLIGHT")
        conn.mav.open_drone_id_operator_id_send(self.suite.sysid_thismav(), 1, [0] * 20, 0, b"OPERATOR1")

    def send_status(self, conn=None):
        conn = self.module if conn is None else conn
        if self.module_error is None:
            conn.mav.open_drone_id_arm_status_send(ARM_STATUS_GOOD, b"")
        else:
            conn.mav.open_drone_id_arm_status_send(ARM_STATUS_FAIL, self.module_error)

    def send_all_of_the_station(self, conn=None):
        self.send_id(conn)
        self.send_texts(conn)
        self.send_system(conn)
        self.send_system_update(conn)

    def drain(self):
        while self.module is not None:
            m = self.module.recv_msg()
            if m is None:
                return
            if m.get_type().startswith("OPEN_DRONE_ID_"):
                self.got.append(m)

    def received(self, name):
        '''the messages OPEN_DRONE_ID_<name> that the module received'''
        return [m for m in self.got if m.get_type() == "OPEN_DRONE_ID_" + name]

    def hook(self, mav, m):
        if m.get_type() != "SYSTEM_TIME":
            return
        now = m.time_boot_ms * 0.001
        self.drain()
        # the station: the operator location at 1 Hz, the other messages each 5 s. The module: its status at 1 Hz
        if self.last_update is not None and 0 <= now - self.last_update < 1:
            return
        self.last_update = now
        if self.station_on:
            if self.last_static is None or not 0 <= now - self.last_static < 5:
                self.last_static = now
                self.send_all_of_the_station()
            else:
                self.send_system_update()
        if self.module_on:
            self.send_status()


class VortexRemoteIdTests:
    '''mixin for the Copter test suite'''

    # The vehicle finds a lost source after 5 s. A text can wait 5 s for the text before it. 5 s are for the 1 Hz of the
    # player and for the computer
    VX_RID_TEXT_S = 15
    # A text of the boot can come before the autotest has its link again. The next one comes after 30 s, and then each
    # fault has 5 s. With three faults that is 50 s after the boot
    VX_RID_BOOT_TEXT_S = 60

    # ---- helpers ----

    def vortex_remoteid_arm(self, force):
        return lambda: self.send_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=FORCE_ARM if force else 0)

    def vortex_remoteid_refused(self, text, what):
        '''the normal arm and the forced arm of the station get the same refusal'''
        for force in (False, True):
            self.vortex_assert_arm_refused("%s, %s arm" % (what, "forced" if force else "normal"),
                                           self.vortex_remoteid_arm(force), "OpenDroneID: " + text)

    def vortex_remoteid_player(self):
        '''the module on SERIAL2 (TCP 5763). The player stops at the end of the context'''
        player = RemoteIdPlayer(self, self.vortex_link(5763, compid=COMPID_MODULE))
        self.install_message_hook_context(player.hook)
        return player

    def vortex_remoteid_close(self, player):
        if player is not None:
            # the hook reads the link until the end of the context
            link = player.module
            player.module = None
            player.module_on = False
            self.vortex_access_close(link)
            return
        self.vortex_access_close()

    def vortex_remoteid_wait(self, text, timeout=None):
        self.vortex_fault_wait_text(text, self.VX_RID_TEXT_S if timeout is None else timeout)

    # ---- tests ----

    def VortexRemoteIdOff(self):
        '''O6, D8: with the default (DID_ENABLE 0) the messages of a station and of a module have no effect: the vehicle
        sends no message and no text of Remote ID, and it arms. MAVLink routing sends the status of the module, which
        has no target, to the station. It keeps the component id of the module and is not a message of the autopilot.
        Then DID_ENABLE 1 acts only after a reboot, and it says so. After the reboot the messages come (positive
        control)'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        player = None
        try:
            for (name, value) in (("DID_ENABLE", 0), ("DID_OPTIONS", 0), ("DID_CANDRIVER", 0), ("DID_MAVPORT", -1)):
                self.assert_parameter_value(name, value)
            # the port is set, so that only DID_ENABLE keeps the function off
            self.set_parameters({
                "DID_MAVPORT": 2,
                "DISARM_DELAY": 0,
            })
            self.reboot_sitl()
            self.wait_ready_to_arm()
            player = self.vortex_remoteid_player()
            own = []            # what the autopilot sent to the station
            forwarded = []      # the status of the module, by MAVLink routing

            def own_link(mav, m):
                if not m.get_type().startswith("OPEN_DRONE_ID_"):
                    return
                if m.get_srcComponent() == COMPID_MODULE and m.get_type() == "OPEN_DRONE_ID_ARM_STATUS":
                    forwarded.append(m.get_type())
                    return
                own.append("%s of component %u" % (m.get_type(), m.get_srcComponent()))
            self.install_message_hook_context(own_link)

            self.start_subtest("off: no message, no text, and the arm")
            self.vortex_fault_mark()
            player.station_on = True
            player.module_on = True
            player.module_error = b"TEST FAULT"
            self.delay_sim_time(7)
            self.arm_vehicle()
            self.delay_sim_time(7)
            self.disarm_vehicle()
            if player.got or own:
                raise NotAchievedException("with DID_ENABLE 0 the vehicle sent %s" %
                                           sorted(set([m.get_type() for m in player.got] + own)))
            # the vehicle received the messages of the module: the test has a module (control)
            if not forwarded:
                raise NotAchievedException("test error: no status of the module came through the vehicle")
            self.vortex_fault_assert_no_text("ODID", "OpenDroneID")

            self.start_subtest("DID_ENABLE 1 before the reboot")
            self.vortex_fault_mark()
            self.set_parameter("DID_ENABLE", 1)
            self.vortex_remoteid_wait("ODID: reboot to start Remote ID")
            self.set_parameter("DID_OPTIONS", ENFORCE_ARM)
            self.vortex_remoteid_refused("DID_ENABLE changed, reboot", "before the reboot")
            if player.got or own:
                raise NotAchievedException("before the reboot the vehicle sent %s" % (player.got[:1] + own[:1]))
            self.vortex_fault_assert_no_text("ODID: lost")

            self.start_subtest("DID_ENABLE 1 after the reboot")
            player.module.close()
            player.module = None
            player.module_on = False
            self.reboot_sitl()
            player.module = self.vortex_link(5763, compid=COMPID_MODULE)
            player.module_on = True
            player.module_error = None
            player.station_on = True
            self.wait_ready_to_arm()
            self.delay_sim_time(5)
            for name in ("LOCATION", "SYSTEM_UPDATE", "BASIC_ID"):
                if not player.received(name):
                    raise NotAchievedException("no OPEN_DRONE_ID_%s with DID_ENABLE 1" % name)
        finally:
            self.vortex_remoteid_close(player)

    def VortexRemoteIdArm(self):
        '''O6: with DID_OPTIONS 0 a missing module and a missing station give texts, and the vehicle arms. With bit 0
        each missing part refuses the normal arm and the forced arm, with its own text. With all the data it arms, and
        with a station that stops it does not. Bit 2 (the permanent ID) changes nothing: the ID stays'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        player = None
        try:
            self.set_parameters({
                "DID_ENABLE": 1,
                "DID_MAVPORT": 2,
                "DID_OPTIONS": 0,
                "DISARM_DELAY": 0,
            })
            self.reboot_sitl()
            player = self.vortex_remoteid_player()

            self.start_subtest("a warning only")
            self.vortex_remoteid_wait("ODID: lost transmitter", self.VX_RID_BOOT_TEXT_S)
            self.vortex_remoteid_wait("ODID: lost operator location", self.VX_RID_BOOT_TEXT_S)
            self.wait_ready_to_arm()
            self.vortex_fault_mark()
            self.arm_vehicle()
            # the pilot gets the faults again at the arm
            self.vortex_remoteid_wait("ODID: lost transmitter")
            if not self.armed():
                raise NotAchievedException("the vehicle disarmed with no Remote ID data")
            self.disarm_vehicle()

            self.start_subtest("a refusal of the arm")
            self.set_parameter("DID_OPTIONS", ENFORCE_ARM)
            self.vortex_remoteid_refused("UA_TYPE required in BasicID", "no data")
            player.send_id()
            self.vortex_remoteid_refused("operator location must be set", "the ID only")
            player.position = (0, 0)
            player.send_system()
            self.vortex_remoteid_refused("operator location must be set", "the operator location is zero")
            player.position = OPERATOR
            player.send_system()
            self.vortex_remoteid_refused("ARM_STATUS not available", "no module")
            player.module_on = True
            # the operator location is good for 3 s
            self.delay_sim_time(4)
            self.vortex_remoteid_refused("SYSTEM not available", "the station stopped")
            player.module_error = b"TEST FAULT"
            player.station_on = True
            self.delay_sim_time(2)
            self.vortex_remoteid_refused("TEST FAULT", "an error of the module")

            self.start_subtest("all the data: the normal arm")
            self.vortex_fault_mark()
            player.module_error = None
            self.vortex_remoteid_wait("ODID: all data OK")
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle()

            self.start_subtest("the station stops, on the ground")
            player.station_on = False
            self.delay_sim_time(4)
            self.vortex_remoteid_refused("SYSTEM not available", "the station stopped after a flight")

            self.start_subtest("DID_ENABLE 0 with the refusal of the arm")
            self.set_parameter("DID_ENABLE", 0)
            self.vortex_remoteid_refused("DID_ENABLE must be 1", "DID_ENABLE 0")

            self.start_subtest("DID_OPTIONS bit 2")
            player.module.close()
            player.module = None
            player.module_on = False
            self.set_parameters({
                "DID_ENABLE": 1,
                "DID_OPTIONS": PERMANENT_ID,
            })
            self.vortex_fault_mark()
            self.reboot_sitl()
            player.module = self.vortex_link(5763, compid=COMPID_MODULE)
            # one time only: the code of ArduPilot forgets the ID when it writes the flash
            player.send_id()
            self.delay_sim_time(2)
            player.drain()
            player.got = []
            self.vortex_remoteid_wait("ODID: DID_OPTIONS bit 2 has no effect", self.VX_RID_BOOT_TEXT_S)
            self.delay_sim_time(7)
            player.drain()
            ids = player.received("BASIC_ID")
            # each 3 s
            if len(ids) < 2:
                raise NotAchievedException("the module received %u BASIC_ID in 7 s, want 2 or more" % len(ids))
            for m in ids:
                if m.id_type != ID_TYPE_SERIAL_NUMBER or bytes(m.uas_id) != UAS_ID:
                    raise NotAchievedException("the ID changed: %s" % m)
            self.assert_parameter_value("DID_OPTIONS", PERMANENT_ID)
            self.vortex_fault_assert_no_text("Locked", "ID is locked")
        finally:
            self.vortex_remoteid_close(player)

    def VortexRemoteIdFlight(self):
        '''O6: in flight the vehicle sends its data at 1 Hz. A lost module, an error of the module, a lost station, an
        operator location of zero, a missing ID and a lost GPS give texts only: the mode and the place stay, and the
        vehicle stays armed. Two texts have 5 s or more between them. The end of the faults has one text'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        player = None
        try:
            self.set_parameters({
                "DID_ENABLE": 1,
                "DID_MAVPORT": 2,
                "DID_OPTIONS": ENFORCE_ARM,
            })
            self.reboot_sitl()
            player = self.vortex_remoteid_player()
            player.station_on = True
            player.module_on = True
            texts = self.vortex_collect_texts(r"ODID: ")
            self.takeoff(20, mode="LOITER")
            self.wait_groundspeed(0, 1, timeout=30)

            def fault(what, text, change):
                self.start_subtest(what)
                self.vortex_fault_mark()
                change()
                self.vortex_remoteid_wait(text)

            def end(change):
                self.vortex_fault_mark()
                change()
                self.vortex_remoteid_wait("ODID: all data OK")

            def set_player(**values):
                def change():
                    for (name, value) in values.items():
                        setattr(player, name, value)
                    # the next message of the player has each part
                    player.last_static = None
                return change

            self.start_subtest("the data for the module")
            player.got = []
            self.delay_sim_time(6)
            for (name, least, most) in (("LOCATION", 4, 7), ("SYSTEM_UPDATE", 4, 7), ("BASIC_ID", 1, 3),
                                        ("SYSTEM", 1, 3), ("SELF_ID", 1, 3), ("OPERATOR_ID", 1, 3)):
                count = len(player.received(name))
                if not least <= count <= most:
                    raise NotAchievedException("%u OPEN_DRONE_ID_%s in 6 s, want %u to %u" % (count, name, least, most))
            m = player.received("LOCATION")[-1]
            here = self.mav.location()
            # 0.0001 degree is 11 m. The vehicle holds its place to 1 m
            if m.status != STATUS_AIRBORNE or abs(m.latitude * 1e-7 - here.lat) > 1e-4 or \
                    abs(m.longitude * 1e-7 - here.lng) > 1e-4:
                raise NotAchievedException("the location for the module is wrong: %s, the vehicle is at %s" % (m, here))
            m = player.received("SYSTEM")[-1]
            if (m.operator_latitude, m.operator_longitude) != OPERATOR:
                raise NotAchievedException("the operator location for the module is wrong: %s" % m)
            m = player.received("BASIC_ID")[-1]
            if bytes(m.uas_id) != UAS_ID or m.ua_type != UA_TYPE_MULTIROTOR:
                raise NotAchievedException("the ID for the module is wrong: %s" % m)

            start = self.sim_location()
            alt = self.vortex_fault_true_alt()
            with self.vortex_fence_wait_mode_guard("LOITER"):
                fault("the module stops", "ODID: lost transmitter", set_player(module_on=False))
                end(set_player(module_on=True))
                fault("an error of the module", "ODID: transmitter: RADIO FAULT", set_player(module_error=b"RADIO FAULT"))
                end(set_player(module_error=None))
                fault("the operator location is zero", "ODID: operator location is zero", set_player(position=(0, 0)))
                end(set_player(position=OPERATOR))
                fault("no ID", "ODID: no aircraft ID", set_player(id_type=ID_TYPE_NONE))
                end(set_player(id_type=ID_TYPE_SERIAL_NUMBER))
                fault("the station and the module stop", "ODID: lost operator location",
                      set_player(module_on=False, station_on=False))
                self.vortex_remoteid_wait("ODID: lost transmitter")
                # the repeat comes after 30 s
                self.vortex_fault_mark()
                self.delay_sim_time(20)
                self.vortex_fault_assert_no_text("ODID")
                end(set_player(module_on=True, station_on=True))
            # LOITER holds its place to 1 m with no wind
            distance = self.get_distance(self.sim_location(), start)
            climb = abs(self.vortex_fault_true_alt() - alt)
            if distance > 3 or climb > 3:
                raise NotAchievedException("the vehicle moved %.1f m, and %.1f m in altitude" % (distance, climb))

            # a mode that needs no position: the failsafe of the EKF does not change it
            self.change_mode("ALT_HOLD")
            with self.vortex_fence_wait_mode_guard("ALT_HOLD"):
                fault("the GPS stops", "ODID: no GPS position", lambda: self.set_parameter("SIM_GPS1_ENABLE", 0))
                player.got = []
                self.delay_sim_time(3)
                locations = player.received("LOCATION")
                if not locations or locations[-1].status != STATUS_EMERGENCY:
                    raise NotAchievedException("with no GPS the module received %s, want the status %u" %
                                               (locations[-1:], STATUS_EMERGENCY))
                self.vortex_fault_mark()
                self.set_parameter("SIM_GPS1_ENABLE", 1)
                # the simulated GPS needs some seconds for its fix
                self.vortex_remoteid_wait("ODID: all data OK", 40)
            if not self.armed():
                raise NotAchievedException("the vehicle disarmed")

            self.start_subtest("the time between the texts")
            times = [now for (now, _) in texts]
            self.progress("the texts: %s" % ["%.1f %s" % (now, match.string) for (now, match) in texts])
            # 4 faults with their end, 2 faults with one end, the GPS and its end
            if len(times) < 13:
                raise NotAchievedException("test error: only %u texts of Remote ID" % len(times))
            shortest = min(b - a for (a, b) in zip(times, times[1:]))
            # each time comes from the SYSTEM_TIME before it (5 Hz): an error of 0.2 s for each of the two
            if shortest < 4.5:
                raise NotAchievedException("two texts came in %.1f s, want 5 s or more" % shortest)
        finally:
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.set_rc(3, 1000)
            self.vortex_remoteid_close(player)

    def VortexRemoteIdWatchdog(self):
        '''S-150: after a watchdog reset of an armed vehicle the forced arm of the station starts the motors with no Remote
        ID data. After the landing the refusal is back. After a reset of a disarmed vehicle the refusal stays (control)

        SITL starts again on the ground after the reset (VortexAccessLeaseWatchdog). Thus this test does not show an arm
        of a vehicle that falls'''
        if self.gdb or self.valgrind or self.callgrind:
            # the process of the autotest is not the process of the vehicle
            raise NotAchievedException("this test cannot run under a debugger")
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.vortex_set_dds_cutoff_channel()
            self.set_parameters({
                "BRD_OPTIONS": 1,       # bit 0: the watchdog
                "DISARM_DELAY": 0,
                "DID_ENABLE": 1,
                "DID_OPTIONS": 0,
            })
            no_data = "UA_TYPE required in BasicID"
            for in_flight in (False, True):
                what = "a watchdog reset in flight" if in_flight else "a watchdog reset of a disarmed vehicle"
                self.start_subtest(what)
                self.set_parameter("DID_OPTIONS", 0)
                # the end of the process does not wait for the storage thread
                self.delay_sim_time(1)
                # a new process each time: a process that had a watchdog reset keeps the mark of it
                self.customise_SITL_commandline([])
                self.zero_throttle()
                self.change_mode("STABILIZE")
                self.wait_ready_to_arm()
                if in_flight:
                    self.takeoff(10, mode="LOITER")
                self.set_parameter("DID_OPTIONS", ENFORCE_ARM)
                # SITL saves the persistent data each 0.1 s of vehicle time
                self.delay_sim_time(1)
                if self.armed() != in_flight:
                    raise NotAchievedException("test error: the armed state before the reset is %s" % self.armed())
                old_bootcount = self.get_parameter("STAT_BOOTCNT")
                self.vortex_fault_mark()
                os.kill(self.sitl.pid, signal.SIGALRM)
                self.detect_and_handle_reboot(old_bootcount)
                self.wait_statustext("WDG:", timeout=30, check_context=True)
                if self.armed():
                    raise NotAchievedException("%s: the vehicle is armed after the boot" % what)
                self.assert_parameter_value("DID_OPTIONS", ENFORCE_ARM)
                self.zero_throttle()
                self.wait_mode("STABILIZE")
                # the mandatory checks of a forced arm need the EKF
                self.wait_ekf_happy()
                if not in_flight:
                    self.vortex_assert_arm_refused("the forced arm after " + what, self.vortex_remoteid_arm(True),
                                                   "OpenDroneID: " + no_data)
                    continue

                self.vortex_fault_mark()
                self.arm_vehicle(force=True)
                self.vortex_fault_assert_no_text("OpenDroneID: ")

                self.start_subtest("a disarm before the flight: the next arm needs no data")
                self.disarm_vehicle(force=True)
                self.arm_vehicle(force=True)

                self.start_subtest("the landing ends it")
                self.change_mode("ALT_HOLD")
                self.set_rc(3, 1700)
                self.wait_altitude(4, 15, relative=True, timeout=30)
                self.hover()
                self.change_mode("LAND")
                self.wait_disarmed(timeout=60)
                self.zero_throttle()
                self.change_mode("STABILIZE")
                self.vortex_assert_arm_refused("the forced arm after the landing", self.vortex_remoteid_arm(True),
                                               "OpenDroneID: " + no_data)
        finally:
            # only a new process removes the internal error of the reset
            self.customise_SITL_commandline([])
            self.vortex_access_close()

    def VortexRemoteIdSources(self):
        '''O6, D2: the companion, a payload board, the ADS-B receiver and an unsigned link give no Remote ID data, and they
        cannot pose as the module. The vehicle counts each message as a refusal, and the arm stays refused for the same
        cause. The same messages of the station have an effect (positive control). With a signing key, the signed link of
        the station gives the data, and the same link with no signature does not'''
        mav = mavutil.mavlink
        no_id = "OpenDroneID: UA_TYPE required in BasicID"
        no_module = "OpenDroneID: ARM_STATUS not available"
        self.context_push()
        link = None
        try:
            self.vortex_set_dds_cutoff_channel()
            self.set_parameters({
                "DID_ENABLE": 1,
                "DID_MAVPORT": 2,
                "DID_OPTIONS": ENFORCE_ARM,
            })
            for (what, parameters, sysid, compid) in (
                    ("the companion", {"MAV_CC_PORT": 2, "MAV3_OPTIONS": 16385}, None, 191),
                    ("a payload board", {"MAV_PAY_PORTS": 1 << 2, "MAV3_OPTIONS": 1}, None, self.VORTEX_PAYLOAD_COMPID),
                    ("the ADS-B receiver", {"MAV_ADSB_PORT": 2, "MAV3_OPTIONS": 1}, None, mav.MAV_COMP_ID_ADSB),
                    ("an unsigned link", {"MAV3_OPTIONS": 1}, 240, 190),
            ):
                self.start_subtest(what)
                self.context_push()
                try:
                    self.set_parameters(parameters)
                    self.reboot_sitl()
                    self.wait_ekf_happy()
                    link = self.vortex_link(5763, sysid=sysid, compid=compid)
                    refusals = self.vortex_collect_refusal_texts()
                    player = RemoteIdPlayer(self, link)
                    player.send_all_of_the_station(link)
                    player.send_status(link)
                    # one text each 5 s for a link. The five messages of the station and the status
                    tstart = self.get_sim_time()
                    while refusals.count(3) < 6:
                        if self.get_sim_time() - tstart > 12:
                            raise NotAchievedException("%s: %u refusals, want 6" % (what, refusals.count(3)))
                    self.vortex_assert_arm_refused("no data from " + what, self.vortex_remoteid_arm(True), no_id)

                    player.send_all_of_the_station()
                    player.send_status(link)
                    # the module status is good for 3 s: with an effect of it, the vehicle arms
                    self.vortex_assert_arm_refused("no module status from " + what, self.vortex_remoteid_arm(True), no_module)
                finally:
                    if link is not None:
                        link.close()
                        link = None
                    self.context_pop()

            self.start_subtest("the signed link of the station")
            self.reboot_sitl()
            self.wait_ekf_happy()
            self.vortex_set_signing_key(self.VORTEX_SIGNING_KEY)
            for (signed, text) in ((False, no_id), (True, no_module)):
                link = self.vortex_station_link(signed)
                link.mav.heartbeat_send(mav.MAV_TYPE_GCS, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                RemoteIdPlayer(self, link).send_all_of_the_station(link)
                self.delay_sim_time(1)
                self.vortex_assert_arm_refused("signed: %s" % signed, self.vortex_remoteid_arm(True), text)
                link.close()
                link = None
        finally:
            self.vortex_set_signing_key(bytes(32))
            self.vortex_access_close(link)

    # ---- the list for arducopter.py ----

    def vortex_remoteid_tests_copter(self):
        '''the data is old after 3 s of vehicle time. At speedup 10 that is 0.3 s of the computer'''
        return [
            Test(self.VortexRemoteIdOff, speedup=10),
            Test(self.VortexRemoteIdArm, speedup=10),
            Test(self.VortexRemoteIdFlight, speedup=10),
            Test(self.VortexRemoteIdWatchdog, speedup=10),
            Test(self.VortexRemoteIdSources, speedup=10),
        ]
