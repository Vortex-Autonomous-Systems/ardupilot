'''
Tests of faults of the payload place and of two faults at the same time
(Vortex F-21, F-24, owner ruling R6 of 2026-12-23).

The vehicle test suites use the class VortexFaultTests as a mixin. The
tests are for Copter: they use the helpers vortex_fault_* of
arducopter.py. The class VortexFaultPlaneTests has the test for Plane.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import math

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

from vortex_dds_agent import DDSAgent
from vortex_status_tests import COMPANION
from vortex_status_tests import RAW_COMPANION_COMMAND

RELEASE = mavutil.mavlink.GRIPPER_ACTION_RELEASE
GRAB = mavutil.mavlink.GRIPPER_ACTION_GRAB
ACCEPTED = mavutil.mavlink.MAV_RESULT_ACCEPTED
DENIED = mavutil.mavlink.MAV_RESULT_DENIED
SAFETY_ARMED = mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED


# the answers of the payload board to a gripper command (vortex_scripted_board)
def accept(number, action):
    return ACCEPTED


def refuse(number, action):
    return DENIED


def silent(number, action):
    return None


def late(number, action):
    return (4.0, ACCEPTED)


def accept_after_2_s(number, action):
    # AP_Gripper_Confirm waits 3 s for the answer
    return (2.0, ACCEPTED)


def accept_first_refuse_second(number, action):
    return ACCEPTED if number == 1 else DENIED


class PlaceFlight:
    '''A mission with a payload place, a payload board on SERIAL2 and the texts of the vehicle'''

    RC_GRIPPER_CHANNEL = 9
    START_ALT = 10      # m: the takeoff item, and so the start altitude of the descent
    PLACE_ITEM = 2      # the payload place item (the item 0 is home)
    NEXT_ITEM = 3
    # 10 m of height with 1.5 m for the takeoff accuracy and the barometer noise of SITL
    ALT_TOLERANCE = 1.5

    def __init__(self, suite, parameters=None):
        self.suite = suite
        self.board = None
        self.beat = None
        suite.set_rc(self.RC_GRIPPER_CHANNEL, 1500)
        wanted = {
            "RC%u_OPTION" % self.RC_GRIPPER_CHANNEL: 19,
            "AUTO_OPTIONS": 3,
            "PLDP_SPEED_DN": 1,
        }
        if parameters is not None:
            wanted.update(parameters)
        suite.set_parameters(wanted)
        suite.set_analog_rangefinder_parameters()
        suite.vortex_payload_setup(gripper=True)
        self.sysid = suite.sysid_thismav()
        self.auto = suite.get_mode_from_mode_mapping("AUTO")
        self.texts = suite.vortex_collect_timed_texts()
        self.new_board_state()

        def heartbeat_hook(conn, m):
            # the vehicle forwards the HEARTBEAT of the board to this link, with the same system id. So
            # armed(cached=True) and mode_is(cached=True) can read the HEARTBEAT of the board
            if m.get_type() == "HEARTBEAT" and m.get_srcSystem() == self.sysid and m.get_srcComponent() == 1:
                self.beat = m
        suite.install_message_hook_context(heartbeat_hook)

    def close(self):
        '''the end of the test, for a finally block'''
        suite = self.suite
        if self.board is not None:
            self.board.close()
            self.board = None
        suite.set_rc(self.RC_GRIPPER_CHANNEL, 1500)

    def connect_board(self):
        self.board = self.suite.vortex_payload_board()

    def disconnect_board(self):
        self.board.close()
        self.board = None

    def new_board_state(self):
        self.st = self.suite.vortex_new_board_state()

    def armed(self):
        return self.beat is None or (self.beat.base_mode & SAFETY_ARMED) != 0

    def mode(self):
        return None if self.beat is None else self.beat.custom_mode

    def in_mode(self, name):
        return self.mode() == self.suite.get_mode_from_mode_mapping(name)

    def rel_alt(self):
        m = self.suite.mav.messages.get("GLOBAL_POSITION_INT")
        return None if m is None else m.relative_alt * 0.001

    def current(self):
        m = self.suite.mav.messages.get("MISSION_CURRENT")
        return None if m is None else (m.seq, m.mission_state)

    def seen(self, text):
        return [t for (t, x) in self.texts if text.lower() in x.lower()]

    def run(self, seconds, policy, until=None):
        '''the vehicle time goes on; the board answers with policy. With no board only the time goes on. Returns True
        if until() became true'''
        if self.board is not None:
            return self.suite.vortex_scripted_board(self.board, seconds, policy, self.st, until=until)
        tstart = self.suite.get_sim_time()
        while self.suite.get_sim_time() - tstart < seconds:
            if until is not None and until():
                return True
        return False

    def wait(self, what, timeout, policy, until):
        if not self.run(timeout, policy, until):
            raise NotAchievedException("%s (not seen in %u s); the texts are %s" %
                                       (what, timeout, [x for (_, x) in self.texts]))

    def actions(self):
        return [action for (_, action, _) in self.st["commands"]]

    def start_mission(self):
        '''with a board the pilot first closes the gripper. A place that starts with a released gripper ends at once
        with "Abort: Gripper Open" and does not descend (upstream). Then the mission starts'''
        suite = self.suite
        mav = mavutil.mavlink
        del self.texts[:]
        self.new_board_state()
        if self.board is not None:
            self.run(2, accept)      # the vehicle needs a HEARTBEAT of the board
            suite.rc_queue.put({self.RC_GRIPPER_CHANNEL: 2000})
            self.wait("the board did not confirm the grab", 20, accept, lambda: self.seen("Gripper load grabbed"))
            suite.rc_queue.put({self.RC_GRIPPER_CHANNEL: 1500})
            self.run(1, accept)
            if self.actions() != [GRAB]:
                raise NotAchievedException("want one grab at the board, got %s" % self.st["commands"])
            self.new_board_state()
        del self.texts[:]
        suite.start_flying_simple_relhome_mission([
            (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, self.START_ALT),
            (mav.MAV_CMD_NAV_PAYLOAD_PLACE, 0, 0, 0),
            (mav.MAV_CMD_NAV_WAYPOINT, 20, 0, self.START_ALT),
            (mav.MAV_CMD_NAV_LAND, 0, 0, 0),
        ])

    def start_flight(self, policy):
        self.start_mission()
        self.wait("the place did not release", 150, policy, lambda: self.seen("Releasing the gripper"))

    def end_flight(self, policy):
        self.suite.change_mode("LAND")
        self.wait("the aircraft did not disarm", 150, policy, lambda: not self.armed())
        self.suite.change_mode("STABILIZE")

    def wait_failure(self, what, policy):
        '''a release that the board did not confirm: the warning comes 5 s after the release started'''
        release_t = self.seen("Releasing the gripper")[0]
        self.wait("%s: no release failed warning" % what, 20, policy, lambda: self.seen("release failed"))
        took = self.seen("release failed")[0] - release_t
        self.suite.progress("%s: the warning came %.1f s after the release started" % (what, took))
        # not before the 5 s, and not later than the 5 s and the time to read the text
        if took < 4.5 or took > 8:
            raise NotAchievedException("%s: the warning came %.1f s after the release, want 5 s" % (what, took))

    def check_mission_stopped(self, what):
        (seq, state) = self.current()
        if seq != self.PLACE_ITEM or state == self.suite.VORTEX_MISSION_STATE_ACTIVE:
            raise NotAchievedException("%s: want the place item %u stopped, got item %u and state %u" %
                                       (what, self.PLACE_ITEM, seq, state))

    def check_stays_on_ground(self, what, policy, released=0):
        '''R6: the release failed after a touchdown. A person can be near the aircraft. It does not take off: the
        mission stops, the motors go to ground idle, and the normal disarm acts. Call this after the warning.
        released: how many releases the board confirmed before'''
        suite = self.suite
        highest = [self.rel_alt()]
        outputs = [0]
        commands = len(self.st["commands"])

        def watch(conn, m):
            if m.get_type() == "GLOBAL_POSITION_INT":
                highest[0] = max(highest[0], m.relative_alt * 0.001)
            elif m.get_type() == "SERVO_OUTPUT_RAW":
                outputs[0] = max(m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw)
        start = highest[0]
        suite.install_message_hook(watch)
        try:
            # AP_Gripper_Place.h: at most 3 s for the check of the ground. The land detector needs 1 s
            self.wait("%s: the aircraft did not stop the mission on the ground" % what, 10, policy,
                      lambda: self.seen("PayloadPlace: mission stopped, on the ground"))
            self.check_mission_stopped(what)
            # the spool time to ground idle is less than 1 s (MOT_SPOOL_TIME)
            self.run(2, policy)
            # ground idle is MOT_SPIN_ARM (0.1 is 1100). 20 is 2 % of the range, for the battery compensation
            idle = 1000 + 1000 * suite.get_parameter("MOT_SPIN_ARM") + 20
            for _ in range(0, 6):
                self.run(0.5, policy)
                if self.armed() and outputs[0] > idle:
                    raise NotAchievedException("%s: a motor output is %u on the ground, ground idle is at most %u" %
                                               (what, outputs[0], idle))
            # DISARM_DELAY is 10 s
            self.wait("%s: the aircraft did not disarm" % what, 30, policy, lambda: not self.armed())
        finally:
            suite.remove_message_hook(watch)
        suite.progress("%s: the altitude was %.2f m at the failure, and %.2f m at most after it" % (what, start, highest[0]))
        # the noise of the barometer on the ground is less than 0.5 m. A climb to the start altitude is 10 m
        if highest[0] > start + 0.5 or highest[0] > 1.5:
            raise NotAchievedException("%s: the aircraft climbed to %.2f m after a failed release" % (what, highest[0]))
        if self.seen("mission stopped, holding"):
            raise NotAchievedException("%s: the aircraft climbed to its hold" % what)
        if len(self.seen("Gripper load released")) != released:
            raise NotAchievedException("%s: the failed release gave a released state" % what)
        if len(self.st["commands"]) != commands:
            raise NotAchievedException("%s: the vehicle sent a gripper command after the failure" % what)
        suite.change_mode("STABILIZE")

    def start_release_in_air(self):
        '''the pilot releases in the descent, well above the ground, and the board accepts that. The place then sends
        its own release, and the board refuses it: a failed release in the air (F-21, an old RELEASED state)'''
        self.start_mission()
        # the text comes first: on the ground before the takeoff the altitude is also low
        self.wait("the place item did not start", 100, accept_first_refuse_second,
                  lambda: self.seen("Mission: %u PayloadPlace" % self.PLACE_ITEM))
        self.wait("the descent did not start", 30, accept_first_refuse_second,
                  lambda: self.rel_alt() is not None and self.rel_alt() < self.START_ALT - 2)
        self.suite.rc_queue.put({self.RC_GRIPPER_CHANNEL: 1000})
        self.wait("the second release did not reach the board", 20, accept_first_refuse_second,
                  lambda: len(self.st["commands"]) >= 2)
        if self.actions() != [RELEASE, RELEASE]:
            raise NotAchievedException("want two releases at the board, got %s" % self.st["commands"])
        if not self.seen("Manual release"):
            raise NotAchievedException("the place did not see the release of the pilot")
        # the first release is the pilot's: the place did not start its own release before that
        if not self.seen("Gripper load released") or \
                self.seen("Gripper load released")[0] > self.seen("Releasing the gripper")[0]:
            raise NotAchievedException("the place released before the pilot's release was confirmed")
        self.suite.rc_queue.put({self.RC_GRIPPER_CHANNEL: 1500})

    def check_climbs_and_holds(self, what, policy):
        '''the release failed in the air: a climb to the start altitude, the mission stopped at the place item, and a
        hold in AUTO with no more commands to the board'''
        self.wait("%s: no climb to the start altitude" % what, 60, policy,
                  lambda: self.rel_alt() is not None and self.rel_alt() >= self.START_ALT - self.ALT_TOLERANCE)
        self.wait("%s: the mission did not stop" % what, 30, policy, lambda: self.seen("mission stopped, holding"))
        if self.seen("on the ground"):
            raise NotAchievedException("%s: the aircraft in the air has the state of the ground" % what)
        # one 'released' is the pilot's release, which the board accepted
        if len(self.seen("Gripper load released")) > 1:
            raise NotAchievedException("%s: the refusal of the board gave a released state" % what)
        commands = len(self.st["commands"])
        alt_a = self.rel_alt()
        self.run(10, policy)
        alt_b = self.rel_alt()
        self.suite.progress("%s: hold, altitude %.1f m then %.1f m" % (what, alt_a, alt_b))
        if self.mode() != self.auto:
            raise NotAchievedException("%s: the mode is not AUTO in the hold" % what)
        self.check_mission_stopped(what)
        for alt in (alt_a, alt_b):
            if abs(alt - self.START_ALT) > self.ALT_TOLERANCE:
                raise NotAchievedException("%s: the hold altitude %.1f m is not the start altitude %u m" %
                                           (what, alt, self.START_ALT))
        if abs(alt_a - alt_b) > 1:
            raise NotAchievedException("%s: the altitude changed in the hold, %.1f m to %.1f m" % (what, alt_a, alt_b))
        if len(self.st["commands"]) != commands:
            raise NotAchievedException("%s: the vehicle sent a gripper command in the hold" % what)


class VortexFaultTests:
    '''mixin for the Copter test suite'''

    def vortex_fault_place_end(self, place):
        '''the clean-up of a payload place test'''
        try:
            if place is not None:
                place.close()
            # a failure in flight leaves the vehicle armed, and the reboot of context_pop would hide the failure
            self.disarm_vehicle(force=True)
        finally:
            self.context_pop()
            self.reboot_sitl()

    # ---- payload place ----

    def VortexPayloadPlaceRelease(self):
        """F-21 (S-91, CR-0015 rules 5 and 6), R6: AUTO payload place with the MAVLink gripper (payload board). A confirmed
        release: the mission goes on. After a touchdown, a release that the board refuses, that it does not answer, or
        that it answers too late (after the 3 s of the gripper): a warning 5 s after the release starts, then the
        aircraft stays on the ground, the mission stops and the aircraft disarms. A failed release in the air: the
        aircraft climbs to the start altitude of the descent and holds in AUTO. A mode change ends the hold, and a return
        to AUTO starts the mission again"""
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        try:
            place = PlaceFlight(self)
            place.connect_board()

            self.start_subtest("(1) a confirmed release: the mission goes on to the next item")
            place.start_flight(accept)
            place.wait("the mission did not go to the next item", 120, accept,
                       lambda: place.current() is not None and place.current()[0] == place.NEXT_ITEM)
            if place.actions() != [RELEASE]:
                raise NotAchievedException("want one release at the board, got %s" % place.st["commands"])
            if not place.seen("Gripper load released") or place.seen("release failed"):
                raise NotAchievedException("the confirmed release gave no 'released' text or gave a failure")
            place.end_flight(accept)

            for (number, what, policy, text) in (
                    (2, "refused", refuse, "Gripper: payload board refused (%u)" % DENIED),
                    (3, "no answer", silent, "Gripper: no answer from payload board %u" % self.VORTEX_PAYLOAD_COMPID),
                    (4, "late answer", late, "Gripper: no answer from payload board %u" % self.VORTEX_PAYLOAD_COMPID)):
                self.start_subtest("(%u) %s, after a touchdown: the aircraft stays on the ground" % (number, what))
                place.start_flight(policy)
                place.wait_failure(what, policy)
                place.check_stays_on_ground(what, policy)
                if not place.seen(text):
                    raise NotAchievedException("%s: no text '%s' of the gripper" % (what, text))

            self.start_subtest("(5) a failed release in the air: climb and hold")
            policy = accept_first_refuse_second
            place.start_release_in_air()
            place.wait_failure("in the air", policy)
            place.check_climbs_and_holds("in the air", policy)
            self.progress("(5) the pilot changes the mode: the hold ends")
            self.change_mode("LOITER")
            place.run(2, policy)
            if place.mode() == place.auto:
                raise NotAchievedException("the mode did not change from the hold")
            self.progress("(5) a return to AUTO: the mission runs again")
            self.change_mode("AUTO")
            place.wait("the mission did not run again after the return to AUTO", 20, policy,
                       lambda: place.current() is not None and place.current()[1] == self.VORTEX_MISSION_STATE_ACTIVE)
            place.end_flight(policy)
        finally:
            self.vortex_fault_place_end(place)

    def VortexFaultPlaceLink(self):
        '''R6: the link to the payload board is not there at the release, or it stops 1 s after the release. The aircraft
        is on the ground: it stays there, the mission stops and the aircraft disarms'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        try:
            place = PlaceFlight(self)

            self.start_subtest("no link to the board since the boot")
            place.start_mission()
            # no wait for an answer is possible: the failure comes at once
            place.wait("no failure with no link", 150, silent,
                       lambda: place.seen("release failed, no link to the payload board"))
            if place.seen("Releasing the gripper"):
                raise NotAchievedException("the place started a release with no link")
            place.check_stays_on_ground("no link", silent)

            self.start_subtest("the link stops 1 s after the release")
            place.connect_board()
            place.start_flight(silent)
            place.wait("the release did not reach the board", 5, silent, lambda: place.actions() == [RELEASE])
            place.run(1, silent)
            place.disconnect_board()
            place.wait_failure("link lost", silent)
            place.check_stays_on_ground("link lost", silent)
        finally:
            self.vortex_fault_place_end(place)

    def VortexFaultPlaceHold(self):
        '''R6, F-24: in the hold after a failed release in the air, the RC link is lost, or the battery gets low. The
        failsafe wins: RTL, a landing at home and a disarm. The mission stays stopped, and the vehicle sends no gripper
        command. A companion with no control does not change this: the vehicle has no segment

        Source: failsafe_radio_on_event() and handle_battery_failsafe() in ArduCopter/events.cpp. FS_OPTIONS 24 has no
        option to continue in AUTO (bit 0). The hold is not a landing (ModeAuto::is_landing()), so FS_OPTIONS bit 3 does
        not act'''
        clear = {"SIM_RC_FAIL": 0, "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V}
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        policy = accept_first_refuse_second
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(self.vortex_fault_battery_params())
            parameters["SIM_BATT_VOLTAGE"] = self.VX_FAULT_BATT_FULL_V
            for (what, fault, text) in (
                    ("RC loss", {"SIM_RC_FAIL": 1}, "Radio Failsafe"),
                    ("low battery", {"SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_LOW_V}, "Battery Failsafe")):
                self.start_subtest("%s in the hold" % what)
                # a new boot for each flight: a battery failsafe has no other reset
                place = PlaceFlight(self, parameters)
                place.connect_board()
                place.start_release_in_air()
                place.wait_failure(what, policy)
                place.check_climbs_and_holds(what, policy)
                commands = len(place.st["commands"])
                self.set_parameters(fault)
                place.wait("%s: no failsafe" % what, 40, policy, lambda: place.seen(text))
                place.wait("%s: no RTL" % what, 10, policy, lambda: place.in_mode("RTL"))
                if place.seen("Continuing"):
                    raise NotAchievedException("%s: the vehicle continued in its mode" % what)
                place.check_mission_stopped(what)
                place.wait("%s: the aircraft did not land and disarm" % what, 180, policy, lambda: not place.armed())
                if len(place.st["commands"]) != commands:
                    raise NotAchievedException("%s: the vehicle sent a gripper command in the RTL" % what)
                self.set_parameters(clear)
                self.change_mode("STABILIZE")
                place.close()
                place = None
        finally:
            self.set_parameters(clear)
            self.vortex_fault_place_end(place)

    def VortexFaultPlaceDelay(self):
        '''F-21: a good release that ends some seconds after the touchdown: with PLDP_DELAY 3, and with a payload board that
        answers 2 s after the command. The aircraft stays on the ground until the board confirms the release. Then it
        climbs to the start altitude, flies the next waypoint, lands there and disarms

        In this time the land detector can detect the landing. The place then ran only its state for a landed
        aircraft, which had no way back to the climb: the aircraft stayed on the ground, and the mission stopped'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        try:
            for (what, delay, policy) in (("a delay of 3 s", 3, accept), ("an answer after 2 s", 0, accept_after_2_s)):
                self.start_subtest(what)
                place = PlaceFlight(self, {"PLDP_DELAY": delay})
                place.connect_board()
                place.start_flight(policy)
                highest = [0]

                def released():
                    # the climb can start with the confirmation: only the
                    # altitude before the text counts
                    if place.seen("Gripper load released"):
                        return True
                    highest[0] = max(highest[0], place.rel_alt())
                    return False
                place.wait("%s: the release was not confirmed" % what, 10, policy, released)
                if highest[0] > 1.5:
                    raise NotAchievedException("%s: the aircraft climbed to %.1f m before the release" % (what, highest[0]))
                place.wait("%s: no climb after the release" % what, 60, policy,
                           lambda: place.rel_alt() >= place.START_ALT - place.ALT_TOLERANCE)
                place.wait("%s: the mission did not go to the next item" % what, 30, policy,
                           lambda: place.current()[0] >= place.NEXT_ITEM)
                place.wait("%s: the mission did not go to the landing" % what, 60, policy,
                           lambda: place.current()[0] >= place.NEXT_ITEM + 1)
                place.wait("%s: the aircraft did not land and disarm" % what, 120, policy, lambda: not place.armed())
                # the waypoint before the landing is 20 m from home
                distance = self.distance_to_home()
                if abs(distance - 20) > 5:
                    raise NotAchievedException("%s: the aircraft landed %.1f m from home, want 20 m" % (what, distance))
                if place.seen("release failed") or place.seen("mission stopped"):
                    raise NotAchievedException("%s: a good release gave a failure" % what)
                if place.actions() != [RELEASE]:
                    raise NotAchievedException("%s: want one release at the board, got %s" % (what, place.st["commands"]))
                self.change_mode("STABILIZE")
                place.close()
                place = None
        finally:
            self.vortex_fault_place_end(place)

    def VortexFaultPlaceManualRelease(self):
        '''R6: the aircraft touches the ground, and a manual release opens the gripper before the place detects the
        touchdown. The place then sends its own release, and the board refuses it. The aircraft is on the ground: it stays
        there. The climb of a failed release is only for an aircraft in the air (VortexPayloadPlaceRelease (5))

        The place kept "no touchdown" from the manual release, and held its altitude. The land detector does not detect a
        landing in that time, so 5 s later the aircraft climbed to the start altitude with a person near it.

        The time between the contact and the detection is about 1 s. So the test has a low speedup, and it uses
        DO_GRIPPER of the station: an RC switch has a debounce time of 0.2 s more. If the release comes too late, the
        test flies again'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        policy = accept_first_refuse_second
        what = "manual release on the ground"
        try:
            # 0.5 is the lowest value: the detection by the thrust takes longer
            place = PlaceFlight(self, {"PLDP_THRESH": 0.5})
            place.connect_board()
            for attempt in (1, 2, 3):
                self.progress("attempt %u" % attempt)
                place.start_mission()
                place.wait("the aircraft did not touch the ground", 150, policy, lambda: place.seen("SIM Hit ground"))
                self.mav.mav.command_long_send(place.sysid, 1, mavutil.mavlink.MAV_CMD_DO_GRIPPER, 0,
                                               1, RELEASE, 0, 0, 0, 0, 0)
                place.wait("no second release at the board", 15, policy, lambda: len(place.st["commands"]) >= 2)
                if place.seen("Manual release"):
                    break
                place.end_flight(policy)
            else:
                raise NotAchievedException("test error: in 3 flights the place detected the touchdown before the release")
            if place.rel_alt() > 1:
                raise NotAchievedException("test error: the release was at %.1f m" % place.rel_alt())
            place.wait_failure(what, policy)
            place.check_stays_on_ground(what, policy, released=1)
        finally:
            self.vortex_fault_place_end(place)

    # ---- a companion segment ----

    def VortexFaultSegmentResume(self):
        '''F-22: the limits of a companion segment (DO_GUIDED_LIMITS, NAV_GUIDED_ENABLE) stay when the pilot selects LOITER
        and then AUTO. The time limit counts from the first start of the segment, and the distance limit is from the
        first start position. The pilot uses the mode switch

        Source: ModeAuto::do_nav_guided_enable() reads the limits at each start of the segment. It keeps the start time and
        the start position if the limits did not change'''
        mav = mavutil.mavlink
        TIME_S = 30
        DISTANCE_M = 40
        SPEED = 2
        (TIME_SEGMENT, DISTANCE_SEGMENT, LAST) = (3, 6, 7)
        VELOCITY_ONLY = 0b110111000111      # ignore the position, the acceleration, the yaw and the yaw rate

        def limits(timeout, distance):
            return self.create_MISSION_ITEM_INT(mav.MAV_CMD_DO_GUIDED_LIMITS, p1=timeout, p4=distance)
        enable = (mav.MAV_CMD_NAV_GUIDED_ENABLE, 0, 0, 20, {"p1": 1})
        self.context_push()
        try:
            self.set_parameters(self.vortex_fault_airframe_params())
            self.set_rc(5, 1800)
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                limits(TIME_S, 0),
                enable,
                # not LOITER_TIME: the helper gives it an absolute altitude
                (mav.MAV_CMD_NAV_WAYPOINT, 0, 0, 20),
                limits(300, DISTANCE_M),
                enable,
                (mav.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 20),
            ])

            def loiter_and_auto(segment):
                self.set_rc(5, 1650)        # FLTMODE5 is LOITER
                self.wait_mode("LOITER", timeout=5)
                self.delay_sim_time(6)
                self.set_rc(5, 1550)        # FLTMODE4 is AUTO
                self.wait_mode("AUTO", timeout=5)
                self.wait_current_waypoint(segment, timeout=5)

            self.start_subtest("the time limit counts from the first start")
            self.wait_current_waypoint(TIME_SEGMENT, timeout=60)
            start = self.get_sim_time()
            self.set_rc(3, 1500)        # LOITER holds the altitude
            self.delay_sim_time(10)
            loiter_and_auto(TIME_SEGMENT)
            # with a new start at the AUTO the end is 16 s later than this
            while self.current_waypoint() == TIME_SEGMENT:
                if self.get_sim_time() - start > TIME_S + 3:
                    raise NotAchievedException("the segment continues after its time limit of %u s" % TIME_S)
            took = self.get_sim_time() - start
            self.progress("the segment ended %.1f s after its first start" % took)
            if took < TIME_S - 2:
                raise NotAchievedException("the segment ended %.1f s after its first start, the limit is %u s" %
                                           (took, TIME_S))
            self.wait_current_waypoint(DISTANCE_SEGMENT, timeout=20)

            self.start_subtest("the distance limit is from the first start position")
            origin = self.sim_location()
            last_send = [0.0]

            def distance():
                """fly north, and return the distance from the start of the segment"""
                now = self.get_sim_time()
                # GUID_TIMEOUT is 3 s: send the velocity each second
                if now - last_send[0] > 1:
                    last_send[0] = now
                    self.mav.mav.set_position_target_local_ned_send(
                        0, 1, 1, mav.MAV_FRAME_LOCAL_NED, VELOCITY_ONLY, 0, 0, 0, SPEED, 0, 0, 0, 0, 0, 0, 0)
                return self.get_distance(self.sim_location(), origin)

            def fly(what, until):
                tstart = self.get_sim_time()
                while not until():
                    if self.get_sim_time_cached() - tstart > 60:
                        raise NotAchievedException("%s: not in 60 s" % what)
            fly("15 m from the start", lambda: distance() > 15)
            loiter_and_auto(DISTANCE_SEGMENT)

            def ended():
                flown = distance()
                if flown > DISTANCE_M + 4:
                    raise NotAchievedException("the segment continues %.1f m from its start, the limit is %u m" %
                                               (flown, DISTANCE_M))
                return self.current_waypoint() == LAST
            fly("the end of the segment", ended)
            flown = self.get_distance(self.sim_location(), origin)
            self.progress("the segment ended %.1f m from its first start" % flown)
            if flown < DISTANCE_M - 2:
                raise NotAchievedException("the segment ended %.1f m from its start, the limit is %u m" % (flown, DISTANCE_M))
            self.assert_mode_is("AUTO")
        finally:
            self.set_rc(5, 1800)
            self.set_rc(3, 1000)
            self.vortex_access_close(mission=True)

    def VortexFaultSegmentFailsafe(self):
        '''R2: an RC loss flies the landing part of the mission (FS_THR_ENABLE 6, DO_LAND_START), and that part has a
        companion segment. The companion has no control in a mission that a failsafe flies, thus nothing flies the
        segment. The vehicle ends the segment at once, continues with the next item, lands and disarms. In AUTO with no
        failsafe the same segment stays active (positive control)

        Source: ModeAuto::verify_nav_guided_enable() and AP_ExternalControl::companion_segment_refused(), which is false
        while the control of the companion is off. This test needs a build with DDS'''
        self.vortex_access_need_dds()
        mav = mavutil.mavlink
        (FAR, SEGMENT, NEXT) = (2, 5, 6)
        ENDED = "Guided segment: ended, failsafe"
        self.context_push()
        self.context_collect("STATUSTEXT")
        clear = {"SIM_RC_FAIL": 0}
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update({
                "AUTO_OPTIONS": 3,
                "FS_THR_ENABLE": 6,
                # the companion has control only while a fence limits the
                # distance. The flight goes to 500 m from home
                "FENCE_ENABLE": 1,
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 1,
                "FENCE_RADIUS": 2000,
                # no companion sends a heartbeat here. The control below
                # ends before the loss action, which is a hold in AUTO
                "DDS_LOSS_ACT": 0,
            })
            self.set_parameters(parameters)
            self.vortex_set_dds_cutoff_channel()
            self.reboot_sitl()
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 800, 0, 20),
                (mav.MAV_CMD_DO_LAND_START, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 100, 0, 20),
                (mav.MAV_CMD_NAV_GUIDED_ENABLE, 0, 0, 20, {"p1": 1}),
                (mav.MAV_CMD_NAV_WAYPOINT, 30, 0, 20),
                (mav.MAV_CMD_NAV_LAND, 30, 0, 0),
            ])

            self.start_subtest("positive control: with no failsafe the segment stays active")
            self.wait_current_waypoint(FAR, timeout=60)
            self.vortex_fault_mark()
            self.set_current_waypoint(SEGMENT)
            # half of the heartbeat time limit of 10 s
            self.delay_sim_time(5)
            self.assert_current_waypoint(SEGMENT)
            self.vortex_fault_assert_no_text(ENDED)
            self.set_current_waypoint(FAR)

            self.start_subtest("in the mission of the failsafe the segment ends at once")
            self.wait_distance_to_home(300, 500, timeout=120)
            self.vortex_fault_mark()
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("AUTO_RTL", timeout=10)
            # 400 m at 10 m/s to the item before the segment
            self.vortex_fault_wait_text(ENDED, 90)
            self.wait_current_waypoint(NEXT, timeout=5)
            self.wait_disarmed(timeout=120)
            distance = self.distance_to_home()
            if abs(distance - 30) > 5:
                raise NotAchievedException("the vehicle landed %.1f m from home, want 30 m" % distance)
        finally:
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.vortex_access_close(mission=True)

    # ---- two faults at the same time ----

    def VortexFaultGPSLossAndBattery(self):
        '''F-24: the GPS is lost and the battery gets low, in each sequence.

        First the GPS: the EKF failsafe gives ALT_HOLD (FS_EKF_ACTION 2, failsafe_ekf_event() in ekf_check.cpp). The low
        battery asks for RTL, but RTL needs a position, so set_mode_RTL_or_land_with_pause() (events.cpp) gives LAND.
        First the battery: RTL. The loss of the GPS then gives ALT_HOLD, because RTL needs a position. The critical
        battery ends that with LAND (BATT_FS_CRT_ACT 1).

        LIMIT: after a low battery and a GPS loss the vehicle holds in ALT_HOLD until the critical stage, until the pilot
        acts, or for 60 s (FS_EKF_HOLD_S). The critical stage comes about 15 s after ALT_HOLD here'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        clear = {"SIM_GPS1_ENABLE": 1, "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V}
        try:
            self.set_parameters(self.vortex_fault_airframe_params())
            self.set_parameters(self.vortex_fault_battery_params())
            self.set_parameters(clear)
            self.reboot_sitl()

            self.start_subtest("the GPS, then the low battery: ALT_HOLD, then LAND")
            self.vortex_fault_fly_away(30, 50)
            self.vortex_fault_mark()
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            self.vortex_fault_wait_text("EKF Failsafe", 60)
            self.wait_mode("ALT_HOLD", timeout=10)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery Failsafe", 40)
            self.wait_mode("LAND", timeout=10)
            alt = self.vortex_fault_true_alt()
            self.vortex_fault_hold(5, "LAND")
            # a failsafe landing waits 4 s, then it descends with 0.5 m/s or more
            self.vortex_fault_wait_lower(alt, 2, 20)
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the low battery, then the GPS, then the critical battery: RTL, ALT_HOLD, LAND")
            self.vortex_fault_fly_away(30, 300)
            self.vortex_fault_mark()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery Failsafe", 40)
            self.wait_mode("RTL", timeout=10)
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            self.vortex_fault_wait_text("EKF Failsafe", 60)
            self.wait_mode("ALT_HOLD", timeout=10)
            self.vortex_fault_hold(3, "ALT_HOLD")
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery 1 is critical", 40)
            self.wait_mode("LAND", timeout=10)
            alt = self.vortex_fault_true_alt()
            self.vortex_fault_wait_lower(alt, 2, 20)
        finally:
            self.set_rc(3, 1000)
            self.set_parameters(clear)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    def vortex_fault_wait_lower(self, start, distance, timeout):
        '''the true altitude becomes distance m less than start'''
        tstart = self.get_sim_time()
        while self.vortex_fault_true_alt() > start - distance:
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("the vehicle does not land: %.1f m, then %.1f m" %
                                           (start, self.vortex_fault_true_alt()))

    def vortex_fault_segment(self, alt=20, wait=True):
        '''fly a mission with a companion segment (NAV_GUIDED_ENABLE) with no time limit: takeoff, segment, RTL. Returns
        when the segment is active, or after the arm if wait is False. In the segment the companion is in control
        (S-116)'''
        mav = mavutil.mavlink
        items = self.vortex_access_items([
            (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, alt),
            (mav.MAV_CMD_NAV_GUIDED_ENABLE, 0, 0, 0),
            (mav.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        (frame, command, _, p2, p3, p4, x, y, z) = items[2]
        items[2] = (frame, command, 1, p2, p3, p4, x, y, z)     # param1 1: enable
        if self.vortex_access_upload(self.mav, items) != mav.MAV_MISSION_ACCEPTED:
            raise NotAchievedException("the upload of the mission with a segment failed")
        self.change_mode("AUTO")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        if wait:
            self.wait_current_waypoint(2, timeout=120)

    def VortexFaultFenceInSegment(self):
        '''F-24, F-19: a fence breach in a companion segment of a mission. The fence action wins: RTL. The companion, which
        was in control, cannot stop it: each mode gets DENIED, and the vehicle returns.

        Source: fence_check() (ArduCopter/fence.cpp) sets RTL with the reason FENCE_BREACHED for FENCE_ACTION 1. The rule
        R2 (AP_ExternalControl::companion_mode_rule()) gives the companion a safety mode only while it is in control or
        in its own safety mode.

        LIMIT: the station sends the velocity of the segment. The companion sends its setpoints over DDS, and this test
        has no DDS. AVOID_ENABLE is 0, as in VortexFaultFence'''
        mav = mavutil.mavlink
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        clear = {"FENCE_ENABLE": 0}
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update({
                "AUTO_OPTIONS": 3,
                "FENCE_ENABLE": 1,
                "FENCE_ACTION": 1,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 100,
                "AVOID_ENABLE": 0,
            })
            companion = self.vortex_access_open(parameters)
            self.wait_ready_to_arm()
            self.vortex_fault_segment()
            self.vortex_access_assert_modes_refused(companion, ["GUIDED", "AUTO", "ALT_HOLD"], "in the segment", commands=())

            self.vortex_fault_mark()
            last_send = [0.0]
            VELOCITY_ONLY = 0b110111000111      # ignore the position, the acceleration, the yaw and the yaw rate

            def fly_out():
                # GUID_TIMEOUT is 3 s: send the velocity each second
                now = self.get_sim_time_cached()
                if now - last_send[0] < 1:
                    return
                last_send[0] = now
                self.mav.mav.set_position_target_local_ned_send(
                    0, 1, 1, mav.MAV_FRAME_LOCAL_NED, VELOCITY_ONLY, 0, 0, 0, 6, 0, 0, 0, 0, 0, 0, 0)
            self.wait_statustext("Circle fence breached", timeout=120, the_function=fly_out, check_context=True)
            self.wait_mode("RTL", timeout=10)
            distance = self.distance_to_home()
            self.vortex_access_assert_modes_refused(companion, self.vortex_access_safety_modes() + ["GUIDED", "AUTO"],
                                                    "in the RTL of the fence")
            self.vortex_access_wait_returns(distance)
        finally:
            self.set_parameters(clear)
            self.vortex_access_close(companion, mission=True)

    def VortexFaultFenceRecovery(self):
        '''F-19 (M-16): a mode change of the companion in a fence breach does not start the manual recovery of the fence.

        The manual recovery stops each fence action for 10 s. It is for a pilot who flies the vehicle back. The case: the
        fence action gives RTL, and the station then selects GUIDED outside the fence. The breach stays, and the
        companion is in control: the mode rule R2 permits a safety mode. With a recovery at each of its mode changes, the
        companion could stop the fence for all time. Positive control: a mode change of the station starts the recovery.

        Source: Copter::set_mode() (ArduCopter/mode.cpp) and AC_Fence::manual_recovery_start(), which gives the text
        only while the breach is there. FENCE_OPTIONS is 0 (the default of Copter): with bit 0 the station cannot leave
        the RTL of the fence, and the case does not occur.

        LIMIT: Plane and Rover have the same condition in their set_mode(), and no test. AVOID_ENABLE is 0, as in
        VortexFaultFence'''
        mav = mavutil.mavlink
        RADIUS_M = 100
        RECOVERY = "Manual recovery started"
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        clear = {"FENCE_ENABLE": 0}
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update({
                "FENCE_ENABLE": 1,
                "FENCE_ACTION": 1,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": RADIUS_M,
                "FENCE_OPTIONS": 0,
                "AVOID_ENABLE": 0,
            })
            companion = self.vortex_access_open(parameters)
            self.wait_ready_to_arm()
            self.vortex_fault_fly_away(20, RADIUS_M - 20)

            VELOCITY_ONLY = 0b110111000111      # ignore the position, the acceleration, the yaw and the yaw rate
            last_send = [0.0]

            def send_velocity(north):
                self.mav.mav.set_position_target_local_ned_send(
                    0, 1, 1, mav.MAV_FRAME_LOCAL_NED, VELOCITY_ONLY, 0, 0, 0, north, 0, 0, 0, 0, 0, 0, 0)

            def fly_out():
                # GUID_TIMEOUT is 3 s: send the velocity each second
                now = self.get_sim_time_cached()
                if now - last_send[0] < 1:
                    return
                last_send[0] = now
                send_velocity(3)

            self.start_subtest("a breach, and GUIDED of the station outside the fence")
            self.vortex_fault_mark()
            self.wait_statustext("Circle fence breached", timeout=60, the_function=fly_out, check_context=True)
            # The RTL must not end the breach: a second breach in the 10 s of
            # the recovery has its action at their end. The smaller circle
            # keeps the breach, and it does not move the next limit
            self.set_parameter("FENCE_RADIUS", RADIUS_M - 40)
            self.wait_mode("RTL", timeout=10)
            self.change_mode("GUIDED")
            # fly out again. The recovery of the station stops the fence
            # action for 10 s. The next fence action comes only 20 m outside
            # the breach
            tstart = self.get_sim_time()
            while self.distance_to_home(use_cached_home=True) < RADIUS_M + 6:
                if self.get_sim_time() - tstart > 60:
                    raise NotAchievedException("the vehicle does not fly out of the fence")
                fly_out()
            send_velocity(0)
            self.wait_groundspeed(0, 0.5, timeout=20)
            # the recovery of the station ends
            self.delay_sim_time(12)
            self.assert_mode_is("GUIDED")
            distance = self.distance_to_home()
            if distance < RADIUS_M + 1:
                raise NotAchievedException("test error: the vehicle is not outside the fence (%.1f m)" % distance)

            self.start_subtest("the companion changes the mode: no recovery")
            self.vortex_access_give_control()
            self.vortex_fault_mark()
            for mode in ("LOITER", "BRAKE", "LOITER"):
                self.vortex_access_assert_mode_accepted(companion, mode, "outside the fence")
            self.delay_sim_time(2)
            self.vortex_fault_assert_no_text(RECOVERY)

            self.start_subtest("positive control: the station changes the mode, and the recovery starts")
            self.vortex_fault_mark()
            self.change_mode("GUIDED")
            self.vortex_fault_wait_text(RECOVERY, 5)
        finally:
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def VortexFaultFenceType(self):
        '''F-24: a change of FENCE_TYPE in flight. A type that is added while the fence is on becomes active. A fence that
        was switched off stays off.

        The vehicle hovers at 25 m, and FENCE_ALT_MAX is 15 m. With the circle fence only, there is no breach. After the
        station adds the ceiling, the breach comes at once, and the vehicle returns and lands. The behaviour proves that the
        fence is active: a parameter that reads back proves nothing.

        Off: by a command or by the RC switch in flight, and by the disarm with FENCE_AUTOENABLE 3. FENCE_TYPE goes
        through 0, and FENCE_AUTOENABLE changes too. The positive control: the same source switches the fence on again,
        and the breach comes.

        LIMIT: the landing with FENCE_AUTOENABLE 1 has no flight here. The unit test proves its rule. AVOID_ENABLE is 0,
        as in VortexFaultFence'''
        ACTIVE = "Max Alt fence now active"
        BREACH = "Max Alt fence breached"
        REFUSED = "Fence is off, new FENCE_TYPE not active"
        FENCE_CHANNEL = 9
        HOVER_ALT = 25
        self.context_push()
        self.context_collect("STATUSTEXT")
        clear = {"FENCE_ENABLE": 0, "FENCE_AUTOENABLE": 0}
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update({
                "RC%u_OPTION" % FENCE_CHANNEL: 11,  # the fence switch
                "FENCE_ACTION": 1,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 100,
                "FENCE_ALT_MAX": 15,
                "AVOID_ENABLE": 0,
            })
            self.set_rc(FENCE_CHANNEL, 1000)
            self.set_parameters(parameters)

            self.start_subtest("the disarm switches the fence off, and a new type does not start it")
            self.set_parameter("FENCE_AUTOENABLE", 3)
            self.change_mode("GUIDED")
            self.wait_ready_to_arm()
            self.vortex_fault_mark()
            self.arm_vehicle()
            self.vortex_fault_wait_text("Circle fence auto-enabled", 10)
            self.assert_fence_enabled()
            self.disarm_vehicle()
            self.vortex_fault_wait_text("Circle fence auto-disabled", 10)
            self.set_parameter("FENCE_TYPE", 3)
            self.delay_sim_time(2)
            self.assert_fence_disabled()
            self.vortex_fault_assert_no_text("now active")
            self.set_parameter("FENCE_AUTOENABLE", 0)

            self.start_subtest("a value out of range is one change, and the fence can go off")
            self.set_parameter("FENCE_ENABLE", 2)
            self.delay_sim_time(1)
            self.assert_fence_enabled()
            self.do_fence_disable()
            self.delay_sim_time(2)
            self.assert_fence_disabled()
            self.vortex_fault_mark()
            STAYS_OFF = "Fence stays off, FENCE_AUTOENABLE changed"
            self.set_parameter("FENCE_AUTOENABLE", -1)
            self.vortex_fault_wait_text(STAYS_OFF, 10)
            self.delay_sim_time(3)
            texts = [t for t in self.vortex_fault_texts() if STAYS_OFF in t]
            if len(texts) != 1:
                raise NotAchievedException("one change of FENCE_AUTOENABLE gave %u texts" % len(texts))
            self.assert_fence_disabled()
            self.set_parameters(clear)
            self.delay_sim_time(1)

            def hover_with_circle_fence():
                self.set_parameters({"FENCE_TYPE": 2, "FENCE_ENABLE": 1})
                self.takeoff(HOVER_ALT, mode="GUIDED")
                self.hover()
                self.assert_fence_enabled()

            def wait_breach_and_return():
                self.vortex_fault_wait_text(BREACH, 10)
                self.wait_mode("RTL", timeout=10)
                self.vortex_fault_wait_lower(alt, 5, 60)

            self.start_subtest("the fence is on: the added ceiling is active")
            hover_with_circle_fence()
            alt = self.vortex_fault_true_alt()
            self.vortex_fault_mark()
            self.vortex_fault_hold(5, "GUIDED", alt_ref=alt, alt_limit=3)
            self.vortex_fault_assert_no_text("breached")
            self.set_parameter("FENCE_TYPE", 3)
            self.vortex_fault_wait_text(ACTIVE, 10)
            wait_breach_and_return()
            self.vortex_fault_end_flight(clear)

            sources = (
                ("a command", self.do_fence_disable, self.do_fence_enable),
                ("the RC switch", lambda: self.set_rc(FENCE_CHANNEL, 1000), lambda: self.set_rc(FENCE_CHANNEL, 2000)),
            )
            for (name, switch_off, switch_on) in sources:
                self.start_subtest("%s switches the fence off, and it stays off" % name)
                # the switch acts on a change of its position
                self.set_rc(FENCE_CHANNEL, 2000)
                hover_with_circle_fence()
                switch_off()
                self.delay_sim_time(2)
                self.assert_fence_disabled()
                alt = self.vortex_fault_true_alt()
                self.vortex_fault_mark()
                self.set_parameter("FENCE_TYPE", 0)
                self.delay_sim_time(1)
                self.set_parameter("FENCE_TYPE", 3)
                self.vortex_fault_wait_text(REFUSED, 10)
                # a write of FENCE_AUTOENABLE does not start it too
                self.set_parameter("FENCE_AUTOENABLE", 3)
                self.vortex_fault_wait_text("Fence stays off, FENCE_AUTOENABLE changed", 10)
                self.vortex_fault_hold(10, "GUIDED", alt_ref=alt, alt_limit=3)
                self.assert_fence_disabled()
                self.vortex_fault_assert_no_text("now active", "breached")
                switch_on()
                wait_breach_and_return()
                self.vortex_fault_end_flight(clear)
        finally:
            self.set_rc(FENCE_CHANNEL, 1000)
            self.set_rc(3, 1000)
            self.set_parameters(clear)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    # ---- a failsafe in a landing ----
    #
    # The rule: with FS_OPTIONS bit 3 (8), a failsafe does not change a landing
    # into a return, a climb or a hold. The function is
    # Copter::landing_continues_in_failsafe() (ArduCopter/events.cpp).
    #
    # The descent: 1.5 m/s (WP_SPD_DN) down to 10 m (LAND_ALT_LOW_M), then
    # 0.5 m/s (LAND_SPD_MS). From 80 m a landing thus takes 47 s + 20 s.

    def vortex_fault_start_landing(self, distance=2, timeout=20):
        '''wait until the landing goes down distance m. Returns the place of the landing'''
        self.vortex_fault_wait_lower(self.vortex_fault_true_alt(), distance, timeout)
        return self.sim_location()

    def vortex_fault_landing_continues(self, place):
        '''the mode is LAND, the vehicle goes 3 m lower, and it stays at its place. A failsafe that changes the mode to
        LAND waits 4 s (LAND_WITH_DELAY_MS), and 3 m take 6 s at 0.5 m/s: 10 s, so the limit is 20 s. A landing holds
        its position within 1 m with no wind, and a return moves with up to 10 m/s: the limit is 3 m'''
        self.wait_mode("LAND", timeout=5)
        self.vortex_fault_wait_lower(self.vortex_fault_true_alt(), 3, 20)
        self.vortex_fault_hold(1, "LAND")
        moved = self.get_distance(self.sim_location(), place)
        self.progress("the landing continues, %.2f m from its start" % moved)
        if moved > 3:
            raise NotAchievedException("the vehicle moved %.1f m in the landing" % moved)

    def VortexFaultLandingFence(self):
        '''F-24: a fence breach in a landing. With FS_OPTIONS bit 3 the landing continues at its place, with each fence
        action. Without bit 3 the fence action comes, as in ArduPilot.

        The vehicle lands 60 m north of home. The circle fence has a radius of 100 m. The station makes it 40 m, so the
        breach is 20 m deep. This is less than the 100 m at which ArduPilot always lands. The cases:
        1. LAND of the station from 80 m, FS_OPTIONS 8 and 10, FENCE_ACTION 1 (RTL), 3 (SmartRTL) and 4 (brake): LAND
           continues. FENCE_ACTION 0: only the breach text comes.
        2. Positive control in the same landing: FS_OPTIONS 2 and FENCE_ACTION 1 give RTL. VortexFaultFence is the
           second control: FS_OPTIONS 24, but GUIDED and not a landing, gives RTL.
        3. A critical battery starts the landing, then the breach comes, with FS_OPTIONS 8. The vehicle lands and disarms
           less than 3 m from the place where the descent started.
        4. The landing item of a mission, with FS_OPTIONS 10: the mode becomes LAND. The station can then select LOITER.

        LIMIT: the breach comes from a parameter, not from a movement. fence_check() (ArduCopter/fence.cpp) gets the same
        new breach. AVOID_ENABLE is 0, as in VortexFaultFence. VortexFaultLandingZone has the
        movement and an exclusion zone'''
        CONTINUES = "Fence Failsafe - Continuing Landing"
        self.context_push()
        self.context_collect("STATUSTEXT")
        clear = {"FENCE_ENABLE": 0, "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V}

        def set_up(options, action):
            self.set_parameters({
                "FS_OPTIONS": options,
                "FENCE_ACTION": action,
                "FENCE_RADIUS": 100,
                "FENCE_ENABLE": 1,
            })

        def breach():
            self.vortex_fault_mark()
            self.set_parameter("FENCE_RADIUS", 40)
            self.vortex_fault_wait_text("Circle fence breached", 10)

        try:
            self.set_parameters(self.vortex_fault_airframe_params())
            self.set_parameters(self.vortex_fault_battery_params())
            self.set_parameters({"FENCE_TYPE": 2, "FENCE_OPTIONS": 0, "AVOID_ENABLE": 0, "AUTO_OPTIONS": 3})
            self.set_parameters(clear)

            self.start_subtest("LAND: the landing continues with each fence action")
            set_up(8, 1)
            self.vortex_fault_fly_away(80, 60)
            self.change_mode("LAND")
            place = self.vortex_fault_start_landing()
            for (options, action) in ((8, 1), (10, 3), (10, 4), (8, 0)):
                self.progress("FS_OPTIONS %u, FENCE_ACTION %u" % (options, action))
                set_up(options, action)
                breach()
                if action == 0:
                    self.vortex_fault_hold(2, "LAND")
                    self.vortex_fault_assert_no_text("Continuing")
                else:
                    self.vortex_fault_wait_text(CONTINUES, 5)
                    self.vortex_fault_landing_continues(place)
                self.set_parameter("FENCE_RADIUS", 100)
                self.vortex_fault_wait_text("Fence breach cleared", 10)

            self.start_subtest("positive control: without bit 3 the breach gives RTL")
            set_up(2, 1)
            breach()
            self.wait_mode("RTL", timeout=10)
            self.vortex_fault_assert_no_text("Continuing")
            self.vortex_fault_end_flight(clear)

            self.start_subtest("a critical battery, then the breach: the landing continues to the ground")
            set_up(8, 1)
            self.vortex_fault_fly_away(30, 60)
            self.vortex_fault_mark()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery 1 is critical", 40)
            self.wait_mode("LAND", timeout=10)
            place = self.vortex_fault_start_landing()
            breach()
            self.vortex_fault_wait_text(CONTINUES, 5)
            self.vortex_fault_landing_continues(place)
            # the guard for the mode ends with its own context
            self.context_push()
            try:
                self.vortex_fault_mode_guard("LAND")
                self.wait_landed_and_disarmed(timeout=180)
            finally:
                self.context_pop()
            moved = self.get_distance(self.sim_location(), place)
            if moved > 3:
                raise NotAchievedException("the vehicle landed %.1f m from the start of its landing" % moved)
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the landing item of a mission: LAND, and the station can select LOITER")
            set_up(10, 1)
            self.set_rc(3, 1000)
            self.wait_ready_to_arm()
            self.upload_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 40),
                (mavutil.mavlink.MAV_CMD_NAV_LAND, 60, 0, 0),
            ])
            self.change_mode("AUTO")
            self.arm_vehicle()
            self.wait_current_waypoint(2, timeout=120)
            place = self.vortex_fault_start_landing(distance=3, timeout=60)
            self.assert_mode_is("AUTO")
            breach()
            self.vortex_fault_wait_text(CONTINUES, 5)
            self.vortex_fault_landing_continues(place)
            self.set_rc(3, 1500)
            self.change_mode("LOITER")
            self.vortex_fault_hold(3, "LOITER")
        finally:
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.disarm_vehicle(force=True)
            self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
            self.context_pop()
            self.reboot_sitl()

    # ---- an exclusion zone between the vehicle and home ----
    #
    # The zone is a rectangle north of home. The start place is 6 m north of
    # the zone, so each straight path from it to home goes through the zone.
    # The fence is off while the vehicle flies out over the zone.

    VX_ZONE_NORTH = 54      # m north of home: the edge at the start place
    VX_ZONE_SOUTH = 24      # m north of home: the edge at home
    VX_ZONE_HALF_WIDTH = 30     # m to the east and to the west
    VX_ZONE_GAP = 6         # m from the start place to the zone
    VX_ZONE_ALT = 40        # m: the altitude at the start place
    VX_ZONE_BREACH = "Polygon fence breached"

    def vortex_fault_zone_upload(self):
        '''upload the exclusion zone. Call it on the ground. Returns home, for vortex_fault_zone_depth()'''
        home = self.home_position_as_mav_location()
        self.upload_fences_from_locations([
            (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                self.offset_location_ne(home, self.VX_ZONE_SOUTH, -self.VX_ZONE_HALF_WIDTH),
                self.offset_location_ne(home, self.VX_ZONE_NORTH, -self.VX_ZONE_HALF_WIDTH),
                self.offset_location_ne(home, self.VX_ZONE_NORTH, self.VX_ZONE_HALF_WIDTH),
                self.offset_location_ne(home, self.VX_ZONE_SOUTH, self.VX_ZONE_HALF_WIDTH),
            ]),
        ])
        return home

    def vortex_fault_zone_depth(self, home):
        '''the distance in m from the true position to the nearest edge line of the zone: positive in the zone, negative
        outside it'''
        here = self.sim_location()
        m_per_deg = 111319.5
        north = (here.lat - home.lat) * m_per_deg
        east = (here.lng - home.lng) * m_per_deg * math.cos(math.radians(home.lat))
        return min(self.VX_ZONE_NORTH - north, north - self.VX_ZONE_SOUTH, self.VX_ZONE_HALF_WIDTH - abs(east))

    def vortex_fault_zone_assert_at_start(self, home):
        '''the vehicle is outside the zone. The gap is 6 m. fly_guided_move_local() stops less than 1 m from its target,
        and the position error of SITL is less than 2 m'''
        depth = self.vortex_fault_zone_depth(home)
        self.progress("the start place is %.1f m from the zone" % -depth)
        if depth > 3 - self.VX_ZONE_GAP:
            raise NotAchievedException("test error: the vehicle is not outside the zone (%.1f m)" % depth)

    def vortex_fault_zone_fly_to_start(self, home):
        '''take off with the fence off, fly to the start place in GUIDED, and switch the fence on. The nose points to the
        north, so the pitch stick (back) moves the vehicle to the zone and to home'''
        self.set_parameter("FENCE_ENABLE", 0)
        self.vortex_fault_fly_away(self.VX_ZONE_ALT, self.VX_ZONE_NORTH + self.VX_ZONE_GAP)
        self.guided_achieve_heading(0)
        self.vortex_fault_zone_assert_at_start(home)
        self.vortex_fault_mark()
        self.set_parameter("FENCE_ENABLE", 1)
        self.delay_sim_time(1)
        self.assert_fence_enabled()
        self.vortex_fault_assert_no_text("breached")

    def vortex_fault_zone_back_to_start(self, home, alt=None):
        '''from the zone back to the start place in GUIDED. The mode change of the station in a breach starts the manual
        recovery of the fence, which ignores each breach for 10 s: wait until it ends'''
        self.vortex_fault_mark()
        self.change_mode("GUIDED")
        recovery = self.get_sim_time()
        if alt is None:
            alt = self.VX_ZONE_ALT
        self.fly_guided_move_local(self.VX_ZONE_NORTH + self.VX_ZONE_GAP, 0, alt, timeout=60)
        self.vortex_fault_wait_text("Fence breach cleared", 10)
        self.wait_groundspeed(0, 1, timeout=30)
        self.guided_achieve_heading(0)
        self.vortex_fault_zone_assert_at_start(home)
        left = recovery + 12 - self.get_sim_time()
        if left > 0:
            self.delay_sim_time(left)

    def vortex_fault_zone_stick_breach(self, home, pwm):
        '''the pilot pulls the pitch stick until the breach comes. The stick stays there. Returns the depth in the zone'''
        self.vortex_fault_zone_assert_at_start(home)
        self.vortex_fault_assert_no_text("breached")
        self.set_rc(2, pwm)
        self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 20)
        depth = self.vortex_fault_zone_depth(home)
        self.progress("the breach came at %.1f m in the zone" % depth)
        return depth

    def VortexFaultLandingZone(self):
        '''F-24: the vehicle moves into an exclusion zone while it lands, with a good battery. With FS_OPTIONS 10 (bit 3)
        the landing continues in the zone, with FENCE_ACTION 4 (brake) and 1 (RTL), and the vehicle disarms there.

        The movement: in LAND the pilot pulls the pitch stick (LAND_REPOSITION 1). LAND ignores the targets of GUIDED, so
        the stick is the one command that moves a landing. Its full deflection gives 1.25 m/s (half of WP_ACC 2.5,
        Mode::land_run_horizontal_control()). The start is 6 m from the zone, and the stick goes back to the middle 5 m
        in the zone: 11 m, about 10 s. The breach text can come 1 m before the edge (the position error) and 4 m after
        it (3 s to read the text and the position).

        The descent from 40 m: 20 s to 10 m, and 20 s more to the ground. The stick phase thus ends in the air.
        The touchdown must be 3 m or more in the zone, and less than 3 m from the place where the stick went back.

        Positive controls, in the same flight with FENCE_ACTION 4:
        1. FS_OPTIONS 10, the same zone and the same stick, but LOITER and not a landing: BRAKE.
        2. FS_OPTIONS 2, LAND and the same movement: BRAKE, and the descent stops.

        AVOID_ENABLE is 0. Else the avoidance stops LOITER at the zone, and control 1 has no breach. In LAND no avoidance
        acts on the stick.

        LIMIT: the zone is one rectangle. The vehicle goes into it less than 10 m deep'''
        CONTINUES = "Fence Failsafe - Continuing Landing"
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameters(self.vortex_fault_airframe_params())
            self.set_parameters({
                "FENCE_ENABLE": 0,
                "FENCE_TYPE": 4,
                "FENCE_OPTIONS": 0,
                "AVOID_ENABLE": 0,
                "LAND_REPOSITION": 1,
                "FS_OPTIONS": 10,
                "FENCE_ACTION": 4,
                # longer than the time in BRAKE of this test
                "FENCE_BRK_WAIT": 300,
            })
            self.wait_ready_to_arm()
            home = self.vortex_fault_zone_upload()
            self.vortex_fault_zone_fly_to_start(home)

            self.start_subtest("positive control: FS_OPTIONS 10, LOITER: the fence action comes")
            self.vortex_fault_mark()
            self.change_mode("LOITER")
            # a quarter of the stick: about 3 m/s at the zone
            self.vortex_fault_zone_stick_breach(home, 1650)
            self.wait_mode("BRAKE", timeout=5)
            self.set_rc(2, 1500)
            self.vortex_fault_assert_no_text("Continuing")

            def land_into_zone(options, action):
                self.vortex_fault_zone_back_to_start(home)
                self.set_parameters({"FS_OPTIONS": options, "FENCE_ACTION": action})
                self.vortex_fault_mark()
                self.change_mode("LAND")
                self.vortex_fault_start_landing()
                depth = self.vortex_fault_zone_stick_breach(home, 2000)
                if depth < -1 or depth > 4:
                    raise NotAchievedException("the breach came at %.1f m in the zone, want -1 m to 4 m" % depth)

            self.start_subtest("positive control: FS_OPTIONS 2, LAND: the fence action comes")
            land_into_zone(2, 4)
            self.wait_mode("BRAKE", timeout=5)
            self.set_rc(2, 1500)
            self.vortex_fault_assert_no_text("Continuing")
            # BRAKE needs about 1 s to stop the 1.5 m/s. A landing goes 3 m lower in the 2 s of the check
            self.delay_sim_time(2)
            self.vortex_fault_hold(2, "BRAKE", alt_ref=self.vortex_fault_true_alt(), alt_limit=1)

            for action in (1, 4):
                self.start_subtest("FS_OPTIONS 10, FENCE_ACTION %u: the landing continues in the zone" % action)
                land_into_zone(10, action)
                self.vortex_fault_wait_text(CONTINUES, 5)
                tstart = self.get_sim_time()
                while self.vortex_fault_zone_depth(home) < 5:
                    if not self.mode_is("LAND", cached=True):
                        raise NotAchievedException("the mode is not LAND in the zone")
                    if self.get_sim_time() - tstart > 20:
                        raise NotAchievedException("the stick does not move the landing")
                self.set_rc(2, 1500)
                place = self.sim_location()
                self.vortex_fault_landing_continues(place)

            # the last landing goes on to the ground. The guard for the mode ends with its own context
            self.context_push()
            try:
                self.vortex_fault_mode_guard("LAND")
                self.wait_landed_and_disarmed(timeout=180)
            finally:
                self.context_pop()
            depth = self.vortex_fault_zone_depth(home)
            moved = self.get_distance(self.sim_location(), place)
            self.progress("the touchdown is %.1f m in the zone, %.1f m from the last stick input" % (depth, moved))
            if depth < 3 or moved > 3:
                raise NotAchievedException("the touchdown is %.1f m in the zone and %.1f m from the last stick input" %
                                           (depth, moved))
        finally:
            self.set_rc(2, 1500)
            self.set_rc(3, 1000)
            self.set_parameter("FENCE_ENABLE", 0)
            self.disarm_vehicle(force=True)
            self.clear_fence()
            self.context_pop()
            self.reboot_sitl()

    def VortexFaultLandingDeadReckoning(self):
        '''F-24: dead reckoning starts in the landing part of RTL, with FS_DR_ENABLE 4 (SmartRTL or land). With FS_OPTIONS
        10 the mode becomes LAND and the descent continues, also after FS_DR_TIMEOUT (30 s): the EKF failsafe stops the
        position control of LAND, and it does not change the mode. Positive control: with FS_OPTIONS 2 the mode becomes
        SMART_RTL. VortexFaultDeadReckoning is the second control: bit 3 is set, but LOITER is not a landing.

        The set-up is the set-up of VortexFaultDeadReckoning (drag values of the SITL model, wind 5 m/s, 60 s to learn
        the wind). RTL starts above home at 70 m, so its landing starts there. The dead reckoning starts about 8 s after
        the GPS loss, at about 55 m. With the pause of 4 s the vehicle is at about 16 m at the timeout.

        LIMIT: the test stops the flight before the touchdown: with no position the vehicle drifts with the wind'''
        CONTINUES = "Dead Reckoning Failsafe - Continuing Landing"
        self.context_push()
        self.context_collect("STATUSTEXT")
        clear = {"SIM_GPS1_ENABLE": 1}
        try:
            self.set_parameters(dict(self.vortex_fault_airframe_params(), **{
                "EK3_DRAG_BCOEF_X": 9.5,
                "EK3_DRAG_BCOEF_Y": 9.5,
                "EK3_DRAG_MCOEF": 0.082,
                "SIM_WIND_DIR": 0,
                "SIM_WIND_SPD": 5,
            }))
            # the drag values need a new start of the EKF
            self.reboot_sitl()
            for (options, continues) in ((10, True), (2, False)):
                self.start_subtest("dead reckoning in the landing of RTL, FS_OPTIONS %u" % options)
                self.set_parameter("FS_OPTIONS", options)
                self.takeoff(70, mode="LOITER")
                self.delay_sim_time(60, reason="the EKF learns the wind from the drag")
                self.change_mode("RTL")
                # RTL_LOIT_TIME is 5 s
                self.vortex_fault_start_landing(distance=3, timeout=40)
                self.vortex_fault_mark()
                self.set_parameter("SIM_GPS1_ENABLE", 0)
                self.vortex_fault_wait_text("Dead Reckoning started", 40)
                if continues:
                    self.vortex_fault_wait_text(CONTINUES, 5)
                    self.wait_mode("LAND", timeout=5)
                    self.vortex_fault_wait_lower(self.vortex_fault_true_alt(), 3, 20)
                    self.vortex_fault_wait_text("EKF Failsafe", 45)
                    self.vortex_fault_hold(2, "LAND")
                    self.vortex_fault_wait_lower(self.vortex_fault_true_alt(), 2, 15)
                    self.assert_mode_is("LAND")
                else:
                    self.wait_mode("SMART_RTL", timeout=10)
                    self.vortex_fault_assert_no_text("Continuing", "SmartRTL Unavailable")
                self.vortex_fault_end_flight(clear)
        finally:
            self.set_rc(3, 1000)
            self.set_parameters(clear)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    def VortexFaultLandingTerrain(self):
        '''F-24: terrain data is missing in the landing item of a mission. With FS_OPTIONS 10 the mode becomes LAND and the
        landing continues. Positive controls in the same flight: the same loss in AUTO, but not in a landing, gives RTL,
        and the same loss in the landing with FS_OPTIONS 2 gives RTL.

        A landing itself uses no terrain altitude. The failsafe comes when an item with a terrain altitude starts:
        ModeAuto::do_nav_wp() calls failsafe_terrain_on_event(). TERRAIN_ENABLE is 0 (the method of the upstream test
        TerrainFailsafe), and the station selects the item 3 in the landing. The mission starts at 60 m, 60 m north.

        LIMIT: the landing part of RTL has no flight here'''
        MISSING = "Failsafe: Terrain"
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.install_terrain_handlers_context()
            self.set_parameters(self.vortex_fault_airframe_params())
            self.set_parameters({"AUTO_OPTIONS": 3, "FS_OPTIONS": 10})
            self.set_rc(3, 1000)
            self.upload_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
                (mavutil.mavlink.MAV_CMD_NAV_LAND, 60, 0, 0),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 120, 0, 0, {
                    "frame": mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
                }),
            ])
            self.change_mode("AUTO")
            self.wait_ready_to_arm(timeout=200)
            self.set_parameter("TERRAIN_ENABLE", 0)
            # the arm check needs the terrain data for the item 3
            self.arm_vehicle(force=True)

            self.start_subtest("FS_OPTIONS 10, in the landing: the landing continues")
            self.wait_current_waypoint(2, timeout=120)
            place = self.vortex_fault_start_landing(distance=3, timeout=60)
            self.assert_mode_is("AUTO")
            self.vortex_fault_mark()
            self.set_current_waypoint(3, check_afterwards=False)
            self.vortex_fault_wait_text(MISSING, 10)
            self.vortex_fault_wait_text("Terrain Failsafe - Continuing Landing", 5)
            self.vortex_fault_landing_continues(place)

            self.start_subtest("positive control: FS_OPTIONS 10, not in a landing: RTL")
            self.vortex_fault_mark()
            # AUTO starts the item 3 again and changes to RTL at once: change_mode() would not see AUTO
            self.send_cmd_do_set_mode("AUTO")
            self.vortex_fault_wait_text(MISSING, 10)
            self.wait_mode("RTL", timeout=10)
            self.vortex_fault_assert_no_text("Continuing")

            self.start_subtest("positive control: FS_OPTIONS 2, in the landing: RTL")
            self.set_parameter("FS_OPTIONS", 2)
            self.set_current_waypoint(2, check_afterwards=False)
            self.change_mode("AUTO")
            self.vortex_fault_start_landing(distance=3, timeout=60)
            self.assert_mode_is("AUTO")
            self.vortex_fault_mark()
            self.set_current_waypoint(3, check_afterwards=False)
            self.vortex_fault_wait_text(MISSING, 10)
            self.wait_mode("RTL", timeout=10)
            self.vortex_fault_assert_no_text("Continuing")
        finally:
            self.disarm_vehicle(force=True)
            self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
            self.context_pop()
            self.reboot_sitl()

    def VortexFaultLandingFailsafes(self):
        '''F-24: the RC link, the station and the battery (low) fail one after the other in one landing. With FS_OPTIONS 10
        each text is "Continuing Landing", and the vehicle continues to go down at its place. Positive control: with
        FS_OPTIONS 2 each failure gives RTL.

        The source: the three functions in ArduCopter/events.cpp. This is the ArduPilot behaviour. VortexFaultRCLoss and
        VortexFaultBattery prove it for FS_OPTIONS 24. The time: 1 s for the RC loss, 5 s for the station
        (FS_GCS_TIMEOUT), 10 s for the battery (BATT_LOW_TIMER), and 3 checks of the descent. The landing starts at 100 m
        and takes 60 s to 10 m and 20 s more to the ground'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        clear = {"SIM_RC_FAIL": 0, "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V}

        def rc_lost():
            self.set_parameter("SIM_RC_FAIL", 1)

        def rc_returns():
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_fault_wait_text("Radio Failsafe Cleared", 20)

        def station_lost():
            # it also makes the simulator slower, so that the test does not lose the station by itself
            self.setGCSfailsafe(1)
            self.set_heartbeat_rate(0)

        def station_returns():
            self.set_heartbeat_rate(self.speedup)
            self.vortex_fault_wait_text("GCS Failsafe Cleared", 60)
            self.setGCSfailsafe(0)

        def battery_low():
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)

        faults = (
            ("Radio Failsafe", rc_lost, rc_returns),
            ("GCS Failsafe", station_lost, station_returns),
            # the battery failsafe has no end in flight, so it is the last
            ("Battery Failsafe", battery_low, None),
        )
        try:
            self.set_parameters(self.vortex_fault_airframe_params())
            self.set_parameters(self.vortex_fault_battery_params())
            self.set_parameters(clear)
            self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
            for (options, continues) in ((10, True), (2, False)):
                self.set_parameter("FS_OPTIONS", options)
                self.vortex_fault_fly_away(100, 100)
                for (text, start, end) in faults:
                    self.start_subtest("%s in LAND, FS_OPTIONS %u" % (text, options))
                    self.change_mode("LAND")
                    place = self.vortex_fault_start_landing()
                    self.vortex_fault_mark()
                    start()
                    self.vortex_fault_wait_text(text, 40)
                    if continues:
                        self.vortex_fault_wait_text(text + " - Continuing Landing", 5)
                        self.vortex_fault_landing_continues(place)
                    else:
                        self.wait_mode("RTL", timeout=10)
                        self.vortex_fault_assert_no_text("Continuing")
                    if end is not None:
                        end()
                self.vortex_fault_end_flight(clear)
        finally:
            self.set_heartbeat_rate(self.speedup)
            self.setGCSfailsafe(0)
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    def VortexFaultFenceMarginText(self):
        '''F-24: the station removes a fence type while the vehicle is in the margin of that fence, with the margin texts on
        (FENCE_OPTIONS bit 2). The text names exactly the fence whose margin breach ends, and the vehicle continues to
        hover. Before the correction the text took names from after the end of the list.

        The numbers: the vehicle hovers at 25 m. FENCE_ALT_MAX is 30 m and FENCE_MARGIN is 10 m, so the margin starts at
        20 m. The circle (100 m) is far away. AVOID_ENABLE is 0, as in VortexFaultFence'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        clear = {"FENCE_ENABLE": 0}
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update({
                "FENCE_ENABLE": 1,
                "FENCE_ACTION": 1,
                "FENCE_TYPE": 3,
                "FENCE_RADIUS": 100,
                "FENCE_ALT_MAX": 30,
                "FENCE_MARGIN": 10,
                "FENCE_OPTIONS": 4,
                "AVOID_ENABLE": 0,
            })
            self.set_parameters(parameters)
            self.takeoff(25, mode="GUIDED")
            self.hover()
            self.vortex_fault_wait_text("Max Alt fence in", 10)

            alt = self.vortex_fault_true_alt()
            self.vortex_fault_mark()
            self.set_parameter("FENCE_TYPE", 2)
            self.vortex_fault_wait_text("cleared margin breach", 10)
            self.vortex_fault_hold(10, "GUIDED", alt_ref=alt, alt_limit=3)
            texts = [t for t in self.vortex_fault_texts() if "cleared margin breach" in t]
            if texts != ["Max Alt fence cleared margin breach"]:
                raise NotAchievedException("the texts for the end of the margin breach are %s" % texts)
            self.vortex_fault_assert_no_text("fence breached")
        finally:
            self.set_rc(3, 1000)
            self.set_parameters(clear)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    def VortexFaultCutOffInReturn(self):
        '''F-19, F-24: the pilot switches the RC cut-off on, then off, while a failsafe returns the vehicle (low battery,
        RTL). The return continues, and the companion changes no mode at any time. The cut-off stops only the companion:
        AP_ExternalControl::refresh_control() holds the vehicle only in a mode of external control. This test needs a
        build with DDS: the cut-off belongs to it'''
        self.vortex_access_need_dds()
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        clear = {"SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V}
        safety = self.vortex_access_safety_modes()
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(self.vortex_fault_battery_params())
            parameters.update(clear)
            companion = self.vortex_access_open(parameters)
            self.vortex_fault_fly_away(20, 300)
            # positive control: before the failsafe the companion has the control
            self.vortex_access_give_control()
            self.vortex_access_assert_mode_accepted(companion, "LOITER", "before the failsafe")
            self.change_mode("GUIDED")
            self.vortex_fault_mark()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery Failsafe", 40)
            self.wait_mode("RTL", timeout=10)
            for (what, pwm) in (("on", 1900), ("off", 1100)):
                self.progress("the cut-off goes %s in the RTL" % what)
                distance = self.distance_to_home()
                self.set_rc(self.VORTEX_CUTOFF_CHANNEL, pwm)
                self.vortex_access_wait_returns(distance, distance=20)
                self.vortex_access_assert_modes_refused(companion, safety, "in the RTL, with the cut-off %s" % what)
            self.wait_disarmed(timeout=180)
        finally:
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1500)
            self.set_parameters(clear)
            self.vortex_access_close(companion)

    def VortexFaultCompanionAndRCLoss(self):
        '''F-19, F-24: the companion and the RC link are lost, in each sequence, in a companion segment of a mission. No
        companion sends a heartbeat over DDS here, so the companion is lost after DDS_HB_TIMEOUT.

        First the companion with the action "hold": the vehicle holds in AUTO. The RC loss then gives RTL. With the action
        "land": the vehicle lands, and the RC loss does not stop the landing (FS_OPTIONS bit 3). First the RC link: RTL,
        and no action of the companion watchdog follows, because the segment ended.

        Source: AP_ExternalControl::update() (the watchdog needs the control), do_loss_action(), and
        failsafe_radio_on_event() in events.cpp. The flight copter_failsafe of Tools/ros2/companion_control_tests has the
        same faults with a real companion in GUIDED. This test needs a build with DDS'''
        self.vortex_access_need_dds()
        self.context_push()
        self.context_collect("STATUSTEXT")
        clear = {"SIM_RC_FAIL": 0}
        HB_TIMEOUT_S = 5
        try:
            self.set_parameters(self.vortex_fault_airframe_params())
            self.set_parameters({
                "AUTO_OPTIONS": 3,
                # the companion has control only while a fence limits the distance
                "FENCE_ENABLE": 1,
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 1,
                "FENCE_RADIUS": 300,
            })
            self.vortex_set_dds_cutoff_channel()

            def start(loss_action, timeout_s):
                self.set_parameters({"DDS_LOSS_ACT": loss_action, "DDS_HB_TIMEOUT": timeout_s * 1000})
                self.reboot_sitl()
                self.wait_ready_to_arm()
                self.vortex_fault_mark()
                self.vortex_fault_segment()

            self.start_subtest("the companion (hold), then the RC link")
            start(0, HB_TIMEOUT_S)
            self.vortex_fault_wait_text("ExtCtrl: companion lost, holding", HB_TIMEOUT_S + 5)
            self.vortex_fault_hold(5, "AUTO", alt_ref=self.vortex_fault_true_alt(), alt_limit=2, dist_limit=3)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe", 20)
            self.wait_mode("RTL", timeout=10)
            self.vortex_fault_assert_no_text("Continuing")
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the companion (land), then the RC link")
            start(2, HB_TIMEOUT_S)
            self.vortex_fault_wait_text("ExtCtrl: companion lost, landing", HB_TIMEOUT_S + 5)
            self.wait_mode("LAND", timeout=5)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe - Continuing Landing", 20)
            alt = self.vortex_fault_true_alt()
            self.vortex_fault_wait_lower(alt, 2, 20)
            self.assert_mode_is("LAND")
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the RC link, then the companion")
            # the largest time limit: the RC loss comes first
            start(2, 10)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe", 15)
            self.wait_mode("RTL", timeout=10)
            # the 10 s of the watchdog end in this time
            self.delay_sim_time(15)
            self.vortex_fault_assert_no_text("companion lost")
            self.assert_mode_is("RTL")
        finally:
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.vortex_access_close(mission=True)

    def VortexFaultCompanionLossWait(self):
        '''owner ruling 2026-12-24: after a companion loss with the action "hold" the vehicle holds for DDS_LOSS_WAIT, and
        then it returns. No companion sends a heartbeat over DDS here, so the companion is lost after DDS_HB_TIMEOUT in the
        segment of the mission. The flights of Tools/ros2/companion_control_tests have a real companion, and the wait in
        GUIDED.

        1. Nobody acts: SmartRTL at the end of the wait, not early and not late. The texts come at the start, 10 s before
           the end and at the return.
        2. A battery failsafe with no action in the wait: RTL on the straight line at once.
        3. The station link stops in the wait. With the option "continue in AUTO" the wait continues. With no option the
           failsafe returns, and the wait does nothing more.
        4. A fence breach in the wait: BRAKE with the wait of the fence. At the end of the companion wait nothing occurs.
        5. The pilot moves the yaw stick, the station selects LOITER, the parameter gets the value 0: no return.
        6. The fence goes off in the segment: the wait starts, and the return follows.

        Source: AP_ExternalControl_LossWait and AP_ExternalControl::update_loss_wait(). This test needs a build with DDS'''
        self.vortex_access_need_dds()
        WAIT_S = 30
        LOST = "ExtCtrl: companion lost, holding, home in %u s" % WAIT_S
        RETURN = "ExtCtrl: companion lost, returning"
        ENDED = "ExtCtrl: wait ended, no return"
        clear = {
            "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
            "FS_GCS_ENABLE": 0,
            "FS_OPTIONS": 0,
            "FENCE_ALT_MAX": 100,
        }
        self.context_push()
        self.context_collect("STATUSTEXT")
        texts = self.vortex_collect_timed_texts()
        try:
            wanted = self.vortex_fault_airframe_params()
            wanted.update(self.vortex_fault_battery_params())
            wanted.update(clear)
            wanted.update({
                "AUTO_OPTIONS": 3,
                # only the wait acts on the battery failsafe
                "BATT_FS_LOW_ACT": 0,
                "BATT_LOW_TIMER": 2,
                # the companion has control only while a fence limits the distance
                "FENCE_ENABLE": 1,
                "FENCE_TYPE": 3,
                "FENCE_ACTION": 4,
                "FENCE_RADIUS": 300,
                # longer than the rest of the companion wait
                "FENCE_BRK_WAIT": WAIT_S + 10,
                "DDS_LOSS_ACT": 0,
                # the station failsafe counts only the heartbeats of this station
                "MAV_GCS_SYSID": self.mav.source_system,
            })
            self.set_parameters(wanted)
            self.vortex_set_dds_cutoff_channel()

            def start(timeout_s=5):
                '''a clean vehicle in the companion segment, 20 m above home'''
                self.set_parameters({"DDS_LOSS_WAIT": WAIT_S, "DDS_HB_TIMEOUT": timeout_s * 1000})
                self.reboot_sitl()
                self.wait_ready_to_arm()
                self.vortex_fault_mark()
                self.vortex_fault_segment()

            def lost():
                start()
                self.vortex_fault_wait_text(LOST, 10)

            def took(first, last):
                '''the vehicle time from the text first to the text last. The two texts have the same path. A text needs less
                than 1 s of vehicle time to come here, and 2 s more are for a slow computer'''
                seconds = self.vortex_fence_wait_time(texts, last) - self.vortex_fence_wait_time(texts, first)
                self.progress("(%s) came %.1f s after (%s)" % (last, seconds, first))
                return seconds

            def assert_at_the_end(first, last):
                seconds = took(first, last)
                if seconds < WAIT_S - 1 or seconds > WAIT_S + 3:
                    raise NotAchievedException("the return came after %.1f s, want %u s" % (seconds, WAIT_S))

            def assert_no_return(mode):
                '''the mode stays for longer than the complete wait'''
                self.vortex_fault_hold(WAIT_S + 5, mode)
                self.vortex_fault_assert_no_text(RETURN)

            self.start_subtest("nobody acts: the return comes at the end of the wait")
            lost()
            self.vortex_fault_hold(WAIT_S - 5, "AUTO", alt_ref=self.vortex_fault_true_alt(), alt_limit=2, dist_limit=3)
            self.vortex_fault_wait_text("ExtCtrl: home in 10 s, select a mode", 1)
            self.vortex_fault_assert_no_text(RETURN)
            self.vortex_fault_wait_text(RETURN, 15)
            self.wait_mode("SMART_RTL", timeout=5)
            assert_at_the_end(LOST, RETURN)
            self.wait_disarmed(timeout=120)

            self.start_subtest("a battery failsafe with no action: the straight return at once")
            lost()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("ExtCtrl: battery low, returning", 10)
            self.wait_mode("RTL", timeout=5)
            if took(LOST, "ExtCtrl: battery low, returning") > WAIT_S / 2:
                raise NotAchievedException("the return with a low battery came too late")
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the station link stops, with the option to continue in AUTO")
            lost()
            self.set_parameters({"FS_OPTIONS": 2, "FS_GCS_ENABLE": 1})
            self.set_heartbeat_rate(0)
            self.vortex_fault_wait_text("GCS Failsafe - Continuing Auto Mode", 15)
            self.vortex_fault_wait_text(RETURN, WAIT_S)
            self.set_heartbeat_rate(1)
            assert_at_the_end(LOST, RETURN)
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the station link stops: the failsafe returns")
            lost()
            self.set_parameters({"FS_OPTIONS": 0, "FS_GCS_ENABLE": 1})
            self.set_heartbeat_rate(0)
            self.vortex_fault_wait_text("GCS Failsafe", 15)
            self.wait_mode("RTL", timeout=5)
            self.set_heartbeat_rate(1)
            self.wait_disarmed(timeout=120)
            self.vortex_fault_assert_no_text(RETURN, "ExtCtrl: home in", "ExtCtrl: wait ended")
            self.set_parameters(clear)

            self.start_subtest("a fence breach: the wait of the fence replaces the wait")
            lost()
            # the vehicle is at 20 m
            self.set_parameter("FENCE_ALT_MAX", 12)
            self.wait_mode("BRAKE", timeout=10)
            self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, WAIT_S + 10), 5)
            assert_no_return("BRAKE")
            self.vortex_fault_assert_no_text("ExtCtrl: home in", "ExtCtrl: wait ended")
            self.vortex_fault_wait_text(self.VX_WAIT_SAME_WAY, 15)
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the pilot moves the yaw stick")
            lost()
            self.set_rc(4, 1700)
            self.vortex_fault_wait_text(ENDED, 10)
            self.set_rc(4, 1500)
            assert_no_return("AUTO")
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the station selects LOITER")
            lost()
            # a middle throttle holds the altitude
            self.set_rc(3, 1500)
            self.change_mode("LOITER")
            assert_no_return("LOITER")
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the parameter gets the value 0 in the wait")
            lost()
            self.set_parameter("DDS_LOSS_WAIT", 0)
            self.vortex_fault_wait_text(ENDED, 5)
            assert_no_return("AUTO")
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the fence goes off in the segment")
            # the time for the station to switch the fence off: 1 s of the computer at speedup 10
            start(timeout_s=10)
            self.do_fence_disable()
            fence_off = "ExtCtrl: fence off, holding, home in %u s" % WAIT_S
            self.vortex_fault_wait_text(fence_off, 15)
            self.vortex_fault_wait_text("ExtCtrl: fence off, returning", WAIT_S + 10)
            assert_at_the_end(fence_off, "ExtCtrl: fence off, returning")
            self.vortex_fault_assert_no_text("companion lost")
            self.vortex_fault_end_flight(clear)
        finally:
            self.set_heartbeat_rate(1)
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.set_rc(4, 1500)
            self.vortex_access_close(mission=True)

    # ---- a companion on DDS that is silent ----

    VX_SILENT = "ExtCtrl: no heartbeat from the companion"
    VX_BACK = "ExtCtrl: companion heartbeat is back"
    VX_SILENT_SPACING_S = 30        # AP_ExternalControl_Silence::TEXT_SPACING_MS
    VX_SILENT_TIMEOUT_S = 5         # DDS_HB_TIMEOUT in these tests
    VX_NO_HEARTBEAT = 0xFFFFFFFF    # DDSL.HbA with no heartbeat since the boot

    def vortex_dds_companion_open(self, agent, parameters=None):
        '''the vehicle with the DDS agent of this test (vortex_dds_agent.py) and with the companion on MAVLink (SERIAL2).
        The companion can get the control: a fence limits the distance. It reboots the vehicle. The agent starts after the
        reboot, so its session is a session of this boot'''
        wanted = self.vortex_fault_airframe_params()
        wanted.update({
            "FENCE_ENABLE": 1,
            "FENCE_TYPE": 2,
            "FENCE_ACTION": 1,
            "FENCE_RADIUS": 300,
            "DDS_LOSS_ACT": 0,
            "DDS_LOSS_WAIT": 0,
            "LOG_DISARMED": 1,
            # the rates of a model with a serial link. The agent is a Python program
            "DDS_IMU_MS": 100,
            "DDS_TIME_MS": 100,
            "DDS_CLK_MS": 100,
        })
        if parameters is not None:
            wanted.update(parameters)
        companion = self.vortex_access_open(wanted)
        # vortex_access_open() sets the largest limit
        self.set_parameter("DDS_HB_TIMEOUT", self.VX_SILENT_TIMEOUT_S * 1000)
        self.vortex_fault_mark()
        agent.start()
        self.vortex_dds_wait(agent.connected, "DDS session", 120)
        return companion

    def vortex_dds_wait(self, condition, what, timeout):
        tstart = self.get_sim_time()
        while not condition():
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("no %s in %u s" % (what, timeout))

    def vortex_dds_assert_texts(self, silent, back):
        '''the number of the two texts since the last mark'''
        texts = self.vortex_fault_texts()
        got = (texts.count(self.VX_SILENT), texts.count(self.VX_BACK))
        if got != (silent, back):
            raise NotAchievedException("%u warnings and %u texts back, want %u and %u: %s" % (got + (silent, back, texts)))

    def vortex_dds_records(self, path):
        '''the DDSL records of a log as (vehicle time in s, record)'''
        dfreader = self.dfreader_for_path(path)
        records = []
        while True:
            m = dfreader.recv_match(type="DDSL")
            if m is None:
                return records
            records.append((m.TimeUS * 1e-6, m))

    def vortex_dds_window(self, records, name, start_s, end_s):
        '''the records of one part of a test. They come at about 1 Hz, and no counter goes back'''
        window = [m for (t, m) in records if start_s <= t <= end_s]
        self.progress("%s: %u records in %.1f s, the last one is %s" %
                      (name, len(window), end_s - start_s, window[-1] if window else None))
        if abs(len(window) - (end_s - start_s)) > 2:
            raise NotAchievedException("%s: %u records in %.1f s" % (name, len(window), end_s - start_s))
        for (a, b) in zip(window, window[1:]):
            if not 0.5e6 < b.TimeUS - a.TimeUS < 1.5e6:
                raise NotAchievedException("%s: the time between two records is wrong: %s, %s" % (name, a, b))
            if b.Loop < a.Loop or b.PrF < a.PrF or b.SnF < a.SnF:
                raise NotAchievedException("%s: a counter went back: %s, %s" % (name, a, b))
        return window

    def VortexFaultCompanionSilent(self):
        '''a companion that does not have the control stops its heartbeat: one warning and no action. The heartbeat comes back:
        one text. The heartbeat comes over DDS, from vortex_dds_agent.py.

        1. The companion stops on the ground: no text while the vehicle is disarmed. The station arms and takes off in
           GUIDED: the warning comes with the arm. The companion did not show itself, so no loss action comes.
        2. The pilot flies in LOITER, and the companion stops: one warning after DDS_HB_TIMEOUT. The mode, the height and
           the position stay, and no second text comes.
        3. The heartbeat comes back and stops again at once: the new warning comes 30 s after the last one, and not earlier.
        4. The station writes a wrong DDS_HB_TIMEOUT in flight, 0 and then 30000: the watchdog is not off. The warning comes
           after the default of 5 s, and not after the 9 s that were there before.
        5. The companion has the control and stops: only the loss action and its text.

        Source: AP_ExternalControl_Silence and AP_ExternalControl::update(). This test needs a build with DDS'''
        self.vortex_access_need_dds()
        TIMEOUT_S = self.VX_SILENT_TIMEOUT_S
        SPACING_S = self.VX_SILENT_SPACING_S
        LOST = "ExtCtrl: companion lost, holding"
        self.context_push()
        self.context_collect("STATUSTEXT")
        texts = self.vortex_collect_timed_texts()
        companion = None
        agent = DDSAgent()
        try:
            companion = self.vortex_dds_companion_open(agent)
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)

            def warnings():
                self.drain_mav()
                return [t for (t, text) in texts if text == self.VX_SILENT]

            def back():
                self.vortex_fault_mark()
                agent.beating = True
                self.vortex_fault_wait_text(self.VX_BACK, 5)

            self.start_subtest("the companion stops on the ground, and the station arms")
            self.wait_ready_to_arm()
            agent.beating = False
            self.vortex_fault_mark()
            self.delay_sim_time(3 * TIMEOUT_S)
            self.vortex_dds_assert_texts(0, 0)
            self.takeoff(20, mode="GUIDED")
            self.vortex_dds_assert_texts(1, 0)
            self.vortex_fault_assert_no_text("companion lost")
            back()

            self.start_subtest("the companion stops while the pilot flies in LOITER")
            self.hover()
            self.change_mode("LOITER")
            # the rate limit of the texts ends
            self.delay_sim_time(SPACING_S)
            self.vortex_fault_mark()
            alt = self.vortex_fault_true_alt()
            loiter_start_s = self.get_sim_time()
            agent.beating = False
            self.vortex_fault_hold(TIMEOUT_S - 2, "LOITER", alt_ref=alt, alt_limit=2, dist_limit=3)
            self.vortex_dds_assert_texts(0, 0)
            self.vortex_fault_wait_text(self.VX_SILENT, 5)
            self.vortex_fault_hold(2 * TIMEOUT_S, "LOITER", alt_ref=alt, alt_limit=2, dist_limit=3)
            self.vortex_dds_assert_texts(1, 0)
            self.vortex_fault_assert_no_text("companion lost")
            loiter_end_s = self.get_sim_time()

            self.start_subtest("the heartbeat comes back and stops again")
            first_s = warnings()[-1]
            back()
            agent.beating = False
            self.vortex_fault_mark()
            self.vortex_fault_wait_text(self.VX_SILENT, SPACING_S)
            spacing = warnings()[-1] - first_s
            self.progress("the second warning came %.1f s after the first one" % spacing)
            if not SPACING_S - 1 < spacing < SPACING_S + 3:
                raise NotAchievedException("the time between two warnings is %.1f s, want %u s" % (spacing, SPACING_S))
            self.vortex_dds_assert_texts(1, 0)
            back()

            for wrong in (0, 30000):
                self.start_subtest("DDS_HB_TIMEOUT %u in flight: the default operates" % wrong)
                self.set_parameter("DDS_HB_TIMEOUT", 9000)
                # the rate limit of the texts ends
                self.delay_sim_time(SPACING_S)
                self.set_parameter("DDS_HB_TIMEOUT", wrong)
                self.vortex_fault_mark()
                agent.beating = False
                self.vortex_fault_hold(TIMEOUT_S - 2, "LOITER")
                self.vortex_dds_assert_texts(0, 0)
                # 5 s after the last heartbeat. The next possible time is 9 s
                self.vortex_fault_wait_text(self.VX_SILENT, 4)
                back()
            self.set_parameter("DDS_HB_TIMEOUT", TIMEOUT_S * 1000)

            self.start_subtest("the companion has the control and stops")
            self.change_mode("GUIDED")
            control_start_s = self.get_sim_time()
            self.delay_sim_time(5)
            control_end_s = self.get_sim_time()
            self.vortex_fault_mark()
            agent.beating = False
            self.vortex_fault_wait_text(LOST, TIMEOUT_S + 5)
            alt = self.vortex_fault_true_alt()
            self.vortex_fault_hold(2 * TIMEOUT_S, "GUIDED", alt_ref=alt, alt_limit=2, dist_limit=3)
            # also when the companion can not have the control any more
            self.change_mode("LOITER")
            self.vortex_fault_hold(2 * TIMEOUT_S, "LOITER")
            agent.beating = True
            self.delay_sim_time(3)
            self.vortex_dds_assert_texts(0, 0)
            if self.vortex_fault_texts().count(LOST) != 1:
                raise NotAchievedException("want one text of the loss action")

            self.start_subtest("the log has the control and the silence")
            records = self.vortex_dds_records(self.current_onboard_log_filepath())
            # the control starts less than 1 s after the mode
            window = self.vortex_dds_window(records, "in control", control_start_s + 1, control_end_s)
            if any(m.Ctl != 1 for m in window):
                raise NotAchievedException("DDSL.Ctl must be 1 while the companion has the control")
            window = self.vortex_dds_window(records, "silent in LOITER", loiter_start_s, loiter_end_s)
            if any(m.Ctl != 0 for m in window) or window[-1].HbA < 2 * TIMEOUT_S * 1000:
                raise NotAchievedException("DDSL.Ctl must be 0, and DDSL.HbA must have the age: %s" % window[-1])
        finally:
            agent.stop()
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def VortexFaultDDSLinkLog(self):
        '''the log record DDSL has the state of the DDS link at 1 Hz, on the ground:

        1. a session with no heartbeat since the boot: the age is 0xFFFFFFFF;
        2. a heartbeat: the age is small. The loops and the sequence numbers go on;
        3. the companion stops: the age goes up with the time, and the session stays;
        4. the agent stops: the record goes on, and the session ends;
        5. DDS_ENABLE 0: no record.

        The heartbeat comes from vortex_dds_agent.py. Source: AP_DDS_Client::write_link_log(). This test needs a build with
        DDS. It does not stop the DDS thread: no command does this'''
        self.vortex_access_need_dds()
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        agent = DDSAgent(beating=False)
        try:
            companion = self.vortex_dds_companion_open(agent)
            parts = {}

            def part(name, seconds):
                self.delay_sim_time(1)
                start_s = self.get_sim_time()
                self.delay_sim_time(seconds)
                parts[name] = (start_s, self.get_sim_time())

            part("no heartbeat", 6)
            agent.beating = True
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            part("a heartbeat", 10)
            agent.beating = False
            part("a silent companion", 10)
            agent.stop()
            # the vehicle finds the loss in 3 s
            self.delay_sim_time(5)
            part("no agent", 15)
            self.vortex_fault_assert_no_text("ExtCtrl:")
            path = self.current_onboard_log_filepath()

            # a reboot ends each link
            companion.close()
            companion = None
            self.set_parameter("DDS_ENABLE", 0)
            self.vortex_fault_mark()
            self.reboot_sitl()
            self.delay_sim_time(10)
            self.vortex_fault_assert_no_text("ExtCtrl:")
            no_dds_path = self.current_onboard_log_filepath()
            if no_dds_path == path:
                raise NotAchievedException("test error: the vehicle has no new log")

            records = self.vortex_dds_records(path)
            got = {name: self.vortex_dds_window(records, name, *times) for (name, times) in parts.items()}

            def check(name, what, condition):
                wrong = [str(m) for m in got[name] if not condition(m)]
                if wrong:
                    raise NotAchievedException("%s: %s: %s" % (name, what, wrong[:3]))

            for (name, connected) in (("no heartbeat", 1), ("a heartbeat", 1), ("a silent companion", 1), ("no agent", 0)):
                check(name, "the state of the session is wrong", lambda m: m.Con == connected)
                check(name, "a disarmed vehicle gives no control", lambda m: m.Ctl == 0)
            check("no heartbeat", "the age must be 0xFFFFFFFF", lambda m: m.HbA == self.VX_NO_HEARTBEAT)
            check("a heartbeat", "the age is too large", lambda m: m.HbA < 2000)
            for name in ("no heartbeat", "a heartbeat", "a silent companion"):
                check(name, "too many messages wait for an acknowledge", lambda m: (m.Snt - m.Ack) & 0xFFFF <= 8)
                for (a, b) in zip(got[name], got[name][1:]):
                    if b.Loop - a.Loop < 10 or a.Snt == b.Snt:
                        raise NotAchievedException("%s: the DDS thread did not go on: %s, %s" % (name, a, b))
            for name in ("a silent companion", "no agent"):
                for (a, b) in zip(got[name], got[name][1:]):
                    if abs((b.HbA - a.HbA) - (b.TimeUS - a.TimeUS) * 0.001) > 50:
                        raise NotAchievedException("%s: the age does not go up with the time: %s, %s" % (name, a, b))
            if got["no agent"][-1].HbA < 25000:
                raise NotAchievedException("the age is too small: %s" % got["no agent"][-1])

            if self.dfreader_for_path(no_dds_path).recv_match(type="PARM") is None:
                raise NotAchievedException("test error: the log with DDS_ENABLE 0 is empty")
            if self.vortex_dds_records(no_dds_path):
                raise NotAchievedException("a DDSL record came with DDS_ENABLE 0")
        finally:
            agent.stop()
            self.vortex_access_close(companion)

    def VortexFaultSilentCompanionMode(self):
        '''a silent companion on DDS keeps its right on MAVLink. It selected LOITER itself, its heartbeat stops, and then it
        selects RTL: accepted, with the class "companion" in VX_MODE. After a person selected LOITER, the same RTL is refused
        and the mode stays (F-19, R2: companion_mode_rule()). The heartbeat comes over DDS, from vortex_dds_agent.py. This
        test needs a build with DDS'''
        self.vortex_access_need_dds()
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        agent = DDSAgent()
        try:
            companion = self.vortex_dds_companion_open(agent)
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            # the return must not end in the first part
            self.vortex_fault_fly_away(20, 150)

            self.start_subtest("LOITER of the companion, a silence, and its RTL")
            self.vortex_access_give_control()
            self.vortex_access_assert_mode_accepted(companion, "LOITER", "with the control")
            self.vortex_fault_mark()
            agent.beating = False
            self.vortex_fault_wait_text(self.VX_SILENT, self.VX_SILENT_TIMEOUT_S + 5)
            self.vortex_fault_hold(5, "LOITER")
            self.vortex_access_assert_mode_accepted(companion, "RTL", "after the silence started")
            value = (COMPANION | self.get_mode_from_mode_mapping("LOITER") << 8 |
                     self.get_mode_from_mode_mapping("RTL") << 16 | RAW_COMPANION_COMMAND << 24)

            def is_mode(m):
                return m.name == "VX_MODE" and m.value == value
            if self.vortex_wait_on(companion, "NAMED_VALUE_INT", 5, is_mode) is None:
                raise NotAchievedException("no VX_MODE=%#010x on the link of the companion" % value)
            self.vortex_dds_assert_texts(1, 0)

            self.start_subtest("LOITER of a person, and the RTL of the companion")
            self.change_mode("LOITER")
            self.vortex_access_assert_modes_refused(companion, ["RTL"], "after a person selected LOITER")
            self.vortex_fault_hold(5, "LOITER")
        finally:
            agent.stop()
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def VortexFaultControlStatus(self):
        '''the control status over DDS, with the fields of the companion interface 6. The companion sends its heartbeat:

        1. the station takes off in GUIDED: the companion loses its control with the reason 12 (a target of the station),
           and the station is the owner of the target. The heartbeat does not give the control back;
        2. the station selects GUIDED again: the companion has the control. The target of the station stays;
        3. a "go to" of the station: the control ends again, with one count, and the vehicle arrives;
        4. a reboot: the number of the boot is different, and it is not 0.

        Source: AP_ExternalControl::note_guided_target() and AP_DDS_Boot_Id. This test needs a build with DDS'''
        self.vortex_access_need_dds()
        OTHER_TARGET = 12
        STATION = 2
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        agent = DDSAgent()
        try:
            companion = self.vortex_dds_companion_open(agent)
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            self.vortex_dds_wait(lambda: agent.status is not None, "control status", 5)

            def wait_status(what, count=None, **wanted):
                '''wait for the values, and for the count of the changes. Return the count'''
                def agrees():
                    agent.check()
                    status = agent.status
                    return status is not None and all(getattr(status, name) == value for (name, value) in wanted.items())
                try:
                    self.vortex_dds_wait(agrees, what, 5)
                except NotAchievedException:
                    raise NotAchievedException("%s: the status is %s, want %s" % (what, agent.status, wanted))
                status = agent.status
                self.progress("%s: %s" % (what, status))
                if count is not None and status.change_count != count:
                    raise NotAchievedException("%s: the change count is %u, want %u" % (what, status.change_count, count))
                return status.change_count

            self.start_subtest("the take-off of the station")
            boot_id = agent.status.boot_id
            wait_status("on the ground", in_control=False, segment=False, segment_limit_ms=0, target_owner=0)
            self.change_mode("GUIDED")
            self.wait_ready_to_arm()
            self.arm_vehicle()
            count = wait_status("armed in GUIDED", in_control=True, target_owner=0)
            self.user_takeoff(alt_min=15)
            wait_status("after the take-off", count + 1, in_control=False, reason=OTHER_TARGET, target_owner=STATION)
            self.delay_sim_time(5)
            wait_status("with the heartbeat", count + 1, in_control=False, reason=OTHER_TARGET, target_owner=STATION)

            self.start_subtest("GUIDED of the station gives the control back")
            self.vortex_access_give_control()
            wait_status("after GUIDED", count + 2, in_control=True, target_owner=STATION)

            self.start_subtest("a target of the station in the control")
            self.fly_guided_move_local(40, 0, 15)
            wait_status("after the target", count + 3, in_control=False, reason=OTHER_TARGET, target_owner=STATION)
            self.vortex_fault_assert_no_text("companion lost")

            self.start_subtest("a reboot gives a different number")
            self.disarm_vehicle(force=True)
            companion.close()
            companion = None
            self.reboot_sitl()
            statuses = []

            def new_boot():
                agent.check()
                # the thread of the agent forgets the status at the start of a session
                status = agent.status
                if status is not None and status.boot_id != boot_id:
                    statuses.append(status)
                return len(statuses) > 0
            # also the time until the session is complete
            self.vortex_dds_wait(new_boot, "different number of the boot", 120)
            self.progress("the number of the boot was %08x, and it is %08x" % (boot_id, statuses[0].boot_id))
            if 0 in (boot_id, statuses[0].boot_id):
                raise NotAchievedException("the number of a boot is 0")
        finally:
            agent.stop()
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def VortexFaultCompanionOwnHold(self):
        '''DDS_LOSS_WAIT in a hold that the companion selected itself, on Copter. VortexCompanionWait has the cases that each
        vehicle type has.

        1. BRAKE of the companion, and its heartbeat stops: the vehicle stays at its place, and it returns at the end of the
           wait. The same with LOITER and a low throttle stick.
        2. A companion that operates stays in BRAKE for longer than the wait, and then it selects RTL itself.
        3. A battery failsafe with no action in the wait: RTL on the straight line at once.
        4. The pilot moves the roll stick in the wait: no return.
        5. The pilot moves the roll stick in LOITER, and then the heartbeat stops: no wait. The text about the silence
           comes.

        Source: AP_ExternalControl_LossWait and AP_ExternalControl_Copter::pilot_moves_vehicle(). This test needs a build
        with DDS'''
        self.vortex_access_need_dds()
        WAIT_S = 20
        SOON_S = self.VX_SILENT_TIMEOUT_S + 5
        LOST = "ExtCtrl: companion lost, holding, home in %u s" % WAIT_S
        RETURN = "ExtCtrl: companion lost, returning"
        ENDED = "ExtCtrl: wait ended, no return"
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        agent = DDSAgent()
        try:
            battery = self.vortex_fault_battery_params()
            battery.update({
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
                # only the wait acts on the battery failsafe
                "BATT_FS_LOW_ACT": 0,
                "BATT_LOW_TIMER": 2,
            })
            self.set_parameters(battery)
            companion = self.vortex_dds_companion_open(agent)
            self.set_parameter("DDS_LOSS_WAIT", WAIT_S)
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            self.vortex_fault_fly_away(20, 100)

            def own_hold(mode):
                agent.beating = True
                self.change_mode("GUIDED")
                # the vehicle stops first, so that the hold has no way
                self.wait_groundspeed(0, 0.5, timeout=30)
                self.vortex_access_assert_mode_accepted(companion, mode, "with the control")
                self.delay_sim_time(2)
                self.vortex_fault_mark()

            def lost(mode):
                own_hold(mode)
                agent.beating = False
                self.vortex_fault_wait_text(LOST, SOON_S)

            self.start_subtest("BRAKE of the companion, and its heartbeat stops")
            lost("BRAKE")
            lost_s = self.get_sim_time()
            self.vortex_fault_hold(WAIT_S - 5, "BRAKE", alt_ref=self.vortex_fault_true_alt(), alt_limit=2, dist_limit=3)
            self.vortex_fault_assert_no_text(RETURN)
            self.vortex_fault_wait_text(RETURN, 15)
            seconds = self.get_sim_time() - lost_s
            self.wait_mode("SMART_RTL", timeout=5)
            # the test reads the two times 1 s late at most, and 2 s more are for a slow computer
            if seconds < WAIT_S - 2 or seconds > WAIT_S + 3:
                raise NotAchievedException("the return came after %.1f s, want %u s" % (seconds, WAIT_S))
            self.vortex_dds_assert_texts(0, 0)

            self.start_subtest("LOITER of the companion with a low throttle stick: the stick is no act of the pilot")
            self.set_rc(3, 1000)
            lost("LOITER")
            self.vortex_fault_hold(WAIT_S - 5, "LOITER", alt_ref=self.vortex_fault_true_alt(), alt_limit=2, dist_limit=3)
            self.vortex_fault_wait_text(RETURN, 15)
            self.wait_mode("SMART_RTL", timeout=5)
            self.set_rc(3, 1500)

            self.start_subtest("a companion that operates selects RTL itself")
            own_hold("BRAKE")
            self.vortex_fault_hold(WAIT_S + 10, "BRAKE")
            self.vortex_fault_assert_no_text("ExtCtrl:")
            self.vortex_access_assert_mode_accepted(companion, "RTL", "in its own BRAKE")

            self.start_subtest("the pilot moves the roll stick in the wait")
            lost("LOITER")
            self.set_rc(1, 1600)
            self.vortex_fault_wait_text(ENDED, 5)
            self.set_rc(1, 1500)
            self.vortex_fault_hold(WAIT_S + 5, "LOITER")
            self.vortex_fault_assert_no_text(RETURN)

            self.start_subtest("the pilot moves the roll stick before the silence")
            own_hold("LOITER")
            # the last warning is older than 30 s: none came in this flight
            self.set_rc(1, 1600)
            self.delay_sim_time(2)
            self.set_rc(1, 1500)
            agent.beating = False
            self.vortex_fault_wait_text(self.VX_SILENT, SOON_S)
            self.vortex_fault_hold(WAIT_S + 5, "LOITER")
            self.vortex_fault_assert_no_text(LOST, RETURN)

            # the last part: a battery failsafe stays until a reboot
            self.start_subtest("a battery failsafe with no action in the wait")
            lost("BRAKE")
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            # half of the wait
            self.vortex_fault_wait_text("ExtCtrl: battery low, returning", WAIT_S / 2)
            self.wait_mode("RTL", timeout=5)
        finally:
            agent.stop()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_FULL_V)
            self.set_rc(1, 1500)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def VortexFaultCompanionPositionBack(self):
        '''owner ruling of 2026-12-25: a lost position stops the wait of DDS_LOSS_WAIT. When the position is good again for
        5 s, and no person acted, the vehicle holds in BRAKE, waits again and returns.

        1. BRAKE of the companion, and its heartbeat stops. The GPS goes off for 10 s with a wind of 5 m/s from the east:
           ALT_HOLD, then BRAKE and a new wait. The heartbeat comes back: the companion cannot select a mode, and the wait
           continues. The GPS goes off a second time: one more new wait, with its full time. Then the return comes. The GPS
           goes off on this return: 5 s after the position is good, the return starts again with no BRAKE and no new wait.
        2. The companion is lost in GUIDED. The pilot moves the roll stick in ALT_HOLD: no return.
        3. The same, and the station selects LOITER when the position is back: no return.
        4. A battery failsafe with no action in ALT_HOLD: RTL on the straight line, with no new wait.

        The numbers: the vehicle is 100 m north of home, and the fence has 300 m. In 25 s the wind moves it up to 125 m to the
        west: 160 m from home. The return has 1 m/s until the EKF failsafe, so that it does not come home before it. The wait
        is 20 s, and a hold of 25 s shows that no return comes. SmartRTL is off after 15 s with no position, so SMART_RTL and
        RTL are correct.

        Source: AP_Vehicle_WaitAgain, ArduCopter/wait_again.cpp and AP_ExternalControl::start_loss_wait_again(). This test
        needs a build with DDS. Vehicle time: about 470 s'''
        self.vortex_access_need_dds()
        WAIT_S = 20
        SOON_S = self.VX_SILENT_TIMEOUT_S + 5
        LOST = "ExtCtrl: companion lost, holding, home in %u s" % WAIT_S
        NO_POSITION = "ExtCtrl: no position, the return waits for it"
        AGAIN = "ExtCtrl: position good, home in %u s, select mode" % WAIT_S
        RETURN = "ExtCtrl: companion lost, returning"
        ENDED = "ExtCtrl: wait ended, no return"
        clear = {"SIM_GPS1_ENABLE": 1, "SIM_WIND_SPD": 0, "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V}
        self.context_push()
        self.context_collect("STATUSTEXT")
        texts = self.vortex_collect_timed_texts()
        companion = None
        agent = DDSAgent()
        try:
            wanted = self.vortex_fault_battery_params()
            wanted.update(clear)
            wanted.update({
                # only the wait acts on the battery failsafe
                "BATT_FS_LOW_ACT": 0,
                "BATT_LOW_TIMER": 2,
                "FS_EKF_ACTION": 2,
            })
            self.set_parameters(wanted)
            companion = self.vortex_dds_companion_open(agent)
            self.set_parameter("DDS_LOSS_WAIT", WAIT_S)
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            self.vortex_fault_fly_away(20, 100)

            def lost(own_hold):
                '''the companion has the control in GUIDED, or it selected BRAKE itself. Then its heartbeat stops'''
                agent.beating = True
                self.change_mode("GUIDED")
                self.wait_groundspeed(0, 0.5, timeout=30)
                self.delay_sim_time(2)
                if own_hold:
                    self.vortex_access_assert_mode_accepted(companion, "BRAKE", "with the control")
                    self.delay_sim_time(2)
                self.vortex_fault_mark()
                agent.beating = False
                self.vortex_fault_wait_text(LOST, SOON_S)

            def no_position():
                self.set_parameter("SIM_GPS1_ENABLE", 0)
                self.vortex_fault_wait_text("EKF Failsafe", 25)
                self.wait_mode("ALT_HOLD", timeout=5)
                self.vortex_fault_wait_text(NO_POSITION, 2)

            def position_back():
                self.set_parameter("SIM_GPS1_ENABLE", 1)
                self.vortex_fault_wait_text("EKF Failsafe Cleared", 60)

            def again():
                position_back()
                self.vortex_fault_wait_text(AGAIN, 10)
                self.wait_mode("BRAKE", timeout=5)
                took = self.vortex_fence_wait_time(texts, AGAIN) - self.vortex_fence_wait_time(texts, "EKF Failsafe Cleared")
                self.progress("the new wait came %.1f s after the end of the EKF failsafe" % took)
                # 5 s, and 2 s for the check at 10 Hz and for a slow computer
                if took < 4 or took > 7:
                    raise NotAchievedException("the new wait came after %.1f s, want 5 s" % took)

            self.start_subtest("wind, a companion that comes back, and a GPS that goes two times")
            lost(True)
            self.set_parameters({"SIM_WIND_DIR": 90, "SIM_WIND_SPD": 5})
            tstart = self.get_sim_time()
            no_position()
            left = tstart + 10 - self.get_sim_time()
            if left > 0:
                self.delay_sim_time(left)
            again()
            self.set_parameter("SIM_WIND_SPD", 0)
            agent.beating = True
            self.vortex_fault_hold(5, "BRAKE")
            self.vortex_access_assert_modes_refused(companion, ["LOITER"], "in the wait after a lost position")
            self.vortex_fault_assert_no_text(ENDED, RETURN)
            self.vortex_fault_mark()
            no_position()
            again()
            self.vortex_fault_hold(WAIT_S - 5, "BRAKE")
            speed = self.get_parameter("WP_SPD")
            self.set_parameter("WP_SPD", 1)
            self.vortex_fault_wait_text(RETURN, 15)
            took = self.vortex_fence_wait_time(texts, RETURN) - self.vortex_fence_wait_time(texts, AGAIN)
            self.progress("the return came %.1f s after the start of the new wait" % took)
            if took < WAIT_S - 1 or took > WAIT_S + 3:
                raise NotAchievedException("the return came after %.1f s, want %u s" % (took, WAIT_S))
            self.vortex_fence_wait_mode_in(["SMART_RTL", "RTL"], 5)

            self.start_subtest("the position is lost on the return")
            self.vortex_fault_mark()
            with self.vortex_fence_wait_mode_guard("SMART_RTL", "ALT_HOLD", "RTL"):
                no_position()
                position_back()
                self.vortex_fault_wait_text(RETURN, 10)
                self.vortex_fence_wait_mode_in(["SMART_RTL", "RTL"], 5)
                took = self.vortex_fence_wait_time(texts, RETURN) - self.vortex_fence_wait_time(texts, "EKF Failsafe Cleared")
                self.progress("the return came %.1f s after the end of the EKF failsafe" % took)
                if took < 4 or took > 7:
                    raise NotAchievedException("the return came after %.1f s, want 5 s" % took)
            self.vortex_fault_assert_no_text(AGAIN)
            self.set_parameter("WP_SPD", speed)

            self.start_subtest("the pilot moves a stick")
            lost(False)
            no_position()
            self.set_rc(1, 1600)
            self.vortex_fault_wait_text(ENDED, 5)
            self.set_rc(1, 1500)
            position_back()
            self.vortex_fault_hold(WAIT_S + 5, "ALT_HOLD")
            self.vortex_fault_assert_no_text(AGAIN, RETURN)

            self.start_subtest("the station selects LOITER")
            lost(False)
            no_position()
            position_back()
            self.change_mode("LOITER")
            self.vortex_fault_wait_text(ENDED, 5)
            self.vortex_fault_hold(WAIT_S + 5, "LOITER")
            self.vortex_fault_assert_no_text(AGAIN, RETURN)

            # the last part: a battery failsafe stays until a reboot
            self.start_subtest("a battery failsafe with no action")
            lost(False)
            no_position()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery 1 is low", 10)
            self.vortex_fault_hold(3, "ALT_HOLD")
            position_back()
            self.vortex_fault_wait_text("ExtCtrl: battery low, returning", 10)
            self.wait_mode("RTL", timeout=5)
            self.vortex_fault_assert_no_text(AGAIN)
        finally:
            agent.stop()
            self.set_parameters(clear)
            self.set_rc(1, 1500)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    # ---- the position topics of DDS ----

    # the topics that need a known estimate
    VX_ESTIMATE_TOPICS = ("pose", "twist", "geopose")

    def vortex_dds_clock(self):
        '''the time of the DDS stamps minus the time since the boot, in s. The stamps are UTC, and an armed vehicle does not
        change its UTC time'''
        m = self.assert_receive_message("SYSTEM_TIME", timeout=5)
        if m.time_unix_usec == 0:
            raise NotAchievedException("test error: the vehicle has no UTC time")
        return m.time_unix_usec * 1e-6 - m.time_boot_ms * 1e-3

    def vortex_dds_around(self, agent, name, stamp):
        '''the last message of a topic before a time, and the first one after it. The time in MAVLink has steps of 1 ms, so
        2 ms are sufficient for the two times of the clock'''
        MARGIN_S = 0.002
        self.vortex_dds_wait(lambda: any(s.stamp > stamp + MARGIN_S for s in agent.samples[name][-3:]), name, 5)
        samples = list(agent.samples[name])
        before = [s for s in samples if s.stamp < stamp - MARGIN_S]
        after = [s for s in samples if s.stamp > stamp + MARGIN_S]
        if not before:
            raise NotAchievedException("no message of %s before the time" % name)
        return (before[-1], after[0])

    def vortex_dds_assert_position(self, agent):
        '''10 times: GLOBAL_POSITION_INT is between the DDS message before it and the DDS message after it.

        The limit of the latitude and the longitude is the resolution of the vehicle, 1e-7 degrees (11 mm). A value of 32
        bits has steps of 3.8e-6 degrees here. The hover moves the vehicle by less than 5 mm between two messages in an arc,
        and the two messages have the straight part of the movement. The altitude has steps of 0.01 m. relative_alt and the
        pose come to the height above home on two ways, so their limit is larger. A velocity changes by less than 0.1 m/s in
        the 34 ms between two messages: this is an acceleration of 3 m/s/s, and the vehicle hovers'''
        clock = self.vortex_dds_clock()
        worst = {}
        for _ in range(10):
            m = self.assert_receive_message("GLOBAL_POSITION_INT", timeout=5)
            stamp = clock + m.time_boot_ms * 1e-3
            wanted = {
                "geopose": ((0, m.lat * 1e-7, 1.01e-7), (1, m.lon * 1e-7, 1.01e-7), (2, m.alt * 1e-3, 0.02)),
                "pose": ((2, m.relative_alt * 1e-3, 0.3),),
                "twist": ((0, m.vy * 0.01, 0.1), (1, m.vx * 0.01, 0.1), (2, m.vz * -0.01, 0.1)),
            }
            for (name, values) in wanted.items():
                (before, after) = self.vortex_dds_around(agent, name, stamp)
                for (i, value, limit) in values:
                    pair = (before.values[i], after.values[i])
                    error = max(min(pair) - value, value - max(pair), 0)
                    worst[(name, i)] = max(worst.get((name, i), 0), error)
                    if error > limit:
                        raise NotAchievedException("%s, value %u: MAVLink has %.9f, DDS has %.9f before and %.9f after it" %
                                                   (name, i, value, pair[0], pair[1]))
        self.progress("the largest differences between DDS and MAVLink: %s" % worst)

    def vortex_dds_distance(self, sample, loc):
        '''the distance in m from a message with a latitude and a longitude to a location'''
        return self.get_distance(mavutil.location(sample.values[0], sample.values[1]), loc)

    def VortexFaultPositionTopics(self):
        '''the topics of the position and the velocity (DDS) send a message only while the vehicle knows the value.

        1. The vehicle starts with no GPS: no message on the four topics, thus no latitude 0. /ap/time continues.
        2. The GPS starts. The EKF examines the GPS for 10 s (NavEKF3_core::calcGpsGoodToAlign()), and then the origin
           starts. The other three topics start when the EKF uses the GPS: it also needs the bias of the gyros
           (readyToUseGPS()), about 36 s after its start. Before this time the AHRS gives the raw position of the GPS, and
           the three topics must stay silent.
        3. In GUIDED each value agrees with GLOBAL_POSITION_INT.
        4. The GPS stops in GUIDED. The EKF gives its position up 7 s after the last GPS data (posRetryTimeNoVel_ms), and
           the three topics stop. They stay silent, also in the constant position mode of the EKF (after 15 s). The
           origin and the time continue. The pilot moves the vehicle away from the place of the loss.
        5. The GPS comes back: the topics start with the place where the vehicle is now, and with no old message.

        The messages come to vortex_dds_agent.py. Source: AP_DDS_Estimate. This test needs a build with DDS'''
        self.vortex_access_need_dds()
        ESTIMATE = self.VX_ESTIMATE_TOPICS
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        agent = DDSAgent()
        try:
            self.start_subtest("no GPS since the boot: no message")
            companion = self.vortex_dds_companion_open(agent, {
                "SIM_GPS1_ENABLE": 0,
                # the vehicle flies about 60 m with no position
                "FENCE_RADIUS": 1000,
            })
            # the EKF starts in the first seconds. /ap/time comes 10 times in a second
            time_count = agent.time_count
            self.delay_sim_time(15)
            if agent.time_count - time_count < 100:
                raise NotAchievedException("test error: only %u messages of /ap/time" % (agent.time_count - time_count))
            flags = self.assert_receive_message("EKF_STATUS_REPORT", timeout=5).flags
            if not flags & mavutil.mavlink.ESTIMATOR_ATTITUDE:
                raise NotAchievedException("test error: the EKF did not start")
            if any(agent.counts().values()):
                raise NotAchievedException("messages came with no position: %s" % agent.counts())

            self.start_subtest("the GPS starts: the topics wait for the EKF")
            place = self.sim_location()
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.assert_receive_message("GPS_RAW_INT", timeout=30, condition="GPS_RAW_INT.fix_type>=3")
            fix_s = self.get_sim_time()
            self.vortex_dds_wait(lambda: any(agent.counts().values()), "first message", 90)
            wait_s = self.get_sim_time() - fix_s
            self.progress("the first message came %.1f s after the 3D fix: %s" % (wait_s, agent.counts()))
            # the EKF examines the GPS for 10 s. Half of it is far from this and from 0
            if wait_s < 5:
                raise NotAchievedException("a message came %.1f s after the 3D fix: the EKF did not use the GPS" % wait_s)
            self.vortex_dds_wait(lambda: any(agent.counts()[name] for name in ESTIMATE), "position or velocity", 60)
            # The text and the message have different links: 2 s are more than the difference
            self.vortex_fault_wait_text("is using GPS", 2)
            # the origin comes 1 time in a second
            self.vortex_dds_wait(lambda: all(agent.counts().values()), "message on each topic", 5)

            self.start_subtest("GUIDED: the values agree with MAVLink")
            self.takeoff(20, mode="GUIDED")
            self.hover()
            self.delay_sim_time(5, reason="the vehicle holds its position")
            self.vortex_dds_assert_position(agent)

            self.start_subtest("the GPS stops in GUIDED: the topics stop")
            clock = self.vortex_dds_clock()
            off = clock + self.get_sim_time()
            self.vortex_fault_mark()
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            self.vortex_fault_wait_text("EKF Failsafe", 30)
            self.wait_mode("ALT_HOLD", timeout=10)
            lost_place = self.sim_location()
            last = {}
            for name in ESTIMATE:
                last[name] = agent.samples[name][-1].stamp
                self.progress("the last message of %s came %.2f s after the GPS stopped" % (name, last[name] - off))
                # 7 s, and the time of the parameter and of the last GPS data (less than 1 s). Before 5.5 s the flight code
                # still uses the position. The EKF failsafe comes 1 s after the loss, so 10 s is later than all of them
                if not 5.5 < last[name] - off < 10:
                    raise NotAchievedException("%s stopped %.2f s after the GPS, want about 7 s" % (name, last[name] - off))
            counts = agent.counts()
            time_count = agent.time_count
            # 11 degrees for 12 s, then level for 6 s. With the air drag of SITL the vehicle moves about 60 m with 6 m/s or
            # less, and at the end it has less than 1 m/s (calculated)
            self.set_rc(2, 1300)
            self.delay_sim_time(12)
            self.set_rc(2, 1500)
            self.delay_sim_time(6)
            silent = agent.counts()
            if any(silent[name] != counts[name] for name in ESTIMATE):
                raise NotAchievedException("messages came with no position: %s, then %s" % (counts, silent))
            # 18 s: 18 messages of the origin and 180 of the time
            if silent["origin"] - counts["origin"] < 12 or agent.time_count - time_count < 120:
                raise NotAchievedException("the origin and the time must continue")
            moved = self.get_distance(self.sim_location(), lost_place)
            if moved < 25:
                raise NotAchievedException("test error: the vehicle moved only %.1f m" % moved)

            self.start_subtest("the GPS comes back: the topics start again")
            on = clock + self.get_sim_time()
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.vortex_dds_wait(lambda: agent.counts()["geopose"] > silent["geopose"], "geopose", 90)
            here = self.sim_location()
            first = agent.samples["geopose"][silent["geopose"]]
            distance = self.vortex_dds_distance(first, here)
            self.progress("the first position came %.1f s after the GPS, %.1f m from the true place. The movement: %.1f m" %
                          (first.stamp - on, distance, moved))
            # the vehicle moves with less than 5 m/s, and the test sees the message after less than 1 s. The GPS of SITL has
            # an error of less than 1 m. The place of the loss is 25 m away or more
            if distance > 10:
                raise NotAchievedException("the first position is %.1f m from the true place" % distance)
            self.vortex_dds_wait(lambda: all(agent.counts()[name] > silent[name] for name in ESTIMATE), "each topic", 5)
            for name in ESTIMATE:
                if agent.samples[name][silent[name]].stamp < on:
                    raise NotAchievedException("%s started with an old message" % name)
            self.wait_ekf_happy(timeout=30)
            self.delay_sim_time(5, reason="the EKF settles")
            self.vortex_dds_assert_position(agent)

            self.start_subtest("each message of this flight")
            if agent.sessions != 1:
                raise NotAchievedException("test error: %u DDS sessions, want 1" % agent.sessions)
            for (name, limit) in (("geopose", 500), ("origin", 5)):
                # the origin is the first position of the EKF. The flight stays in 500 m
                worst = max(self.vortex_dds_distance(s, place) for s in agent.samples[name])
                self.progress("%s: the largest distance from the start is %.1f m" % (name, worst))
                if worst > limit:
                    raise NotAchievedException("%s has a place %.1f m from the start" % (name, worst))
            for (name, samples) in agent.samples.items():
                if any(b.stamp <= a.stamp for (a, b) in zip(samples, samples[1:])):
                    raise NotAchievedException("the time of %s went back" % name)
        finally:
            agent.stop()
            self.set_rc(2, 1500)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def VortexFaultHomeAndOrigin(self):
        '''the pose topic is relative to home, and the position target of the companion is relative to the EKF origin.

        The station moves home 50 m to the north in flight. /ap/pose/filtered changes by 50 m, and LOCAL_POSITION_NED and
        /ap/gps_global_origin/filtered do not. Then the companion sends one position target on /ap/cmd_traj. The vehicle
        flies to this place from the origin, not from home. Source: AP_DDS_Client::update_topic() and
        AP_DDS_External_Control::handle_trajectory(). This test needs a build with DDS'''
        self.vortex_access_need_dds()
        mav = mavutil.mavlink
        HOME_NORTH_M = 50
        (NORTH_M, EAST_M, UP_M) = (30, 10, 20)
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        agent = DDSAgent()
        try:
            companion = self.vortex_dds_companion_open(agent)
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            self.takeoff(UP_M, mode="GUIDED")
            self.hover()
            self.delay_sim_time(5, reason="the vehicle holds its position")

            def positions():
                '''(north, east) from the origin (MAVLink), and (north, east) of the pose topic at the same time'''
                clock = self.vortex_dds_clock()
                m = self.assert_receive_message("LOCAL_POSITION_NED", timeout=5)
                (_, pose) = self.vortex_dds_around(agent, "pose", clock + m.time_boot_ms * 1e-3)
                self.progress("from the EKF origin: north %.2f m, east %.2f m. /ap/pose/filtered: north %.2f m, east %.2f m" %
                              (m.x, m.y, pose.values[1], pose.values[0]))
                return ((m.x, m.y), (pose.values[1], pose.values[0]))

            def assert_offset(where, home_north):
                (local, pose) = positions()
                # home is at the origin at the start, with the movement of the EKF before the arm: less than 0.5 m. The
                # vehicle moves with less than 2 m/s for 34 ms
                if abs(local[0] - pose[0] - home_north) > 2 or abs(local[1] - pose[1]) > 2:
                    raise NotAchievedException("%s: the pose is not relative to home: %s and %s" % (where, local, pose))

            assert_offset("home at the origin", 0)
            origin = agent.samples["origin"][-1].values

            self.start_subtest("the station moves home")
            old_home = self.home_position_as_mav_location()
            new_home = self.offset_location_ne(mavutil.location(origin[0], origin[1], old_home.alt), HOME_NORTH_M, 0)
            self.run_cmd_int(mav.MAV_CMD_DO_SET_HOME, x=int(new_home.lat * 1e7), y=int(new_home.lng * 1e7), z=old_home.alt)
            self.delay_sim_time(2)
            assert_offset("home %u m to the north" % HOME_NORTH_M, HOME_NORTH_M)
            if agent.samples["origin"][-1].values[:2] != origin[:2]:
                raise NotAchievedException("the origin moved with home")

            self.start_subtest("a position target of the companion")
            # the take-off of the station ended the control of the companion
            self.vortex_access_give_control()
            try:
                self.vortex_dds_wait(lambda: agent.status is not None and agent.status.in_control, "control", 5)
            except NotAchievedException:
                raise NotAchievedException("test error: the companion has no control: %s" % (agent.status,))
            agent.send_position_target(NORTH_M, EAST_M, -UP_M)

            def distance():
                m = self.assert_receive_message("LOCAL_POSITION_NED", timeout=5)
                return math.hypot(m.x - NORTH_M, m.y - EAST_M)
            # 32 m. With the target from home the vehicle would go to 80 m north, 50 m away
            self.vortex_dds_wait(lambda: distance() < 1, "arrival at the target from the EKF origin", 60)
            self.vortex_fault_hold(5, "GUIDED", dist_limit=3)
            assert_offset("at the target", HOME_NORTH_M)
            if distance() > 2:
                raise NotAchievedException("the vehicle did not stay at the target from the EKF origin")
        finally:
            agent.stop()
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    # ---- the list for arducopter.py ----

    # the reasons of the skips. A run of a test by its name ignores them
    VORTEX_FAULT_DISABLED = {
        "VortexFaultSegmentFailsafe": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCutOffInReturn": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCompanionAndRCLoss": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCompanionLossWait": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCompanionSilent": "runs in test dds (needs --enable-DDS)",
        "VortexFaultDDSLinkLog": "runs in test dds (needs --enable-DDS)",
        "VortexFaultSilentCompanionMode": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCompanionOwnHold": "runs in test dds (needs --enable-DDS)",
        "VortexFaultControlStatus": "runs in test dds (needs --enable-DDS)",
        "VortexFaultPositionTopics": "runs in test dds (needs --enable-DDS)",
        "VortexFaultHomeAndOrigin": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCompanionPositionBack": "runs in test dds (needs --enable-DDS)",
    }

    def vortex_fault_tests_copter(self):
        '''the tests with a time or a distance in flight run slower, see vortex_access_tests_copter()'''
        return [
            self.VortexPayloadPlaceRelease,
            self.VortexFaultPlaceLink,
            self.VortexFaultPlaceHold,
            self.VortexFaultPlaceDelay,
            Test(self.VortexFaultPlaceManualRelease, speedup=2),
            Test(self.VortexFaultSegmentResume, speedup=10),
            Test(self.VortexFaultSegmentFailsafe, speedup=20),
            self.VortexFaultGPSLossAndBattery,
            Test(self.VortexFaultFenceInSegment, speedup=20),
            Test(self.VortexFaultFenceRecovery, speedup=10),
            Test(self.VortexFaultFenceType, speedup=20),
            Test(self.VortexFaultFenceMarginText, speedup=20),
            # a landing is a fixed time in flight: the checks must fit in it
            Test(self.VortexFaultLandingFence, speedup=8),
            Test(self.VortexFaultLandingZone, speedup=8),
            Test(self.VortexFaultLandingDeadReckoning, speedup=8),
            Test(self.VortexFaultLandingTerrain, speedup=8),
            Test(self.VortexFaultLandingFailsafes, speedup=8),
            Test(self.VortexFaultCutOffInReturn, speedup=20),
            Test(self.VortexFaultCompanionAndRCLoss, speedup=10),
            # the wait has a time: a text must not come late in vehicle time
            Test(self.VortexFaultCompanionLossWait, speedup=10),
            # the DDS session ends after 1.5 s of vehicle time with no answer of the agent of the test
            # A pause of the computer of 0.4 s was measured in the CI, so the speedup is 2
            Test(self.VortexFaultCompanionSilent, speedup=2),
            Test(self.VortexFaultDDSLinkLog, speedup=2),
            Test(self.VortexFaultSilentCompanionMode, speedup=2),
            Test(self.VortexFaultCompanionOwnHold, speedup=2),
            Test(self.VortexFaultControlStatus, speedup=2),
            Test(self.VortexFaultPositionTopics, speedup=2),
            Test(self.VortexFaultHomeAndOrigin, speedup=2),
            Test(self.VortexFaultCompanionPositionBack, speedup=2),
        ]


class VortexFaultPlaneTests:
    '''mixin for the Plane test suite'''

    def VortexFaultPlaneFenceType(self):
        '''F-24: the station adds the ceiling to the default FENCE_TYPE of Plane (4, the polygon) in flight. The plane then
        climbs through the ceiling: the breach comes, and the fence action (RTL) takes the plane below the ceiling again.

        The sources: AC_Fence::update_type() and Plane::fence_check(). RTL_ALTITUDE is 60 m, and the ceiling is 100 m.
        The circle fence becomes active too: its radius is larger than the flight'''
        CEILING_M = 100
        mav = mavutil.mavlink
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            # the test needs the default type
            self.assert_parameter_value("FENCE_TYPE", 4)
            self.set_parameters({
                "FENCE_ACTION": 1,
                "FENCE_ALT_MAX": CEILING_M,
                "FENCE_RADIUS": 5000,
                "RTL_ALTITUDE": 60,
            })
            self.wait_ready_to_arm()
            home = self.home_position_as_mav_location()
            self.upload_fences_from_locations([
                (mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, [
                    self.offset_location_ne(home, -5000, -5000),
                    self.offset_location_ne(home, -5000, 5000),
                    self.offset_location_ne(home, 5000, 5000),
                    self.offset_location_ne(home, 5000, -5000),
                ]),
            ])
            self.set_parameter("FENCE_ENABLE", 1)
            self.takeoff(50, mode="TAKEOFF", timeout=60)
            self.assert_fence_enabled()

            self.context_clear_collection("STATUSTEXT")
            self.set_parameter("FENCE_TYPE", 7)
            self.wait_statustext("Max Alt and Circle fences now active", timeout=10, check_context=True)
            self.assert_mode_is("TAKEOFF")
            if self.statustext_in_collections("breached"):
                raise NotAchievedException("a breach came below the ceiling")

            self.change_mode("FBWA")
            self.set_rc_from_map({
                2: 1000,
                3: 2000,
            })
            self.wait_statustext("Max Alt fence breached", timeout=60, check_context=True)
            alt = self.get_altitude(relative=True)
            self.wait_mode("RTL", timeout=10)
            self.set_rc_from_map({
                2: 1500,
                3: 1500,
            })
            # the climb is less than 15 m/s, and the plane examines the fence 3 times each second
            if alt < CEILING_M - 5 or alt > CEILING_M + 40:
                raise NotAchievedException("the breach came at %.1f m, want about %u m" % (alt, CEILING_M))
            self.wait_altitude(45, CEILING_M - 10, relative=True, timeout=120)
            self.assert_mode_is("RTL")
            # in the fence recovery Plane sends no text for the end of the breach
            self.assert_fence_sys_status(True, True, True)
        finally:
            self.set_rc_from_map({
                2: 1500,
                3: 1000,
            })
            self.set_parameter("FENCE_ENABLE", 0)
            self.disarm_vehicle(force=True)
            self.clear_fence()
            self.context_pop()
            self.reboot_sitl()

    def VortexFaultPlaneHeadingEnds(self):
        '''a new position target ends a heading of the station (GUIDED_CHANGE_HEADING). No companion flies here.

        1. A course to the north, and then a breach of the circle fence with FENCE_ACTION 6 (GUIDED): the aircraft flies to
           its return point (home), and not on the course.
        2. A course to the east, and then a "go to" 600 m to the west: the aircraft goes there.

        The companion flight quadplane_fw has a target of the companion and the loss of the companion after a heading.
        Source: Plane::set_guided_WP()'''
        mav = mavutil.mavlink
        RADIUS_M = 600
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameters({
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 6,
                "FENCE_RADIUS": RADIUS_M,
                "FENCE_RET_ALT": 60,
                "FENCE_RET_RALLY": 0,
                "FENCE_OPTIONS": 0,
            })
            self.wait_ready_to_arm()
            home = self.home_position_as_mav_location()
            self.set_parameter("FENCE_ENABLE", 1)
            self.takeoff(60, mode="TAKEOFF", timeout=60)

            def course(heading_deg):
                self.run_cmd_int(
                    mav.MAV_CMD_GUIDED_CHANGE_HEADING,
                    p1=mav.HEADING_TYPE_COURSE_OVER_GROUND,
                    p2=heading_deg,
                    p3=10,      # the largest acceleration in the turn, m/s/s
                )

            self.start_subtest("a breach of the fence on the course")
            self.change_mode("GUIDED")
            course(0)
            self.wait_statustext("Circle fence breached", timeout=120, check_context=True)
            distance = self.distance_to_home()
            self.progress("the breach came %.0f m from home" % distance)
            # the aircraft flies 22 m/s, and the test sees the breach some seconds late
            if distance < RADIUS_M - 20 or distance > RADIUS_M + 150:
                raise NotAchievedException("the breach came %.0f m from home, want %u m" % (distance, RADIUS_M))
            # On the course the aircraft goes 2 km in this time. The return needs 40 s, and its circle is less than 100 m
            self.wait_distance_to_home(0, 200, timeout=90)
            self.assert_mode_is("GUIDED")

            self.start_subtest("a new position target after a course")
            self.do_fence_disable()
            # the end of the fence action can change the mode
            self.delay_sim_time(2)
            self.change_mode("LOITER")
            self.change_mode("GUIDED")
            course(90)
            # the aircraft flies the course: 300 m east of home
            tstart = self.get_sim_time()
            while self.get_distance(self.offset_location_ne(home, 0, -1000), self.mav.location()) < 1300:
                if self.get_sim_time() - tstart > 90:
                    raise NotAchievedException("the aircraft does not fly the course to the east")
            goal = self.offset_location_ne(home, 0, -600)
            self.run_cmd_int(
                mav.MAV_CMD_DO_REPOSITION,
                p1=-1,      # the default speed
                p2=0,       # no mode change
                p5=int(goal.lat * 1e7),
                p6=int(goal.lng * 1e7),
                p7=60,
                frame=mav.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            )
            # 900 m at 22 m/s are 41 s, and the circle has a radius of 60 m
            self.wait_distance_to_location(goal, 0, 150, timeout=90)
            self.assert_mode_is("GUIDED")
        finally:
            self.set_parameter("FENCE_ENABLE", 0)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    def vortex_fault_tests_plane(self):
        return [
            Test(self.VortexFaultPlaneHeadingEnds, speedup=20),
            Test(self.VortexFaultPlaneFenceType, speedup=20),
        ]
