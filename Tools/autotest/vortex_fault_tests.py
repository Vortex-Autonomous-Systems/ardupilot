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

        ModeAuto::init() cleared the limits, and the mission starts only the NAV item again, not the DO item with the
        limits. So after a LOITER the segment had no end'''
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
                # a DO item runs together with the NAV item before it: with
                # no NAV item here the second limits replace the first ones
                # (not LOITER_TIME: the helper gives it an absolute altitude)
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
                # no companion sends a heartbeat here: a loss action
                # (hold in AUTO) must not come in the control
                "DDS_LOSS_ACT": 0,
                "DDS_HB_TIMEOUT": 30000,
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
            self.delay_sim_time(10)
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

        LIMIT: after a low battery and a GPS loss the vehicle holds in ALT_HOLD until the critical stage, or until the
        pilot acts. This is the result of FS_EKF_ACTION 2, and the test shows it'''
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
            self.wait_mode("RTL", timeout=10)
            self.change_mode("GUIDED")
            # the RTL can be back inside the fence: fly out again. The
            # recovery of the station stops the fence action for 10 s. The
            # next fence action comes only 20 m outside the breach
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
            # a long time limit: the RC loss comes first
            start(2, 20)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe", 15)
            self.wait_mode("RTL", timeout=10)
            # the 20 s of the watchdog end in this time
            self.delay_sim_time(25)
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
            # the time for the station to switch the fence off at speedup 20
            start(timeout_s=20)
            self.do_fence_disable()
            fence_off = "ExtCtrl: fence off, holding, home in %u s" % WAIT_S
            self.vortex_fault_wait_text(fence_off, 25)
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

    # ---- the list for arducopter.py ----

    # the reasons of the skips. A run of a test by its name ignores them
    VORTEX_FAULT_DISABLED = {
        "VortexFaultSegmentFailsafe": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCutOffInReturn": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCompanionAndRCLoss": "runs in test dds (needs --enable-DDS)",
        "VortexFaultCompanionLossWait": "runs in test dds (needs --enable-DDS)",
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
            Test(self.VortexFaultCompanionAndRCLoss, speedup=20),
            # the wait has a time: a text must not come late in vehicle time
            Test(self.VortexFaultCompanionLossWait, speedup=10),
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

    def vortex_fault_tests_plane(self):
        return [
            Test(self.VortexFaultPlaneFenceType, speedup=20),
        ]
