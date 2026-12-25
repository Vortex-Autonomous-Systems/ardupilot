'''
Tests of the rules of the companion in a state of the vehicle: on the ground
in a mission, in motion, and at a change of the mission, the rally points or
the fence (Vortex F-18, F-19, owner rulings R1 to R4 of 2026-12-23).

The vehicle test suites use the class VortexCompanionRuleTests as a mixin. The tests
use the helpers vortex_access_* of vortex_access_tests.py.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import math

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

from vortex_fault_tests import PlaceFlight
from vortex_fault_tests import silent

mav = mavutil.mavlink
MISSION = mav.MAV_MISSION_TYPE_MISSION
RALLY = mav.MAV_MISSION_TYPE_RALLY
ACCEPTED = mav.MAV_RESULT_ACCEPTED
DENIED = mav.MAV_RESULT_DENIED


class VortexCompanionRuleTests:
    '''mixin for a vehicle test suite'''

    # ---- helpers ----

    def vortex_rule_result(self, conn, name, *params, form="LONG"):
        '''the result of the command MAV_CMD_<name>'''
        values = (list(params) + [0] * 7)[:7]
        return self.vortex_access_results(conn, form, [(getattr(mav, "MAV_CMD_" + name), values, False)])[0]

    def vortex_rule_expect(self, what, got, want):
        self.progress("%s: %s" % (what, got))
        if got != want:
            raise NotAchievedException("%s gave %s, want %s" % (what, got, want))

    def vortex_rule_mission_refused(self, companion, item, items, where):
        '''the companion cannot select the item, start the mission again, or write or clear the mission'''
        old = self.vortex_access_mission()
        current = self.mav.waypoint_current()
        target = self.sysid_thismav()
        companion.mav.mission_set_current_send(target, 1, item)
        for form in ("LONG", "INT"):
            for (name, params) in (("DO_SET_MISSION_CURRENT", (item, 0)), ("DO_SET_MISSION_CURRENT", (item, 1)),
                                   ("DO_JUMP_TAG", (1,)), ("MISSION_START", (0, 0))):
                self.vortex_rule_expect("%s: %s%s as COMMAND_%s" % (where, name, params, form),
                                        self.vortex_rule_result(companion, name, *params, form=form), DENIED)
        self.vortex_rule_expect("%s: an upload" % where, self.vortex_access_upload(companion, items),
                                mav.MAV_MISSION_DENIED)
        for (what, send) in (
                ("a clear", lambda: companion.mav.mission_clear_all_send(target, 1, MISSION)),
                ("a partial list", lambda: companion.mav.mission_write_partial_list_send(target, 1, 1, 1, MISSION))):
            self.vortex_drain(companion)
            send()
            m = self.vortex_wait_on(companion, "MISSION_ACK", 5)
            self.vortex_rule_expect("%s: %s" % (where, what), None if m is None else m.type, mav.MAV_MISSION_DENIED)
        if self.vortex_access_mission() != old:
            raise NotAchievedException("%s: the companion changed the mission" % where)
        self.vortex_rule_expect("%s: the present item" % where, self.mav.waypoint_current(), current)

    def vortex_rule_start_again(self):
        '''the station starts the mission again at the item 1'''
        self.vortex_rule_expect("the start of the station",
                                self.vortex_rule_result(self.mav, "DO_SET_MISSION_CURRENT", 1, 1), ACCEPTED)

    def vortex_rule_upload_accepted(self, companion, items, where):
        self.vortex_rule_expect("%s: an upload of the companion" % where, self.vortex_access_upload(companion, items),
                                mav.MAV_MISSION_ACCEPTED)

    def vortex_rule_select_accepted(self, companion, item, where):
        self.vortex_rule_expect("%s: the companion selects item %u" % (where, item),
                                self.vortex_rule_result(companion, "DO_SET_MISSION_CURRENT", item), ACCEPTED)
        self.wait_current_waypoint(item, timeout=10)

    def vortex_rule_stays_on_ground(self, seconds, where, outputs=(), idle=None):
        '''the vehicle stays armed on the ground for this time. outputs: the numbers of the lift motors, with an output of
        idle at most'''
        highest = [0]
        altitudes = []

        def hook(conn, m):
            if m.get_type() == "GLOBAL_POSITION_INT":
                altitudes.append(m.relative_alt * 0.001)
            elif m.get_type() == "SERVO_OUTPUT_RAW":
                highest[0] = max([highest[0]] + [getattr(m, "servo%u_raw" % n) for n in outputs])
        start = self.get_altitude(relative=True)
        self.install_message_hook(hook)
        try:
            self.delay_sim_time(seconds, reason="the vehicle must stay on the ground")
        finally:
            self.remove_message_hook(hook)
        if not self.armed():
            raise NotAchievedException("%s: test error: the vehicle disarmed" % where)
        if not altitudes:
            raise NotAchievedException("%s: test error: no GLOBAL_POSITION_INT" % where)
        change = max(abs(alt - start) for alt in altitudes)
        self.progress("%s: the altitude changed %.2f m, the largest output is %u" % (where, change, highest[0]))
        # the noise of the barometer on the ground is less than 0.5 m. A take-off climbs 10 m or more in this time
        if change > 1:
            raise NotAchievedException("%s: the altitude changed %.2f m" % (where, change))
        if idle is not None and not 0 < highest[0] <= idle:
            raise NotAchievedException("%s: a motor output is %u, ground idle is %u at most" % (where, highest[0], idle))

    # ---- on the ground in a mission ----

    def VortexGroundStayCopter(self):
        '''The decision of 2026-12-23 "Stay on the ground" on a Copter: armed, on the ground and in AUTO, the companion selects
        no item, starts no mission again and writes no mission. The first state is a payload release that failed: the
        mission is stopped. The second one is a NAV_DELAY between a landing and a take-off (MIS_OPTIONS 4): the mission
        runs. The motors stay at ground idle for 20 s. The stick is in the middle and DISARM_DELAY is 0, so the state has
        no end.

        Positive control: the station starts the take-off in each state. In the air the companion writes the mission and
        selects an item

        Source: AP_ExternalControl::companion_mission_rule(), the input on_ground. Copter: ap.land_complete'''
        DELAY_ITEM = 4
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        companion = None
        try:
            place = PlaceFlight(self, {
                "DISARM_DELAY": 0,
                "MIS_OPTIONS": 4,
            })
            # SERIAL2 is the port of the payload board. The component id 191 gives the class of the companion on SERIAL1
            companion = self.vortex_link(5762)
            self.vortex_assert_answers(companion, "the companion at the start")
            idle = 1000 + 1000 * self.get_parameter("MOT_SPIN_ARM") + 20
            motors = (1, 2, 3, 4)

            self.start_subtest("after a failed release")
            place.start_mission()
            place.wait("no failure with no link", 150, silent,
                       lambda: place.seen("release failed, no link to the payload board"))
            place.wait("the mission did not stop on the ground", 10, silent,
                       lambda: place.seen("PayloadPlace: mission stopped, on the ground"))
            self.set_rc(3, 1500)
            self.delay_sim_time(2, reason="the motors go to ground idle")
            path = self.vortex_access_items([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 15),
                (mav.MAV_CMD_NAV_WAYPOINT, 20, 0, 15),
                (mav.MAV_CMD_NAV_LAND, 0, 0, 0),
                (mav.MAV_CMD_NAV_DELAY, 0, 0, 0),
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 15),
                (mav.MAV_CMD_NAV_WAYPOINT, 40, 0, 15),
            ])
            # param1 of NAV_DELAY is the time in seconds: longer than each check below
            path[DELAY_ITEM] = path[DELAY_ITEM][:2] + (300,) + path[DELAY_ITEM][3:]
            self.vortex_rule_mission_refused(companion, 1, path, "after a failed release")
            self.vortex_rule_stays_on_ground(20, "after a failed release", motors, idle)

            self.start_subtest("positive control: the station starts the take-off again")
            self.vortex_rule_start_again()
            self.wait_altitude(5, 20, relative=True, timeout=30)

            self.start_subtest("positive control: in the air the companion writes the mission and selects an item")
            self.vortex_rule_upload_accepted(companion, path, "in the air")
            self.vortex_rule_select_accepted(companion, 2, "in the air")

            self.start_subtest("in a delay between a landing and a take-off")
            self.wait_current_waypoint(DELAY_ITEM, timeout=120)
            self.delay_sim_time(3, reason="the motors go to ground idle")
            self.vortex_rule_mission_refused(companion, DELAY_ITEM + 1, path[:3], "in the delay")
            self.vortex_rule_stays_on_ground(20, "in the delay", motors, idle)
            self.wait_current_waypoint(DELAY_ITEM, timeout=5)

            self.start_subtest("positive control: the station selects the take-off item")
            self.set_current_waypoint(DELAY_ITEM + 1)
            self.wait_altitude(5, 20, relative=True, timeout=30)
            self.change_mode("LAND")
            self.wait_disarmed(timeout=120)
        finally:
            self.set_rc(3, 1000)
            if companion is not None:
                companion.close()
            self.vortex_fault_place_end(place)

    def VortexGroundStayPlane(self):
        '''The decision "Stay on the ground" on a Plane: armed in AUTO, the aircraft waits for its launch (TKOFF_THR_MINACC).
        The companion selects no item, starts no mission again and writes no mission. After the take-off it writes the mission
        (positive control)

        Source: AP_ExternalControl_Plane::mission_on_ground(). On the ground the aircraft does not fly (is_flying())'''
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                # 50 m/s/s: no movement on the ground gives this acceleration
                "TKOFF_THR_MINACC": 50,
            })
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 40, {"p1": 15}),
                (mav.MAV_CMD_NAV_WAYPOINT, 1500, 0, 60),
                (mav.MAV_CMD_NAV_WAYPOINT, 1500, 800, 60),
            ])
            path = self.vortex_access_items([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 40),
                (mav.MAV_CMD_NAV_WAYPOINT, 1500, 0, 60),
                (mav.MAV_CMD_NAV_WAYPOINT, 1500, -800, 60),
            ])
            self.start_subtest("before the launch")
            self.vortex_rule_mission_refused(companion, 2, path, "before the launch")
            self.vortex_rule_stays_on_ground(10, "before the launch")

            self.start_subtest("positive control: after the take-off")
            self.set_parameter("TKOFF_THR_MINACC", 0)
            self.wait_altitude(20, 100, relative=True, timeout=60)
            self.vortex_rule_upload_accepted(companion, path, "in the air")
            self.vortex_rule_select_accepted(companion, 2, "in the air")
        finally:
            self.vortex_access_close(companion, mission=True)

    def VortexGroundStayQuadPlane(self):
        '''The decision "Stay on the ground" on a QuadPlane: after the touchdown of a payload place the lift motors stop, and
        the aircraft waits, armed and in AUTO. The companion selects no item, starts no mission again and writes no mission.
        The motors stay stopped for 20 s. Then the station starts the take-off, and in the air the companion writes the
        mission (positive control)

        Source: QuadPlane::check_land_complete() and QuadPlane::lift_motors_idle_in_vtol(). 5 s after the motors idle,
        is_flying_vtol() says "flying": the test waits longer than that'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            companion = self.vortex_access_open()
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 15),
                (mav.MAV_CMD_NAV_PAYLOAD_PLACE, 0, 0, 0),
                (mav.MAV_CMD_NAV_WAYPOINT, 300, 0, 30),
            ])
            path = self.vortex_access_items([
                (mav.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 25),
                (mav.MAV_CMD_NAV_WAYPOINT, 300, 0, 30),
            ])
            self.wait_statustext("Land complete", timeout=180, check_context=True)
            self.delay_sim_time(6, reason="the landing detector says 'flying' after 5 s")

            self.start_subtest("on the ground after the payload place")
            idle = 1000 + 1000 * self.get_parameter("Q_M_SPIN_ARM") + 20
            self.vortex_rule_mission_refused(companion, 1, path, "after the payload place")
            self.vortex_rule_stays_on_ground(20, "after the payload place", (5, 6, 7, 8), idle)

            self.start_subtest("positive control: the station starts, and the companion writes the mission in the air")
            self.vortex_rule_start_again()
            self.wait_altitude(5, 30, relative=True, timeout=60)
            self.vortex_rule_upload_accepted(companion, path, "in the air")
            self.change_mode("QLAND")
            self.wait_disarmed(timeout=120)
        finally:
            self.vortex_access_close(companion, mission=True)

    # ---- the disarm of a vehicle that moves ----

    def VortexDisarmMovingRover(self):
        '''F-19 (S-125): the companion does not disarm a Rover that moves. In MANUAL at 2 m/s, and in the RTL of an RC loss,
        its disarm gets DENIED as COMMAND_LONG and as COMMAND_INT: the Rover stays armed and drives on. The station disarms
        the Rover at 2 m/s, and the companion disarms the Rover that stands (positive controls).

        A Rover that stands in AUTO is not "on the ground": it has no take-off. The companion changes its mission there

        Source: AP_ExternalControl_RoverStop. The limit is 0.1 m/s (ATC_STOP_SPEED has the same default), so 2 m/s is 20
        times the limit'''
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "FS_THR_ENABLE": 1,
                "FS_ACTION": 1,         # RTL
                "FS_TIMEOUT": 1.5,
            })
            self.wait_ready_to_arm()

            def disarm_refused(where):
                for form in ("LONG", "INT"):
                    self.vortex_rule_expect("%s: a disarm of the companion as COMMAND_%s" % (where, form),
                                            self.vortex_rule_result(companion, "COMPONENT_ARM_DISARM", 0, form=form), DENIED)
                self.delay_sim_time(1, reason="a disarm that the vehicle accepted acts in this time")
                if not self.armed():
                    raise NotAchievedException("%s: the companion disarmed the Rover" % where)

            self.start_subtest("in MANUAL at 2 m/s")
            self.change_mode("MANUAL")
            self.arm_vehicle()
            self.set_rc(3, 1700)
            self.wait_groundspeed(2, 30, timeout=20)
            disarm_refused("in MANUAL")
            self.assert_mode_is("MANUAL")
            self.wait_groundspeed(2, 30, timeout=5)

            self.start_subtest("in the RTL of an RC loss")
            self.wait_distance_to_home(80, 1000, timeout=120)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=15)
            self.wait_groundspeed(1, 30, timeout=30)
            disarm_refused("in the RTL")
            start = self.distance_to_home()
            self.vortex_access_wait_returns(start, distance=20)

            self.start_subtest("positive control: the station disarms the Rover that moves")
            # the RC link must come back before the stick can move
            self.set_parameter("SIM_RC_FAIL", 0)
            self.set_rc(3, 1500)
            self.change_mode("MANUAL")
            self.set_rc(3, 1700)
            self.wait_groundspeed(2, 30, timeout=20)
            self.vortex_rule_expect("a disarm of the station", self.vortex_rule_result(self.mav, "COMPONENT_ARM_DISARM", 0),
                                    ACCEPTED)
            self.wait_disarmed()
            self.set_rc(3, 1500)

            self.start_subtest("the Rover stands in AUTO: the companion changes the mission")
            items = [
                (mav.MAV_CMD_NAV_WAYPOINT, 30, 0, 0),
                # the vehicle does not store the frame of this item: it comes back with this one
                (mav.MAV_CMD_NAV_DELAY, 0, 0, 0, {"p1": 300, "frame": mav.MAV_FRAME_GLOBAL}),
                (mav.MAV_CMD_NAV_WAYPOINT, 60, 0, 0),
            ]
            self.start_flying_simple_relhome_mission(items)
            self.wait_current_waypoint(2, timeout=200)
            self.wait_groundspeed(0, 0.1, timeout=30, minimum_duration=1)
            path = self.vortex_access_items([
                (mav.MAV_CMD_NAV_WAYPOINT, 30, 0, 0),
                (mav.MAV_CMD_NAV_WAYPOINT, 30, 30, 0),
            ])
            self.vortex_rule_upload_accepted(companion, path, "while the Rover stands in AUTO")
            self.vortex_rule_select_accepted(companion, 2, "while the Rover stands in AUTO")

            self.start_subtest("positive control: the companion disarms the Rover that stands")
            self.change_mode("HOLD")
            self.wait_groundspeed(0, 0.1, timeout=30, minimum_duration=1)
            # the speed estimate has noise: one sample above the limit is a correct refusal
            tstart = self.get_sim_time()
            while self.vortex_rule_result(companion, "COMPONENT_ARM_DISARM", 0) != ACCEPTED:
                if self.get_sim_time() - tstart > 10:
                    raise NotAchievedException("the companion cannot disarm a Rover that stands")
                self.delay_sim_time(0.5)
            self.wait_disarmed()
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.set_rc(3, 1500)
            self.vortex_access_close(companion, mission=True)

    # ---- the RC cut-off ----

    def VortexCutOffMAVLink(self):
        '''R2, R3, S-101: with the RC cut-off on, the MAVLink link of the companion selects no mode, writes, clears and
        selects no mission, and does not disarm. This is true with DDS_ENABLE 1 and also with DDS_ENABLE 0. The gripper
        gets "temporarily rejected" only with DDS_ENABLE 1. With DDS_ENABLE 0 its result is the one of the station. At the
        end of the cut-off each request is accepted (positive control). This test needs a build with DDS

        Source: AP_ExternalControl::companion_cut_off() and companion_locked_out()'''
        self.vortex_access_need_dds()
        (start_mode, safety_mode, arm_mode) = ("STABILIZE", "LOITER", "STABILIZE")
        if self.is_rover():
            (start_mode, safety_mode, arm_mode) = ("MANUAL", "HOLD", "MANUAL")
        elif not self.is_copter():
            (start_mode, safety_mode, arm_mode) = ("FBWA", "LOITER", "FBWA")
            if self.vortex_parameter_exists("Q_ENABLE") and self.get_parameter("Q_ENABLE") > 0:
                arm_mode = "QLOITER"
        TEMPORARILY = mav.MAV_RESULT_TEMPORARILY_REJECTED
        self.context_push()
        companion = None

        def cut_off(on):
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1900 if on else 1100)
            # the vehicle reads the channel 20 times in a second. The end of the cut-off needs 0.5 s of low values
            self.delay_sim_time(1)

        def gripper(conn):
            return self.vortex_rule_result(conn, "DO_GRIPPER", 1, mav.GRIPPER_ACTION_GRAB)
        try:
            for dds in (1, 0):
                where = "DDS_ENABLE %u" % dds
                if companion is not None:
                    companion.close()
                    companion = None
                if dds:
                    companion = self.vortex_access_open({"DISARM_DELAY": 0} if self.is_copter() else None)
                else:
                    companion = self.vortex_access_open({"DDS_ENABLE": 0}, cutoff=False)
                self.assert_parameter_value("DDS_ENABLE", dds)
                self.assert_parameter_value("DDS_RC_CUT_CH", self.VORTEX_CUTOFF_CHANNEL)
                target = self.sysid_thismav()
                cut_off(False)
                self.change_mode(start_mode)
                self.wait_ready_to_arm()
                WAYPOINT = mav.MAV_CMD_NAV_WAYPOINT
                old = self.vortex_access_items([(WAYPOINT, 100, 0, 30), (WAYPOINT, 100, 100, 30)])
                new = self.vortex_access_items([(WAYPOINT, -100, 0, 30), (WAYPOINT, 0, 100, 30)])
                self.vortex_rule_expect("the upload of the station", self.vortex_access_upload(self.mav, old),
                                        mav.MAV_MISSION_ACCEPTED)
                stored = self.vortex_access_mission()

                self.start_subtest("%s: the cut-off is on" % where)
                cut_off(True)
                self.vortex_access_assert_modes_refused(companion, [safety_mode], "%s, with the cut-off on" % where)
                self.vortex_rule_expect("an upload", self.vortex_access_upload(companion, new), mav.MAV_MISSION_DENIED)
                companion.mav.mission_clear_all_send(target, 1, MISSION)
                m = self.vortex_wait_on(companion, "MISSION_ACK", 5)
                self.vortex_rule_expect("a clear", None if m is None else m.type, mav.MAV_MISSION_DENIED)
                self.vortex_rule_expect("a selection", self.vortex_rule_result(companion, "DO_SET_MISSION_CURRENT", 2), DENIED)
                self.vortex_rule_expect("the mission is the old one", self.vortex_access_mission() == stored, True)
                self.vortex_rule_expect("the gripper", gripper(companion), TEMPORARILY if dds else gripper(self.mav))
                self.change_mode(arm_mode)
                self.arm_vehicle()
                self.vortex_rule_expect("a disarm", self.vortex_rule_result(companion, "COMPONENT_ARM_DISARM", 0), DENIED)
                self.delay_sim_time(1, reason="a disarm that the vehicle accepted acts in this time")
                if not self.armed():
                    raise NotAchievedException("%s: the companion disarmed the vehicle with the cut-off on" % where)

                self.start_subtest("%s: positive control, the cut-off is off" % where)
                cut_off(False)
                self.vortex_rule_expect("a disarm", self.vortex_rule_result(companion, "COMPONENT_ARM_DISARM", 0), ACCEPTED)
                self.wait_disarmed()
                self.change_mode(start_mode)
                self.vortex_access_assert_mode_accepted(companion, safety_mode, "%s, with the cut-off off" % where)
                self.vortex_rule_expect("an upload", self.vortex_access_upload(companion, new), mav.MAV_MISSION_ACCEPTED)
                self.vortex_rule_select_accepted(companion, 2, "%s, with the cut-off off" % where)
                self.vortex_rule_expect("the gripper", gripper(companion), gripper(self.mav))
        finally:
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1500)
            self.vortex_access_close(companion, mission=True)

    # ---- the station and a mission of the companion ----

    def VortexCompanionMissionText(self):
        '''R3: the companion changes the mission. Each link of the station gets one text for each change. An upload that stops
        and an upload of the station give no such text.

        The companion starts an upload before each request of the station, and never completes it. The station still gets
        the count and each item of the mission (the upload of the companion ends each time), and the items are the old ones

        Source: GCS_MAVLINK::mission_items_changed() and station_takes_upload()'''
        self.context_push()
        companion = None
        second = None
        texts = {"the first link": [], "the second link": []}
        sysid = self.sysid_thismav()

        def collect(name):
            def hook(conn, m):
                # the vehicle sends the progress texts of the autotest to the other links: they are not from the vehicle
                if m.get_type() == "STATUSTEXT" and m.get_srcSystem() == sysid and "Companion c" in m.text:
                    texts[name].append(m.text)
            return hook
        first_hook = collect("the first link")
        self.install_message_hook(first_hook)
        try:
            companion = self.vortex_access_open()
            self.wait_ready_to_arm()
            # a second link of the station: its system id, on SERIAL1
            second = self.vortex_link(5762, sysid=self.mav.mav.srcSystem, compid=self.mav.mav.srcComponent)
            self.vortex_assert_answers(second, "the second link of the station")
            second.message_hooks.append(collect("the second link"))
            target = self.sysid_thismav()

            def expect_texts(where, want):
                self.delay_sim_time(2, reason="a text needs less than 1 s")
                self.vortex_drain(second)
                for (name, got) in texts.items():
                    self.vortex_rule_expect("%s: the texts on %s" % (where, name), got, want)
                    del got[:]

            path = self.vortex_access_items([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 50, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 50, 50, 20),
            ])

            def companion_starts():
                self.vortex_drain(companion)
                companion.mav.mission_count_send(target, 1, 5, MISSION)
                if self.vortex_wait_on(companion, "MISSION_REQUEST", 5) is None:
                    raise NotAchievedException("the vehicle did not ask the companion for an item")

            self.start_subtest("one text for each change of the companion")
            self.vortex_rule_upload_accepted(companion, path, "on the ground")
            expect_texts("an upload", ["Companion changed the mission, 3 items"])
            companion.mav.mission_clear_all_send(target, 1, MISSION)
            expect_texts("a clear", ["Companion cleared the mission"])

            self.start_subtest("no text for the station")
            self.vortex_rule_expect("the upload of the station", self.vortex_access_upload(self.mav, path),
                                    mav.MAV_MISSION_ACCEPTED)
            expect_texts("an upload of the station", [])

            self.start_subtest("the station reads the mission while the companion starts uploads")
            companion_starts()
            count = self.vortex_download_count(self.mav, MISSION)
            self.vortex_rule_expect("the count", count, len(path))
            for seq in range(1, len(path)):
                companion_starts()
                got = []

                def item_hook(conn, m):
                    if m.get_type() in ("MISSION_ITEM_INT", "MISSION_ACK") and m.mission_type == MISSION:
                        got.append(m)
                self.install_message_hook(item_hook)
                try:
                    self.mav.mav.mission_request_int_send(target, 1, seq, MISSION)
                    tstart = self.get_sim_time()
                    while not got and self.get_sim_time() - tstart < 5:
                        pass
                finally:
                    self.remove_message_hook(item_hook)
                if not got or got[0].get_type() != "MISSION_ITEM_INT":
                    raise NotAchievedException("the request for item %u gave %s" % (seq, got))
                self.vortex_rule_expect("item %u" % seq, (got[0].seq, got[0].command, got[0].x, got[0].y),
                                        (seq, path[seq][1], path[seq][6], path[seq][7]))
            m = self.vortex_wait_on(companion, "MISSION_ACK", 5)
            self.vortex_rule_expect("the last upload of the companion", None if m is None else m.type,
                                    mav.MAV_MISSION_OPERATION_CANCELLED)
            expect_texts("uploads that stopped", [])
        finally:
            self.remove_message_hook(first_hook)
            if second is not None:
                second.close()
            self.vortex_access_close(companion, mission=True)

    # ---- the rally points ----

    def vortex_rule_rally_items(self, places):
        '''rally points for vortex_mission_upload_result(): places are (north, east) from home'''
        home = self.home_position_as_mav_location()
        items = []
        for (north, east) in places:
            loc = self.offset_location_ne(home, north, east)
            items.append((mav.MAV_FRAME_GLOBAL_RELATIVE_ALT, mav.MAV_CMD_NAV_RALLY_POINT, 0, 0, 0, 0,
                          int(loc.lat * 1e7), int(loc.lng * 1e7), 40))
        return items

    def vortex_rule_rally_stored(self):
        '''the rally points of the vehicle as (x, y)'''
        return [(m.x, m.y) for m in self.download_using_mission_protocol(RALLY)]

    def VortexRallyUploadStops(self):
        '''R4: a rally upload is all or nothing. The vehicle has 3 points. An upload of 2 points stops after its first point:
        after the 8 s of the upload timeout, the source gets "cancelled" and a text, and the 3 old points stay. The same
        is true for an upload with a wrong point, for a companion that the station interrupts, and for a list for one
        point that stops. An upload of 2 points gives these 2 points, and an upload of 0 points clears them (positive
        controls)

        Source: MissionItemProtocol_Rally::complete() and AP_Rally::replace_points()'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            companion = self.vortex_access_open()
            self.wait_ready_to_arm()
            target = self.sysid_thismav()
            old = self.vortex_rule_rally_items([(100, 0), (100, 100), (0, 100)])
            new = self.vortex_rule_rally_items([(-100, 0), (-100, -100)])

            def places(items):
                return [(item[6], item[7]) for item in items]

            def expect_stored(where, items):
                self.vortex_rule_expect("%s: the stored points" % where, self.vortex_rule_rally_stored(), places(items))

            def start_and_stop(conn, first, count):
                '''start an upload, send its first item, and wait for the request of the next item'''
                self.vortex_drain(conn)
                if first is None:
                    conn.mav.mission_count_send(target, 1, count, RALLY)
                else:
                    conn.mav.mission_write_partial_list_send(target, 1, first, first + count - 1, RALLY)
                start = 0 if first is None else first
                for (seq, item) in ((start, new[0]), (start + 1, None)):
                    if self.vortex_wait_on(conn, "MISSION_REQUEST", 5,
                                           lambda m: m.mission_type == RALLY and m.seq == seq) is None:
                        raise NotAchievedException("no request for the rally point %u" % seq)
                    if item is not None:
                        conn.mav.mission_item_int_send(target, 1, seq, item[0], item[1], 0, 1, *item[2:], RALLY)

            def wait_cancelled(conn, where):
                # 8 s of the timeout, and 1 s for the vehicle to examine it
                m = self.vortex_wait_on(conn, "MISSION_ACK", 12, lambda m: m.mission_type == RALLY)
                self.vortex_rule_expect("%s: the answer" % where, None if m is None else m.type,
                                        mav.MAV_MISSION_OPERATION_CANCELLED)

            self.vortex_rule_expect("the upload of 3 points", self.vortex_mission_upload_result(self.mav, RALLY, old),
                                    mav.MAV_MISSION_ACCEPTED)
            expect_stored("at the start", old)

            for (name, conn) in (("the station", self.mav), ("the companion", companion)):
                for (what, first) in (("a new list", None), ("a partial list", 0)):
                    where = "%s stops %s" % (name, what)
                    self.start_subtest(where)
                    start_and_stop(conn, first, 2)
                    wait_cancelled(conn, where)
                    expect_stored(where, old)
            self.wait_statustext("Rally upload timeout, rally points not changed", timeout=5, check_context=True)

            self.start_subtest("an upload with a wrong point")
            wrong = [new[0], new[1][:6] + (910000000,) + new[1][7:]]
            self.vortex_rule_expect("the wrong point", self.vortex_mission_upload_result(self.mav, RALLY, wrong),
                                    mav.MAV_MISSION_INVALID_PARAM5_X)
            expect_stored("a wrong point", old)

            self.start_subtest("the station starts an upload while the companion uploads")
            start_and_stop(companion, None, 2)
            start_and_stop(self.mav, None, 2)
            wait_cancelled(companion, "the station takes the upload")
            wait_cancelled(self.mav, "the station stops too")
            expect_stored("two uploads that stopped", old)

            self.start_subtest("positive controls: 2 points of the companion, then 0 points")
            self.vortex_rule_expect("the upload of 2 points", self.vortex_mission_upload_result(companion, RALLY, new),
                                    mav.MAV_MISSION_ACCEPTED)
            expect_stored("2 new points", new)
            self.vortex_rule_expect("the upload of 0 points", self.vortex_mission_upload_result(companion, RALLY, []),
                                    mav.MAV_MISSION_ACCEPTED)
            expect_stored("0 points", [])
        finally:
            try:
                self.clear_mission(RALLY)
            finally:
                self.vortex_access_close(companion)

    # ---- a mission upload while a Rover drives ----

    def vortex_rule_path(self, points):
        '''items for vortex_mission_upload_result(): home, then a waypoint for each (north, east)'''
        return self.vortex_access_items([(mav.MAV_CMD_NAV_WAYPOINT, north, east, 0) for (north, east) in points])

    def VortexMissionUploadRover(self):
        '''R4 on a Rover: the companion uploads a new mission while the Rover drives at its speed. The Rover drives the new
        path: on the line between two new waypoints, its distance to this line is 3 m at most. Then the mission gets shorter
        than the present item: the Rover drives to its present waypoint and stops there. It does not drive the leg
        after it

        Source: ModeAuto::update() and AR_WPNav::set_desired_location(). The lines of the old and the new path are 60 m
        apart. The position controller of the Rover holds a line with less than 1 m. The test reads each position message of
        the vehicle (sitl_streamrate(): 10 Hz, so 0.5 m at 5 m/s). 10 m of the line with no position is a test error'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            companion = self.vortex_access_open()
            WAYPOINT = mav.MAV_CMD_NAV_WAYPOINT
            self.start_flying_simple_relhome_mission([(WAYPOINT, n, e, 0) for (n, e) in ((40, 0), (120, 0), (120, 80))])
            home = self.home_position_as_mav_location()
            self.wait_current_waypoint(2, timeout=60)
            self.wait_groundspeed(2, 30, timeout=20)

            def position():
                here = self.mav.location()
                (north, east) = (self.get_distance(home, mavutil.location(here.lat, home.lng)),
                                 self.get_distance(home, mavutil.location(home.lat, here.lng)))
                return (north if here.lat >= home.lat else -north, east if here.lng >= home.lng else -east)

            self.start_subtest("a new path: the present item is a different waypoint")
            self.vortex_rule_upload_accepted(companion, self.vortex_rule_path([(40, 0), (60, 60), (160, 60), (160, 0)]),
                                             "in motion")
            self.wait_statustext("Auto mission changed, restarted command", timeout=5, check_context=True)
            self.wait_current_waypoint(3, timeout=60)
            # not in the corners: a corner has a radius of some metres
            (START, END) = (75, 145)
            line = []
            sysid = self.sysid_thismav()

            def hook(conn, m):
                if m.get_type() != "GLOBAL_POSITION_INT" or m.get_srcSystem() != sysid:
                    return
                north = (m.lat * 1e-7 - home.lat) * 111319.5
                east = (m.lon * 1e-7 - home.lng) * 111319.5 * math.cos(math.radians(home.lat))
                if START < north < END:
                    line.append((north, east))
            self.install_message_hook(hook)
            try:
                # 100 m at 5 m/s: 20 s
                self.wait_current_waypoint(4, timeout=60)
            finally:
                self.remove_message_hook(hook)
            self.assert_mode_is("AUTO")
            places = [START] + sorted(north for (north, _) in line) + [END]
            largest_gap = max(b - a for (a, b) in zip(places, places[1:]))
            if largest_gap > 10:
                raise NotAchievedException("test error: %u positions on the new line, and %.1f m with no position" %
                                           (len(line), largest_gap))
            largest = max(abs(east - 60) for (_, east) in line)
            self.progress("%u positions, %.2f m from the new line at most" % (len(line), largest))
            if largest > 3:
                raise NotAchievedException("the Rover was %.1f m from the line of the new mission" % largest)

            self.start_subtest("a shorter mission: a stop at the present waypoint")
            self.vortex_rule_upload_accepted(companion, self.vortex_rule_path([(0, 0), (20, 0)]), "with less items")
            self.wait_statustext("Auto mission changed but failed to restart command", timeout=5, check_context=True)
            self.wait_groundspeed(0, 0.1, timeout=60, minimum_duration=3)
            (north, east) = position()
            distance = math.hypot(north - 160, east)
            self.progress("the Rover stands %.1f m from its waypoint" % distance)
            # WP_RADIUS is 3 m, and the vehicle can go on for 2 m
            if distance > 5:
                raise NotAchievedException("the Rover stands %.1f m from its waypoint, want 5 m at most" % distance)
        finally:
            self.vortex_access_close(companion, mission=True)

    # ---- a fence upload in flight ----

    def VortexFenceUploadInFlight(self):
        '''the station uploads 6 fences in flight. In each SYS_STATUS (20 Hz) the fence is present, enabled and healthy: the
        old fence or the new one is active. The number of the stored items is correct at once after each upload. A fence
        with only a circle stays. Then the vehicle is 60 m outside of a new polygon: the fence action RTL comes (positive
        control). At more than 100 m Copter lands (AC_FENCE_GIVE_UP_DISTANCE)

        Source: AC_PolyFence_loader::write_fence() and load_from_storage(). The vehicle loads the new fence in 0.1 s
        (10 Hz) and examines it 25 times each second, so the limit of 2 s is more than 10 times this time'''
        BIT = mav.MAV_SYS_STATUS_GEOFENCE
        FENCE = mav.MAV_MISSION_TYPE_FENCE
        bad = []
        seen = [0]

        def hook(conn, m):
            if m.get_type() != "SYS_STATUS":
                return
            seen[0] += 1
            if not (m.onboard_control_sensors_present & m.onboard_control_sensors_enabled &
                    m.onboard_control_sensors_health & BIT):
                bad.append(m)
        hook_installed = False
        self.context_push()
        try:
            self.set_parameters({
                "FENCE_TYPE": 4,
                "FENCE_ACTION": 1,
            })
            self.wait_ready_to_arm()
            home = self.home_position_as_mav_location()

            def square(half, north=0):
                corners = ((-1, -1), (-1, 1), (1, 1), (1, -1))
                return (mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, [
                    self.offset_location_ne(home, north + n * half, e * half) for (n, e) in corners])

            def circle(north):
                return (mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, {
                    "radius": 20,
                    "loc": self.offset_location_ne(home, north, 0),
                })
            self.upload_fences_from_locations([square(200)])
            self.set_parameter("FENCE_ENABLE", 1)
            self.takeoff(15, mode="GUIDED")
            self.context_set_message_rate_hz("SYS_STATUS", 20)
            self.delay_sim_time(1)
            self.install_message_hook(hook)
            hook_installed = True
            for (fences, count) in (([square(150)], 4), ([circle(100)], 1), ([square(100), circle(60)], 5),
                                    ([circle(80), circle(-80)], 2), ([square(50)], 4), ([square(200), circle(-100)], 5)):
                self.upload_fences_from_locations(fences)
                self.vortex_rule_expect("the number of the stored items", self.vortex_download_count(self.mav, FENCE), count)
                self.delay_sim_time(1, reason="the vehicle loads the new fence")
                self.vortex_rule_expect("the number after 1 s", self.vortex_download_count(self.mav, FENCE), count)
            self.remove_message_hook(hook)
            hook_installed = False
            # 6 s with 20 messages each second. The computer can drop some of them
            if seen[0] < 60:
                raise NotAchievedException("test error: only %u SYS_STATUS" % seen[0])
            if bad:
                raise NotAchievedException("the fence was not active in %u of %u SYS_STATUS: %s" % (len(bad), seen[0], bad[0]))
            self.assert_mode_is("GUIDED")

            self.start_subtest("positive control: the vehicle is outside of the new fence")
            self.upload_fences_from_locations([square(50, north=110)])
            self.wait_mode("RTL", timeout=2)
        finally:
            if hook_installed:
                self.remove_message_hook(hook)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.clear_fence()
            self.reboot_sitl()

    # ---- the pin of the scripts ----

    def VortexScriptPinNeeded(self):
        '''R5: a vehicle with a companion link and with scripting on does not arm while SCR_LD_CHECKSUM is -1, also with a
        forced arm. It arms with the pin 0 (no script is on the card), with no companion link, and with scripting off
        (positive controls)

        Source: AP_Arming::script_pin_checks()'''
        TEXT = "Script pin not set (SCR_LD_CHECKSUM)"
        ARM = mav.MAV_CMD_COMPONENT_ARM_DISARM
        FORCE_ARM = 2989
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None

        def arms(where):
            self.progress("the vehicle must arm: %s" % where)
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle()
        try:
            companion = self.vortex_access_open({
                "SCR_ENABLE": 1,
                "SCR_LD_CHECKSUM": -1,
            })
            self.start_subtest("a companion link and no pin")
            self.delay_sim_time(20, reason="the other arm checks pass")
            self.try_arm(result=False, expect_msg=TEXT)
            self.context_clear_collection("STATUSTEXT")
            self.run_cmd(ARM, p1=1, p2=FORCE_ARM, want_result=mav.MAV_RESULT_FAILED)
            self.wait_statustext(TEXT, timeout=5, check_context=True)
            if self.armed():
                raise NotAchievedException("the forced arm passed the check of the pin")

            self.start_subtest("positive controls")
            self.set_parameter("SCR_LD_CHECKSUM", 0)
            arms("the pin of a set with no script")
            self.set_parameters({"SCR_LD_CHECKSUM": -1, "MAV_CC_PORT": -1, "MAV3_OPTIONS": 0})
            self.reboot_sitl()
            arms("no companion link")
            self.set_parameters({"SCR_ENABLE": 0, "MAV_CC_PORT": 2, "MAV3_OPTIONS": 16385})
            self.reboot_sitl()
            arms("scripting is off")
        finally:
            self.vortex_access_close(companion)

    # ---- the lists for the vehicle files ----

    # the reasons of the skips. A run of a test by its name ignores them
    VORTEX_COMPANION_RULE_DISABLED = {
        "VortexCutOffMAVLink": "runs in test dds (needs --enable-DDS)",
    }

    # the tests with a time or a distance in flight run slower, see vortex_access_tests_copter()

    def vortex_companion_rule_tests_copter(self):
        return [
            Test(self.VortexCutOffMAVLink, speedup=10),
            Test(self.VortexGroundStayCopter, speedup=10),
            Test(self.VortexCompanionMissionText, speedup=10),
            Test(self.VortexFenceUploadInFlight, speedup=5),
            Test(self.VortexScriptPinNeeded, speedup=10),
            Test(self.VortexRallyUploadStops, speedup=10),
        ]

    def vortex_companion_rule_tests_plane(self):
        return [
            Test(self.VortexCutOffMAVLink, speedup=10),
            Test(self.VortexGroundStayPlane, speedup=10),
            Test(self.VortexRallyUploadStops, speedup=10),
        ]

    def vortex_companion_rule_tests_quadplane(self):
        return [
            Test(self.VortexCutOffMAVLink, speedup=10),
            Test(self.VortexGroundStayQuadPlane, speedup=10),
        ]

    def vortex_companion_rule_tests_rover(self):
        return [
            Test(self.VortexCutOffMAVLink, speedup=10),
            Test(self.VortexDisarmMovingRover, speedup=10),
            Test(self.VortexMissionUploadRover, speedup=5),
        ]
