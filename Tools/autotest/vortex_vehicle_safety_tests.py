'''
Tests of the companion rules on Plane, QuadPlane and Rover: the mission rule R3, the RC cut-off over MAVLink, the
update lock, an upload in flight, and the resume and the failsafe of a companion segment. Copter has these tests in
vortex_access_tests.py, vortex_mission_tests.py and vortex_fault_tests.py.

The vehicle test suites use the class VortexVehicleSafetyTests as a mixin, with VortexAccessTests. The common code of
the rules is in AP_ExternalControl, but each vehicle has its own flies_mission(), its own mode list, its own motor
test and its own segment. So a proof on Copter is no proof for these vehicles.

Each time in a check is vehicle time.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

from vortex_access_tests import AUX_ARM_DISARM
from vortex_access_tests import FORCE_ARM
from vortex_access_tests import MISSION
from vortex_access_tests import command_id

DDS_REASON = "runs in test dds (needs --enable-DDS)"


class VortexVehicleSafetyTests:
    '''mixin for the Plane, QuadPlane and Rover test suites'''

    # ---- helpers ----

    def vortex_safe_expect(self, what, got, want):
        if got != want:
            raise NotAchievedException("%s gave %s, want %s" % (what, got, want))

    def vortex_safe_upload_accepted(self, companion, items, where):
        '''the companion replaces the mission, and the vehicle has the new one'''
        self.vortex_safe_expect("the mission upload %s" % where, self.vortex_access_upload(companion, items),
                                mavutil.mavlink.MAV_MISSION_ACCEPTED)
        got = [(command, p1, x, y) for (_, command, p1, _, _, _, x, y, _) in self.vortex_access_mission()]
        want = [(command, p1, x, y) for (_, command, p1, _, _, _, x, y, _) in items[1:]]
        self.vortex_safe_expect("the read-back of the mission %s" % where, got, want)

    def vortex_safe_mission_refused(self, companion, items, where):
        '''an upload, a clear and each selection of an item by the companion get DENIED. The mission and the mode of the
        vehicle stay, and the present item does not go back'''
        mav = mavutil.mavlink
        target = self.sysid_thismav()
        self.wait_heartbeat()
        mode = self.get_mode(cached=True)
        old = self.vortex_access_mission()
        item = self.current_waypoint()
        self.vortex_safe_expect("an upload %s" % where, self.vortex_access_upload(companion, items), mav.MAV_MISSION_DENIED)
        companion.mav.mission_clear_all_send(target, 1, MISSION)
        m = self.vortex_wait_on(companion, "MISSION_ACK", 10)
        self.vortex_safe_expect("a clear %s" % where, None if m is None else m.type, mav.MAV_MISSION_DENIED)
        # the message has no answer. The next command has one, and it comes after the message
        companion.mav.mission_set_current_send(target, 1, 1)
        for (name, values) in (("DO_SET_MISSION_CURRENT", (1,)), ("DO_SET_MISSION_CURRENT", (1, 1)), ("DO_JUMP_TAG", (1,))):
            self.vortex_safe_expect("%s %s" % (name, where),
                                    self.vortex_command_result(companion, command_id(name), *values), mav.MAV_RESULT_DENIED)
        self.vortex_safe_expect("the mission %s" % where, self.vortex_access_mission(), old)
        if self.current_waypoint() < item:
            raise NotAchievedException("%s: the item went from %u back to %u" % (where, item, self.current_waypoint()))
        self.wait_heartbeat()
        self.vortex_safe_expect("the mode %s" % where, self.get_mode(cached=True), mode)

    def vortex_safe_items(self, commands):
        '''vortex_access_items() with the parameter 1 of each item: (command, north, east, alt, param1)'''
        items = self.vortex_access_items([c[:4] for c in commands])
        for (i, c) in enumerate(commands):
            if len(c) > 4:
                (frame, command, _, p2, p3, p4, x, y, z) = items[i + 1]
                items[i + 1] = (frame, command, c[4], p2, p3, p4, x, y, z)
        return items

    def vortex_safe_start_mission(self, items):
        '''the station uploads the items, selects AUTO and arms'''
        self.vortex_safe_expect("the upload of the station", self.vortex_access_upload(self.mav, items),
                                mavutil.mavlink.MAV_MISSION_ACCEPTED)
        self.set_current_waypoint(0, check_afterwards=False)
        self.change_mode("AUTO")
        self.wait_ready_to_arm()
        self.arm_vehicle()

    def vortex_safe_wait(self, what, condition, timeout):
        tstart = self.get_sim_time()
        while not condition():
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("%s: not in %u s" % (what, timeout))

    def vortex_safe_comes_home(self, what, distance, timeout):
        '''the vehicle comes nearer to home by distance m'''
        start = self.distance_to_home()
        self.vortex_safe_wait("%s: %u m nearer to home than %.0f m" % (what, distance, start),
                              lambda: self.distance_to_home() < start - distance, timeout)

    def vortex_safe_cut_off(self, on):
        '''the vehicle reads the channel 20 times in a second. The end of the cut-off needs 0.5 s of low values, so 1 s is
        sufficient for the two changes'''
        self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1900 if on else 1100)
        self.delay_sim_time(1)

    # ---- R3: a mission that a failsafe flies ----

    def vortex_safe_mission_fixed_wing(self, takeoff, land, rtl_options):
        '''the body of VortexRuleMissionPlane and VortexRuleMissionQuadPlane'''
        mav = mavutil.mavlink
        (FAR, APPROACH) = (3, 5)
        ALT = 60
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            parameters = {
                "THR_FAILSAFE": 1,
                "FS_SHORT_ACTN": 3,         # no short action
                "FS_LONG_ACTN": 1,          # RTL
                "FS_LONG_TIMEOUT": 2,
                "RTL_ALTITUDE": ALT,
                "RTL_AUTOLAND": 3,          # RTL does not use the landing part of the mission
            }
            parameters.update(rtl_options)
            companion = self.vortex_access_open(parameters)
            self.wait_ready_to_arm()

            def mission(east):
                return self.vortex_safe_items([
                    takeoff,
                    (mav.MAV_CMD_NAV_WAYPOINT, 600, 0, ALT),
                    (mav.MAV_CMD_NAV_WAYPOINT, 3000, east, ALT),        # FAR
                    (mav.MAV_CMD_DO_LAND_START, 0, 0, 0),
                    (mav.MAV_CMD_NAV_WAYPOINT, 900, -300, ALT),         # APPROACH
                    (mav.MAV_CMD_NAV_WAYPOINT, 600, 0, 40),
                    land,
                ])

            def fly_out():
                '''AUTO of the station, on the way to the far item. 1000 m from home the way back has 40 s or more'''
                self.set_parameter("SIM_RC_FAIL", 0)
                # the vehicle must see the RC link before a new loss can start
                self.delay_sim_time(2)
                self.change_mode("LOITER")
                self.set_current_waypoint(FAR, check_afterwards=False)
                self.change_mode("AUTO")
                self.wait_current_waypoint(FAR, timeout=20)
                self.wait_distance_to_home(1000, 2000, timeout=200)

            self.start_subtest("positive control: in the mission of the station the companion writes the mission")
            self.vortex_safe_start_mission(mission(0))
            self.wait_current_waypoint(FAR, timeout=180)
            self.vortex_safe_upload_accepted(companion, mission(50), "in the AUTO of the station")
            self.assert_mode_is("AUTO")
            self.wait_distance_to_home(1000, 2000, timeout=200)

            self.start_subtest("an RTL that does not use the mission: the companion writes it, and the RTL continues")
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=20)
            self.vortex_safe_upload_accepted(companion, mission(100), "in an RTL with no landing part")
            self.assert_mode_is("RTL")
            self.vortex_safe_comes_home("the RTL", 150, 60)

            self.start_subtest("RTL_AUTOLAND 1: the RTL, and then the landing part of the mission")
            self.set_parameter("RTL_AUTOLAND", 1)
            fly_out()
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=20)
            self.vortex_safe_mission_refused(companion, mission(0), "in the RTL that ends in the mission")
            self.wait_mode("AUTO", timeout=200)
            self.wait_current_waypoint(APPROACH, timeout=5)
            self.vortex_safe_mission_refused(companion, mission(0), "in the landing part after the RTL")

            self.start_subtest("RTL_AUTOLAND 2: the landing part of the mission at once")
            self.set_parameter("RTL_AUTOLAND", 2)
            fly_out()
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_current_waypoint(APPROACH, timeout=20)
            self.wait_mode("AUTO", timeout=5)
            self.vortex_safe_mission_refused(companion, mission(0), "in the landing part of the failsafe")
            self.vortex_access_assert_modes_refused(companion, ["LOITER", "RTL", "GUIDED"],
                                                    "in the landing part of the failsafe", commands=("NAV_RETURN_TO_LAUNCH",))

            self.progress("the mission of the failsafe goes to its landing item, and the vehicle goes down")
            self.wait_current_waypoint(7, timeout=300)
            # the approach has 40 m: below 20 m only the landing item takes the vehicle
            self.wait_altitude(-20, 20, relative=True, timeout=180)
            self.assert_mode_is("AUTO")
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_access_close(companion, mission=True)

    def VortexRuleMissionPlane(self):
        '''R3 on Plane: a mission that a failsafe flies belongs to the failsafe. With an RC loss and RTL_AUTOLAND 1 and 2 the
        companion cannot upload, clear or select an item, in the RTL and in the landing part. The mission stays, and the
        vehicle flies it to the landing item. In the AUTO of the station, and in an RTL that uses no mission
        (RTL_AUTOLAND 3), the upload of the companion is accepted (positive controls)

        Source: AP_ExternalControl_Plane::flies_mission() and companion_mission_rule(). RTL_AUTOLAND 4 has only the unit
        test. Expected vehicle time: 700 s'''
        mav = mavutil.mavlink
        self.vortex_safe_mission_fixed_wing(
            (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 40, 15),        # 15 degrees of pitch
            (mav.MAV_CMD_NAV_LAND, 1, 0, 0),
            {})

    def VortexRuleMissionQuadPlane(self):
        '''R3 on a QuadPlane: as VortexRuleMissionPlane, with a VTOL takeoff and a VTOL landing. Q_RTL_MODE is 0, because an
        aircraft with RTL_AUTOLAND cannot use QRTL. Expected vehicle time: 700 s'''
        mav = mavutil.mavlink
        self.vortex_safe_mission_fixed_wing(
            (mav.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 30),
            (mav.MAV_CMD_NAV_VTOL_LAND, 1, 0, 0),
            {"Q_RTL_MODE": 0})

    def VortexRuleMissionRover(self):
        '''R3 on Rover: after an RC loss the vehicle continues its mission (FS_THR_ENABLE 2). In the landing part of this
        mission the companion cannot upload, clear or select an item, and the vehicle drives the mission to its end. Before
        the RC loss the same upload is accepted (positive control).

        Then an RC loss gives RTL (FS_THR_ENABLE 1). RTL does not use the mission, so the companion can write it and
        select an item with "reset mission". The vehicle continues to home: the test measures the way

        Source: AP_ExternalControl_Rover::flies_mission(). Expected vehicle time: 250 s'''
        mav = mavutil.mavlink
        (FAR, LANDING, LAST) = (2, 4, 5)
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            companion = self.vortex_access_open({
                "FS_THR_ENABLE": 2,
                "FS_ACTION": 1,         # RTL
                "FS_TIMEOUT": 1.5,
            })
            self.wait_ready_to_arm()

            def mission(east):
                return self.vortex_safe_items([
                    (mav.MAV_CMD_NAV_WAYPOINT, 30, 0, 0),
                    (mav.MAV_CMD_NAV_WAYPOINT, 150, east, 0),           # FAR
                    (mav.MAV_CMD_DO_LAND_START, 0, 0, 0),
                    (mav.MAV_CMD_NAV_WAYPOINT, 150, 150, 0),            # LANDING
                    (mav.MAV_CMD_NAV_WAYPOINT, 100, 150, 0),            # LAST
                ])

            self.start_subtest("positive control: the mission of the station")
            self.vortex_safe_start_mission(mission(0))
            self.wait_current_waypoint(FAR, timeout=60)
            self.vortex_safe_upload_accepted(companion, mission(10), "in the AUTO of the station")

            self.start_subtest("an RC loss: the vehicle continues the mission, and the landing part starts")
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_statustext("Failsafe - Continuing Auto Mode", timeout=10, check_context=True)
            self.wait_current_waypoint(LANDING, timeout=120)
            self.assert_mode_is("AUTO")
            self.vortex_safe_mission_refused(companion, mission(0), "in the landing part, with an RC loss")
            self.vortex_access_assert_modes_refused(companion, ["HOLD", "RTL", "GUIDED"],
                                                    "in the landing part, with an RC loss", commands=("NAV_RETURN_TO_LAUNCH",))
            self.wait_current_waypoint(LAST, timeout=120)

            self.start_subtest("the RTL of an RC loss: a mission write and a restart do not change the way")
            self.set_parameters({"SIM_RC_FAIL": 0, "FS_THR_ENABLE": 1})
            self.delay_sim_time(3)
            self.change_mode("GUIDED")
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=15)
            self.vortex_safe_upload_accepted(companion, mission(0), "in the RTL")
            start = self.distance_to_home()
            self.vortex_safe_expect("the selection of the far item with a reset",
                                    self.vortex_command_result(companion, mav.MAV_CMD_DO_SET_MISSION_CURRENT, FAR, 1),
                                    mav.MAV_RESULT_ACCEPTED)
            nearest = start
            tstart = self.get_sim_time()
            while self.distance_to_home() > 20:
                nearest = min(nearest, self.distance_to_home())
                # the far item is 150 m from home. The vehicle can turn on 10 m
                if self.distance_to_home() > nearest + 10:
                    raise NotAchievedException("the vehicle left its way to home: %.0f m, then %.0f m" %
                                               (nearest, self.distance_to_home()))
                if self.get_sim_time() - tstart > 180:
                    raise NotAchievedException("the vehicle did not come home (%.0f m)" % self.distance_to_home())
            self.assert_mode_is("RTL")
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_access_close(companion, mission=True)

    # ---- the RC cut-off over MAVLink, with DDS ----

    def vortex_safe_cutoff_test(self, items, first_item, arm_mode, own_mode):
        '''the body of the three cut-off tests. first_item: the present item in flight. own_mode: a safety mode of the
        companion on this vehicle'''
        mav = mavutil.mavlink
        self.vortex_access_need_dds()
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open()
            self.vortex_safe_cut_off(False)
            self.wait_ready_to_arm()

            self.start_subtest("on the ground: the disarm of the companion")
            self.change_mode(arm_mode)
            self.arm_vehicle()
            self.vortex_safe_cut_off(True)
            self.vortex_safe_expect("a disarm with the cut-off on",
                                    self.vortex_command_result(companion, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0),
                                    mav.MAV_RESULT_DENIED)
            self.delay_sim_time(1)
            if not self.armed():
                raise NotAchievedException("the companion disarmed the vehicle with the cut-off on")
            self.vortex_safe_cut_off(False)
            self.vortex_safe_expect("a disarm after the cut-off",
                                    self.vortex_command_result(companion, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0),
                                    mav.MAV_RESULT_ACCEPTED)
            self.wait_disarmed(timeout=10)

            self.start_subtest("in AUTO: the mission")
            self.vortex_safe_start_mission(items)
            self.wait_current_waypoint(first_item, timeout=180)
            self.vortex_safe_cut_off(True)
            self.vortex_safe_mission_refused(companion, items, "with the cut-off on")
            if self.vortex_download_count(companion, MISSION) != len(items):
                raise NotAchievedException("the companion cannot read the mission with the cut-off on")
            self.vortex_safe_cut_off(False)
            self.vortex_safe_upload_accepted(companion, items, "after the cut-off")
            self.assert_mode_is("AUTO")

            self.start_subtest("in GUIDED: the safety modes")
            self.change_mode("GUIDED")
            self.vortex_safe_cut_off(True)
            self.vortex_access_assert_modes_refused(companion, self.vortex_access_safety_modes() + [own_mode],
                                                    "with the cut-off on", commands=("NAV_RETURN_TO_LAUNCH",))
            self.vortex_safe_cut_off(False)
            self.vortex_access_assert_mode_accepted(companion, own_mode, "after the cut-off")
        finally:
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1500)
            self.vortex_access_close(companion, mission=True)

    def VortexRuleCutOffPlane(self):
        '''R2, R3 on Plane: with the RC cut-off on, the companion does not disarm, writes no mission, selects no item and
        selects no mode over MAVLink. It can read. At most 1 s after the end of the cut-off each request is accepted (positive
        control). This test needs a build with DDS. Expected vehicle time: 150 s'''
        mav = mavutil.mavlink
        self.vortex_safe_cutoff_test(self.vortex_safe_items([
            (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 40, 15),
            (mav.MAV_CMD_NAV_WAYPOINT, 3000, 0, 60),
            (mav.MAV_CMD_NAV_WAYPOINT, 3000, 300, 60),
        ]), 2, "MANUAL", "LOITER")

    def VortexRuleCutOffQuadPlane(self):
        '''R2, R3 on a QuadPlane: as VortexRuleCutOffPlane, in forward flight and with a VTOL takeoff. QLOITER is the safety
        mode after the cut-off. This test needs a build with DDS. Expected vehicle time: 150 s'''
        mav = mavutil.mavlink
        self.vortex_safe_cutoff_test(self.vortex_safe_items([
            (mav.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 30),
            (mav.MAV_CMD_NAV_WAYPOINT, 3000, 0, 40),
            (mav.MAV_CMD_NAV_WAYPOINT, 3000, 300, 40),
        ]), 2, "QHOVER", "QLOITER")

    def VortexRuleCutOffRover(self):
        '''R2, R3 on Rover: as VortexRuleCutOffPlane, with HOLD as the safety mode. The vehicle stands still at the disarm.
        This test needs a build with DDS. Expected vehicle time: 100 s'''
        mav = mavutil.mavlink
        self.vortex_safe_cutoff_test(self.vortex_safe_items([
            (mav.MAV_CMD_NAV_WAYPOINT, 30, 0, 0),
            (mav.MAV_CMD_NAV_WAYPOINT, 800, 0, 0),
            (mav.MAV_CMD_NAV_WAYPOINT, 800, 50, 0),
        ]), 2, "HOLD", "HOLD")

    # ---- the update lock, with DDS ----

    def vortex_safe_update_lock(self, arm_mode, motor_test=None, channels=()):
        '''the body of the three update lock tests. motor_test: the parameters of DO_MOTOR_TEST, with a time of 10 s.
        channels: the outputs of the motors'''
        mav = mavutil.mavlink
        self.vortex_access_need_dds()
        ARM_CHANNEL = 10
        REFUSAL = "Update in progress"
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            companion = self.vortex_access_open({"RC%u_OPTION" % ARM_CHANNEL: AUX_ARM_DISARM})
            self.set_rc(ARM_CHANNEL, 1000)
            self.zero_throttle()
            self.change_mode(arm_mode)
            self.wait_ready_to_arm()
            sources = (
                ("the station", lambda: self.send_cmd(mav.MAV_CMD_COMPONENT_ARM_DISARM, p1=1)),
                ("the forced arm", lambda: self.send_cmd(mav.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=FORCE_ARM)),
                ("the sticks", self.vortex_stick_arm_attempt),
                ("the RC switch", lambda: self.set_rc(ARM_CHANNEL, 2000)),
                ("the aux function", lambda: self.vortex_try_aux_function_arm(AUX_ARM_DISARM)),
            )

            self.start_subtest("in the lease no source arms")
            self.vortex_write_update_lock(companion, 1800)
            for (what, attempt) in sources:
                self.progress("in the lease: %s" % what)
                self.vortex_assert_arm_refused(what, attempt, REFUSAL)
            self.set_rc(ARM_CHANNEL, 1000)

            if motor_test is not None:
                self.start_subtest("the motor test")
                idle = self.vortex_access_largest_output(channels, 1)
                self.vortex_safe_expect("the motor test in the lease",
                                        self.vortex_command_result(self.mav, mav.MAV_CMD_DO_MOTOR_TEST, *motor_test),
                                        mav.MAV_RESULT_FAILED)
                # two requests with no pause: the first one must not open the way for the second one
                for _ in range(2):
                    self.mav.mav.command_long_send(self.sysid_thismav(), 1, mav.MAV_CMD_DO_MOTOR_TEST, 0, *motor_test, 0)
                largest = self.vortex_access_largest_output(channels, 3)
                if largest > idle or self.armed():
                    raise NotAchievedException("the motor test in the lease: output %u (idle %u), armed %s" %
                                               (largest, idle, self.armed()))

                self.progress("no lock starts in a motor test: the vehicle is armed, and the motor test continues")
                self.vortex_write_update_lock(companion, 0)
                self.wait_ready_to_arm()
                self.vortex_safe_expect("the motor test after the lease",
                                        self.vortex_command_result(self.mav, mav.MAV_CMD_DO_MOTOR_TEST, *motor_test),
                                        mav.MAV_RESULT_ACCEPTED)
                running = self.vortex_access_largest_output(channels, 1)
                if running <= idle:
                    raise NotAchievedException("test error: the motor does not turn (output %u, idle %u)" % (running, idle))
                self.context_clear_collection("STATUSTEXT")
                self.vortex_assert_param_write_refused(self.mav, "DDS_UPD_LOCK", 1800, "a lock in the motor test")
                self.wait_statustext("Update lock refused: armed", timeout=5, check_context=True)
                running = self.vortex_access_largest_output(channels, 1)
                if running <= idle:
                    raise NotAchievedException("the refused lock stopped the motor (output %u, idle %u)" % (running, idle))
                self.wait_disarmed(timeout=15)
                self.assert_parameter_value("DDS_UPD_LOCK", 0)
            self.vortex_write_update_lock(self.mav, 0)

            self.start_subtest("positive control: after the lease each source arms")
            for (what, attempt) in sources:
                self.progress("after the lease: %s" % what)
                self.wait_ready_to_arm()
                attempt()
                self.wait_armed()
                self.disarm_vehicle(force=True)
                self.set_rc(ARM_CHANNEL, 1000)
        finally:
            self.set_rc(ARM_CHANNEL, 1000)
            self.set_parameter("DDS_UPD_LOCK", 0)
            self.vortex_access_close(companion)

    def VortexRuleUpdateLockPlane(self):
        '''while the update lease is above 0, the station, a forced arm, the sticks, an RC switch and an
        aux function do not arm. After the lease each one arms (positive control). A Plane with no VTOL has no motor test.
        This test needs a build with DDS. Expected vehicle time: 120 s'''
        self.vortex_safe_update_lock("FBWA")

    def VortexRuleUpdateLockQuadPlane(self):
        '''as VortexRuleUpdateLockPlane. The motor test (motor 1, 20 %, 10 s) is refused in the lease,
        and no lock starts in the test. This test needs a build with DDS. Expected vehicle time: 130 s'''
        # the VTOL motors of the QuadPlane frame of SITL are on the outputs 5 to 8
        self.vortex_safe_update_lock("QHOVER", motor_test=(1, 0, 20, 10, 1, 0), channels=range(5, 9))

    def VortexRuleUpdateLockRover(self):
        '''as VortexRuleUpdateLockPlane. The motor test (the throttle, 1812 us, 10 s, as in MotorTest) is
        refused in the lease, and no lock starts in the test. This test needs a build with DDS.
        Expected vehicle time: 130 s'''
        self.vortex_safe_update_lock("MANUAL", motor_test=(1, mavutil.mavlink.MOTOR_TEST_THROTTLE_PWM, 1812, 10, 1, 0),
                                     channels=(3,))

    # ---- an upload in flight ----

    def vortex_safe_stopped_upload(self, companion, items, where):
        '''the companion starts an upload and sends no item. The upload ends by itself after 8 s, and the mission stays'''
        old = self.vortex_access_mission()
        self.vortex_drain(companion)
        companion.mav.mission_count_send(self.sysid_thismav(), 1, len(items), MISSION)
        if self.vortex_wait_on(companion, ["MISSION_REQUEST", "MISSION_REQUEST_INT"], 5) is None:
            raise NotAchievedException("%s: the vehicle did not ask for an item" % where)
        # only the link of the upload gets this text
        if self.vortex_wait_on(companion, "STATUSTEXT", 15, lambda m: "mission not changed" in m.text) is None:
            raise NotAchievedException("%s: no text at the end of the stopped upload" % where)
        self.vortex_safe_expect("the mission after a stopped upload %s" % where, self.vortex_access_mission(), old)

    def VortexRuleUploadRover(self):
        '''R4 on Rover: an upload of the companion while the vehicle drives. A stopped upload leaves the old mission and its
        way. A complete one gives the new way: the vehicle drives to the new place and does not go to the old one. Then the
        companion cuts the mission after the present item, and the vehicle ends there

        The two ways are 120 m apart at their ends. The limit of the track is 5 m: the turn at 5 m/s needs up to 3 m, and
        the position error of SITL is less than 2 m. Expected vehicle time: 200 s'''
        mav = mavutil.mavlink
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            companion = self.vortex_access_open()
            self.wait_ready_to_arm()
            home = self.home_position_as_mav_location()

            def mission(points):
                return self.vortex_safe_items([(mav.MAV_CMD_NAV_WAYPOINT, n, e, 0) for (n, e) in points])

            self.vortex_safe_start_mission(mission([(20, 0), (200, 0), (200, 60), (0, 60)]))
            self.wait_current_waypoint(2, timeout=60)

            self.start_subtest("a stopped upload")
            new = mission([(20, 0), (200, 0), (200, -60), (160, -60), (0, -60)])
            self.vortex_safe_stopped_upload(companion, new, "in the drive")
            self.assert_mode_is("AUTO")

            self.start_subtest("a complete upload: the new way")
            self.vortex_safe_upload_accepted(companion, new, "in the drive")
            self.wait_current_waypoint(3, timeout=90)
            self.wait_current_waypoint(4, timeout=60)
            corner = self.offset_location_ne(home, 200, -60)
            distance = self.get_distance(self.mav.location(), corner)
            self.progress("at the item change the vehicle is %.1f m from the new corner" % distance)
            # WP_RADIUS is 2 m, and the vehicle drives on while the test reads the item
            if distance > 10:
                raise NotAchievedException("the vehicle is %.1f m from the new corner" % distance)

            self.start_subtest("a cut after the present item")
            self.vortex_safe_upload_accepted(companion, new[:5], "with the present item as the last one")
            self.wait_statustext("Mission Complete", timeout=60, check_context=True)
            self.wait_groundspeed(0, 0.5, timeout=20)
            distance = self.get_distance(self.mav.location(), self.offset_location_ne(home, 160, -60))
            if distance > 5:
                raise NotAchievedException("the vehicle stopped %.1f m from the last item" % distance)
            self.assert_mode_is("AUTO")
        finally:
            self.vortex_access_close(companion, mission=True)

    def VortexRuleUploadQuadPlane(self):
        '''R4 on a QuadPlane: an upload of the companion in two parts of the flight.
        1. In hover, in a VTOL loiter item: the hover continues, and no transition starts.
        2. In the VTOL landing: the new mission has the same landing item. The aircraft lands and disarms at home.
        In each part a stopped upload leaves the old mission.

        The altitude limit of the hover is 5 m: SITL holds 1 m, and the barometer drifts less than 1 m in this time. The
        landing must be less than 10 m from home (VTOL landings of the QuadPlane tests are in 5 m). Expected vehicle
        time: 200 s'''
        mav = mavutil.mavlink
        (LOITER, LAND) = (3, 4)
        ALT = 30
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            companion = self.vortex_access_open()
            self.wait_ready_to_arm()

            def mission(tag):
                return self.vortex_safe_items([
                    (mav.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, ALT),
                    # a hover, as in vortex_nav_guided_segments()
                    (mav.MAV_CMD_DO_VTOL_TRANSITION, 0, 0, 0, mav.MAV_VTOL_STATE_MC),
                    (mav.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, ALT),          # LOITER
                    (mav.MAV_CMD_NAV_VTOL_LAND, 1, 0, 0),               # LAND
                    (mav.MAV_CMD_JUMP_TAG, 0, 0, 0, tag),               # it shows which mission the aircraft has
                ])

            def assert_hover(where):
                m = self.assert_receive_message("EXTENDED_SYS_STATE", timeout=10)
                if m.vtol_state != mav.MAV_VTOL_STATE_MC:
                    raise NotAchievedException("%s: the VTOL state is %u, want MC" % (where, m.vtol_state))

            self.set_message_rate_hz("EXTENDED_SYS_STATE", 5)
            self.vortex_safe_start_mission(mission(1))
            self.wait_current_waypoint(LOITER, timeout=90)
            # the climb ends
            self.delay_sim_time(5)

            self.start_subtest("in hover")
            alt = self.get_altitude(relative=True)
            self.vortex_safe_stopped_upload(companion, mission(2), "in hover")
            self.vortex_safe_upload_accepted(companion, mission(2), "in hover")
            tend = self.get_sim_time() + 10
            while self.get_sim_time() < tend:
                assert_hover("in hover")
                if abs(self.get_altitude(relative=True) - alt) > 5:
                    raise NotAchievedException("the height changed from %.1f m to %.1f m" %
                                               (alt, self.get_altitude(relative=True)))
            self.assert_current_waypoint(LOITER)

            self.start_subtest("in the VTOL landing")
            self.set_current_waypoint(LAND)
            self.wait_altitude(5, ALT - 5, relative=True, timeout=60)
            self.vortex_safe_upload_accepted(companion, mission(3), "in the landing")
            self.assert_mode_is("AUTO")
            assert_hover("in the landing")
            self.wait_disarmed(timeout=120)
            distance = self.distance_to_home()
            if distance > 10:
                raise NotAchievedException("the aircraft landed %.1f m from home" % distance)
        finally:
            self.vortex_access_close(companion, mission=True)

    # ---- a companion segment: the resume after a mode change ----

    def vortex_safe_segment_mission(self, takeoff, alt, time_s, distance_m):
        '''the way to the segment, the limits, the segment (item 4), and a place 1000 m on the other side'''
        mav = mavutil.mavlink
        items = self.vortex_safe_items([
            takeoff,
            (mav.MAV_CMD_NAV_WAYPOINT, 30 if self.is_rover() else 300, 0, alt),
            (mav.MAV_CMD_DO_GUIDED_LIMITS, 0, 0, 0, time_s),
            (mav.MAV_CMD_NAV_GUIDED_ENABLE, 0, 0, alt, 1),
            (mav.MAV_CMD_NAV_WAYPOINT, -1000, 0, alt),
        ])
        # the parameter 4 of the limits is the distance
        (frame, command, p1, p2, p3, _, x, y, z) = items[3]
        items[3] = (frame, command, p1, p2, p3, distance_m, x, y, z)
        return items

    def vortex_safe_segment_target(self, north, alt):
        '''the station gives a target in the segment, north of home. It does not change the mode'''
        loc = self.offset_location_ne(self.home_position_as_mav_location(), north, 0)
        self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_REPOSITION, p1=-1, p2=0, p5=int(loc.lat * 1e7), p6=int(loc.lng * 1e7),
                         p7=alt, frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)

    def vortex_safe_segment_resume(self, takeoff, alt, pause_mode):
        '''the body of the two time tests: the time limit counts from the first start of the segment. A person selects
        pause_mode for 15 s, and then AUTO'''
        (SEGMENT, NEXT) = (4, 5)
        TIME_S = 60
        self.context_push()
        try:
            self.wait_ready_to_arm()
            self.vortex_safe_start_mission(self.vortex_safe_segment_mission(takeoff, alt, TIME_S, 0))
            self.wait_current_waypoint(SEGMENT, timeout=180)
            start = self.get_sim_time()
            self.delay_sim_time(10)
            self.change_mode(pause_mode)
            self.delay_sim_time(15)
            self.change_mode("AUTO")
            self.wait_current_waypoint(SEGMENT, timeout=5)
            if self.get_sim_time() - start > TIME_S - 10:
                raise NotAchievedException("test error: the pause was too long")
            # a second start at the AUTO would end the segment 25 s later than this
            self.wait_current_waypoint(NEXT, timeout=TIME_S)
            took = self.get_sim_time() - start
            self.progress("the segment ended %.1f s after its first start, the limit is %u s" % (took, TIME_S))
            # 1 s for the read of the item at the start and at the end, and 3 s for a slow computer (speedup 10)
            if took < TIME_S - 3 or took > TIME_S + 5:
                raise NotAchievedException("the segment ended after %.1f s, the limit is %u s" % (took, TIME_S))
            self.assert_mode_is("AUTO")
        finally:
            self.vortex_access_close(mission=True)

    def VortexRuleSegmentResumePlane(self):
        '''the time limit of a companion segment on Plane stays when a person selects LOITER and then AUTO: it counts from the
        first start of the segment. The segment ends in AUTO, and the mission continues. VortexPlaneNavGuided proves the
        limits with no mode change. Expected vehicle time: 130 s'''
        self.vortex_safe_segment_resume((mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 40, 15), 60, "LOITER")

    def VortexRuleSegmentResumeQuadPlane(self):
        '''as VortexRuleSegmentResumePlane, on a QuadPlane. Expected vehicle time: 150 s'''
        self.vortex_safe_segment_resume((mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 30), 30, "LOITER")

    def VortexRuleSegmentResumeRover(self):
        '''the limits of a companion segment on Rover stay when a person selects HOLD and then AUTO.
        1. The time limit counts from the first start of the segment.
        2. The distance limit is from the first start position. The station gives a target 200 m away, the vehicle drives
           20 m, and a person selects HOLD and AUTO. The segment ends 40 m from its first start, and not 60 m

        The limit of the check is 40 m to 48 m: the vehicle drives with 5 m/s at most, and the item change needs less than
        1 s to come here (speedup 10). Expected vehicle time: 200 s'''
        (SEGMENT, NEXT) = (4, 5)
        DISTANCE_M = 40
        way = (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 10, 0, 0)
        self.vortex_safe_segment_resume(way, 0, "HOLD")

        self.start_subtest("the distance limit")
        self.context_push()
        try:
            self.wait_ready_to_arm()
            self.vortex_safe_start_mission(self.vortex_safe_segment_mission(way, 0, 300, DISTANCE_M))
            self.wait_current_waypoint(SEGMENT, timeout=60)
            origin = self.sim_location()

            def driven():
                return self.get_distance(self.sim_location(), origin)
            self.vortex_safe_segment_target(230, 0)
            self.vortex_safe_wait("20 m in the segment", lambda: driven() > 20, 60)
            self.change_mode("HOLD")
            self.delay_sim_time(5)
            self.change_mode("AUTO")
            self.wait_current_waypoint(SEGMENT, timeout=5)
            self.vortex_safe_segment_target(230, 0)
            last = [0.0]

            def ended():
                last[0] = driven()
                if last[0] > DISTANCE_M + 8:
                    raise NotAchievedException("the segment continues %.1f m from its first start, the limit is %u m" %
                                               (last[0], DISTANCE_M))
                return self.current_waypoint() == NEXT
            self.vortex_safe_wait("the end of the segment", ended, 90)
            self.progress("the segment ended %.1f m from its first start" % last[0])
            if last[0] < DISTANCE_M - 2:
                raise NotAchievedException("the segment ended %.1f m from its first start, the limit is %u m" %
                                           (last[0], DISTANCE_M))
            self.assert_mode_is("AUTO")
        finally:
            self.vortex_access_close(mission=True)

    # ---- a companion segment: a mission that a failsafe flies, with DDS ----

    def vortex_safe_segment_failsafe(self, parameters, items, segment, start_failsafe, mission_ends):
        '''the body of the three tests. In the AUTO of the station the segment stays active for 5 s (control). In the mission
        of a failsafe it ends at once, and the next item starts'''
        ENDED = "Guided segment: ended, failsafe"
        self.vortex_access_need_dds()
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            # a companion has control only while a fence limits the distance. No companion sends a heartbeat here. The
            # control below ends before the loss action, which comes after 10 s (vortex_set_dds_cutoff_channel)
            wanted = {"FENCE_TYPE": 2, "FENCE_RADIUS": 5000, "FENCE_ACTION": 1, "DDS_LOSS_ACT": 0}
            wanted.update(parameters)
            self.set_parameters(wanted)
            self.vortex_set_dds_cutoff_channel()
            self.reboot_sitl()
            self.wait_ready_to_arm()
            self.vortex_safe_start_mission(items())
            self.do_fence_enable()
            self.wait_current_waypoint(2, timeout=180)

            self.start_subtest("positive control: in the AUTO of the station the segment stays active")
            self.set_current_waypoint(segment)
            # half of the heartbeat time limit of 10 s
            self.delay_sim_time(5)
            self.assert_current_waypoint(segment)
            if self.statustext_in_collections(ENDED):
                raise NotAchievedException("the segment ended with no failsafe")
            self.set_current_waypoint(2)

            self.start_subtest("in the mission of the failsafe the segment ends at once")
            self.context_clear_collection("STATUSTEXT")
            start_failsafe()
            self.wait_statustext(ENDED, timeout=240, check_context=True)
            self.wait_current_waypoint(segment + 1, timeout=5)
            self.assert_mode_is("AUTO")
            mission_ends()
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.do_fence_disable()
            self.vortex_access_close(mission=True)

    def vortex_safe_segment_failsafe_fixed_wing(self, takeoff, land):
        mav = mavutil.mavlink
        SEGMENT = 5

        def start_failsafe():
            self.wait_distance_to_home(700, 2000, timeout=200)
            self.set_parameter("SIM_RC_FAIL", 1)

        def mission_ends():
            self.wait_current_waypoint(SEGMENT + 2, timeout=240)
            self.wait_altitude(-20, 20, relative=True, timeout=180)
        self.vortex_safe_segment_failsafe(
            {
                "THR_FAILSAFE": 1,
                "FS_SHORT_ACTN": 3,
                "FS_LONG_ACTN": 1,
                "FS_LONG_TIMEOUT": 2,
                "RTL_AUTOLAND": 2,
            },
            lambda: self.vortex_safe_items([
                takeoff,
                (mav.MAV_CMD_NAV_WAYPOINT, 3000, 0, 60),
                (mav.MAV_CMD_DO_LAND_START, 0, 0, 0),
                (mav.MAV_CMD_NAV_WAYPOINT, 900, -300, 60),
                (mav.MAV_CMD_NAV_GUIDED_ENABLE, 0, 0, 60, 1),       # SEGMENT
                (mav.MAV_CMD_NAV_WAYPOINT, 600, 0, 40),
                land,
            ]),
            SEGMENT, start_failsafe, mission_ends)

    def VortexRuleSegmentFailsafePlane(self):
        '''R2 on Plane: an RC loss flies the landing part of the mission (RTL_AUTOLAND 2), and that part has a companion
        segment. Nothing flies the segment, so the vehicle ends it at once with a text, and it flies on to the landing item. In
        the AUTO of the station the same segment stays active (positive control). This test needs a build with DDS

        Source: Plane::verify_nav_guided_enable(). Expected vehicle time: 350 s'''
        mav = mavutil.mavlink
        self.vortex_safe_segment_failsafe_fixed_wing((mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 40, 15), (mav.MAV_CMD_NAV_LAND, 1, 0, 0))

    def VortexRuleSegmentFailsafeQuadPlane(self):
        '''as VortexRuleSegmentFailsafePlane, on a QuadPlane with a VTOL takeoff and a VTOL landing. Expected vehicle time:
        350 s'''
        mav = mavutil.mavlink
        self.vortex_safe_segment_failsafe_fixed_wing((mav.MAV_CMD_NAV_VTOL_TAKEOFF, 0, 0, 30),
                                                     (mav.MAV_CMD_NAV_VTOL_LAND, 1, 0, 0))

    def VortexRuleSegmentFailsafeRover(self):
        '''R2 on Rover: after an RC loss the vehicle continues its mission (FS_THR_ENABLE 2), and the landing part has a
        companion segment. The segment ends at once with a text, and the vehicle drives to the last item. In the AUTO of the
        station the same segment stays active (positive control). This test needs a build with DDS

        Source: ModeAuto::verify_nav_guided_enable() of Rover. Expected vehicle time: 200 s'''
        mav = mavutil.mavlink
        LAST = (100, 60)

        def start_failsafe():
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_statustext("Failsafe - Continuing Auto Mode", timeout=10, check_context=True)

        def mission_ends():
            place = self.offset_location_ne(self.home_position_as_mav_location(), *LAST)
            # WP_RADIUS is 2 m, and the vehicle stops after the last item
            self.vortex_safe_wait("5 m from the last item", lambda: self.get_distance(self.mav.location(), place) < 5, 90)
        self.vortex_safe_segment_failsafe(
            {"FS_THR_ENABLE": 2, "FS_ACTION": 1, "FS_TIMEOUT": 1.5},
            lambda: self.vortex_safe_items([
                (mav.MAV_CMD_NAV_WAYPOINT, 20, 0, 0),
                (mav.MAV_CMD_NAV_WAYPOINT, 150, 0, 0),
                (mav.MAV_CMD_DO_LAND_START, 0, 0, 0),
                (mav.MAV_CMD_NAV_WAYPOINT, 150, 60, 0),
                (mav.MAV_CMD_NAV_GUIDED_ENABLE, 0, 0, 0, 1),
                (mav.MAV_CMD_NAV_WAYPOINT, LAST[0], LAST[1], 0),
            ]),
            5, start_failsafe, mission_ends)

    # ---- the fence ----

    def vortex_safe_fence_off_and_on(self, mode, action_mode):
        '''the vehicle is outside its fence, and FENCE_ENABLE is 0. The fence comes on: the action. A person selects mode, and
        the fence goes off and on in less than 10 s: the action comes again'''
        self.change_mode(mode)
        self.set_parameter("FENCE_ENABLE", 1)
        self.wait_mode(action_mode, timeout=5)
        start = self.get_sim_time()
        self.change_mode(mode)
        self.set_parameter("FENCE_ENABLE", 0)
        self.delay_sim_time(2)
        self.assert_mode_is(mode)
        took = self.get_sim_time() - start
        if took > 8:
            raise NotAchievedException("test error: %.1f s after the change to %s, want less than 10 s" % (took, mode))
        self.set_parameter("FENCE_ENABLE", 1)
        self.wait_mode(action_mode, timeout=5)

    def VortexRuleFenceOffAndOnPlane(self):
        '''a fence that comes on again gives a new breach on Plane: the ceiling is 30 m, and the aircraft flies at 60 m. The
        first breach gives RTL (positive control). The person selects LOITER, and FENCE_OPTIONS 0 permits it. Plane examines
        the fence 3 times in a second, so 5 s are sufficient. Expected vehicle time: 60 s'''
        self.context_push()
        try:
            self.set_parameters({
                "FENCE_ENABLE": 0,
                "FENCE_TYPE": 1,
                "FENCE_ACTION": 1,
                "FENCE_ALT_MAX": 30,
                "FENCE_OPTIONS": 0,
                "RTL_ALTITUDE": 60,
            })
            self.wait_ready_to_arm()
            self.takeoff(60, mode="TAKEOFF", timeout=90)
            self.vortex_safe_fence_off_and_on("LOITER", "RTL")
        finally:
            self.set_parameter("FENCE_ENABLE", 0)
            self.vortex_access_close()

    def VortexRuleFenceOffAndOnRover(self):
        '''a fence that comes on again gives a new breach on Rover. FENCE_RADIUS is 0, so each place is outside, and the
        vehicle stands still. The first breach gives HOLD (positive control). Expected vehicle time: 40 s'''
        self.context_push()
        try:
            self.set_parameters({
                "FENCE_ENABLE": 0,
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 2,      # HOLD
                "FENCE_RADIUS": 0,
            })
            self.change_mode("MANUAL")
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.vortex_safe_fence_off_and_on("MANUAL", "HOLD")
        finally:
            self.set_parameter("FENCE_ENABLE", 0)
            self.vortex_access_close()

    def vortex_safe_fence_second_breach(self, mode, action_mode, parameter, near, far):
        '''the vehicle is outside its fence with the value near, and inside with the value far. The first breach has its
        action. A person selects mode, the breach ends, and it comes again in the 10 s:
        1. It ends again in the 10 s: the mode stays.
        2. It is there at the end of the 10 s: the action comes then, and not before'''
        def second_breach():
            '''returns the vehicle time before the mode change'''
            self.set_parameter(parameter, near)
            self.wait_mode(action_mode, timeout=5)
            start = self.get_sim_time()
            self.change_mode(mode)
            # Plane examines the fence 3 times in a second
            for value in (far, near):
                self.set_parameter(parameter, value)
                self.delay_sim_time(1)
            return start

        self.set_parameters({parameter: far, "FENCE_ENABLE": 1})
        self.change_mode(mode)

        self.start_subtest("the second breach ends in time")
        start = second_breach()
        self.set_parameter(parameter, far)
        if self.get_sim_time() > start + 8:
            raise NotAchievedException("test error: the second breach was not back in time")
        while self.get_sim_time() < start + 15:
            self.assert_mode_is(mode)

        self.start_subtest("the second breach stays")
        start = second_breach()
        while self.get_sim_time() < start + 9:
            self.assert_mode_is(mode)
        # the mode change needs less than 1 s, and the HEARTBEAT comes one time in a second
        self.wait_mode(action_mode, timeout=5)

    def VortexRuleFenceSecondBreachPlane(self):
        '''a second breach in the 10 s of the manual recovery on Plane, with FENCE_ACTION 1 (RTL). The aircraft flies at
        60 m, and the ceiling moves between 30 m and 500 m. The person selects LOITER. The rule for a return of a failsafe
        (Plane::fence_return_continues()) has no flight here. Expected vehicle time: 90 s'''
        self.context_push()
        try:
            self.set_parameters({
                "FENCE_ENABLE": 0,
                "FENCE_TYPE": 1,
                "FENCE_ACTION": 1,
                "FENCE_ALT_MAX": 500,
                "FENCE_OPTIONS": 0,
                "RTL_ALTITUDE": 60,
            })
            self.wait_ready_to_arm()
            self.takeoff(60, mode="TAKEOFF", timeout=90)
            self.vortex_safe_fence_second_breach("LOITER", "RTL", "FENCE_ALT_MAX", 30, 500)
        finally:
            self.set_parameter("FENCE_ENABLE", 0)
            self.vortex_access_close()

    def VortexRuleFenceSecondBreachRover(self):
        '''a second breach in the 10 s of the manual recovery on Rover, with FENCE_ACTION 2 (HOLD). The vehicle stands
        still. With FENCE_RADIUS 0 each place is outside. Expected vehicle time: 70 s'''
        self.context_push()
        try:
            self.set_parameters({
                "FENCE_ENABLE": 0,
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 2,      # HOLD
                "FENCE_RADIUS": 300,
            })
            self.change_mode("MANUAL")
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.vortex_safe_fence_second_breach("MANUAL", "HOLD", "FENCE_RADIUS", 0, 300)
        finally:
            self.set_parameter("FENCE_ENABLE", 0)
            self.vortex_access_close()

    # ---- the lists for the vehicle files ----

    # the reasons of the skips. A run of a test by its name ignores them
    VORTEX_VEHICLE_SAFETY_DISABLED = {
        "VortexRuleCutOffPlane": DDS_REASON,
        "VortexRuleCutOffQuadPlane": DDS_REASON,
        "VortexRuleCutOffRover": DDS_REASON,
        "VortexRuleUpdateLockPlane": DDS_REASON,
        "VortexRuleUpdateLockQuadPlane": DDS_REASON,
        "VortexRuleUpdateLockRover": DDS_REASON,
        "VortexRuleSegmentFailsafePlane": DDS_REASON,
        "VortexRuleSegmentFailsafeQuadPlane": DDS_REASON,
        "VortexRuleSegmentFailsafeRover": DDS_REASON,
    }

    # speedup 10: a request of the companion needs some milliseconds of the computer, that is less than 1 s of the flight

    def vortex_vehicle_safety_tests_plane(self):
        return [
            Test(self.VortexRuleMissionPlane, speedup=10),
            Test(self.VortexRuleSegmentResumePlane, speedup=10),
            Test(self.VortexRuleFenceOffAndOnPlane, speedup=10),
            Test(self.VortexRuleFenceSecondBreachPlane, speedup=10),
            Test(self.VortexRuleCutOffPlane, speedup=10),
            Test(self.VortexRuleUpdateLockPlane, speedup=10),
            Test(self.VortexRuleSegmentFailsafePlane, speedup=10),
            # signing and the classes of the links: the code is common, but the arming class is of the vehicle
            self.VortexSigningExemption,
            self.VortexUnsignedLinkRestricted,
            self.VortexLinkClassAtBoot,
        ]

    def vortex_vehicle_safety_tests_quadplane(self):
        return [
            Test(self.VortexRuleMissionQuadPlane, speedup=10),
            Test(self.VortexRuleUploadQuadPlane, speedup=8),
            Test(self.VortexRuleSegmentResumeQuadPlane, speedup=10),
            Test(self.VortexRuleCutOffQuadPlane, speedup=10),
            Test(self.VortexRuleUpdateLockQuadPlane, speedup=10),
            Test(self.VortexRuleSegmentFailsafeQuadPlane, speedup=10),
        ]

    def vortex_vehicle_safety_tests_rover(self):
        return [
            Test(self.VortexRuleMissionRover, speedup=10),
            Test(self.VortexRuleUploadRover, speedup=8),
            Test(self.VortexRuleSegmentResumeRover, speedup=10),
            Test(self.VortexRuleFenceOffAndOnRover, speedup=10),
            Test(self.VortexRuleFenceSecondBreachRover, speedup=10),
            Test(self.VortexRuleCutOffRover, speedup=10),
            Test(self.VortexRuleUpdateLockRover, speedup=10),
            Test(self.VortexRuleSegmentFailsafeRover, speedup=10),
            self.VortexSigningExemption,
            self.VortexUnsignedLinkRestricted,
            self.VortexLinkClassAtBoot,
        ]
