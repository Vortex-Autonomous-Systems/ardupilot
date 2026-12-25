'''
Tests of an external position (VIO) as the second source of the EKF, for Copter.

The path has two parts. The tests use a different simulation for each one:

1. AP_VisualOdom and EKF3: the simulated Vicon on SERIAL5 sends only VISION_POSITION_ESTIMATE. This message gives the same
   data as /ap/tf: a position and an attitude, with no velocity, no quality and no reset counter.
2. /ap/tf: vortex_dds_agent.py sends the true place of the simulator. This test needs a build with DDS.

The vehicle does not select the source itself. The pilot selects it with a switch (RCn_OPTION 90), as in these tests.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import math

from pymavlink import mavutil
from pymavlink import quaternion

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

from vortex_dds_agent import DDSAgent

VISION_SENSOR = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_VISION_POSITION


class VortexVisionTests:
    '''mixin for the Copter test suite'''

    VX_SOURCE_CHANNEL = 8
    VX_SOURCE_GPS = 1000
    VX_SOURCE_VISION = 1500

    # The pilot selects the external position 2 s after the GPS loss. The EKF flies with its inertial sensors in this time,
    # and the external position continues from there. The error of the simulated sensors is less than 0.5 m in 2 s. The
    # limit is far below the 10 m that the position watch of a person sees, and above the movement of a hover
    VX_VISION_HOLD_M = 3
    # the GPS is good: only the movement of a hover, less than 1 m
    VX_GPS_HOLD_M = 2
    # the EKF gives the position up 7 s after the last data (posRetryTimeNoVel_ms), and the EKF check needs 1 s more
    VX_FAILSAFE_S = (5, 12)

    def vortex_vision_params(self):
        '''the fleet failsafe settings, with the external position as source set 2. The height stays with the baro and the
        heading with the compass. There is no velocity in the data, so no velocity source'''
        wanted = self.vortex_fault_airframe_params()
        wanted.update({
            "VISO_TYPE": 1,
            "EK3_SRC2_POSXY": 6,
            "EK3_SRC2_VELXY": 0,
            "EK3_SRC2_POSZ": 1,
            "EK3_SRC2_VELZ": 0,
            "EK3_SRC2_YAW": 1,
            "RC%u_OPTION" % self.VX_SOURCE_CHANNEL: 90,
        })
        return wanted

    def vortex_vision_open(self):
        '''the vehicle with the simulated Vicon. The caller has the context'''
        self.set_rc(self.VX_SOURCE_CHANNEL, self.VX_SOURCE_GPS)
        wanted = self.vortex_vision_params()
        wanted.update({
            "SERIAL5_PROTOCOL": 2,
            "SIM_VICON_TMASK": 1,       # VISION_POSITION_ESTIMATE only
        })
        self.set_parameters(wanted)
        self.customise_SITL_commandline(["--serial5=sim:vicon:"])

    def vortex_vision_close(self):
        '''for a finally block'''
        self.set_rc(self.VX_SOURCE_CHANNEL, self.VX_SOURCE_GPS)
        self.set_rc(3, 1000)
        self.set_parameters({
            "SIM_GPS1_ENABLE": 1,
            "SIM_VICON_FAIL": 0,
            "SIM_VICON_GLIT_X": 0,
            "SIM_VICON_YAW": 0,
        })
        self.disarm_vehicle(force=True)
        self.context_pop()
        self.reboot_sitl()

    def vortex_vision_select(self, pwm):
        '''the pilot moves the switch for the source'''
        self.set_rc(self.VX_SOURCE_CHANNEL, pwm)
        self.vortex_fault_wait_text("Using EKF Source Set %u" % (1 if pwm == self.VX_SOURCE_GPS else 2), 5)

    def vortex_vision_lose_gps(self):
        '''the GPS stops, and the pilot selects the external position 2 s later'''
        self.vortex_fault_mark()
        self.set_parameter("SIM_GPS1_ENABLE", 0)
        self.delay_sim_time(2, reason="the time that the pilot needs")
        self.vortex_vision_select(self.VX_SOURCE_VISION)

    def vortex_vision_assert_near(self, place, limit, what):
        '''the true place of the vehicle'''
        distance = self.get_distance(self.sim_location(), place)
        self.progress("%s: %.2f m, the limit is %.1f m" % (what, distance, limit))
        if distance > limit:
            raise NotAchievedException("%s: %.2f m, the limit is %.1f m" % (what, distance, limit))

    def vortex_vision_return_home(self, home, limit):
        '''RTL with the present source, and a landing at the true home'''
        self.change_mode("RTL")
        self.wait_disarmed(timeout=200)
        self.vortex_vision_assert_near(home, limit, "the landing place from home")

    def VortexVisionGpsLoss(self):
        '''the GPS is lost, and the vehicle continues with an external position: LOITER, a GUIDED target of 40 m and RTL.

        The mode stays, no EKF failsafe comes, and the true place stays in the limit. The position ends 7 s after the last
        GPS data with no other source, so 30 s in LOITER prove that the EKF uses the external position. Source:
        NavEKF3_core::SelectVelPosFusion() and AP_NavEKF_Source::align_inactive_sources(). It does not prove a source
        change with no person: the vehicle has none'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.vortex_vision_open()
            self.wait_ready_to_arm()
            home = self.sim_location()

            self.start_subtest("LOITER")
            self.takeoff(15, mode="LOITER")
            self.delay_sim_time(5, reason="the vehicle holds its position")
            place = self.sim_location()
            alt = self.vortex_fault_true_alt()
            self.vortex_vision_lose_gps()
            self.vortex_fault_hold(30, "LOITER", alt_ref=alt, alt_limit=2, dist_limit=self.VX_VISION_HOLD_M)
            self.vortex_vision_assert_near(place, self.VX_VISION_HOLD_M, "the movement since the GPS loss")
            self.vortex_fault_assert_no_text("failsafe", "variance")

            self.start_subtest("a GUIDED target 40 m to the north")
            self.change_mode("GUIDED")
            start = self.sim_location()
            local = self.assert_receive_message("LOCAL_POSITION_NED", timeout=5)
            self.fly_guided_move_local(local.x + 40, local.y, 15)
            self.delay_sim_time(5, reason="the vehicle stops")
            self.vortex_vision_assert_near(self.offset_location_ne(start, 40, 0), self.VX_VISION_HOLD_M,
                                           "the true place from the target")
            self.assert_mode_is("GUIDED")

            self.start_subtest("RTL")
            self.vortex_vision_return_home(home, self.VX_VISION_HOLD_M)
            self.vortex_fault_assert_no_text("failsafe", "variance")
        finally:
            self.vortex_vision_close()

    def VortexVisionLost(self):
        '''the GPS is lost, and then the external position is lost too: the vehicle holds its height in ALT_HOLD.

        The EKF failsafe comes 7 s to 9 s after the last data (FS_EKF_ACTION 2). The place is not known then, so the test
        examines only the height. The throttle stick is in its middle. The hold of 30 s is shorter than FS_EKF_HOLD_S (60 s),
        so no landing comes (VortexNoPositionLands has it). The GPS returns, and the pilot selects it. The switch of the
        source is no act for the flight: the vehicle holds its place in BRAKE after 5 s. Then the pilot selects RTL'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.vortex_vision_open()
            self.wait_ready_to_arm()
            home = self.sim_location()
            self.takeoff(15, mode="LOITER")
            self.delay_sim_time(5, reason="the vehicle holds its position")
            alt = self.vortex_fault_true_alt()
            self.vortex_vision_lose_gps()
            self.vortex_fault_hold(15, "LOITER", dist_limit=self.VX_VISION_HOLD_M)

            self.start_subtest("the external position stops: hold the height")
            self.vortex_fault_mark()
            tstart = self.get_sim_time()
            self.set_parameter("SIM_VICON_FAIL", 1)
            self.vortex_fault_wait_text("EKF Failsafe: changed to", 30)
            seconds = self.get_sim_time() - tstart
            self.progress("the EKF failsafe came %.1f s after the last external position" % seconds)
            (early, late) = self.VX_FAILSAFE_S
            if not early < seconds < late:
                raise NotAchievedException("the EKF failsafe came after %.1f s, want %u s to %u s" % (seconds, early, late))
            self.wait_mode("ALT_HOLD", timeout=5)
            # the baro loop needs about 1 m after a change of the mode (VortexFaultGPSLoss has the same limit)
            self.vortex_fault_hold(30, "ALT_HOLD", alt_ref=alt, alt_limit=3)

            self.start_subtest("the GPS returns")
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.vortex_vision_select(self.VX_SOURCE_GPS)
            self.wait_ekf_happy(timeout=90)
            self.vortex_fault_wait_text("EKF Failsafe Cleared", 30)
            self.vortex_fault_wait_text("Nav: position good, home in", 15)
            self.wait_mode("BRAKE", timeout=5)
            self.vortex_vision_return_home(home, self.VX_VISION_HOLD_M)
        finally:
            self.vortex_vision_close()

    def VortexVisionBadDataGoodGps(self):
        '''with a good GPS as the source, a wrong external position does not move the vehicle.

        LOITER holds its true place in 2 m while the external position jumps 5 m and 50 m, drifts with 0.5 m/s, turns by 90
        degrees and stops. The data arrives: the message in the telemetry has the wrong value. Not here: data that does not
        change, no numbers and an old stamp (VortexVisionDDS)'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.vortex_vision_open()
            self.takeoff(15, mode="LOITER")
            self.delay_sim_time(5, reason="the vehicle holds its position")
            place = self.sim_location()
            self.vortex_fault_mark()

            def north():
                return self.assert_receive_message("VISION_POSITION_ESTIMATE", timeout=5).x

            def hold(seconds, what):
                self.vortex_fault_hold(seconds, "LOITER", dist_limit=self.VX_GPS_HOLD_M)
                self.vortex_vision_assert_near(place, self.VX_GPS_HOLD_M, what)

            for jump in (5, 50):
                self.start_subtest("a jump of %u m" % jump)
                before = north()
                self.set_parameter("SIM_VICON_GLIT_X", jump)
                hold(10, "after a jump of %u m" % jump)
                step = north() - before
                if abs(step - jump) > 3:
                    raise NotAchievedException("test error: the external position moved %.1f m, want %u m" % (step, jump))
                self.set_parameter("SIM_VICON_GLIT_X", 0)
                hold(3, "after the jump back")

            self.start_subtest("a drift of 0.5 m/s")
            for i in range(20):
                self.set_parameter("SIM_VICON_GLIT_X", 0.5 * (i + 1))
                hold(1, "in the drift")
            self.set_parameter("SIM_VICON_GLIT_X", 0)

            self.start_subtest("the axes turn by 90 degrees")
            self.set_parameter("SIM_VICON_YAW", 90)
            hold(10, "with the wrong axes")
            self.set_parameter("SIM_VICON_YAW", 0)

            self.start_subtest("no data")
            self.set_parameter("SIM_VICON_FAIL", 1)
            self.wait_sensor_state(VISION_SENSOR, True, True, False)
            hold(10, "with no external position")
            self.vortex_fault_assert_no_text("failsafe", "variance", "glitch")
        finally:
            self.vortex_vision_close()

    def VortexVisionGpsReturn(self):
        '''the GPS returns after a time with an external position that drifts.

        The external position drifts 8 m in 16 s, and LOITER follows it. The vehicle cannot know this. Then the GPS returns
        and the pilot selects it. The position estimate moves by the drift in one step, and LOITER does not: the vehicle
        stays at its true place (AC_PosControl::NE_handle_ekf_reset(), MoveTarget). RTL then lands at the true home'''
        DRIFT_M = 8
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.vortex_vision_open()
            self.wait_ready_to_arm()
            home = self.sim_location()
            self.takeoff(15, mode="LOITER")
            self.delay_sim_time(5, reason="the vehicle holds its position")
            self.vortex_vision_lose_gps()
            self.vortex_fault_hold(10, "LOITER", dist_limit=self.VX_VISION_HOLD_M)

            self.start_subtest("the external position drifts")
            place = self.sim_location()
            for i in range(2 * DRIFT_M):
                # less than the 1.4 m that the EKF accepts in one step
                self.set_parameter("SIM_VICON_GLIT_X", 0.5 * (i + 1))
                self.delay_sim_time(1)
            self.delay_sim_time(5, reason="the vehicle stops")
            moved = self.get_distance(self.sim_location(), place)
            self.progress("the vehicle followed the drift for %.1f m" % moved)
            if abs(moved - DRIFT_M) > 3:
                raise NotAchievedException("test error: the vehicle moved %.1f m, want about %u m" % (moved, DRIFT_M))

            self.start_subtest("the GPS returns, and the pilot selects it")
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.assert_receive_message("GPS_RAW_INT", timeout=30, condition="GPS_RAW_INT.fix_type>=3")
            self.delay_sim_time(5, reason="the GPS is good for some time")
            place = self.sim_location()
            self.vortex_vision_select(self.VX_SOURCE_GPS)
            self.vortex_fault_hold(20, "LOITER", dist_limit=self.VX_VISION_HOLD_M)
            self.vortex_vision_assert_near(place, self.VX_VISION_HOLD_M, "the movement since the change to the GPS")
            self.vortex_vision_assert_near(self.mav.location(), self.VX_GPS_HOLD_M, "the error of the estimate")
            self.vortex_fault_assert_no_text("failsafe", "variance")

            self.start_subtest("RTL")
            self.vortex_vision_return_home(home, self.VX_VISION_HOLD_M)
        finally:
            self.vortex_vision_close()

    def VortexVisionDDS(self):
        '''the external position over /ap/tf: the switch DDS_OPTIONS bit 3, wrong data with a good GPS, and a GPS loss.

        1. With the bit off the vehicle does not use the data that comes.
        2. LOITER with a good GPS holds its true place in 2 m while the data does not change, has a value that is no number,
           or has a stamp that is 2 s old. The vehicle drops the last two, so the sensor is not healthy.
        3. The GPS stops. The vehicle holds its true place for 30 s with /ap/tf, and RTL lands at home.

        The data comes from SIMSTATE through the test, so it is up to 0.2 s old. The messages come at the rate of /ap/time,
        10 Hz. Source: AP_DDS_External_Odom. This test needs a build with DDS'''
        self.vortex_access_need_dds()
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        agent = DDSAgent()
        state = {"origin": None, "frozen": False}

        def pose(mav, m):
            '''SIMSTATE as a transform. The axes: north, west, up. The body: forward, left, up'''
            if m.get_type() != "SIMSTATE" or state["frozen"]:
                return
            if state["origin"] is None:
                state["origin"] = (m.lat, m.lng)
            (lat, lng) = state["origin"]
            metres = 0.011131884502145034       # LOCATION_SCALING_FACTOR
            north = (m.lat - lat) * metres
            east = (m.lng - lng) * metres * math.cos(math.radians(lat * 1e-7))
            q = quaternion.Quaternion([m.roll, m.pitch, m.yaw]).q
            # the height comes from the baro
            agent.transform = (north, -east, 0.0, q[1], -q[2], -q[3], q[0])

        try:
            self.set_rc(self.VX_SOURCE_CHANNEL, self.VX_SOURCE_GPS)
            wanted = self.vortex_vision_params()
            wanted["DDS_OPTIONS"] = 0
            companion = self.vortex_dds_companion_open(agent, wanted)
            self.context_set_message_rate_hz("SIMSTATE", 25)
            self.install_message_hook_context(pose)

            self.start_subtest("the bit is off")
            self.vortex_dds_wait(lambda: agent.transform_count > 20, "external position from the agent", 30)
            for _ in range(5):
                self.assert_sensor_state(VISION_SENSOR, healthy=False)
            self.set_parameter("DDS_OPTIONS", 8)
            self.wait_sensor_state(VISION_SENSOR, timeout=10)

            self.start_subtest("wrong data with a good GPS")
            self.wait_ready_to_arm()
            home = self.sim_location()
            self.takeoff(15, mode="LOITER")
            self.delay_sim_time(5, reason="the vehicle holds its position")
            place = self.sim_location()
            self.vortex_fault_mark()

            def hold(what):
                count = agent.transform_count
                self.vortex_fault_hold(10, "LOITER", dist_limit=self.VX_GPS_HOLD_M)
                self.vortex_vision_assert_near(place, self.VX_GPS_HOLD_M, what)
                if agent.transform_count - count < 50:
                    raise NotAchievedException("test error: only %u messages" % (agent.transform_count - count))

            state["frozen"] = True
            hold("with data that does not change")
            agent.transform = (float("nan"),) + agent.transform[1:]
            self.wait_sensor_state(VISION_SENSOR, True, True, False)
            hold("with a value that is no number")
            state["frozen"] = False
            self.wait_sensor_state(VISION_SENSOR, timeout=10)
            agent.transform_age_s = 2
            self.wait_sensor_state(VISION_SENSOR, True, True, False)
            hold("with an old stamp")
            agent.transform_age_s = 0
            self.wait_sensor_state(VISION_SENSOR, timeout=10)

            self.start_subtest("the GPS stops")
            place = self.sim_location()
            alt = self.vortex_fault_true_alt()
            self.vortex_vision_lose_gps()
            self.vortex_fault_hold(30, "LOITER", alt_ref=alt, alt_limit=2, dist_limit=self.VX_VISION_HOLD_M)
            self.vortex_vision_assert_near(place, self.VX_VISION_HOLD_M, "the movement since the GPS loss")
            self.vortex_vision_return_home(home, self.VX_VISION_HOLD_M)
            self.vortex_fault_assert_no_text("EKF Failsafe", "variance")
            if agent.sessions != 1:
                raise NotAchievedException("test error: %u DDS sessions, want 1" % agent.sessions)
        finally:
            agent.stop()
            self.set_rc(self.VX_SOURCE_CHANNEL, self.VX_SOURCE_GPS)
            self.set_rc(3, 1000)
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.vortex_access_close(companion)

    # ---- the lists for arducopter.py ----

    VORTEX_VISION_DISABLED = {
        "VortexVisionDDS": "runs in test dds (needs --enable-DDS)",
    }

    def vortex_vision_tests_copter(self):
        return [
            # the pilot and the drift have a time in flight
            Test(self.VortexVisionGpsLoss, speedup=10),
            Test(self.VortexVisionLost, speedup=10),
            Test(self.VortexVisionBadDataGoodGps, speedup=10),
            Test(self.VortexVisionGpsReturn, speedup=10),
            # as the other tests with the DDS agent
            Test(self.VortexVisionDDS, speedup=2),
        ]
