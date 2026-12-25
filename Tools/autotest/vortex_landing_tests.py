'''
Tests of the landing: a payload place that waits on the ground, a false
rangefinder, a second updraft in more modes, and the landing pad with wind and
with four events in one landing.

The Copter test suite uses the class VortexLandingTests as a mixin. It uses
the helpers of arducopter.py, vortex_fault_tests.py and
vortex_precland_tests.py.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import math

from pymavlink import mavextra
from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

from vortex_fault_tests import PlaceFlight
from vortex_fault_tests import RELEASE
from vortex_fault_tests import accept
from vortex_fault_tests import accept_after_2_s
from vortex_fault_tests import silent
from vortex_sensor_record import SENSOR_SPEEDUP

M_PER_DEG = 111319.5


class UpdraftMissed(NotAchievedException):
    '''The simulated updraft did not put the vehicle into the state that the test needs, and each check of the vehicle was
    good. Only this permits a second flight in a test. Each result of the vehicle counts at the first flight'''
    pass


class VortexLandingTests:
    '''mixin for the Copter test suite'''

    def vortex_fly_updraft(self, what, fly):
        '''fly() is one flight with an updraft, from the setup to the clean-up. Only after UpdraftMissed there is one more
        flight, and the test prints it'''
        try:
            fly()
        except UpdraftMissed as e:
            self.progress("SECOND FLIGHT of %s: the simulated updraft did not reach its state: %s" % (what, e))
            self.start_subtest("%s, a new updraft" % what)
            fly()

    # ---- the onboard log ----

    def vortex_log_text_time(self, text, start_s=0):
        '''the vehicle time (s) of the first STATUSTEXT with this text after start_s in the current onboard log. The arrival
        of a text at the test depends on the load of the computer, and this time does not.

        Only a text of the vehicle counts. The test sends each line of its progress to the vehicle, and the vehicle logs it
        too. Such a line can have the text for which the test waits. Its first part has the prefix of the sender, and its
        other parts have a Seq above 0. A text of the vehicle has only one part (GCS::send_textv())'''
        dfreader = self.dfreader_for_current_onboard_log()
        while True:
            m = dfreader.recv_match(type="MSG")
            if m is None:
                raise NotAchievedException("the log has no text (%s) after %.1f s" % (text, start_s))
            if m.Seq > 0 or m.Message.startswith(("SRC=", "GCS:")):
                continue
            if m.TimeUS * 1.0e-6 >= start_s and text in m.Message:
                return m.TimeUS * 1.0e-6

    def vortex_place_in_log(self, start_s):
        '''Read the current onboard log from the start of a release (s of vehicle time) to a height of 3 m. SIM2 has the true
        state. Returns a dict: lift_s (the time of the lift-off, None for none), leans (time, demanded lean in degrees),
        moved_m (the largest true distance from the place of the release) and stands (the start and the end of each period
        with LDET bit 15: the place stands on the ground, with the true height at its end)'''
        self.assert_log_has_no_dropped_blocks(self.current_onboard_log_filepath())
        rows = []
        leans = []
        stands = []
        flag_s = None
        height = None
        dfreader = self.dfreader_for_current_onboard_log()
        while True:
            m = dfreader.recv_match(type=["SIM2", "ATT", "LDET"])
            if m is None:
                break
            now_s = m.TimeUS * 1.0e-6
            if m.get_type() == "SIM2":
                height = -m.PD
                if now_s >= start_s:
                    rows.append((now_s, height, m.PN, m.PE))
            elif m.get_type() == "ATT":
                if now_s >= start_s:
                    leans.append((now_s, math.hypot(m.DesRoll, m.DesPitch)))
            else:
                flag = bool(m.Flags & self.VORTEX_LDET_PLACE_STANDS)
                if flag and flag_s is None:
                    flag_s = now_s
                elif not flag and flag_s is not None:
                    stands.append((flag_s, now_s, height))
                    flag_s = None
        if flag_s is not None:
            stands.append((flag_s, now_s, height))
        if not rows or not leans:
            raise NotAchievedException("test error: the log has no SIM2 or no ATT after %.1f s" % start_s)
        end = next((i for (i, row) in enumerate(rows) if row[1] > 3), len(rows))
        rows = rows[:max(end, 1)]
        # 0.05 m is more than the change of the height on the ground, which is 0
        ground_m = min(row[1] for row in rows) + 0.05
        # the last time on the ground, if the vehicle was in the air after it
        lift_s = max(row[0] for row in rows if row[1] <= ground_m)
        return {
            "lift_s": lift_s if rows[-1][1] > ground_m else None,
            "leans": leans,
            "moved_m": max(math.hypot(row[2] - rows[0][2], row[3] - rows[0][3]) for row in rows),
            "stands": stands,
        }

    # ---- a payload place on the ground ----

    def VortexPayloadPlaceGroundDrift(self):
        """Vortex: a payload place waits on the ground for PLDP_DELAY, and the position estimate moves by 0.5 m, as with the
        drift of a GPS. The vehicle cannot follow it. The horizontal controller collects no lean demand in the wait, so the
        climb starts level.

        Two descent speeds: with 1 m/s the land detector has its signs before the thrust shows the touchdown, and with 0.5 m/s
        the thrust is first.

        The limit of the lean at the lift-off is 5 degrees. A vehicle that stands has no demand. The climb needs 1 s to 2 s for
        its thrust, and the horizontal controller operates in this time with a velocity noise of 0.1 m/s and a position error
        of 0.2 m: 2 * (0.1 + 0.2) = 0.6 m/s/s, or 3.5 degrees. If the controller collects an error of 0.5 m in the wait, the
        P term is 2 * 0.5 = 1.0 m/s/s, and the I term is 0.5 / 2 * 5 + 0.5 * 4 = 3.3 m/s/s. The sum is 4.3 m/s/s, or 23
        degrees. The log has LDET bit 15 in the wait, and never above 1 m"""
        DELAY_S = 10
        DRIFT_M = 0.5
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        try:
            for speed_ms in (0.5, 1.0):
                what = "a descent with %.1f m/s" % speed_ms
                self.start_subtest(what)
                place = PlaceFlight(self, {
                    "PLDP_DELAY": DELAY_S,
                    "PLDP_SPEED_DN": speed_ms,
                    # the default of the tests is 10 Hz, and a change of the LDET flags can then be lost
                    "LOG_FILE_RATEMAX": 0,
                })
                place.connect_board()
                place.start_flight(accept)
                start = self.assert_receive_message("LOCAL_POSITION_NED", timeout=5)
                # 0.1 m/s: less than the 0.5 m/s at which a vehicle moves (AP_Gripper_PlaceGround::MOVE_SPEED_MS)
                steps = 5
                for step in range(1, steps + 1):
                    self.set_parameter("SIM_GPS1_GLTCH_X", DRIFT_M * step / steps / M_PER_DEG)
                    place.run(0.8, accept)
                place.run(1, accept)
                if place.rel_alt() > 1.5:
                    raise NotAchievedException("test error: %s: the climb started before the end of the drift" % what)
                moved = self.assert_receive_message("LOCAL_POSITION_NED", timeout=5)
                drift_m = math.hypot(moved.x - start.x, moved.y - start.y)
                self.progress("%s: the position estimate moved %.2f m on the ground" % (what, drift_m))
                place.wait("%s: no climb after the wait" % what, 60, accept,
                           lambda: place.rel_alt() >= place.START_ALT - place.ALT_TOLERANCE)
                place.end_flight(accept)

                start_s = self.vortex_log_text_time("Releasing the gripper")
                log = self.vortex_place_in_log(start_s)
                if log["lift_s"] is None:
                    raise NotAchievedException("test error: %s: no lift-off in the log" % what)
                wait_s = log["lift_s"] - start_s
                lean_deg = max(lean for (t, lean) in log["leans"] if log["lift_s"] - 2 <= t <= log["lift_s"])
                stand_s = sum(end - begin for (begin, end, _) in log["stands"])
                self.progress("%s: the lift-off is %.1f s after the release. The largest lean demand in the 2 s before it is "
                              "%.1f degrees. The vehicle moved %.2f m to a height of 3 m. It stood for %.1f s: %s" %
                              (what, wait_s, lean_deg, log["moved_m"], stand_s, log["stands"]))
                # the estimator follows a drift of the GPS slowly. 0.2 m gives 9 degrees in the same calculation
                if drift_m < 0.2:
                    raise NotAchievedException("test error: %s: the position estimate moved only %.2f m" % (what, drift_m))
                # the board confirms the release after the text, and PLDP_DELAY starts then
                if wait_s < DELAY_S:
                    raise NotAchievedException("%s: the lift-off is %.1f s after the release, want %u s" %
                                               (what, wait_s, DELAY_S))
                if lean_deg > 5:
                    raise NotAchievedException("%s: the climb starts with a lean demand of %.1f degrees, want 5 or less" %
                                               (what, lean_deg))
                if log["moved_m"] > 1:
                    raise NotAchievedException("%s: the vehicle moved %.2f m, want 1 m or less" % (what, log["moved_m"]))
                # the signs of the land detector come less than 1 s after the thrust: 0.4 s in the model for 0.5 m/s
                if stand_s < DELAY_S - 3:
                    raise NotAchievedException("%s: the place saw the ground for only %.1f s" % (what, stand_s))
                if any(height > 1 for (_, _, height) in log["stands"]):
                    raise NotAchievedException("%s: the place stands on the ground in the air: %s" % (what, log["stands"]))
                self.set_parameter("SIM_GPS1_GLTCH_X", 0)
                place.close()
                place = None
        finally:
            self.set_parameter("SIM_GPS1_GLTCH_X", 0)
            self.vortex_fault_place_end(place)

    def VortexPayloadPlaceDelay(self):
        """Vortex: PLDP_DELAY starts at the end of the release. The board confirms the release after 2 s, and PLDP_DELAY is
        5 s. So the lift-off is 5 s or more after the text of the confirmed release. The times come from the onboard log.

        A wait from the touchdown ends 3 s after the confirmation, and the motors need less than 1.5 s for the lift-off. So the
        lower limit has a margin of 0.5 s. The upper limit is 5 s, 3 s for the lift-off and 1 s for the period of the log"""
        DELAY_S = 5
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        try:
            place = PlaceFlight(self, {"PLDP_DELAY": DELAY_S})
            place.connect_board()
            place.start_flight(accept_after_2_s)
            place.wait("no confirmed release", 10, accept_after_2_s, lambda: place.seen("Gripper load released"))
            place.wait("no climb after the release", 60, accept_after_2_s,
                       lambda: place.rel_alt() >= place.START_ALT - place.ALT_TOLERANCE)
            place.end_flight(accept_after_2_s)
            log = self.vortex_place_in_log(self.vortex_log_text_time("Releasing the gripper"))
            if log["lift_s"] is None:
                raise NotAchievedException("test error: no lift-off in the log")
            wait_s = log["lift_s"] - self.vortex_log_text_time("Gripper load released")
            self.progress("the lift-off is %.1f s after the confirmed release" % wait_s)
            if not DELAY_S <= wait_s <= DELAY_S + 4:
                raise NotAchievedException("the lift-off is %.1f s after the confirmed release, want %u s to %u s" %
                                           (wait_s, DELAY_S, DELAY_S + 4))
        finally:
            self.vortex_fault_place_end(place)

    def VortexPayloadPlaceSoftTune(self):
        """Vortex: a release fails on the ground, and the vertical controller is so soft that the motors need more than 3 s
        to come to their lower limit. The land detector sees nothing in this time. The vehicle stays on the ground, because
        its height does not follow the demanded descent (AP_Gripper_Place::DescentCheck).

        A model of the controller gives 5.5 s from the touchdown to the first signs, with half of the default P gain, an
        eighth of the default I gain and 0.2 m/s. The thrust shows the touchdown after 0.9 s, so the signs come 4.6 s after
        the failure, and the landing 0.8 s later. The test needs more than 3.5 s, so the landing
        comes after the shortest window of the check (3 s). With 0.2 m/s the window is 5 s.
        VortexPayloadPlaceRelease has the opposite case: a release that fails in the air gives a climb"""
        what = "a soft tune"
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        try:
            place = PlaceFlight(self, {
                "PLDP_SPEED_DN": 0.2,
                "PSC_D_ACC_P": 0.025,       # half of the default
                "PSC_D_ACC_I": 0.0125,      # an eighth of the default
            })
            # with no board the release fails at once, so the vehicle has no other time to put its motors low
            place.start_mission()
            place.wait("no failure with no link", 200, silent,
                       lambda: place.seen("release failed, no link to the payload board"))
            place.check_stays_on_ground(what, silent)
            took = place.seen("mission stopped, on the ground")[0] - place.seen("release failed")[0]
            self.progress("%s: the landing came %.1f s after the failure" % (what, took))
            if took < 3.5:
                raise NotAchievedException("test error: %s: the landing came %.1f s after the failure, want more than 3.5 s" %
                                           (what, took))
        finally:
            self.vortex_fault_place_end(place)

    def VortexPayloadPlaceLanded(self):
        """Vortex: the land detector completes a landing in the descent of a payload place before the place feels the ground.
        The place stops, and a text tells that the load is still there. Then the mission stops on the ground.

        "Force flying" keeps the throttle mix high, so there are no first signs of a landing. PLDP_THRESH -1 switches the
        detection by the thrust off. The rangefinder shows the ground, so the landing comes 1 s after the motors are at their
        lower limit"""
        what = "a landing in the descent"
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        try:
            place = PlaceFlight(self, {
                "PLDP_THRESH": -1,
                "SIM_TERRAIN": 0,           # refer to VortexLandDetectorEndOfDemand
            })
            place.connect_board()
            self.vortex_assert_rangefinder_on_ground()
            self.run_auxfunc(159, 2)
            place.start_mission()
            place.wait("the aircraft did not touch the ground", 150, accept, lambda: place.seen("SIM Hit ground"))
            # 1 s for the thrust, 1 s for the landing. The ground reading can start its time again one time
            place.wait("no text after the landing", 10, accept,
                       lambda: place.seen("PayloadPlace: release failed, landed, not released"))
            place.check_stays_on_ground(what, accept)
            if place.seen("Releasing the gripper") or place.actions():
                raise NotAchievedException("the place released its load: %s" % place.st["commands"])
        finally:
            # the reboot also clears the option "force flying"
            self.vortex_fault_place_end(place)

    # ---- a failsafe and a landing ----

    def vortex_landing_first_check(self, what, text="Failsafe: landing first"):
        '''a failsafe came at the first signs of the ground. Read the onboard log from the text to the end: the landing
        completes in the time limit of AC_LandingFailsafe, the vehicle never climbs, and it selects no return'''
        LIMIT_S = 13
        LAND_COMPLETE = 18      # LogEvent::LAND_COMPLETE
        start_s = self.vortex_log_text_time(text)
        self.assert_log_has_no_dropped_blocks(self.current_onboard_log_filepath())
        returns = [self.get_mode_from_mode_mapping(name) for name in ("RTL", "SMART_RTL")]
        heights = []
        landed_s = None
        modes = []
        dfreader = self.dfreader_for_current_onboard_log()
        while True:
            m = dfreader.recv_match(type=["SIM2", "EV", "MODE"])
            if m is None:
                break
            after_s = m.TimeUS * 1.0e-6 - start_s
            if after_s < 0:
                continue
            if m.get_type() == "SIM2":
                heights.append(-m.PD)
            elif m.get_type() == "MODE":
                modes.append(m.ModeNum)
            elif m.Id == LAND_COMPLETE and landed_s is None:
                landed_s = after_s
        if not heights:
            raise NotAchievedException("test error: %s: the log has no height of the simulator" % what)
        climb_m = max(heights) - heights[0]
        self.progress("%s: the landing was complete %s s after the failsafe, the climb was %.2f m, the modes were %s" %
                      (what, landed_s, climb_m, modes))
        if landed_s is None or landed_s > LIMIT_S:
            raise NotAchievedException("%s: the landing was complete after %s s, want %u s or less" %
                                       (what, landed_s, LIMIT_S))
        # the height of the simulator on the ground does not change
        if climb_m > 0.2:
            raise NotAchievedException("%s: the vehicle climbed %.2f m after the failsafe" % (what, climb_m))
        if any(mode in returns for mode in modes):
            raise NotAchievedException("%s: the vehicle selected a return: modes %s" % (what, modes))

    def VortexFaultLandingFirst(self):
        """Vortex, owner ruling of 2026-12-25: a failsafe that comes at the first signs of the ground finishes the landing,
        and the vehicle does not climb. The flights are LOITER with the stick at the centre after the touchdown, a GUIDED
        target 1 m below the ground, and a payload place in its wait. The failures are a lost radio, a lost station, a low
        battery and a fence breach, each with the action RTL. After a lost position (the EKF failsafe with FS_EKF_ACTION 2)
        the vehicle selects LAND and not ALT_HOLD: a return can come after ALT_HOLD.

        A usual landing is complete 1.4 s to 1.7 s after the touchdown. A lost radio needs 1 s, and a lost station 5 s. So
        the flights in LOITER and GUIDED have "force flying" (RCx_OPTION 159): the throttle mix stays high, and the usual
        landing is not possible. The first signs and the landing with no demand do not need a low mix.
        - LOITER: the stick stays down until the vehicle has the first signs. With the stick down there is no landing, so a
          slow computer changes nothing. From the stick at the centre, the desired speed needs 1.9 s to decay from 1 m/s, and
          the landing 10 s: 11.9 s. The failsafes come after 1.5 s to 7 s.
        - GUIDED: the target below the ground stays a demand, so there is no landing. After the text of the failsafe the test
          switches "force flying" off

        If the landing is complete before the failure, the text does not come. Then the flight proves nothing, and the
        test gives "test error\""""
        FULL = {"SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V}
        LOW = {"SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_LOW_V}
        TEXT = "Failsafe: landing first"
        NO_POSITION = "No position: the landing continues here"
        self.context_push()
        self.context_collect("STATUSTEXT")
        place = None
        try:
            parameters = self.vortex_fault_battery_params()
            parameters.update(FULL)
            parameters.update({
                "RNGFND1_TYPE": 0,
                "BATT_LOW_TIMER": 1,
                "FS_THR_ENABLE": 1,
                "FS_GCS_ENABLE": 0,         # the test switches it on after the touchdown
                # the system id of the test station
                "MAV_GCS_SYSID": self.mav.source_system,
                "FS_OPTIONS": 8,            # a landing continues. LOITER, GUIDED and a payload place are no landing modes
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 50,
                "FENCE_ACTION": 1,
                "FS_EKF_ACTION": 2,
                "FS_EKF_THRESH": 0.8,       # the default
                "PILOT_SPD_DN": 1,
                # the default of the tests is 10 Hz, and a change of the LDET flags can then be lost
                "LOG_FILE_RATEMAX": 0,
            })

            def lose_station():
                # FS_GCS_TIMEOUT is 5 s
                self.set_heartbeat_rate(0)
                self.set_parameter("FS_GCS_ENABLE", 1)

            for (what, mode, fault) in (
                    ("LOITER, a lost radio", "LOITER", lambda: self.set_parameter("SIM_RC_FAIL", 1)),
                    ("LOITER, a lost station", "LOITER", lose_station),
                    ("LOITER, a fence breach", "LOITER", lambda: self.set_parameter("FENCE_RADIUS", 3)),
                    # each variance is above this limit: the failsafe comes after 1 s, and a lost GPS needs 8 s
                    ("LOITER, a lost position", "LOITER", lambda: self.set_parameter("FS_EKF_THRESH", 0.0001)),
                    ("GUIDED, a low battery", "GUIDED", lambda: self.set_parameters(LOW))):
                self.start_subtest(what)
                self.set_parameters(parameters)
                # a new log and a new battery failsafe for each flight
                self.reboot_sitl()
                self.wait_ready_to_arm()
                self.set_parameter("FENCE_ENABLE", 1)
                self.takeoff(5, mode="GUIDED")
                # the fence breach needs a place that is more than 3 m from home
                self.fly_guided_move_local(6, 0, 5)
                self.context_clear_collection("STATUSTEXT")
                # the reboot of the next flight clears it
                self.run_auxfunc(159, 2)
                if mode == "GUIDED":
                    loc = self.mav.location()
                    self.send_set_position_target_global_int(int(loc.lat * 1e7), int(loc.lng * 1e7), -1)
                else:
                    self.set_rc(3, 1500)
                    self.change_mode("LOITER")
                    self.set_rc(3, 1000)
                self.wait_statustext("SIM Hit ground", check_context=True, timeout=30)
                # the logs give 0.1 s to 0.7 s until the motors are at the lower limit, and the first signs need 0.2 s more
                self.delay_sim_time(2, reason="the first signs of the ground")
                if mode == "LOITER":
                    self.set_rc(3, 1500)
                    self.delay_sim_time(1.5, reason="the end of the demand")
                fault()
                if mode == "GUIDED":
                    self.wait_statustext(TEXT, check_context=True, timeout=10)
                    self.run_auxfunc(159, 0)
                self.wait_disarmed(timeout=40)
                self.set_heartbeat_rate(self.speedup)
                self.set_parameters({"SIM_RC_FAIL": 0, "FS_GCS_ENABLE": 0, "FENCE_ENABLE": 0})
                self.set_rc(3, 1000)
                text = NO_POSITION if "position" in what else TEXT
                if not self.statustext_in_collections(text):
                    raise NotAchievedException("test error: %s: the landing was complete before the failsafe" % what)
                self.vortex_landing_first_check(what, text)
                self.change_mode("STABILIZE")

            what = "a payload place in its wait, a low battery"
            self.start_subtest(what)
            parameters["PLDP_DELAY"] = 20       # longer than the time limit of the failsafe
            place = PlaceFlight(self, parameters)
            place.connect_board()
            place.start_flight(accept)
            self.set_parameters(LOW)
            place.wait("%s: no text of the failsafe" % what, 10, accept, lambda: place.seen(TEXT))
            place.wait("%s: the aircraft did not land and disarm" % what, 40, accept, lambda: not place.armed())
            if place.actions() != [RELEASE]:
                raise NotAchievedException("%s: want one release at the board, got %s" % (what, place.st["commands"]))
            self.vortex_landing_first_check(what)
        finally:
            self.set_heartbeat_rate(self.speedup)
            self.set_parameter("SIM_RC_FAIL", 0)
            self.set_parameters(FULL)
            self.vortex_fault_place_end(place)

    def VortexFaultLandingFirstInAir(self):
        """Vortex: the control of VortexFaultLandingFirst: in the air nothing changes"""
        self.vortex_fly_updraft("the return in the air", self.vortex_landing_first_in_air)

    def vortex_landing_first_in_air(self):
        '''One flight of VortexFaultLandingFirstInAir. The vehicle holds its height in LOITER after a descent. An updraft puts
        the motors at the lower limit, so the vehicle has the signs of the ground. Then the battery gets low. The return
        comes at once, because the signs did not come in the descent. There is no landing.

        The log must show the signs for 2 s before the failsafe. The GTest has the end of a wait in the air: the simulator
        cannot give the signs in a descent with no landing (section 3.10 of the developer guide)'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            parameters = self.vortex_fault_battery_params()
            parameters.update({
                "RNGFND1_TYPE": 0,
                "BATT_LOW_TIMER": 1,
                "FS_OPTIONS": 8,
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
                "SIM_WIND_T": 1,            # the same wind at every altitude
                "SIM_WIND_SPD": 0,
                "SIM_WIND_DIR_Z": 90,       # straight up
                "LOG_FILE_RATEMAX": 0,
            })
            self.set_parameters(parameters)
            self.reboot_sitl()
            self.set_message_rate_hz('EXTENDED_SYS_STATE', 10)
            self.takeoff(40, mode="GUIDED")
            self.vortex_wait_in_air(10, "the end of the takeoff")
            self.set_rc(3, 1500)
            self.change_mode("LOITER")
            self.set_rc(3, 1000)
            self.delay_sim_time(4, reason="the descent")
            self.set_rc(3, 1500)
            self.delay_sim_time(3, reason="the descent stops")
            start_s = self.get_sim_time()
            # vortex_find_motor_limit_updraft(): a climb of 0.7 m/s with zero throttle
            self.set_parameter("SIM_WIND_SPD", 16.07)
            # In the GUIDED holds of VortexLandDetectorUpdraftLong the signs started 4 s to 6 s after this change
            self.vortex_assert_in_air_for(10, "the hold in the updraft")
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery Failsafe", 10)
            self.wait_mode("RTL", timeout=30)
            self.vortex_assert_in_air_for(5, "the return in the updraft")
            self.vortex_assert_no_ground_hit("the return")
            self.set_parameter("SIM_WIND_SPD", 0)
            self.wait_disarmed(timeout=180)
            self.set_rc(3, 1000)

            failsafe_s = self.vortex_log_text_time("Battery Failsafe")
            rtl = self.get_mode_from_mode_mapping("RTL")
            dfreader = self.dfreader_for_current_onboard_log()
            while True:
                m = dfreader.recv_match(type="MODE")
                if m is None:
                    raise NotAchievedException("the log has no RTL")
                if m.ModeNum == rtl:
                    break
            took_s = m.TimeUS * 1.0e-6 - failsafe_s
            self.progress("the return came %.2f s after the failsafe" % took_s)
            (signs_s, landings) = self.vortex_landing_conditions(("the updraft", start_s, failsafe_s), demanded=False)
            if landings:
                raise NotAchievedException("FALSE LANDING above 2 m: %s" % landings[:5])
            if self.statustext_in_collections("Failsafe: landing first"):
                raise NotAchievedException("the failsafe waited for the end of a landing in the air")
            # The mode change is in the same loop as the text. The shortest wait is 0.5 s (AC_LandingFailsafe::GONE_MS)
            if not 0 <= took_s <= 0.1:
                raise NotAchievedException("the return came %.2f s after the failsafe, want no wait in the air" % took_s)
            if signs_s < 2:
                raise UpdraftMissed("test error: the signs of the ground were there for %.1f s, want 2 s" % signs_s)
        finally:
            self.set_rc(3, 1000)
            self.vortex_access_close()

    # ---- the land detector ----

    def VortexLandDetectorSecondUpdraftModes(self):
        """Vortex: the method of VortexLandDetectorSecondUpdraft in more modes: a second updraft holds the vehicle with its
        motors at the lower limit for 25 s, and there is no landing.
        - SMART_RTL at RTL_ALT_FINAL_M, and the AUTO item LOITER_TO_ALT on its way down: the controller demands a descent, and
          the mode does not state that it lands
        - CIRCLE, and GUIDED after the timeout of an attitude target with a descent: the climb rate is zero, so the
          controller has no desired descent. The motors at the lower limit and the other signs are the control"""
        ALT = 30
        FINAL_ALT = 20
        LOITER_ALT = 15
        self.context_push()
        try:
            self.set_parameters({
                "RNGFND1_TYPE": 0,
                "RTL_ALT_FINAL_M": FINAL_ALT,
                "CIRCLE_RADIUS_M": 0,       # the vehicle stays at its place
                "SIM_WIND_T": 1,            # the same wind at every altitude
                "SIM_WIND_SPD": 0,
                "SIM_WIND_DIR_Z": 90,       # straight up
                # the default of the tests is 10 Hz, and a change of the LDET flags can then be lost
                "LOG_FILE_RATEMAX": 0,
            })
            self.context_collect("STATUSTEXT")
            self.wait_ready_to_arm()
            # 0, 0 is the present place, so the item has no way to fly
            self.upload_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_LOITER_TO_ALT, 0, 0, LOITER_ALT),
                (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, LOITER_ALT),
            ])

            def start_circle():
                # the stick at the centre: no climb rate
                self.set_rc(3, 1500)
                self.change_mode("CIRCLE")

            def start_angle():
                # 0.5 is a climb rate of zero, and 0 is WP_SPD_DN. GUID_TIMEOUT is 3 s
                self.mav.mav.set_attitude_target_send(
                    0,          # time_boot_ms
                    self.sysid_thismav(),
                    1,          # target compid
                    0,          # bitmask of things to ignore
                    mavextra.euler_to_quat([0, 0, 0]),
                    0, 0, 0,    # body rates
                    0.3)

            self.vortex_second_updraft_parts(ALT, (
                # SMART_RTL first goes along its path to 2 m above the ground, and then up to its final height: 19 s and 8 s
                ("SMART_RTL at its final height", {
                    "start": lambda: self.change_mode("SMART_RTL"), "hold_m": FINAL_ALT, "settle_s": 60}),
                ("AUTO, LOITER_TO_ALT", {
                    "start": lambda: self.change_mode("AUTO"), "hold_m": LOITER_ALT, "settle_s": 0, "lift": False}),
                ("CIRCLE", {"start": start_circle, "settle_s": 10, "demanded": False}),
                ("GUIDED after an attitude target", {"start": start_angle, "settle_s": 10, "demanded": False}),
            ))
        finally:
            self.set_rc(3, 1000)
            self.vortex_access_close(mission=True)

    def VortexSmartRTLFinalHeight(self):
        '''SMART_RTL holds at RTL_ALT_FINAL_M above home, also if home is not at the height of the EKF origin. The station
        sets home 10 m above the place of the start, in flight. With RTL_ALT_FINAL_M 5 the vehicle must hold 15 m above the
        place of the start. The simulator gives the height. A height above the origin is 5 m, and that is below home.

        RTL_ALT_FINAL_M of arducopter.py has the same check for RTL. The limit of 1 m has the 0.2 m of the mode and the error
        of the barometer. Expected vehicle time: 90 s'''
        HOME_UP = 10
        FINAL_ALT = 5
        self.context_push()
        try:
            self.set_parameter("RTL_ALT_FINAL_M", FINAL_ALT)
            self.wait_ready_to_arm()
            ground = self.vortex_fault_true_alt()
            self.takeoff(30, mode="GUIDED")
            home = self.home_position_as_mav_location()
            self.set_home(mavutil.location(home.lat, home.lng, home.alt + HOME_UP, 0))
            self.change_mode("SMART_RTL")

            # the path ends 2 m above the start. Then the vehicle climbs: wait until it stays at one height
            tstart = self.get_sim_time()
            good_since = None
            while True:
                now = self.get_sim_time()
                height = self.vortex_fault_true_alt() - ground
                if abs(height - (HOME_UP + FINAL_ALT)) > 1:
                    good_since = None
                elif good_since is None:
                    good_since = now
                elif now - good_since > 10:
                    break
                if now - tstart > 90:
                    raise NotAchievedException("SMART_RTL did not hold %.0f m above the start for 10 s, the last height is "
                                               "%.2f m" % (HOME_UP + FINAL_ALT, height))
            self.progress("SMART_RTL holds %.2f m above the start" % height)
            self.assert_mode_is("SMART_RTL")
        finally:
            self.vortex_access_close()

    def VortexLandDetectorRangefinderFault(self):
        """Vortex: LAND from 5 m, and the rangefinder is wrong from 1.5 m down to the ground.
        - A sensor above its range is not healthy, and it does not count: the usual landing.
        - A healthy sensor that shows 1.5 m all the time does not show the ground: also the usual landing, by the demand.
        - The land detector accepts no landing while a healthy rangefinder shows 2 m or more. With 3 m all the time the
          vehicle stays at its place with the motors at the lower limit, and the forced disarm of the station stops it.
        The limit of a usual landing is 5 s after the touchdown: refer to VortexLandDetectorUsualLanding"""
        self.vortex_land_detector_test_begin({
            "LOG_FILE_RATEMAX": 0,
            "SIM_TERRAIN": 0,               # refer to VortexLandDetectorEndOfDemand
        })
        PERMITTED = 1 << 12
        try:
            self.set_analog_rangefinder_parameters()
            self.reboot_sitl()
            self.set_message_rate_hz('EXTENDED_SYS_STATE', 10)
            scaling = self.get_parameter("RNGFND1_SCALING")

            # with SIM_SONAR_GLITCH 1 the simulated sensor always gives 5 V. The scaling makes a height of it
            for (what, reading_m, lands) in (
                    ("above its range", 5 * scaling, True), ("1.5 m", 1.5, True), ("3 m", 3.0, False)):
                self.start_subtest("a rangefinder that shows %s" % what)
                self.vortex_assert_rangefinder_on_ground()
                self.takeoff(5, mode="GUIDED")
                self.context_clear_collection("STATUSTEXT")
                start_s = self.get_sim_time()
                self.change_mode("LAND")
                self.wait_altitude(-1, 1.5, relative=True, timeout=30)
                # first above the range, and then the wanted height: a low reading must not come between the two
                self.set_parameter("SIM_SONAR_GLITCH", 1)
                self.set_parameter("RNGFND1_SCALING", reading_m / 5)
                self.wait_statustext("SIM Hit ground", check_context=True, timeout=20)
                if lands:
                    self.vortex_wait_landing(10, start_s)
                    landed_s = self.vortex_print_touchdown(start_s).get("landed")
                    m = self.vortex_assert_landing_cause(start_s, False)
                    if landed_s is None or landed_s >= 5 or not m.Flags & PERMITTED:
                        raise NotAchievedException("%s: the landing was %s s after the touchdown, LDET flags 0x%04x: want "
                                                   "less than 5 s, and the demand" % (what, landed_s, m.Flags))
                else:
                    self.vortex_stays_with_no_landing(what, start_s)
                self.set_parameters({
                    "SIM_SONAR_GLITCH": 0,
                    "RNGFND1_SCALING": scaling,
                })
                self.set_rc(3, 1000)
                self.change_mode("GUIDED")
        finally:
            self.set_parameter("SIM_SONAR_GLITCH", 0)
            self.vortex_land_detector_test_end()

    def vortex_stays_with_no_landing(self, what, start_s):
        '''on the ground with no detected landing: for 15 s the vehicle stays at its place, and its motors are low. Then the
        station stops it. start_s: the start of the descent (s of vehicle time)'''
        SETTLE_S = 3        # 1 s from the touchdown until the motors are at the lower limit, and a margin
        HOLD_S = 15
        self.delay_sim_time(SETTLE_S, reason="the motors go to the lower limit")
        place = self.sim_location()
        self.delay_sim_time(HOLD_S + 1, reason="the vehicle stands with no landing")
        if not self.armed():
            raise NotAchievedException("%s: the vehicle disarmed: the land detector accepted a landing" % what)
        moved_m = self.get_distance(place, self.sim_location())
        self.disarm_vehicle(force=True)
        self.progress("%s: the vehicle moved %.2f m on the ground" % (what, moved_m))
        touchdown_s = self.vortex_log_text_time("SIM Hit ground", start_s)
        self.vortex_assert_motors_low(what, touchdown_s + SETTLE_S, touchdown_s + SETTLE_S + HOLD_S)
        if moved_m > 0.5:
            raise NotAchievedException("%s: the vehicle moved %.2f m on the ground" % (what, moved_m))

    def vortex_assert_motors_low(self, what, start_s, end_s):
        '''Read the current onboard log from start_s to end_s (s of vehicle time). The vehicle stands on the ground with no
        landing, and the controllers operate.
        - The vertical controller demands a throttle of zero: LDET has the lower limit of the motors for 95 % of the time or
          more. This is the limit of the absences in AC_LandingDemand.
        - The attitude controller still corrects the lean and the yaw, because the horizontal demand is not relaxed. The
          throttle mix gives it a mean thrust of ATC_THR_MIX_MIN (0.1) of the hover thrust. One motor can have the sum of
          the four motors, so the output of one motor is no measure. The mean thrust can be 0.15 of the hover thrust: 0.05
          for the noise of the throttle. With the maximum mix it is up to ATC_THR_MIX_MAX (0.5), and a vehicle can tip
        - The height of the simulator does not change'''
        LOWER_LIMIT = 1 << 9
        MIN_MIX = 1 << 10
        self.assert_log_has_no_dropped_blocks(self.current_onboard_log_filepath())
        dfreader = self.dfreader_for_current_onboard_log()
        flags = last_s = None
        low_s = 0.0
        mix_high = False
        outputs = []
        heights = []
        lean_deg = 0.0
        while True:
            m = dfreader.recv_match(type=["LDET", "RCOU", "SIM2", "ATT"])
            if m is None:
                break
            now_s = m.TimeUS * 1.0e-6
            if now_s > end_s:
                break
            if now_s >= start_s:
                if flags is None:
                    raise NotAchievedException("test error: %s: no LDET record before %.1f s" % (what, start_s))
                # the last record stays valid until the next one
                if last_s is not None:
                    low_s += now_s - last_s if flags & LOWER_LIMIT else 0
                mix_high |= not flags & MIN_MIX
                last_s = now_s
            if m.get_type() == "LDET":
                flags = m.Flags
            elif now_s < start_s:
                continue
            elif m.get_type() == "RCOU":
                outputs.append((m.C1, m.C2, m.C3, m.C4))
            elif m.get_type() == "SIM2":
                heights.append(-m.PD)
            else:
                lean_deg = max(lean_deg, math.hypot(m.DesRoll, m.DesPitch))
        if len(outputs) < 10 or not heights or last_s < end_s - 1:
            raise NotAchievedException("test error: %s: the log does not have all data to %.1f s" % (what, end_s))
        (spin_min, spin_max, expo, hover) = [
            self.get_parameter(name) for name in ("MOT_SPIN_MIN", "MOT_SPIN_MAX", "MOT_THST_EXPO", "MOT_THST_HOVER")]

        def thrust(pwm):
            '''0 to 1, from the thrust curve (Thrust_Linearization) with no compensation of the battery voltage'''
            actuator = max((pwm - 1000) / 1000.0 - spin_min, 0) / (spin_max - spin_min)
            return (1 - expo) * actuator + expo * actuator * actuator
        ratio = max(sum(thrust(pwm) for pwm in output) / 4 for output in outputs) / hover
        low = low_s / (end_s - start_s)
        self.progress("%s: in %.0f s on the ground: the motors at the lower limit for %.1f %% of the time, the highest output "
                      "%u, the largest mean thrust %.2f of the hover thrust, the largest lean demand %.1f degrees, the "
                      "throttle mix %s" %
                      (what, end_s - start_s, 100 * low, max(max(output) for output in outputs), ratio, lean_deg,
                       "NOT at its minimum" if mix_high else "at its minimum"))
        if low < 0.95:
            raise NotAchievedException("%s: the motors were at the lower limit for %.1f %% of the time, want 95 %% or more" %
                                       (what, 100 * low))
        if mix_high or ratio > 0.15:
            raise NotAchievedException("%s: the mean thrust on the ground is %.2f of the hover thrust, want 0.15 or less and "
                                       "the minimum mix" % (what, ratio))
        if max(heights) - min(heights) > 0.2:
            raise NotAchievedException("%s: the height changed by %.2f m on the ground" % (what, max(heights) - min(heights)))

    # ---- the landing pad ----

    def VortexPrecLandWind(self):
        """Vortex: the landing pad with a steady wind of 8 m/s, from the side of the way to the pad and against it. The pad
        is 3 m away. The model of the vehicle leans by 20 degrees in this wind, so the touchdown needs the relax of the lean
        demand. Then a payload place in the same wind: the load hangs on a line, so the vehicle is in the air when the load
        is on the ground, and it must hold its position. The wind is the same from the takeoff, so the I term of the
        horizontal controller has its value, and the limits are the same as with no wind"""
        PAD = (2.4, -1.8)
        self.context_push()
        companion = None
        try:
            self.set_servo_gripper_parameters()
            parameters = {
                "SIM_WIND_T": 1,            # the same wind at every altitude
                "SIM_WIND_SPD": 0,
                "SIM_WIND_TURB": 0,
                "LOG_FILE_RATEMAX": 0,
            }
            parameters.update(self.VX_DROP_PARAMETERS)
            (companion, pad) = self.vortex_pad_open(parameters)
            limit_alt = self.get_parameter("PLND_LIM_ALT")
            # the bearing of the pad is 323 degrees: the wind comes from the side, and from the pad
            for direction in (53, 323):
                what = "LAND with the wind from %u degrees" % direction
                self.start_subtest(what)
                self.set_parameters({
                    "PLND_LIM_ALT": 0.5,    # there is no load on a line
                    "SIM_WIND_DIR": direction,
                    "SIM_WIND_SPD": 8,
                })
                pad.hide()
                self.vortex_pad_takeoff(pad)
                pad.show(PAD)
                pad.run(3)
                self.vortex_fault_mark()
                mark = pad.mark()
                self.change_mode("LAND")
                self.vortex_pad_landed(pad)
                self.vortex_pad_check_on_pad(pad, what, *PAD)
                self.vortex_pad_check("%s: the speed in m/s" % what, pad.fastest(mark), 1.4)
                contact = pad.at_text("SIM Hit ground")
                if contact is None:
                    raise NotAchievedException("test error: no text of the touchdown")
                # 0.2 s for the contact, 1.5 s for the relax, 1 s for the landing and 1 s for the motors, and 1 s more for a
                # new start of the landing time
                self.vortex_pad_check("%s: the time from the touchdown to the stop of the motors in s" % what,
                                      pad.now()[0] - contact[0], 6)

            what = "a payload place with the wind from the side"
            self.set_parameters({
                "PLND_LIM_ALT": limit_alt,
                "SIM_WIND_DIR": 90,
            })
            planned = self.vortex_pad_place_start(pad, what, None)
            release = self.vortex_pad_place_end(pad, what, planned, None)
            self.vortex_pad_check("%s: the release from the planned point" % what, math.hypot(*release), self.VX_PAD_HOLD)
            # the correction for a vehicle on the ground must not operate over a load on a line
            log = self.vortex_place_in_log(self.vortex_log_text_time("Releasing the gripper"))
            if log["stands"]:
                raise NotAchievedException("%s: the place stands on the ground in the air: %s" % (what, log["stands"]))
        finally:
            self.set_parameter("SIM_WIND_SPD", 0)
            self.vortex_pad_close(companion, mission=True)

    def VortexPrecLandFourEvents(self):
        """Vortex: four events in one landing on a pad, one each second: the pad is lost, the battery gets low, the pilot
        moves the stick, and the station commands LAND. BATT_FS_LOW_ACT is RTL, and FS_OPTIONS bit 3 continues a landing.
        PLND_STRICT 1 and PLND_RET_MAX 4 permit a climb to the lost pad. After the last event the vehicle does not climb, it
        stays in the fence, and it lands one time"""
        FENCE_M = 20
        self.context_push()
        companion = None
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(self.vortex_fault_battery_params())
            parameters.update({
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
                "BATT_LOW_TIMER": 1,
                "PLND_STRICT": 1,
                "PLND_RET_MAX": 4,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": FENCE_M,
                "FENCE_ACTION": 1,
            })
            (companion, pad) = self.vortex_pad_open(parameters)
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_pad_takeoff(pad)
            pad.show((3, 0))
            pad.run(3)
            self.vortex_fault_mark()
            mark = pad.mark()
            self.change_mode("LAND")
            pad.wait("the movement to the pad", 20, lambda: pad.distance() > 1)

            self.progress("the pad is lost")
            pad.hide()
            pad.run(1)
            self.progress("the battery gets low")
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            pad.run(1)
            self.progress("the pilot moves the stick")
            self.set_rc(2, 1600)
            pad.run(1)
            self.progress("the station commands LAND")
            self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_LAND)
            last = pad.now()
            last_index = len(pad.track) - 1
            if last[3] < 3:
                raise NotAchievedException("test error: the vehicle is only %.1f m high at the last event" % last[3])
            # the stick stays 1 s more, and then it is at the centre
            pad.run(1)
            self.set_rc(2, 1500)
            self.wait_disarmed(timeout=60)
            took = pad.now()[0] - last[0]
            self.set_rc(3, 1000)

            self.assert_mode_is("LAND")
            self.vortex_fault_wait_text("Battery 1 is low", 1)
            self.vortex_fault_wait_text("Battery Failsafe - Continuing Landing", 1)
            self.vortex_fault_assert_no_text("PrecLand: Retrying", "breached")
            # the same limit as in VortexPrecLandTime. A retry climbs to the height of the loss, 1.5 m or more
            self.vortex_pad_check("the climb after the last event", pad.climb(last_index), 0.5)
            self.vortex_pad_check("the largest distance from the start", pad.farthest(mark), FENCE_M)
            contacts = [text for (_, text) in pad.texts if "SIM Hit ground" in text]
            if len(contacts) != 1:
                raise NotAchievedException("want one touchdown, got %s" % contacts)
            # LAND_SPD_MS is 0.5. 8 s are for the speed with a pad in use (half), for the landing and for the motors
            limit_s = last[3] / 0.5 + 8
            self.progress("the motors stopped %.1f s after the last event, the limit is %.1f s" % (took, limit_s))
            if took > limit_s:
                raise NotAchievedException("the motors stopped %.1f s after the last event, want %.1f s" % (took, limit_s))
        finally:
            self.set_rc(2, 1500)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_FULL_V)
            self.vortex_pad_close(companion)

    # ---- the list for arducopter.py ----

    def vortex_landing_tests_copter(self):
        '''the tests of tests1l. Speedup 8: the tests read LDET records, which the logger can drop at a high speedup. The pad
        has its own speedup: refer to SENSOR_SPEEDUP'''
        return [
            Test(self.VortexPayloadPlaceGroundDrift, speedup=8),
            Test(self.VortexPayloadPlaceDelay, speedup=8),
            Test(self.VortexPayloadPlaceSoftTune, speedup=8),
            Test(self.VortexPayloadPlaceLanded, speedup=8),
            Test(self.VortexFaultLandingFirst, speedup=8),
            Test(self.VortexFaultLandingFirstInAir, speedup=8),
            Test(self.VortexLandDetectorSecondUpdraftModes, speedup=8),
            Test(self.VortexLandDetectorRangefinderFault, speedup=8),
            Test(self.VortexSmartRTLFinalHeight, speedup=8),
            Test(self.VortexPrecLandWind, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandFourEvents, speedup=SENSOR_SPEEDUP),
        ]
