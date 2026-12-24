'''
Tests of the wait in BRAKE after a fence breach, and of the return after it
(owner ruling of 2026-12-24, FENCE_ACTION 4, FENCE_BRK_WAIT). After a stop, each
RTL of the autopilot goes to home and not to a rally point (CR-0026).

The Copter test suite uses the class VortexFenceWaitTests as a mixin. It uses
the helpers vortex_fault_* of arducopter.py and vortex_fault_tests.py, and the
helpers vortex_access_* of vortex_access_tests.py.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import contextlib
import math

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

CUSTOM_MODE = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED


class VortexFenceWaitTests:
    '''mixin for the Copter test suite'''

    # The zone of vortex_fault_zone_upload() is 24 m to 54 m north of home. The start place is 60 m north of home, so the
    # straight way home goes across the zone. The time in the wait is vehicle time. The rule runs 25 times each second.
    #
    # The wait in most tests, in s. The default is 300 s: VortexFenceWaitSameWay reads it
    VX_WAIT_S = 20
    # The time from the start text to the return text, less the wait. A text needs less than 1 s of vehicle time to come
    # to the test (speedup 10), and the two texts have the same path. 2 s more are for a slow computer
    VX_WAIT_EARLY_S = 1
    VX_WAIT_LATE_S = 3

    VX_WAIT_START = "Fence: select a mode, else return in"
    VX_WAIT_SAME_WAY = "Fence: return on the same way (SmartRTL)"
    VX_WAIT_STRAIGHT = "Fence: straight return (RTL)"
    VX_WAIT_NO_STOP = "Fence: return continues, no stop"
    VX_WAIT_ENDED = "Fence: wait ended, stays in Brake, no return"
    VX_WAIT_LINK_LOST = "Fence: link lost, return in"
    VX_WAIT_LINK_RETURN = "Fence: link lost, the return continues"
    VX_WAIT_LAND = "Fence: no return, landing"

    # The rally point, in m north of home. It is 26 m north of the zone and 20 m from the start place. A stop in the zone is
    # thus nearer to it than to home, and a landing at home is 80 m from it
    VX_WAIT_RALLY_NORTH = 80

    # The middle of the zone, in m north of home: 15 m from the edge at home and from the edge at the start place. The
    # altitude is 20 m, and not the 40 m of the zone tests, so that a landing takes 20 s less
    VX_WAIT_MIDDLE_NORTH = 39
    VX_WAIT_MIDDLE_ALT = 20

    # what each test sets back before the disarm
    VX_WAIT_CLEAR = {
        "FENCE_ENABLE": 0,
        "SIM_RC_FAIL": 0,
        "SIM_BATT_VOLTAGE": 12.6,   # VX_FAULT_BATT_FULL_V
    }

    # ---- helpers ----

    def vortex_fence_wait_open(self, parameters=None, zone=True):
        '''the start of a test: the parameters of the fleet, FENCE_ACTION 4 and the zone. Returns home and the list of the
        texts with their time'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        wanted = self.vortex_fault_airframe_params()
        wanted.update(self.vortex_fault_battery_params())
        wanted.update(self.VX_WAIT_CLEAR)
        wanted.update({
            "FENCE_ACTION": 4,
            "FENCE_TYPE": 4,
            "FENCE_OPTIONS": 0,
            # as in VortexFaultLandingZone: else the avoidance stops LOITER before the zone
            "AVOID_ENABLE": 0,
            "FENCE_BRK_WAIT": self.VX_WAIT_S,
            # the battery failsafe must come in the wait: 2 s, and not the 10 s of the fleet
            "BATT_LOW_TIMER": 2,
        })
        if parameters is not None:
            wanted.update(parameters)
        self.set_parameters(wanted)
        self.wait_ready_to_arm()
        home = self.vortex_fault_zone_upload() if zone else self.home_position_as_mav_location()
        return (home, self.vortex_collect_timed_texts())

    def vortex_fence_wait_close(self):
        '''the end of a test, for a finally block. The RC link must come back before the sticks can move'''
        self.set_parameters(self.VX_WAIT_CLEAR)
        self.set_rc(2, 1500)
        self.set_rc(3, 1000)
        self.disarm_vehicle(force=True)
        self.clear_fence()
        self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_RALLY)
        self.context_pop()
        self.reboot_sitl()

    def vortex_fence_wait_next_flight(self):
        '''end the flight. A battery failsafe has no other end than a reboot'''
        self.set_parameters(self.VX_WAIT_CLEAR)
        self.set_rc(2, 1500)
        self.vortex_fault_end_flight(self.VX_WAIT_CLEAR)

    def vortex_fence_wait_time(self, texts, text):
        '''the vehicle time of the last text with these words'''
        times = [t for (t, x) in texts if text in x]
        if not times:
            raise NotAchievedException("no text (%s), the texts are %s" % (text, [x for (_, x) in texts]))
        return times[-1]

    def vortex_fence_wait_brake(self, home, wait_s=None):
        '''in LOITER the pilot flies into the zone from the north with a quarter of the stick (about 3 m/s). The fence
        action selects BRAKE and the wait starts'''
        self.change_mode("LOITER")
        self.vortex_fault_mark()
        self.vortex_fault_zone_stick_breach(home, 1650)
        self.wait_mode("BRAKE", timeout=5)
        self.set_rc(2, 1500)
        if wait_s is None:
            wait_s = self.VX_WAIT_S
        self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, wait_s), 5)

    def vortex_fence_wait_return(self, texts, wait_s=None):
        '''BRAKE stays until the end of the wait, then SmartRTL starts. It is not early and not late'''
        if wait_s is None:
            wait_s = self.VX_WAIT_S
        with self.vortex_fence_wait_mode_guard("BRAKE", "SMART_RTL"):
            self.vortex_fault_wait_text(self.VX_WAIT_SAME_WAY, wait_s + 10)
            self.wait_mode("SMART_RTL", timeout=5)
        self.vortex_fence_wait_took(texts, self.VX_WAIT_SAME_WAY, wait_s)

    def vortex_fence_wait_took(self, texts, text, wait_s):
        '''the text came at the end of the wait: not early and not late'''
        took = self.vortex_fence_wait_time(texts, text) - self.vortex_fence_wait_time(texts, self.VX_WAIT_START)
        self.progress("the wait ended after %.1f s, it is %u s" % (took, wait_s))
        if took < wait_s - self.VX_WAIT_EARLY_S or took > wait_s + self.VX_WAIT_LATE_S:
            raise NotAchievedException("the wait ended after %.1f s, want %u s" % (took, wait_s))

    def vortex_fence_wait_hover(self, home):
        '''take off with the fence off, and hold the middle of the zone in LOITER. No stick moves, so the vehicle has no
        speed when the fence becomes active'''
        self.set_parameter("FENCE_ENABLE", 0)
        self.vortex_fault_fly_away(self.VX_WAIT_MIDDLE_ALT, self.VX_WAIT_MIDDLE_NORTH)
        self.change_mode("LOITER")
        depth = self.vortex_fault_zone_depth(home)
        self.progress("the vehicle is %.1f m in the zone" % depth)
        # 15 m, less 1 m for the end of the flight and 2 m for the position error of SITL
        if depth < 12:
            raise NotAchievedException("test error: the vehicle is not in the middle of the zone (%.1f m)" % depth)
        self.vortex_fault_mark()

    def vortex_fence_wait_stop(self, home, wait_s):
        '''the station switches the fence on above the zone: BRAKE, and the wait starts. Returns the place'''
        self.vortex_fence_wait_hover(home)
        self.set_parameter("FENCE_ENABLE", 1)
        self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, wait_s), 10)
        self.wait_mode("BRAKE", timeout=5)
        return self.sim_location()

    @contextlib.contextmanager
    def vortex_fence_wait_mode_guard(self, *modes):
        '''fail if the vehicle sends a HEARTBEAT with a mode that is not in modes, until the end of the with block. It uses
        no context of its own: a new context does not have the texts of the context of the test'''
        numbers = [self.get_mode_from_mode_mapping(mode) for mode in modes]
        sysid = self.sysid_thismav()
        state = {"raised": False}

        def guard(mav, m):
            if m.get_type() != "HEARTBEAT" or m.get_srcSystem() != sysid or m.get_srcComponent() != 1:
                return
            # raise one time only: the clean-up of the test reads messages too
            if m.custom_mode not in numbers and not state["raised"]:
                state["raised"] = True
                raise NotAchievedException("The mode is %u, it must be one of %s" % (m.custom_mode, str(modes)))
        self.install_message_hook(guard)
        try:
            yield
        finally:
            self.remove_message_hook(guard)

    def vortex_fence_wait_hold(self, mode, seconds):
        '''the mode stays for seconds of vehicle time, and no return starts'''
        self.vortex_fault_hold(seconds, mode)
        self.vortex_fault_assert_no_text("Fence: return", "Fence: straight return", "Fence: no return,")

    def vortex_fence_wait_track(self, home):
        '''a list that gets each true position: north, east and the depth in the zone, in m'''
        track = []
        m_per_deg = 111319.5
        cos_lat = math.cos(math.radians(home.lat))

        def hook(mav, m):
            if m.get_type() != "SIMSTATE":
                return
            north = (m.lat * 1e-7 - home.lat) * m_per_deg
            east = (m.lng * 1e-7 - home.lng) * m_per_deg * cos_lat
            depth = min(self.VX_ZONE_NORTH - north, north - self.VX_ZONE_SOUTH, self.VX_ZONE_HALF_WIDTH - abs(east))
            track.append((north, east, depth))
        self.install_message_hook_context(hook)
        return track

    def vortex_fence_wait_lands_at(self, place, name, timeout):
        '''the vehicle lands and disarms at the place. The position error of SITL is less than 2 m, and a landing with no
        wind holds its place within 1 m. 2 m more are for the end of the way'''
        self.wait_disarmed(timeout=timeout)
        distance = self.get_distance(self.sim_location(), place)
        self.progress("the landing is %.1f m from %s" % (distance, name))
        if distance > 5:
            raise NotAchievedException("the vehicle landed %.1f m from %s, want less than 5 m" % (distance, name))

    def vortex_fence_wait_lands_at_home(self, home, timeout):
        '''the vehicle lands and disarms at the place of the takeoff'''
        self.vortex_fence_wait_lands_at(home, "the start", timeout)

    def vortex_fence_wait_lose_position(self):
        '''the GPS is lost in the wait, and the EKF failsafe selects ALT_HOLD (FS_EKF_ACTION 2)'''
        self.set_parameter("SIM_GPS1_ENABLE", 0)
        self.vortex_fault_wait_text("EKF Failsafe", 25)
        self.wait_mode("ALT_HOLD", timeout=5)

    def vortex_fence_wait_find_position(self):
        '''the GPS comes back, and the vehicle can use its position again'''
        self.set_parameter("SIM_GPS1_ENABLE", 1)
        self.vortex_fault_wait_text("EKF Failsafe Cleared", 60)

    def vortex_fence_wait_rally_upload(self, home):
        '''the station uploads one rally point. Call it on the ground. Returns the place'''
        rally = self.offset_location_ne(home, self.VX_WAIT_RALLY_NORTH, 0)
        rally.alt = 20      # m above home
        self.set_parameters({"RALLY_LIMIT_KM": 0.3, "RALLY_INCL_HOME": 1})      # the defaults of Copter
        self.upload_rally_points_from_locations([rally])
        return rally

    def vortex_fence_wait_rally_is_nearer(self, home, rally):
        '''an RTL that starts here goes to the rally point with the rule of ArduPilot. If not, the test proves nothing. Call it
        before a fast RTL starts'''
        here = self.sim_location()
        (to_home, to_rally) = (self.get_distance(here, home), self.get_distance(here, rally))
        self.progress("the vehicle is %.1f m from home and %.1f m from the rally point" % (to_home, to_rally))
        # 5 m are for the way between this check and the start of RTL
        if to_rally > to_home - 5:
            raise NotAchievedException("test error: the rally point is not nearer than home")

    def vortex_fence_wait_comes_home(self, distance, timeout=30):
        '''the vehicle flies distance m nearer to home'''
        start = self.distance_to_home()
        tstart = self.get_sim_time()
        while self.distance_to_home() > start - distance:
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("the vehicle does not return: it is %.1f m from home" % self.distance_to_home())

    # ---- tests ----

    def VortexFenceWaitSameWay(self):
        '''the pilot flies around the zone, then into it from the north, and does nothing. BRAKE, the full wait, then
        SmartRTL. The way back leaves the zone where the vehicle went in, does not go into it again, and ends at home.

        The way out: 45 m east, 60 m north, 45 m west. It is 15 m east of the zone and 6 m north of it, and the fence is on.
        The way back is less than 5 m from the way out: 1 m for the simplification and 2 m for the pruning of the path
        (SRTL_ACCURACY 2), and 2 m for the corners (WP_RADIUS). Thus it is outside the zone, and at least 40 m to the
        east. The straight way home would have 30 m in the zone.

        Expected vehicle time: 160 s'''
        # before a test writes it. This is the ruling of the owner
        self.assert_parameter_value("FENCE_BRK_WAIT", 300)
        (home, texts) = self.vortex_fence_wait_open()
        try:
            self.set_parameter("FENCE_ENABLE", 1)
            self.set_rc_from_map({1: 1500, 2: 1500, 3: 1000, 4: 1500})
            self.takeoff(20, mode="GUIDED")
            self.hover()
            for (north, east) in ((0, 45), (60, 45), (60, 0)):
                self.fly_guided_move_local(north, east, 20, timeout=60)
            self.wait_groundspeed(0, 1, timeout=30)
            self.guided_achieve_heading(0)
            track = self.vortex_fence_wait_track(home)

            self.vortex_fence_wait_brake(home)
            # BRAKE needs less than 1 s to stop the 3 m/s (7.5 m/s/s), and the controller 2 s to come to its place
            self.delay_sim_time(3)
            self.vortex_fault_hold(5, "BRAKE", dist_limit=1)
            self.vortex_fence_wait_return(texts)
            seen = [x for (_, x) in texts if x.startswith("Fence: select a mode, return in")]
            if seen != ["Fence: select a mode, return in 10 s"]:
                raise NotAchievedException("the reminders are %s, want one at 10 s" % seen)

            start = len(track)
            self.vortex_fault_mark()
            self.vortex_fault_mode_guard("SMART_RTL")
            self.vortex_fence_wait_lands_at_home(home, 180)
            self.vortex_fault_wait_text("Fence breach cleared", 1)
            self.vortex_fault_assert_no_text("fence breached", "no stop")

            back = track[start:]
            outside = [i for (i, (_, _, depth)) in enumerate(back) if depth < 0]
            if start == 0 or back[0][2] < 0 or not outside:
                raise NotAchievedException("test error: the way back did not start in the zone, or it did not leave it")
            (north, east, _) = back[outside[0]]
            self.progress("the vehicle left the zone %.1f m north and %.1f m east" % (north, east))
            if north < self.VX_ZONE_NORTH:
                raise NotAchievedException("the vehicle left the zone at a different edge: %.1f m north" % north)
            deepest = max(depth for (_, _, depth) in back[outside[0]:])
            farthest = max(e for (_, e, _) in back)
            self.progress("then it stayed %.1f m or more from the zone, and went %.1f m east" % (-deepest, farthest))
            if deepest > 0:
                raise NotAchievedException("the way back goes %.1f m into the zone again" % deepest)
            if farthest < 40:
                raise NotAchievedException("the way back is not the way out: only %.1f m east" % farthest)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitLinkLoss(self):
        '''a lost link does not make the wait shorter, and it does not change the return.
        1. An RC loss starts RTL, and RTL meets the zone: BRAKE, the full wait, then SmartRTL. The RC link stays lost.
        2. In the wait: the RC link is lost, it comes back, then the station is lost (FS_GCS_ENABLE 1). BRAKE stays, and
           the return comes at the end of the wait. Then the RC link is lost again: SmartRTL stays.

        The numbers: a radio failsafe comes after about 1 s, and the station failsafe after 5 s (FS_GCS_TIMEOUT). The wait
        of the second flight is 40 s, so that the three events fit in it. The speed of the way back is 3 m/s, because the
        third event must come before the landing.

        Expected vehicle time: 190 s, 2 flights'''
        (home, texts) = self.vortex_fence_wait_open()
        try:
            self.start_subtest("RTL of an RC loss meets the zone")
            self.vortex_fault_zone_fly_to_start(home)
            self.change_mode("LOITER")
            self.vortex_fault_mark()
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe", 20)
            self.wait_mode("RTL", timeout=5)
            self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 20)
            self.wait_mode("BRAKE", timeout=5)
            self.vortex_fence_wait_return(texts)
            self.vortex_fault_assert_no_text("Radio Failsafe Cleared")
            self.vortex_fence_wait_next_flight()

            self.start_subtest("the links are lost in the wait")
            wait_s = 40
            self.set_parameters({"FENCE_BRK_WAIT": wait_s, "WP_SPD": 10})
            self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
            self.vortex_fault_zone_fly_to_start(home)
            self.vortex_fence_wait_brake(home, wait_s)
            self.set_parameter("WP_SPD", 3)
            with self.vortex_fence_wait_mode_guard("BRAKE", "SMART_RTL"):
                self.set_parameter("SIM_RC_FAIL", 1)
                self.vortex_fault_wait_text("Radio Failsafe", 10)
                self.vortex_fault_wait_text(self.VX_WAIT_LINK_LOST, 2)
                self.set_parameter("SIM_RC_FAIL", 0)
                self.vortex_fault_wait_text("Radio Failsafe Cleared", 10)
                self.vortex_fault_mark()
                # it also makes the simulator slower, so that the test does not lose the station by itself
                self.setGCSfailsafe(1)
                self.set_heartbeat_rate(0)
                self.vortex_fault_wait_text("GCS Failsafe", 20)
                self.vortex_fault_wait_text(self.VX_WAIT_LINK_LOST, 2)
                self.vortex_fence_wait_return(texts, wait_s)
                self.set_heartbeat_rate(self.speedup)
                self.vortex_fault_wait_text("GCS Failsafe Cleared", 60)

            self.start_subtest("the RC link is lost on the way back")
            self.vortex_fault_mark()
            with self.vortex_fence_wait_mode_guard("SMART_RTL"):
                self.set_parameter("SIM_RC_FAIL", 1)
                self.vortex_fault_wait_text(self.VX_WAIT_LINK_RETURN, 10)
                self.vortex_fault_hold(3, "SMART_RTL")
        finally:
            self.set_heartbeat_rate(self.speedup)
            self.setGCSfailsafe(0)
            self.vortex_fence_wait_close()

    def VortexFenceWaitLowBattery(self):
        '''with a low battery there is no wait: RTL on the straight line, across the zone.
        1. The battery is low before the zone (BATT_FS_LOW_ACT 2): RTL does not stop at the zone, and lands at home.
        2. The battery gets low in the wait: RTL at once.
        3. The same with BATT_FS_LOW_ACT 0 (a script can write it). Then a person flies into the zone again in LOITER: RTL
           at once, with no BRAKE.

        The numbers: the wait is 60 s. The battery failsafe comes 2 s (BATT_LOW_TIMER) after the change of the voltage. The
        way of flight 1 is straight: less than 5 m to the east or the west (the position error is less than 2 m), and it has
        the full 30 m of the zone, so a depth of 10 m or more.

        Expected vehicle time: 280 s, 3 flights'''
        wait_s = 60
        (home, texts) = self.vortex_fence_wait_open({"FENCE_BRK_WAIT": wait_s})
        try:
            self.start_subtest("low before the zone")
            self.vortex_fault_zone_fly_to_start(home)
            track = self.vortex_fence_wait_track(home)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery Failsafe", 20)
            self.wait_mode("RTL", timeout=5)
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 20)
                self.vortex_fault_wait_text(self.VX_WAIT_NO_STOP, 2)
                self.vortex_fence_wait_lands_at_home(home, 180)
                self.vortex_fault_assert_no_text(self.VX_WAIT_START)
            deepest = max(depth for (_, _, depth) in track)
            sideways = max(abs(east) for (_, east, _) in track)
            self.progress("the way went %.1f m deep into the zone, and %.1f m to the side" % (deepest, sideways))
            if deepest < 10 or sideways > 5:
                raise NotAchievedException("the way home is not the straight line across the zone")
            self.vortex_fence_wait_next_flight()

            self.start_subtest("low in the wait, BATT_FS_LOW_ACT 2")
            self.vortex_fault_zone_fly_to_start(home)
            self.vortex_fence_wait_brake(home, wait_s)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery Failsafe", 20)
            self.wait_mode("RTL", timeout=5)
            self.vortex_fence_wait_comes_home(10)
            self.assert_mode_is("RTL")
            self.vortex_fault_assert_no_text(self.VX_WAIT_SAME_WAY)
            self.vortex_fence_wait_next_flight()

            self.start_subtest("low in the wait, BATT_FS_LOW_ACT 0")
            self.set_parameter("BATT_FS_LOW_ACT", 0)
            self.vortex_fault_zone_fly_to_start(home)
            self.vortex_fence_wait_brake(home, wait_s)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery 1 is low", 20)
            self.vortex_fault_wait_text(self.VX_WAIT_STRAIGHT, 2)
            self.wait_mode("RTL", timeout=5)
            self.vortex_fault_assert_no_text(self.VX_WAIT_SAME_WAY)

            self.start_subtest("a person flies into the zone with a low battery")
            self.vortex_fault_zone_back_to_start(home)
            self.change_mode("LOITER")
            self.vortex_fault_mark()
            with self.vortex_fence_wait_mode_guard("LOITER", "RTL"):
                self.vortex_fault_zone_stick_breach(home, 1650)
                self.vortex_fault_wait_text(self.VX_WAIT_STRAIGHT, 2)
                self.wait_mode("RTL", timeout=5)
                self.set_rc(2, 1500)
                self.vortex_fence_wait_comes_home(10)
                self.vortex_fault_assert_no_text(self.VX_WAIT_START)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitPerson(self):
        '''the choice of a person ends the wait, and the other actions stay as in ArduPilot. In one flight:
        1. The station selects LOITER in the wait: LOITER stays.
        2. The station selects BRAKE in the wait, which is the same mode: the text tells that no return comes, and BRAKE
           stays.
        3. FENCE_BRK_WAIT 0: BRAKE stays, with no text of this rule.
        4. FS_THR_ENABLE 3 (land): an RC loss in the wait gives LAND at once.
        Each stage lasts 5 s longer than the wait of 20 s, so a return that comes by mistake is in it.

        Expected vehicle time: 230 s'''
        (home, _) = self.vortex_fence_wait_open()
        try:
            self.vortex_fault_zone_fly_to_start(home)

            self.start_subtest("a person selects LOITER")
            self.vortex_fence_wait_brake(home)
            self.change_mode("LOITER")
            self.vortex_fence_wait_hold("LOITER", self.VX_WAIT_S + 5)
            self.vortex_fault_assert_no_text(self.VX_WAIT_ENDED)

            self.start_subtest("a person selects BRAKE")
            self.vortex_fault_zone_back_to_start(home)
            self.vortex_fence_wait_brake(home)
            self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, p1=CUSTOM_MODE, p2=self.get_mode_from_mode_mapping("BRAKE"))
            self.vortex_fault_wait_text(self.VX_WAIT_ENDED, 2)
            self.vortex_fence_wait_hold("BRAKE", self.VX_WAIT_S + 5)

            self.start_subtest("FENCE_BRK_WAIT 0")
            self.vortex_fault_zone_back_to_start(home)
            self.set_parameter("FENCE_BRK_WAIT", 0)
            self.change_mode("LOITER")
            self.vortex_fault_mark()
            self.vortex_fault_zone_stick_breach(home, 1650)
            self.wait_mode("BRAKE", timeout=5)
            self.set_rc(2, 1500)
            self.vortex_fence_wait_hold("BRAKE", self.VX_WAIT_S + 5)
            self.vortex_fault_assert_no_text("Fence: ")

            self.start_subtest("an RC loss with the action LAND")
            self.vortex_fault_zone_back_to_start(home)
            self.set_parameters({"FENCE_BRK_WAIT": self.VX_WAIT_S, "FS_THR_ENABLE": 3})
            self.vortex_fence_wait_brake(home)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe", 10)
            self.wait_mode("LAND", timeout=5)
            self.vortex_fault_assert_no_text(self.VX_WAIT_LINK_LOST)
            self.vortex_fence_wait_hold("LAND", 5)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitNoSmartRTL(self):
        '''SmartRTL is not possible (SRTL_POINTS 0): after the wait the vehicle returns with RTL. FENCE_OPTIONS is 1: no
        person can change the mode in the breach. That option does not stop the return, and the refused mode of the
        station does not end the wait. A rally point is nearer than home: the vehicle lands at home (CR-0026).

        Expected vehicle time: 140 s'''
        (home, texts) = self.vortex_fence_wait_open({"SRTL_POINTS": 0, "FENCE_OPTIONS": 1})
        try:
            rally = self.vortex_fence_wait_rally_upload(home)
            # SRTL_POINTS acts after a reboot
            self.reboot_sitl()
            self.vortex_fault_zone_fly_to_start(home)
            self.vortex_fence_wait_brake(home)
            self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, p1=CUSTOM_MODE, p2=self.get_mode_from_mode_mapping("LOITER"),
                         want_result=mavutil.mavlink.MAV_RESULT_FAILED)
            self.vortex_fence_wait_rally_is_nearer(home, rally)
            self.vortex_fault_wait_text("Fence: SmartRTL not possible", self.VX_WAIT_S + 10)
            self.vortex_fault_wait_text(self.VX_WAIT_STRAIGHT, 2)
            self.vortex_fence_wait_took(texts, self.VX_WAIT_STRAIGHT, self.VX_WAIT_S)
            self.wait_mode("RTL", timeout=5)
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_fence_wait_lands_at_home(home, 180)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitRally(self):
        '''a rally point of the station is nearer than home (CR-0026). VortexFenceWaitNoSmartRTL has the end of the wait.
        1. Positive control, in one flight: the RTL of an RC loss with no stop before it flies to the rally point. Then the
           fence stops the vehicle, and a person selects RTL in the wait: the vehicle lands at the rally point.
        2. The battery gets low in the wait: the vehicle lands at home. The battery failsafe selects this RTL.
        3. The battery gets low in the SmartRTL after the wait: RTL, and the vehicle lands at home.

        The numbers: the battery failsafe comes 2 s (BATT_LOW_TIMER) after the change of the voltage. SmartRTL has 1 m/s
        (WP_SPD), so that RTL starts more than 40 m from home: there the rally point is nearer.

        Expected vehicle time: 300 s, 3 flights'''
        (home, texts) = self.vortex_fence_wait_open()
        try:
            rally = self.vortex_fence_wait_rally_upload(home)

            self.start_subtest("RTL of an RC loss with no stop")
            self.vortex_fault_zone_fly_to_start(home)
            self.change_mode("LOITER")
            self.vortex_fault_mark()
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe", 20)
            self.wait_mode("RTL", timeout=5)
            self.wait_location(rally, accuracy=3, height_accuracy=None, timeout=30)
            self.assert_mode_is("RTL")
            self.vortex_fault_assert_no_text("breached")
            # the RC link must come back before the stick moves
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_fault_wait_text("Radio Failsafe Cleared", 10)

            self.start_subtest("RTL of a person in the wait")
            self.change_mode("GUIDED")
            self.fly_guided_move_local(self.VX_ZONE_NORTH + self.VX_ZONE_GAP, 0, self.VX_ZONE_ALT, timeout=60)
            self.wait_groundspeed(0, 1, timeout=30)
            self.guided_achieve_heading(0)
            self.vortex_fence_wait_brake(home)
            self.vortex_fence_wait_rally_is_nearer(home, rally)
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_fence_wait_lands_at(rally, "the rally point", 180)
            self.vortex_fence_wait_next_flight()

            self.start_subtest("low battery in the wait")
            self.vortex_fault_zone_fly_to_start(home)
            self.vortex_fence_wait_brake(home)
            self.vortex_fence_wait_rally_is_nearer(home, rally)
            with self.vortex_fence_wait_mode_guard("BRAKE", "RTL"):
                self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
                self.vortex_fault_wait_text("Battery Failsafe", 10)
                self.wait_mode("RTL", timeout=5)
                self.vortex_fence_wait_lands_at_home(home, 180)
            self.vortex_fence_wait_next_flight()

            self.start_subtest("low battery in the SmartRTL after the wait")
            self.set_parameter("WP_SPD", 10)
            self.vortex_fault_zone_fly_to_start(home)
            self.vortex_fence_wait_brake(home)
            self.set_parameter("WP_SPD", 1)
            self.vortex_fence_wait_return(texts)
            with self.vortex_fence_wait_mode_guard("SMART_RTL", "RTL"):
                self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
                self.vortex_fault_wait_text("Battery Failsafe", 10)
                self.wait_mode("RTL", timeout=5)
                # RTL also has 1 m/s until the next line
                self.vortex_fence_wait_rally_is_nearer(home, rally)
                self.set_parameter("WP_SPD", 10)
                self.vortex_fence_wait_lands_at_home(home, 180)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitCriticalBattery(self):
        '''a critical battery with the action LAND, the value of the fleet (BATT_FS_CRT_ACT 1): the vehicle lands at once.
        1. In the wait: BRAKE, then LAND, with no RTL between them. The vehicle lands and disarms at the place of the stop,
           in the zone. The breach stays active in the full landing, and the fence does not stop it.
        2. In the SmartRTL after the wait: LAND, and the vehicle goes down where it is.

        The numbers: the voltage goes below the low and the critical limit in one step. The two timers have the same start,
        and the critical level has the priority, so no low level comes first. The failsafe comes 2 s (BATT_LOW_TIMER) after
        the change. The wait of flight 1 is 60 s, so its end is not the cause of the landing. A landing from 20 m takes
        about 35 s: this is longer than the 10 s in which the fence ignores a breach after a mode change. The middle of the
        zone is 15 m from the edge, and the landing is less than 5 m from the stop: the vehicle is 10 m or more in the
        zone. SmartRTL has 1 m/s (WP_SPD), so that it is in flight, and in the zone, when the battery gets critical.

        Expected vehicle time: 150 s, 2 flights'''
        wait_s = 60
        (home, texts) = self.vortex_fence_wait_open({"FENCE_BRK_WAIT": wait_s})
        try:
            self.start_subtest("critical in the wait")
            place = self.vortex_fence_wait_stop(home, wait_s)
            with self.vortex_fence_wait_mode_guard("BRAKE", "LAND"):
                self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
                self.vortex_fault_wait_text("Battery 1 is critical", 10)
                self.vortex_fault_wait_text("Battery Failsafe", 2)
                self.wait_mode("LAND", timeout=5)
                self.vortex_fence_wait_lands_at(place, "the place of the stop", 120)
            depth = self.vortex_fault_zone_depth(home)
            self.progress("the landing is %.1f m in the zone" % depth)
            if depth < 5:
                raise NotAchievedException("the landing is %.1f m in the zone, want 10 m or more" % depth)
            self.vortex_fault_assert_no_text("Battery 1 is low", "Fence breach cleared", self.VX_WAIT_STRAIGHT,
                                             self.VX_WAIT_SAME_WAY)
            self.vortex_fence_wait_next_flight()

            self.start_subtest("critical in the SmartRTL after the wait")
            wait_s = 10
            self.set_parameters({"FENCE_BRK_WAIT": wait_s, "WP_SPD": 10})
            self.vortex_fence_wait_stop(home, wait_s)
            self.set_parameter("WP_SPD", 1)
            self.vortex_fence_wait_return(texts, wait_s)
            with self.vortex_fence_wait_mode_guard("SMART_RTL", "LAND"):
                self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
                self.vortex_fault_wait_text("Battery 1 is critical", 10)
                self.wait_mode("LAND", timeout=5)
                self.vortex_fault_landing_continues(self.sim_location())
            self.vortex_fault_assert_no_text("Battery 1 is low", self.VX_WAIT_STRAIGHT)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitBatteryMissing(self):
        '''a battery monitor that gives no data has the effect of a low battery: the charge is not known, so the vehicle does
        not wait.
        1. In the wait: RTL at once.
        2. Before the stop: the mode stays LOITER, because the battery failsafe has no action for a monitor with no data
           (AP_BattMonitor::check_failsafes()). This is the control: only the rule of the fence can select RTL. Then the
           fence becomes active: RTL at once, with no BRAKE.

        The numbers: BATT_VOLT_PIN -1 stops the data, as in BatteryMissing. The monitor is "missing" after 5 s with no data.
        The wait is 60 s, so its end is not the cause of the return.

        Expected vehicle time: 130 s, 2 flights'''
        wait_s = 60
        (home, _) = self.vortex_fence_wait_open({"FENCE_BRK_WAIT": wait_s})
        try:
            pin = self.get_parameter("BATT_VOLT_PIN")

            self.start_subtest("no data in the wait")
            self.vortex_fence_wait_stop(home, wait_s)
            with self.vortex_fence_wait_mode_guard("BRAKE", "RTL"):
                self.set_parameter("BATT_VOLT_PIN", -1)
                self.vortex_fault_wait_text("Battery 1 is missing", 10)
                self.vortex_fault_wait_text(self.VX_WAIT_STRAIGHT, 2)
                self.wait_mode("RTL", timeout=5)
                self.vortex_fence_wait_comes_home(10)
            self.vortex_fault_assert_no_text(self.VX_WAIT_SAME_WAY)
            self.set_parameter("BATT_VOLT_PIN", pin)
            self.vortex_fence_wait_next_flight()

            self.start_subtest("no data before the stop")
            self.vortex_fence_wait_hover(home)
            self.set_parameter("BATT_VOLT_PIN", -1)
            self.vortex_fault_wait_text("Battery 1 is missing", 10)
            self.vortex_fault_hold(2, "LOITER")
            with self.vortex_fence_wait_mode_guard("LOITER", "RTL"):
                self.set_parameter("FENCE_ENABLE", 1)
                self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 10)
                self.vortex_fault_wait_text(self.VX_WAIT_STRAIGHT, 2)
                self.wait_mode("RTL", timeout=5)
                self.vortex_fence_wait_comes_home(10)
            self.vortex_fault_assert_no_text(self.VX_WAIT_START)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitNoReturn(self):
        '''SmartRTL and RTL are not possible at the end of the wait, because the GPS is lost: the vehicle lands.

        FS_EKF_ACTION is 0 (report only), and not the 2 of the fleet. With 2 the EKF failsafe selects ALT_HOLD about 1 s
        after the loss of the position, and that ends the wait. A failed RTL is then possible only in that 1 s: a test
        cannot hit it each time. With 0 the vehicle stays in BRAKE, and the same code runs.

        The numbers: the EKF loses the position 7 s after the last GPS data, and the failsafe comes about 2 s later
        (VortexFaultGPSLoss). The wait is 30 s, so the position is lost before its end. With a position, SmartRTL starts,
        and the guard of the modes fails the test. The descent starts with no pause: 3 m take 2 s to 6 s.

        LIMIT: the test stops the flight before the touchdown: with no position the vehicle does not hold its place.

        Expected vehicle time: 100 s'''
        wait_s = 30
        (home, texts) = self.vortex_fence_wait_open({"FENCE_BRK_WAIT": wait_s, "FS_EKF_ACTION": 0})
        try:
            self.vortex_fence_wait_stop(home, wait_s)
            with self.vortex_fence_wait_mode_guard("BRAKE", "LAND"):
                self.set_parameter("SIM_GPS1_ENABLE", 0)
                self.vortex_fault_wait_text("EKF Failsafe", 25)
                self.assert_mode_is("BRAKE")
                self.vortex_fault_wait_text("Fence: SmartRTL not possible", wait_s + 10)
                self.vortex_fault_wait_text("Mode change to RTL failed: requires position", 2)
                self.vortex_fault_wait_text(self.VX_WAIT_LAND, 2)
                self.vortex_fence_wait_took(texts, self.VX_WAIT_LAND, wait_s)
                self.wait_mode("LAND", timeout=5)
                self.vortex_fault_wait_lower(self.vortex_fault_true_alt(), 3, 20)
            self.vortex_fault_assert_no_text(self.VX_WAIT_SAME_WAY, self.VX_WAIT_STRAIGHT, "Fence breach cleared")
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitPositionLoss(self):
        '''the position is lost in the wait, with the values of the fleet (FS_EKF_ACTION 2, FS_OPTIONS 24). In one flight:
        1. The EKF failsafe selects ALT_HOLD, and the wait ends. The position comes back in the zone: ALT_HOLD stays. The
           breach is the same breach: no text of its end or of a new breach comes, and no fence action.
        2. The control: the station flies the vehicle out. The breach ends there. Then the pilot flies into the zone, and
           the fence selects BRAKE again.
        3. The position is lost and comes back again in this new wait. Then the battery gets low: RTL goes to home, and not
           to the rally point, which is nearer (CR-0026). Only the autopilot selected a mode after the stop.

        How stage 1 fails: AC_Fence::check_fence_polygon() must keep the breach while there is no valid location. If it
        clears the breach, the text "Fence breach cleared" comes before ALT_HOLD. The location that comes back is then a
        new breach, with its text and with a fence action, and the guard of the modes sees that mode.

        The numbers: the EKF failsafe comes about 9 s after the loss (VortexFaultGPSLoss), and the wait is 20 s. The hold of
        15 s starts 12 s or more after the stop. Thus it has the end of the wait in it, and the end of the 10 s in which the
        fence ignores a breach after a mode change. The vehicle starts 15 m from each edge with no speed, and no wind blows.
        It can move slowly while it has no position, so the test measures that it is still in the zone.

        Expected vehicle time: 200 s'''
        (home, _) = self.vortex_fence_wait_open()
        try:
            rally = self.vortex_fence_wait_rally_upload(home)

            self.start_subtest("the position comes back in the zone")
            self.vortex_fence_wait_stop(home, self.VX_WAIT_S)
            self.vortex_fault_mark()
            with self.vortex_fence_wait_mode_guard("BRAKE", "ALT_HOLD"):
                self.vortex_fence_wait_lose_position()
            with self.vortex_fence_wait_mode_guard("ALT_HOLD"):
                self.vortex_fault_hold(3, "ALT_HOLD")
                self.vortex_fence_wait_find_position()
                self.vortex_fence_wait_hold("ALT_HOLD", 15)
            depth = self.vortex_fault_zone_depth(home)
            self.progress("the vehicle is %.1f m in the zone" % depth)
            # 2 m are for the position error
            if depth < 2:
                raise NotAchievedException("test error: the vehicle moved out of the zone (%.1f m)" % depth)
            self.vortex_fault_assert_no_text("breached", "Fence breach cleared")

            self.start_subtest("the fence operates after the loss")
            # it waits for the text "Fence breach cleared"
            self.vortex_fault_zone_back_to_start(home, self.VX_WAIT_MIDDLE_ALT)
            self.vortex_fence_wait_brake(home)

            self.start_subtest("a low battery after a second loss")
            with self.vortex_fence_wait_mode_guard("BRAKE", "ALT_HOLD", "RTL"):
                self.vortex_fence_wait_lose_position()
                self.vortex_fence_wait_find_position()
                self.assert_mode_is("ALT_HOLD")
                self.vortex_fence_wait_rally_is_nearer(home, rally)
                self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
                self.vortex_fault_wait_text("Battery Failsafe", 10)
                self.wait_mode("RTL", timeout=5)
                self.vortex_fence_wait_lands_at_home(home, 180)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitLateBreach(self):
        '''a breach at the moment when the position comes back. In one flight:
        1. The vehicle has no breach, and it loses its position above the zone: ALT_HOLD. The station switches the fence on:
           with no position there is no breach. The position comes back: the breach, then BRAKE and the wait. No LAND comes,
           and the breach has one text.
        2. FENCE_OPTIONS bit 0 stops a mode change in a breach, but only while the position is good. The control: LOITER of
           the station is refused. Then the position is lost: the EKF failsafe selects ALT_HOLD, and the station selects
           LAND.

        How stage 1 fails: the location is there with the first GPS fix, and the EKF failsafe ends about 1 s later. BRAKE is
        refused in this time. If the fence action does not wait for the position, it selects LAND at once, and the guard of
        the modes sees LAND. How stage 2 fails: the breach is active, and the mode has the reason of the fence. If the
        option acts with a lost position, ALT_HOLD and LAND are refused, and BRAKE stays.

        The numbers: the fence action waits 2 s or less for the position. The text of the wait must come in 2.5 s after the
        text of the breach: 0.5 s are for the checks at 25 Hz and for the two texts. The vehicle is 15 m from each edge when
        it loses its position. The wait is 40 s, so its end is not the cause of a mode change.

        LIMIT: the GPS of SITL is good with its first fix. With a bad first fix the EKF can need more than 10 s
        (NavEKF3_core::calcGpsGoodToAlign()), and then LAND comes after 2 s.

        Expected vehicle time: 100 s'''
        wait_s = 40
        (home, texts) = self.vortex_fence_wait_open({"FENCE_BRK_WAIT": wait_s})
        try:
            self.start_subtest("the position comes back in the zone")
            self.vortex_fence_wait_hover(home)
            with self.vortex_fence_wait_mode_guard("LOITER", "ALT_HOLD"):
                self.vortex_fence_wait_lose_position()
                self.set_parameter("FENCE_ENABLE", 1)
                self.vortex_fault_hold(2, "ALT_HOLD")
                self.assert_fence_enabled()
            depth = self.vortex_fault_zone_depth(home)
            self.progress("the vehicle is %.1f m in the zone" % depth)
            # 2 m are for the position error, and 3 m for the movement until the position is back
            if depth < 5:
                raise NotAchievedException("test error: the vehicle moved to the edge of the zone (%.1f m)" % depth)
            self.vortex_fault_assert_no_text("breached")
            with self.vortex_fence_wait_mode_guard("ALT_HOLD", "BRAKE"):
                self.set_parameter("SIM_GPS1_ENABLE", 1)
                self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 60)
                self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, wait_s), 5)
                self.wait_mode("BRAKE", timeout=5)
                self.vortex_fault_hold(3, "BRAKE")
            took = self.vortex_fence_wait_time(texts, self.VX_WAIT_START) - \
                self.vortex_fence_wait_time(texts, self.VX_ZONE_BREACH)
            self.progress("BRAKE came %.1f s after the breach" % took)
            if took > 2.5:
                raise NotAchievedException("BRAKE came %.1f s after the breach, want 2 s or less" % took)
            breaches = [x for x in self.vortex_fault_texts() if "breached" in x]
            if len(breaches) != 1:
                raise NotAchievedException("the texts of the breach are %s, want one" % breaches)

            self.start_subtest("FENCE_OPTIONS bit 0 with a good and with a lost position")
            self.set_parameter("FENCE_OPTIONS", 1)
            self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, p1=CUSTOM_MODE, p2=self.get_mode_from_mode_mapping("LOITER"),
                         want_result=mavutil.mavlink.MAV_RESULT_FAILED)
            self.vortex_fault_wait_text("in fence recovery", 2)
            self.vortex_fault_mark()
            with self.vortex_fence_wait_mode_guard("BRAKE", "ALT_HOLD"):
                self.vortex_fence_wait_lose_position()
            self.change_mode("LAND")
            self.vortex_fault_assert_no_text("in fence recovery", "Fence breach cleared")
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitStation(self):
        '''the station in the wait. In one flight:
        1. The station changes FENCE_ACTION from 4 to 1: the text tells that no return comes, and BRAKE stays. The station
           writes 4 again at once: the wait does not start again. The stage lasts 5 s longer than the wait of 20 s, so a
           return that comes by mistake is in it. VortexFenceWaitSameWay is the control: with no change the return comes.
        2. The station is lost, with the action LAND (FS_GCS_ENABLE 5): LAND at once. VortexFenceWaitLinkLoss is the
           control: with the action RTL the wait goes on.

        The numbers: the station failsafe comes after 5 s (FS_GCS_TIMEOUT). The wait of stage 2 is 60 s, so its end is not
        the cause of the landing.

        Expected vehicle time: 140 s'''
        (home, _) = self.vortex_fence_wait_open()
        try:
            self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
            self.vortex_fault_zone_fly_to_start(home)

            self.start_subtest("the station changes FENCE_ACTION")
            self.vortex_fence_wait_brake(home)
            self.set_parameter("FENCE_ACTION", 1)
            self.vortex_fault_wait_text(self.VX_WAIT_ENDED, 2)
            self.set_parameter("FENCE_ACTION", 4)
            self.vortex_fence_wait_hold("BRAKE", self.VX_WAIT_S + 5)

            self.start_subtest("a station loss with the action LAND")
            self.vortex_fault_zone_back_to_start(home)
            wait_s = 60
            self.set_parameter("FENCE_BRK_WAIT", wait_s)
            self.vortex_fence_wait_brake(home, wait_s)
            with self.vortex_fence_wait_mode_guard("BRAKE", "LAND"):
                # it also makes the simulator slower, so that the test does not lose the station by itself
                self.setGCSfailsafe(5)
                self.set_heartbeat_rate(0)
                self.vortex_fault_wait_text("GCS Failsafe", 20)
                self.wait_mode("LAND", timeout=5)
                self.vortex_fault_landing_continues(self.sim_location())
            self.vortex_fault_assert_no_text(self.VX_WAIT_LINK_LOST)
        finally:
            self.set_heartbeat_rate(self.speedup)
            self.setGCSfailsafe(0)
            self.vortex_fence_wait_close()

    def VortexFenceWaitSecondZone(self):
        '''the way back goes across a second zone: the return does not stop there, and no second wait starts.

        The zones are 130 m to 150 m north of home, and 24 m to 54 m north of home. The vehicle flies out over them with the
        fence off, and starts 156 m north of home. The pilot flies into the far zone: BRAKE, the wait, SmartRTL.
        A mode change in a breach starts the manual recovery of the fence: it ignores each breach for 10 s. From 148 m to
        54 m SmartRTL needs 19 s with 5 m/s (WP_SPD), so the breach of the second zone is not in this time. The test proves
        that breach with its text.

        Expected vehicle time: 120 s'''
        (home, texts) = self.vortex_fence_wait_open(zone=False)
        try:
            self.upload_fences_from_locations([
                (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                    self.offset_location_ne(home, south, -30),
                    self.offset_location_ne(home, north, -30),
                    self.offset_location_ne(home, north, 30),
                    self.offset_location_ne(home, south, 30),
                ]) for (south, north) in ((130, 150), (24, 54))
            ])
            self.vortex_fault_fly_away(20, 156)
            self.guided_achieve_heading(0)
            self.set_parameters({"FENCE_ENABLE": 1, "WP_SPD": 5})
            self.delay_sim_time(1)
            self.assert_fence_enabled()
            self.vortex_fault_assert_no_text("breached")

            self.change_mode("LOITER")
            self.vortex_fault_mark()
            self.set_rc(2, 1650)
            self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 20)
            self.wait_mode("BRAKE", timeout=5)
            self.set_rc(2, 1500)
            self.vortex_fence_wait_return(texts)

            self.vortex_fault_mode_guard("SMART_RTL")
            # between the zones: forget the texts of the far zone
            self.wait_distance_to_home(70, 110, timeout=60)
            self.vortex_fault_mark()
            self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 30)
            distance = self.distance_to_home()
            self.progress("the second breach came %.1f m from home" % distance)
            # the edge is at 54 m. The text and the position need less than 2 s, so 10 m
            if distance > 56 or distance < 42:
                raise NotAchievedException("the second breach came %.1f m from home, want about 54 m" % distance)
            self.vortex_fault_wait_text(self.VX_WAIT_NO_STOP, 2)
            # 20 m at 5 m/s are 4 s: the vehicle does not stop
            self.vortex_fence_wait_comes_home(20, timeout=8)
            self.vortex_fault_assert_no_text(self.VX_WAIT_START)
        finally:
            self.vortex_fence_wait_close()

    def VortexFenceWaitCompanion(self):
        '''the companion cannot end the wait, cannot replace the return, and cannot write FENCE_BRK_WAIT (R1, R2). A new
        breach of more than 100 m does not stop the return.

        The vehicle is 300 m north of home, and the circle of 250 m becomes active: a breach of 50 m. The wait is 60 s, so
        that the requests of the companion fit in it. The way back has 5 m/s (WP_SPD). It is 245 m from home after 12 s,
        when the manual recovery of the fence (10 s) is at its end. Then the radius becomes 50 m: a new breach, more than
        150 m outside. ArduPilot lands at more than 100 m (AC_FENCE_GIVE_UP_DISTANCE).

        Expected vehicle time: 170 s'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        modes = self.vortex_access_safety_modes() + ["GUIDED", "AUTO"]
        wait_s = 60
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update({
                "FENCE_ENABLE": 0,
                "FENCE_ACTION": 4,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 250,
                "FENCE_BRK_WAIT": wait_s,
                "AVOID_ENABLE": 0,
            })
            companion = self.vortex_access_open(parameters)
            texts = self.vortex_collect_timed_texts()
            self.vortex_fault_fly_away(20, 300)
            # positive control: before the breach the companion selects a mode
            self.vortex_access_assert_mode_accepted(companion, "LOITER", "before the breach")
            self.set_parameter("WP_SPD", 5)
            self.vortex_fault_mark()
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, wait_s), 10)
            self.wait_mode("BRAKE", timeout=5)

            self.start_subtest("the companion in the wait")
            self.vortex_access_assert_modes_refused(companion, modes, "in the wait after a breach")
            self.vortex_assert_param_write_refused(companion, "FENCE_BRK_WAIT", 0, "in the wait after a breach")
            self.vortex_fence_wait_return(texts, wait_s)

            self.start_subtest("a new breach of more than 100 m in the return")
            with self.vortex_fence_wait_mode_guard("SMART_RTL"):
                self.vortex_fault_wait_text("Fence breach cleared", 40)
                self.vortex_fault_mark()
                self.set_parameter("FENCE_RADIUS", 50)
                self.vortex_fault_wait_text("Circle fence breached", 10)
                distance = self.distance_to_home()
                self.progress("the new breach came %.1f m from home" % distance)
                if distance < 160:
                    raise NotAchievedException("test error: the vehicle is only %.1f m from home" % distance)
                self.vortex_fault_wait_text(self.VX_WAIT_NO_STOP, 2)

                self.start_subtest("the companion in the return")
                self.vortex_access_assert_modes_refused(companion, modes, "in the return after the wait")
                self.vortex_fence_wait_comes_home(10)
        finally:
            self.set_parameter("FENCE_ENABLE", 0)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    # ---- the list for arducopter.py ----

    def vortex_fence_wait_tests_copter(self):
        '''a text and a mode need some milliseconds of the computer. At speedup 10 that is a small part of the wait'''
        return [
            Test(self.VortexFenceWaitSameWay, speedup=10),
            Test(self.VortexFenceWaitLinkLoss, speedup=10),
            Test(self.VortexFenceWaitLowBattery, speedup=10),
            Test(self.VortexFenceWaitPerson, speedup=10),
            Test(self.VortexFenceWaitNoSmartRTL, speedup=10),
            Test(self.VortexFenceWaitRally, speedup=10),
            Test(self.VortexFenceWaitCriticalBattery, speedup=10),
            Test(self.VortexFenceWaitBatteryMissing, speedup=10),
            Test(self.VortexFenceWaitNoReturn, speedup=10),
            Test(self.VortexFenceWaitPositionLoss, speedup=10),
            Test(self.VortexFenceWaitLateBreach, speedup=10),
            Test(self.VortexFenceWaitStation, speedup=10),
            Test(self.VortexFenceWaitSecondZone, speedup=10),
            Test(self.VortexFenceWaitCompanion, speedup=10),
        ]
