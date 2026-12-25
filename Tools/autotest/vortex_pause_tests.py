'''
Tests of a pause of the mission on Copter, of the landing of an RTL item, of the text about a wind that is too strong,
and of facts of AUTO that a mission planner uses.

The vehicle test suite of Copter uses the class VortexPauseTests as a mixin. It needs the class VortexMissionTests.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import math

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

mav = mavutil.mavlink

TAKEOFF = mav.MAV_CMD_NAV_TAKEOFF
WAYPOINT = mav.MAV_CMD_NAV_WAYPOINT
WAIT = mav.MAV_CMD_NAV_LOITER_TIME
# the helper gives LOITER_TIME an absolute altitude: a wait with an altitude needs this frame, or the vehicle goes down
RELATIVE = mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
LAND = mav.MAV_CMD_NAV_LAND
RTL = mav.MAV_CMD_NAV_RETURN_TO_LAUNCH
RETURN_PATH_START = 188     # MAV_CMD_DO_RETURN_PATH_START

# the types of a speed in DO_CHANGE_SPEED
GROUND = 1
CLIMB = 2
DESCENT = 3

RESTART_TEXT = "Auto mission changed, restarted command"
DRIFT_TEXT = "Wind too strong, drifting at the lean limit"
DRIFT_END_TEXT = "Drift ended, lean below its limit"

# the vehicle at a lean of 30 degrees (ATC_ANGLE_MAX) with no wind
LEAN_LIMIT_MSS = 9.80665 * math.tan(math.radians(30))


class VortexPauseTests:
    '''mixin for the vehicle test suite of Copter'''

    # ---- helpers ----

    def vortex_pause_speed_item(self, speed_type, speed_ms):
        return self.create_MISSION_ITEM_INT(mav.MAV_CMD_DO_CHANGE_SPEED, p1=speed_type, p2=speed_ms, p3=-1)

    def vortex_pause_upload(self, items):
        '''upload a mission. An item is a tuple (command, north, east, altitude, options) or a message'''
        mission = self.create_simple_relhome_mission(items)
        if self.vortex_mission_send(mission) != mav.MAV_MISSION_ACCEPTED:
            raise NotAchievedException("The vehicle refused a correct mission")
        return mission

    def vortex_pause_start(self, items, alt, parameters=None):
        '''upload a mission with a takeoff to the altitude, and fly until the altitude'''
        self.context_collect('STATUSTEXT')
        self.set_parameter("AUTO_OPTIONS", 3)
        self.set_parameters(parameters or {})
        self.vortex_pause_upload(items)
        self.set_current_waypoint(0, check_afterwards=False)
        self.zero_throttle()
        self.change_mode("AUTO")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_altitude(alt - 1, alt + 3, relative=True, timeout=120)
        # LOITER holds the height with the stick in the middle
        self.hover()

    def vortex_pause_close(self):
        self.disarm_vehicle(force=True)
        self.zero_throttle()
        self.context_pop()
        self.reboot_sitl()

    def vortex_pause_stop(self, mode="LOITER"):
        self.change_mode(mode)
        self.wait_groundspeed(0, 0.5, timeout=30, minimum_duration=2)

    def vortex_pause_assert_no_text(self, text):
        for m in self.context_collection('STATUSTEXT'):
            if text in m.text:
                raise NotAchievedException("The text (%s) came" % m.text)

    def vortex_pause_position(self):
        '''the place in metres north and east of the EKF origin, and the height'''
        m = self.assert_receive_message('LOCAL_POSITION_NED')
        return (m.x, m.y, -m.z)

    def vortex_pause_fly_speed(self, want_ms, what, peak=True):
        '''AUTO flies with this speed for 8 s. With peak, it was also not faster before: the vehicle starts from a stop'''
        fastest = [0.0]

        def hook(link, m):
            if m.get_type() == 'LOCAL_POSITION_NED':
                fastest[0] = max(fastest[0], math.hypot(m.vx, m.vy))

        self.start_subtest("AUTO flies with %.1f m/s: %s" % (want_ms, what))
        self.change_mode("AUTO")
        self.install_message_hook_context(hook)
        try:
            # the missions have speeds that are 2 m/s or more apart
            self.wait_groundspeed(want_ms - 0.7, want_ms + 0.7, timeout=40, minimum_duration=8)
        finally:
            self.remove_message_hook(hook)
            self.context_get().message_hooks.remove(hook)
        self.progress("The highest speed was %.2f m/s" % fastest[0])
        if peak and fastest[0] > want_ms + 1:
            raise NotAchievedException("%s: %.1f m/s, want %.1f m/s" % (what, fastest[0], want_ms))

    # ---- the speeds of the mission after a pause ----

    def VortexMissionSpeedAfterPause(self):
        '''DO_CHANGE_SPEED of the mission is active again after LOITER, BRAKE and RTL. A speed of the station in the pause
        replaces it. After an upload, a jump and a new arm AUTO flies with WP_SPD'''
        speed = self.vortex_pause_speed_item(GROUND, 3)
        items = [
            (TAKEOFF, 0, 0, 20),        # 1
            speed,                      # 2
            (WAYPOINT, 900, 0, 20),     # 3
            (WAYPOINT, 900, 900, 20),   # 4
        ]
        self.context_push()
        try:
            # WP_SPD is not the default 10 m/s: AC_WPNav must not take the parameter as a new value after the pause
            self.vortex_pause_start(items, 20, {"WP_SPD": 8})
            self.wait_current_waypoint(3)
            self.vortex_pause_fly_speed(3, "the item of the mission")
            for mode in ("LOITER", "BRAKE", "RTL"):
                if mode == "RTL":
                    # the way home is long, so the vehicle does not stop
                    self.change_mode(mode)
                    self.delay_sim_time(5)
                else:
                    self.vortex_pause_stop(mode)
                self.vortex_pause_fly_speed(3, "after %s" % mode, peak=(mode != "RTL"))

            self.vortex_pause_stop()
            self.run_cmd(mav.MAV_CMD_DO_CHANGE_SPEED, p1=GROUND, p2=5)
            self.vortex_pause_fly_speed(5, "the station set 5 m/s in LOITER")
            self.vortex_pause_stop()
            self.vortex_pause_fly_speed(5, "the speed of the station after a second pause")

            self.vortex_pause_stop()
            new = [
                (TAKEOFF, 0, 0, 20),
                (WAYPOINT, 0, 0, 20),
                (WAYPOINT, 900, 100, 20),   # 3
                (WAYPOINT, 900, 900, 20),
            ]
            self.vortex_pause_upload(new)
            # LOITER has no speed of its own, and the mission does not continue
            self.run_cmd(mav.MAV_CMD_DO_CHANGE_SPEED, p1=GROUND, p2=5, want_result=mav.MAV_RESULT_FAILED)
            self.vortex_pause_fly_speed(8, "after the upload of a new mission")

            self.vortex_pause_stop()
            self.vortex_pause_upload(items)
            self.change_mode("AUTO")
            self.set_current_waypoint(2, check_afterwards=False)
            self.vortex_pause_fly_speed(3, "control: the item sets the speed again", peak=False)
            self.vortex_pause_stop()
            self.set_current_waypoint(4)
            self.vortex_pause_fly_speed(8, "after a jump in the pause")

            self.start_subtest("A new arm")
            self.set_current_waypoint(2, check_afterwards=False)
            self.vortex_pause_fly_speed(3, "control: the item sets the speed again", peak=False)
            self.do_RTL(timeout=400)
            self.takeoff(20, mode="LOITER")
            self.set_current_waypoint(3)
            self.vortex_pause_fly_speed(8, "after a new arm")
        finally:
            self.vortex_pause_close()

    def VortexMissionClimbAfterPause(self):
        '''the climb speed and the descent speed of the mission are active again after a pause, and the station can change
        them in the pause'''
        items = [
            (TAKEOFF, 0, 0, 20),                            # 1
            self.vortex_pause_speed_item(CLIMB, 1),         # 2
            self.vortex_pause_speed_item(DESCENT, 0.5),     # 3
            (WAYPOINT, 0, 0, 120),                          # 4
            (WAYPOINT, 0, 0, 20),                           # 5
        ]

        def climb(low, high, what):
            self.start_subtest("A climb rate from %.1f to %.1f m/s: %s" % (low, high, what))
            self.change_mode("AUTO")
            self.wait_climbrate(low, high, timeout=30, minimum_duration=8)

        self.context_push()
        try:
            # the parameters are not the defaults and more than 2 times the speeds of the mission
            self.vortex_pause_start(items, 20, {"WP_SPD_UP": 4, "WP_SPD_DN": 3})
            self.wait_current_waypoint(4)
            climb(0.7, 1.3, "the item of the mission")
            self.vortex_pause_stop()
            climb(0.7, 1.3, "after LOITER")
            self.vortex_pause_stop()
            self.run_cmd(mav.MAV_CMD_DO_CHANGE_SPEED, p1=CLIMB, p2=2)
            climb(1.7, 2.3, "the station set 2 m/s in LOITER")
            self.set_current_waypoint(2, check_afterwards=False)
            self.wait_current_waypoint(4)
            self.wait_altitude(80, 90, relative=True, timeout=120)

            self.start_subtest("The descent")
            self.wait_current_waypoint(5, timeout=120)
            climb(-0.8, -0.2, "the item of the mission")
            self.vortex_pause_stop("BRAKE")
            climb(-0.8, -0.2, "after BRAKE")
            self.vortex_pause_stop()
            self.run_cmd(mav.MAV_CMD_DO_CHANGE_SPEED, p1=DESCENT, p2=1.5)
            climb(-1.8, -1.2, "the station set 1.5 m/s in LOITER")

            self.vortex_pause_stop()
            self.vortex_pause_upload(items)
            climb(-3.3, -2.7, "control: WP_SPD_DN after an upload")
        finally:
            self.vortex_pause_close()

    # ---- the landing state after a pause ----

    def VortexMissionLandingAfterPause(self):
        '''BRAKE and then AUTO in a landing sequence or in a return path: AUTO_RTL continues at the same item. After the
        selection of an item it starts at the start of the sequence (control)'''
        self.context_push()
        try:
            for (start, active_text, start_text) in (
                    (mav.MAV_CMD_DO_LAND_START, "Landing sequence active", "Landing sequence start"),
                    (RETURN_PATH_START, "Return path active", "Return path started"),
            ):
                self.start_subtest("The start item %u" % start)
                self.vortex_pause_start([
                    (TAKEOFF, 0, 0, 20),        # 1
                    (WAYPOINT, 0, 400, 20),     # 2
                    self.create_MISSION_ITEM_INT(start),
                    (WAYPOINT, 40, 0, 20),      # 4
                    (WAYPOINT, 300, 0, 20),     # 5
                    (WAYPOINT, 300, 300, 20),   # 6
                    (LAND, 300, 300, 0),        # 7
                ], 20)
                self.wait_current_waypoint(2)
                # MAV_CMD_DO_LAND_START or MAV_CMD_DO_RETURN_PATH_START
                self.run_cmd(start)
                self.wait_mode("AUTO_RTL", timeout=5)
                self.wait_current_waypoint(5, timeout=60)
                self.vortex_pause_stop("BRAKE")
                self.change_mode("AUTO")
                self.wait_groundspeed(3, 20, timeout=20)

                self.context_clear_collection('STATUSTEXT')
                self.change_mode("AUTO_RTL")
                self.wait_statustext(active_text, check_context=True, timeout=5)
                self.vortex_pause_assert_no_text(start_text)
                self.delay_sim_time(2)
                self.assert_current_waypoint(5)

                self.start_subtest("Control: the selection of the item ends the state")
                self.set_current_waypoint(6)
                self.vortex_pause_stop("BRAKE")
                self.change_mode("AUTO")
                self.context_clear_collection('STATUSTEXT')
                self.change_mode("AUTO_RTL")
                self.wait_statustext(start_text, check_context=True, timeout=5)
                self.vortex_pause_assert_no_text(active_text)
                self.do_RTL()
        finally:
            self.vortex_pause_close()

    # ---- the landing of an RTL item ----

    def VortexMissionRtlItemEnds(self):
        '''after the landing of an RTL item the vehicle disarms as after NAV_LAND, and the takeoff behind the item does not
        start. With bit 2 of MIS_OPTIONS both items continue with the takeoff'''
        self.context_push()
        try:
            for (options, goes_on) in ((0, False), (4, True)):
                for item in (LAND, RTL):
                    self.start_subtest("MIS_OPTIONS %u, the landing item %u" % (options, item))
                    # with DISARM_DELAY 0 no other function disarms the vehicle
                    self.vortex_pause_start([
                        (TAKEOFF, 0, 0, 15),    # 1
                        (WAYPOINT, 30, 0, 15),  # 2
                        (item, 0, 0, 0),        # 3
                        (TAKEOFF, 0, 0, 15),    # 4
                        (LAND, 0, 0, 0),        # 5
                    ], 15, {"MIS_OPTIONS": options, "DISARM_DELAY": 0, "RTL_ALT_FINAL_M": 0})
                    self.zero_throttle()
                    self.wait_current_waypoint(3, timeout=60)
                    self.context_clear_collection('STATUSTEXT')
                    self.wait_altitude(-1, 0.5, relative=True, timeout=120)
                    if goes_on:
                        # it is the same arm
                        self.wait_altitude(10, 20, relative=True, timeout=60)
                        self.vortex_pause_assert_no_text("Disarming motors")
                        self.wait_current_waypoint(5, timeout=60)
                        self.wait_disarmed(timeout=120)
                        continue
                    # 5 s for the last 0.5 m and the land detector, and 5 s for the end of the motors
                    self.wait_disarmed(timeout=10)
                    self.vortex_pause_assert_no_text("Mission: 4")
                    tstart = self.get_sim_time()
                    while self.get_sim_time_cached() - tstart < 30:
                        (_, _, height) = self.vortex_pause_position()
                        if self.armed() or height > 1:
                            raise NotAchievedException("The vehicle did not stay on the ground (%.1f m)" % height)
        finally:
            self.vortex_pause_close()

    # ---- the wind ----

    def vortex_pause_count_texts(self, text):
        return len([m for m in self.context_collection('STATUSTEXT') if text in m.text])

    def VortexWindDriftText(self):
        '''a wind that needs more than the lean limit gives one text, and the end of the drift gives a second one, in LOITER,
        BRAKE, GUIDED, AUTO and RTL. A wind that the vehicle holds gives none'''
        # the drag of the simulated quad (SIM_Frame.h, the text of VortexFaultWind): a lean of 26 degrees at 10 m/s, and 30
        # degrees at 11 m/s. In a wind of 15 m/s the vehicle drifts with 4 m/s
        self.context_push()
        try:
            self.vortex_pause_start([
                (TAKEOFF, 0, 0, 70),
                (WAIT, 0, 0, 0, {"p1": 600}),
            ], 70, {"SIM_WIND_DIR": 0, "SIM_WIND_TURB": 0, "SIM_WIND_SPD": 0, "SIM_WIND_TC": 1})
            self.change_mode("LOITER")

            self.start_subtest("Control: a wind of 10 m/s gives no text")
            self.set_parameter("SIM_WIND_SPD", 10)
            self.delay_sim_time(60)
            self.vortex_pause_assert_no_text(DRIFT_TEXT)

            for mode in ("LOITER", "BRAKE", "GUIDED", "AUTO", "RTL"):
                self.start_subtest("%s in a wind of 15 m/s" % mode)
                self.set_parameter("SIM_WIND_SPD", 5)
                if mode == "RTL":
                    # 100 m downwind of home. The vehicle cannot fly back, so it stays in the air
                    self.change_mode("GUIDED")
                    self.fly_guided_move_local(-100, 0, 70)
                    self.vortex_pause_stop("LOITER")
                else:
                    self.change_mode(mode)
                self.delay_sim_time(20, reason="the vehicle is at its place")
                self.context_clear_collection('STATUSTEXT')
                self.set_parameter("SIM_WIND_SPD", 15)
                if mode == "RTL":
                    self.change_mode(mode)
                start = self.vortex_pause_position()
                self.wait_statustext(DRIFT_TEXT, check_context=True, timeout=40)
                here = self.vortex_pause_position()
                self.progress("The vehicle moved %.1f m to the south" % (start[0] - here[0]))
                if start[0] - here[0] < 2:
                    raise NotAchievedException("The text came, and the vehicle did not drift")
                self.assert_mode_is(mode)

                self.delay_sim_time(35, reason="more than the time between two warnings")
                if self.vortex_pause_count_texts(DRIFT_TEXT) != 1:
                    raise NotAchievedException("One drift gave more than one warning")
                self.vortex_pause_assert_no_text(DRIFT_END_TEXT)
                self.set_parameter("SIM_WIND_SPD", 5)
                # AUTO and RTL fly back to a fixed place, against the wind of 5 m/s. For the full WP_SPD the lean is at its
                # limit on this way, so the text comes 5 s after it. The way is 4 m/s times 41 s of drift, and 100 m more in
                # RTL: 265 m. The vehicle flew 455 m against this wind in 89 s: 5.1 m/s. So RTL needs 57 s
                self.wait_statustext(DRIFT_END_TEXT, check_context=True, timeout=90 if mode in ("AUTO", "RTL") else 40)
        finally:
            self.set_parameters({"SIM_WIND_SPD": 0})
            self.vortex_pause_close()

    def VortexWindDriftNoText(self):
        '''full accelerations, turns, brakes with a small lean limit, gusts and a landing give no text about the wind'''
        self.context_push()
        try:
            self.vortex_pause_start([
                (TAKEOFF, 0, 0, 70),
                (WAYPOINT, 200, 0, 70),
                (WAYPOINT, 200, 60, 70),
                (WAYPOINT, 0, 60, 70),
                (WAYPOINT, 0, 0, 70),
            ], 70, {"SIM_WIND_DIR": 0, "SIM_WIND_TURB": 0, "SIM_WIND_SPD": 0, "SIM_WIND_TC": 1, "WP_SPD": 12, "WP_ACC": 5})

            self.start_subtest("AUTO with fast turns")
            self.wait_current_waypoint(5, timeout=120)

            self.start_subtest("LOITER with the full stick to each side")
            self.change_mode("LOITER")
            for pitch in (1000, 2000, 1000):
                self.set_rc(2, pitch)
                self.delay_sim_time(15)
            self.change_mode("BRAKE")
            self.set_rc(2, 1500)
            self.delay_sim_time(15)

            self.start_subtest("BRAKE from the full speed with a lean limit of 15 degrees")
            self.change_mode("LOITER")
            self.set_rc(2, 1000)
            self.wait_groundspeed(9, 20, timeout=30)
            self.set_parameter("ATC_ANGLE_MAX", 15)
            self.change_mode("BRAKE")
            self.set_rc(2, 1500)
            self.delay_sim_time(20)
            self.set_parameter("ATC_ANGLE_MAX", 30)

            self.start_subtest("Gusts of 3 s above the wind that the vehicle holds")
            self.change_mode("LOITER")
            for _ in range(4):
                self.set_parameter("SIM_WIND_SPD", 14)
                self.delay_sim_time(3)
                self.set_parameter("SIM_WIND_SPD", 5)
                self.delay_sim_time(12)

            self.start_subtest("A turbulent wind, and a landing in it")
            self.set_parameters({"SIM_WIND_SPD": 5, "SIM_WIND_TURB": 1})
            self.delay_sim_time(40)
            self.change_mode("LAND")
            self.wait_disarmed(timeout=300)
            self.vortex_pause_assert_no_text(DRIFT_TEXT)
            self.vortex_pause_assert_no_text(DRIFT_END_TEXT)
        finally:
            self.set_parameters({"SIM_WIND_SPD": 0, "SIM_WIND_TURB": 0})
            self.vortex_pause_close()

    # ---- facts of AUTO for a mission planner ----

    def vortex_pause_jump(self, item):
        '''select a wait with no place. Return the way north and the way up that the vehicle flew after the jump, from
        the place at which it then holds'''
        track = []

        def hook(link, m):
            if m.get_type() == 'LOCAL_POSITION_NED':
                track.append((m.x, -m.z))

        self.install_message_hook_context(hook)
        try:
            self.set_current_waypoint(item)
            self.delay_sim_time(25, reason="the vehicle stops and comes back")
        finally:
            self.remove_message_hook(hook)
            self.context_get().message_hooks.remove(hook)
        self.wait_groundspeed(0, 0.3, timeout=10, minimum_duration=2)
        (north, _, height) = self.vortex_pause_position()
        return (max(t[0] for t in track) - north, max(t[1] for t in track) - height)

    def VortexMissionJumpOvershoot(self):
        '''a jump to a wait with no place: the vehicle holds the place of the jump. It first flies past it, at most the
        stopping distance of the position controller'''
        self.context_push()
        try:
            self.vortex_pause_start([
                (TAKEOFF, 0, 0, 70),            # 1
                (WAYPOINT, 1500, 0, 70),        # 2
                (WAIT, 0, 0, 0, {"p1": 600}),   # 3
                (WAYPOINT, 0, 0, 170),          # 4
                (WAIT, 0, 0, 0, {"p1": 600}),   # 5
            ], 70, {"SIM_WIND_DIR": 180, "SIM_WIND_TURB": 0, "SIM_WIND_SPD": 0, "SIM_WIND_TC": 1,
                    "WP_ACC": 2.5, "PSC_NE_POS_P": 1})
            self.set_message_rate_hz('LOCAL_POSITION_NED', 10)
            for (speed, wind) in ((5, 0), (10, 0), (10, 5)):
                self.start_subtest("A jump at %u m/s, with a wind of %u m/s from behind" % (speed, wind))
                self.set_parameter("SIM_WIND_SPD", wind)
                self.set_current_waypoint(2)
                self.run_cmd(mav.MAV_CMD_DO_CHANGE_SPEED, p1=GROUND, p2=speed)
                self.wait_groundspeed(speed - 0.5, speed + 0.5, timeout=40, minimum_duration=4)
                (way, _) = self.vortex_pause_jump(3)
                # the stopping distance of the controller is 6.25 m and 21.25 m (P = 1, WP_ACC = 2.5). The waypoint
                # radius of 2 m is for the lag. No vehicle stops in less than the way of the full lean
                high = speed ** 2 / 5.0 + 1.25 + 2
                low = speed ** 2 / (2 * LEAN_LIMIT_MSS)
                self.progress("The vehicle flew %.1f m past the place (from %.1f to %.1f m)" % (way, low, high))
                if not low < way < high:
                    raise NotAchievedException("%.1f m past the place at %u m/s" % (way, speed))

            self.start_subtest("A jump in a climb")
            self.set_parameter("SIM_WIND_SPD", 0)
            self.set_current_waypoint(4)
            self.wait_climbrate(2, 3, timeout=30, minimum_duration=4)
            (_, way) = self.vortex_pause_jump(5)
            # 3 m is POSCONTROL_STOPPING_DIST_UP_MAX_M, and 1 m is for the lag. With no thrust the way is 0.2 m
            self.progress("The vehicle climbed %.1f m past the height" % way)
            if not 0.2 < way < 4:
                raise NotAchievedException("%.1f m past the height" % way)
        finally:
            self.set_parameter("SIM_WIND_SPD", 0)
            self.vortex_pause_close()

    def VortexMissionWaitContinues(self):
        '''an upload in a wait that changes only the fourth navigation item from there does not start the time again. A
        change of the next item starts it again (control)'''
        def mission(near, far):
            return [
                (TAKEOFF, 0, 0, 20),                # 1
                (WAYPOINT, 40, 0, 20),              # 2
                (WAIT, 40, 0, 20, {"p1": 40, "frame": RELATIVE}),    # 3
                (WAYPOINT, 40, near, 20),           # 4
                (WAYPOINT, 80, 40, 20),             # 5
                (WAYPOINT, 80, far, 20),            # 6
                (WAYPOINT, 0, 0, 20),               # 7
            ]

        self.context_push()
        try:
            self.vortex_pause_start(mission(40, 0), 20)
            for (new, text, seconds) in (
                    (mission(40, 80), False, 40),
                    (mission(60, 80), True, 60),
            ):
                self.start_subtest("The wait has %u s" % seconds)
                self.wait_current_waypoint(3, timeout=120)
                tstart = self.get_sim_time()
                self.context_clear_collection('STATUSTEXT')
                self.delay_sim_time(20)
                self.vortex_pause_upload(new)
                self.wait_current_waypoint(4, timeout=90)
                wait = self.get_sim_time() - tstart
                self.progress("The wait had %.1f s" % wait)
                if abs(wait - seconds) > 8:
                    raise NotAchievedException("The wait had %.1f s, want %u s" % (wait, seconds))
                if text:
                    self.wait_statustext(RESTART_TEXT, check_context=True, timeout=1)
                else:
                    self.vortex_pause_assert_no_text("Auto mission changed")
                self.set_current_waypoint(2)
            self.do_RTL()
        finally:
            self.vortex_pause_close()

    def VortexMissionEmptyUpload(self):
        '''a mission with 0 items in a leg, in a wait, in RTL and in an RTL item: the vehicle completes its present item
        and holds in AUTO, or it lands and disarms'''
        items = [
            (TAKEOFF, 0, 0, 20),            # 1
            (WAYPOINT, 100, 0, 20),         # 2
            (WAIT, 100, 0, 20, {"p1": 20, "frame": RELATIVE}),  # 3
            (WAYPOINT, 0, 100, 20),         # 4
            (RTL, 0, 0, 0),                 # 5
        ]

        def clear():
            if self.vortex_mission_send([]) != mav.MAV_MISSION_ACCEPTED:
                raise NotAchievedException("The vehicle refused an empty mission")

        self.context_push()
        try:
            for (item, north, east) in ((2, 100, 0), (3, 100, 0), (4, 0, 100)):
                self.start_subtest("0 items in item %u" % item)
                if self.armed():
                    self.vortex_pause_upload(items)
                    self.set_current_waypoint_using_mav_cmd_do_set_mission_current(item, reset=1)
                else:
                    self.vortex_pause_start(items, 20)
                    self.wait_current_waypoint(item)
                self.delay_sim_time(3)
                self.context_clear_collection('STATUSTEXT')
                clear()
                self.wait_statustext("no item %u, stop at target" % item, check_context=True)
                self.vortex_mission_wait_near(north, east, accuracy=3, minimum_duration=30)
                # the error of the height is less than 1 m
                self.assert_altitude(20, accuracy=2, relative=True)
                self.vortex_mission_assert_auto()
                if not self.armed():
                    raise NotAchievedException("The vehicle is not armed")

            self.start_subtest("0 items in RTL")
            self.vortex_pause_upload(items)
            self.change_mode("RTL")
            self.delay_sim_time(3)
            clear()
            self.assert_mode_is("RTL")
            self.zero_throttle()
            self.wait_rtl_complete(quiet=True)

            self.start_subtest("0 items in an RTL item")
            self.vortex_pause_start(items, 20, {"DISARM_DELAY": 0})
            self.set_current_waypoint(4)
            self.wait_current_waypoint(5, timeout=120)
            self.delay_sim_time(3)
            clear()
            self.vortex_mission_assert_auto()
            self.zero_throttle()
            self.wait_disarmed(timeout=200)
            if self.distance_to_home() > 5:
                raise NotAchievedException("The vehicle did not land at home")
        finally:
            self.vortex_pause_close()

    def VortexMissionLandAtNewPlace(self):
        '''NAV_LAND with no place: after a pause and a flight to a different place, AUTO lands at the new place'''
        self.context_push()
        try:
            self.vortex_pause_start([
                (TAKEOFF, 0, 0, 20),
                (WAYPOINT, 40, 0, 20),
                (LAND, 0, 0, 0),
            ], 20)
            self.wait_current_waypoint(3, timeout=60)
            self.wait_altitude(5, 15, relative=True, timeout=60)
            old = self.mav.location()
            self.change_mode("GUIDED")
            new = self.vortex_mission_location(40, 60)
            new.alt = old.alt
            self.fly_guided_move_to(new, timeout=60)
            self.vortex_pause_stop("LOITER")
            place = self.mav.location()
            self.change_mode("AUTO")
            self.zero_throttle()
            self.wait_disarmed(timeout=120)
            here = self.mav.location()
            (to_new, to_old) = (self.get_distance(here, place), self.get_distance(here, old))
            self.progress("The landing is %.1f m from the new place and %.1f m from the old one" % (to_new, to_old))
            # 3 m: the waypoint radius and the error of the GPS. The two places are 60 m apart
            if to_new > 3 or to_old < 50:
                raise NotAchievedException("The vehicle did not land at the new place")
        finally:
            self.vortex_pause_close()

    def VortexMissionAltitudeRounding(self):
        '''an altitude of 30.10 m comes back with a small error, and an upload of the value that came back stores 30.09 m.
        An altitude with a multiple of 0.5 m stays'''
        def store(alt):
            items = self.vortex_pause_upload([(TAKEOFF, 0, 0, 20), (WAYPOINT, 40, 0, alt)])
            got = self.download_using_mission_protocol(mav.MAV_MISSION_TYPE_MISSION)
            if len(got) != len(items):
                raise NotAchievedException("%u items came back" % len(got))
            self.progress("%.7f m came back as %.7f m" % (alt, got[2].z))
            return got[2].z

        # the uploads need the home position
        self.wait_ready_to_arm()
        for (alt, first, second) in ((30.10, 30.099998, 30.09), (30.5, 30.5, 30.5)):
            self.start_subtest("%.2f m" % alt)
            one = store(alt)
            two = store(one)
            # one step of a float at 30 m is 0.0000019 m
            if abs(one - first) > 0.000003 or abs(two - second) > 0.000003:
                raise NotAchievedException("Got %.7f and %.7f, want %.7f and %.7f" % (one, two, first, second))

    # ---- lists for the vehicle test suite ----

    def vortex_pause_tests_copter(self):
        '''the time limits are in vehicle time. At speedup 8 the delay of the computer is a small part of them'''
        return [
            Test(self.VortexMissionSpeedAfterPause, speedup=8),
            Test(self.VortexMissionClimbAfterPause, speedup=8),
            Test(self.VortexMissionLandingAfterPause, speedup=8),
            Test(self.VortexMissionRtlItemEnds, speedup=8),
            Test(self.VortexWindDriftText, speedup=8),
            Test(self.VortexWindDriftNoText, speedup=8),
            Test(self.VortexMissionJumpOvershoot, speedup=8),
            Test(self.VortexMissionWaitContinues, speedup=8),
            Test(self.VortexMissionEmptyUpload, speedup=8),
            Test(self.VortexMissionLandAtNewPlace, speedup=8),
            Test(self.VortexMissionAltitudeRounding, speedup=8),
        ]
