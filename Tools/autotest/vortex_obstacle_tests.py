'''
Tests of the stop at obstacles in Loiter (owner ruling of 2026-12-24): the companion
sends OBSTACLE_DISTANCE, and the autopilot slows and stops the vehicle. An obstacle
never pushes the vehicle, and false data never holds it in the air.

The Copter test suite uses the class VortexObstacleTests as a mixin. It uses the
helpers of arducopter.py, vortex_access_tests.py, vortex_fault_tests.py and
vortex_fence_wait_tests.py.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import math

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test
from vortex_sensor_record import SENSOR_SPEEDUP

PROXIMITY = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_PROXIMITY


class VortexObstacleTests:
    '''mixin for the Copter test suite'''

    # The simulated sensor of the companion: 72 directions of 5 degrees from the nose, 0.2 m to 30 m, 10 messages each
    # second of vehicle time. The distances come from the true position of the simulator
    VX_OBST_MIN_CM = 20
    VX_OBST_MAX_CM = 3000
    # RCx_OPTION 40, the switch of the pilot for the stop at obstacles
    VX_OBST_SWITCH = 10
    # AVOID_MARGIN has its default, 2 m. The data is up to 0.1 s old, and the test reads and sends in some milliseconds of
    # the computer (0.1 s of vehicle time at most). A model of the position controller with 0.25 s of delay stops 1.65 m
    # from the wall. The limits have 0.65 m more, and 1 m of the control error to the other side
    VX_OBST_NEAREST_M = 1.0
    VX_OBST_FARTHEST_M = 4.0
    # LOITER with no wind holds its place in 0.5 m. A push of upstream moves the vehicle 0.75 m each second
    VX_OBST_HOLD_M = 1.0

    VX_OBST_ABSENT = "No obstacle data: no stop at obstacles"
    VX_OBST_STOPPED = "Obstacle data stopped"
    VX_OBST_BACK = "Obstacle data is back"

    # ---- helpers ----

    def vortex_obstacle_clear(self, pose, angle_deg):
        '''no obstacle in the range'''
        return None

    def vortex_obstacle_wall(self, north_m):
        '''a wall from the west to the east, north_m north of home'''
        def distance(pose, angle_deg):
            toward = math.cos(pose["yaw"] + math.radians(angle_deg))
            gap = north_m - pose["north"]
            if toward < 0.01 or gap <= 0:
                # the direction does not meet the wall, or the vehicle is behind it
                return None
            return gap / toward
        return distance

    def vortex_obstacle_all(self, distance_m):
        '''the same distance in each direction: false data'''
        def distance(pose, angle_deg):
            return distance_m
        return distance

    def vortex_obstacle_front(self, state):
        '''an obstacle in front of the nose, state["front"] m away. It moves with the vehicle'''
        def distance(pose, angle_deg):
            return state["front"] if angle_deg <= 10 or angle_deg >= 350 else None
        return distance

    def vortex_obstacle_clock(self, m):
        '''keep the newest time since the boot that the vehicle sent. After a reboot it starts again'''
        if m.get_type() in ("SYSTEM_TIME", "ATTITUDE") and m.get_srcSystem() == self.sysid_thismav():
            self.vx_obst_boot_ms = m.time_boot_ms

    def vortex_obstacle_time_us(self, age_ms=0):
        '''the time of the vehicle for a message of the companion, age_ms old. The vehicle accepts 0.5 s of age and 0.5 s
        ahead. The last time that the test has is up to 0.1 s old, and a stop of the test computer adds to it (0.1 s of the
        computer is 0.2 s at speedup 2). Thus the time is 0.2 s ahead'''
        return max(self.vx_obst_boot_ms + 200 - age_ms, 1) * 1000

    def vortex_obstacle_message(self, distances, age_ms=0, **changes):
        '''the fields of a correct OBSTACLE_DISTANCE, with the changes'''
        fields = {
            "time_usec": self.vortex_obstacle_time_us(age_ms),
            "sensor_type": mavutil.mavlink.MAV_DISTANCE_SENSOR_UNKNOWN,
            "distances": distances,
            "increment": 5,
            "min_distance": self.VX_OBST_MIN_CM,
            "max_distance": self.VX_OBST_MAX_CM,
            "increment_f": 0,
            "angle_offset": 0,
            "frame": mavutil.mavlink.MAV_FRAME_BODY_FRD,
        }
        fields.update(changes)
        return fields

    def vortex_obstacle_link(self, state):
        '''open the link of the companion and start its data'''
        state["companion"] = self.vortex_link(5763)
        self.vortex_assert_answers(state["companion"], "the companion's link")
        state["record"].attach(state["companion"])
        self.context_set_message_rate_hz("SIMSTATE", 10)
        self.set_message_rate_hz("SYSTEM_TIME", 10)     # the reboot at the end resets it
        state["world"] = self.vortex_obstacle_clear

    def vortex_obstacle_open(self, parameters=None, start=True):
        '''the start of a test: the parameters of the test vehicle, the stop at obstacles, the proximity sensor of the
        companion and its link. Returns the state of the simulated sensor: "world" gives the distances (None sends nothing),
        and "track" gets each true position (north, east) in m from home. "poses" gets the position with the height above home
        and the time. "got" gets the messages of the vehicle on the link of the companion while "world" sends, or
        with "listen"'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        state = {"companion": None, "world": None, "home": None, "track": [], "front": 10.0, "pose": None,
                 "range_cm": self.VX_OBST_MAX_CM, "poses": [], "alt": 0.0, "got": [], "listen": False,
                 # the mount of the sensor: the angle of its first distance from the nose, and -1 for upside down
                 "mount": (0, 1)}
        self.vx_obst_boot_ms = 0
        wanted = self.vortex_fault_airframe_params()
        wanted.update(self.vortex_fault_battery_params())
        wanted.update({
            "PRX1_TYPE": 2,
            "AVOID_ENABLE": 3,
            # the default is 0, the behaviour of ArduPilot
            "AVOID_OBS_STOP": 1,
            # the time of this test vehicle. The default is "not measured"
            "AVOID_OBS_DELAY": 1,
            "FENCE_ENABLE": 0,
            "RC%u_OPTION" % self.VX_OBST_SWITCH: 40,
            "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
            # the battery failsafe must come soon: 2 s, and not the default of 10 s
            "BATT_LOW_TIMER": 2,
        })
        if parameters is not None:
            wanted.update(parameters)
        # the switch is on at the boot: a boot with the switch off starts with no stop
        self.set_rc(self.VX_OBST_SWITCH, 2000)
        state["companion"] = self.vortex_access_open(wanted)
        state["record"] = self.vortex_sensor_record("obstacle data")
        state["record"].attach(state["companion"])
        self.context_set_message_rate_hz("SIMSTATE", 10)
        self.set_message_rate_hz("SYSTEM_TIME", 10)     # the reboot at the end resets it
        state["home"] = self.home_position_as_mav_location()
        m_per_deg = 111319.5

        def hook(mav, m):
            self.vortex_obstacle_clock(m)
            if m.get_type() == "GLOBAL_POSITION_INT":
                state["alt"] = m.relative_alt * 0.001
            if m.get_type() != "SIMSTATE":
                return
            home = state["home"]
            state["pose"] = {
                "north": (m.lat * 1e-7 - home.lat) * m_per_deg,
                "east": (m.lng * 1e-7 - home.lng) * m_per_deg * math.cos(math.radians(home.lat)),
                "yaw": m.yaw,
                "alt": state["alt"],
                "time": self.vx_obst_boot_ms * 0.001,
            }
            state["poses"].append(state["pose"])
            state["track"].append((state["pose"]["north"], state["pose"]["east"]))
            if state["companion"] is None or state["world"] is None:
                state["record"].stopped()
            if state["companion"] is None or (state["world"] is None and not state["listen"]):
                return
            while True:
                m = state["companion"].recv_match(blocking=False)
                if m is None:
                    break
                if m.get_type() != "TIMESYNC":
                    state["got"].append(m)
            if state["world"] is None:
                return
            distances = []
            (turned, sign) = state["mount"]
            for i in range(72):
                distance = state["world"](state["pose"], (turned + sign * i * 5) % 360)
                if distance is None or distance * 100 > state["range_cm"]:
                    distances.append(state["range_cm"] + 1)
                else:
                    # a distance below the range of the sensor stays as it is
                    distances.append(int(distance * 100))
            message = self.vortex_obstacle_message(distances, max_distance=state["range_cm"])
            state["companion"].mav.obstacle_distance_send(**message)
            state["record"].sent(state["companion"], self.vx_obst_boot_ms, message["time_usec"] * 0.001)
        self.install_message_hook_context(hook)
        if start:
            state["world"] = self.vortex_obstacle_clear
        return state

    def vortex_obstacle_release(self, state):
        '''the simulated sensor lets go of the link of the companion. The message hook operates until the context ends, and it
        must not read a closed link. Returns the link: the caller closes it'''
        companion = state["companion"]
        state.update({"companion": None, "world": None, "listen": False})
        state["record"].detach()
        return companion

    def vortex_obstacle_close(self, state):
        '''the end of a test, for a finally block'''
        if state is None:
            self.context_pop()
            self.reboot_sitl()
            return
        companion = self.vortex_obstacle_release(state)
        self.set_parameters({"SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V, "FENCE_ENABLE": 0})
        self.set_rc_from_map({1: 1500, 2: 1500, 3: 1000, self.VX_OBST_SWITCH: 1000})
        self.vortex_access_close(companion)

    def vortex_obstacle_loiter(self, north_m, alt=15):
        '''take off, fly north_m to the north, and hold in LOITER with the nose to the north'''
        self.wait_ready_to_arm()
        self.vortex_fault_fly_away(alt, north_m)
        self.guided_achieve_heading(0)
        self.change_mode("LOITER")
        self.wait_groundspeed(0, 0.5, timeout=30)
        self.vortex_fault_mark()

    def vortex_obstacle_track(self, state, seconds):
        '''the true positions of the next seconds of vehicle time'''
        first = len(state["track"])
        self.delay_sim_time(seconds)
        track = state["track"][first:]
        # 10 positions each second. Half of them is sufficient
        if len(track) < 5 * seconds:
            raise NotAchievedException("test error: only %u positions in %u s" % (len(track), seconds))
        return track

    def vortex_obstacle_assert_still(self, state, seconds, what):
        '''the vehicle stays at its place'''
        self.drain_mav()
        (north, east) = state["track"][-1]
        worst = max(math.hypot(n - north, e - east) for (n, e) in self.vortex_obstacle_track(state, seconds))
        self.progress("%s: the vehicle moved %.2f m" % (what, worst))
        if worst > self.VX_OBST_HOLD_M:
            raise NotAchievedException("%s: the vehicle moved %.2f m, the limit is %.2f m" %
                                       (what, worst, self.VX_OBST_HOLD_M))

    def vortex_obstacle_settle(self, state):
        '''the end of a stop from the full speed. The obstacle comes at 0.5 m, and the target of the position stops with
        3 m/s/s. The lean of the vehicle comes later: it passes the target, has the speed 0 there, and comes back to the
        target. A model gives 1.2 m to 2.1 m of way back from 3 m/s, and 0.1 m to 0.3 m of movement after 4 s. The first
        run in CI had 1.21 m. This is the end of the movement before, and not an effect of a stick'''
        self.drain_mav()
        north = state["track"][-1][0]
        self.vortex_obstacle_track(state, 5)
        self.progress("the end of the stop: the vehicle moved %.2f m to the north" % (state["track"][-1][0] - north))

    def vortex_obstacle_wait_north(self, state, north_m, timeout, south=False):
        '''the vehicle comes north of a line, or south of it'''
        tstart = self.get_sim_time()
        while True:
            north = state["track"][-1][0]
            if (north < north_m) if south else (north > north_m):
                return self.get_sim_time() - tstart
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("the vehicle is %.1f m north of home, want %s than %.1f m" %
                                           (north, "less" if south else "more", north_m))

    def vortex_obstacle_assert_at_wall(self, state, wall, seconds):
        '''the vehicle holds before the wall, and it is near it'''
        track = [north for (north, _) in self.vortex_obstacle_track(state, seconds)]
        (nearest, farthest) = (wall - max(track), wall - min(track))
        self.progress("the vehicle holds %.2f m to %.2f m before the wall" % (nearest, farthest))
        if nearest < self.VX_OBST_NEAREST_M or farthest > self.VX_OBST_FARTHEST_M:
            raise NotAchievedException("the vehicle is %.2f m to %.2f m before the wall, want %.1f m to %.1f m" %
                                       (nearest, farthest, self.VX_OBST_NEAREST_M, self.VX_OBST_FARTHEST_M))

    def vortex_obstacle_assert_never_nearer(self, state, first, wall):
        '''from the position first of the track until now, the vehicle was never nearer to the wall than the limit'''
        nearest = wall - max(north for (north, _) in state["track"][first:])
        if nearest < self.VX_OBST_NEAREST_M:
            raise NotAchievedException("the vehicle came %.2f m from the wall, the limit is %.2f m" %
                                       (nearest, self.VX_OBST_NEAREST_M))

    def vortex_obstacle_text_count(self, text):
        return len([x for x in self.vortex_fault_texts() if text.lower() in x.lower()])

    # ---- tests ----

    def VortexObstacleLoiterStop(self):
        '''In LOITER the pilot flies with the full stick at a wall. The vehicle slows and stops before it, and it stays there
        while the stick is forward. At the release of the stick it does not move back. The pilot can fly away from the wall.
        With the switch of the pilot (RCx_OPTION 40) off, the vehicle flies on at once.

        The full stick gives 3.6 m/s/s. The wall is 45 m from the start and comes in the range 15 m after it, at about
        7 m/s. The avoidance permits sqrt(2 * 1 m/s/s * 27.5 m) = 7.4 m/s there. The stop needs about 15 s more.
        Positive control: with the switch off, the same stick goes through the wall. Time: about 130 s'''
        WALL = 55
        state = None
        try:
            state = self.vortex_obstacle_open()
            self.vortex_obstacle_loiter(10)
            state["world"] = self.vortex_obstacle_wall(WALL)
            first = len(state["track"])
            self.start_subtest("the full stick at the wall")
            self.set_rc(2, 1000)
            self.vortex_obstacle_wait_north(state, WALL - self.VX_OBST_FARTHEST_M, 40)
            self.delay_sim_time(5)
            self.vortex_obstacle_assert_at_wall(state, WALL, 8)

            self.start_subtest("the release of the stick gives no movement back")
            before = state["track"][-1][0]
            self.set_rc(2, 1500)
            back = before - min(north for (north, _) in self.vortex_obstacle_track(state, 8))
            self.progress("the vehicle moved back %.2f m" % back)
            # with the lean of the stick in the controller, the model moves back 1.3 m. Without it 0.1 m
            if back > 0.7:
                raise NotAchievedException("the vehicle moved back %.2f m at the release of the stick" % back)
            self.vortex_obstacle_assert_never_nearer(state, first, WALL)

            self.start_subtest("away from the wall")
            self.set_rc(2, 1700)
            self.vortex_obstacle_wait_north(state, WALL - 15, 20, south=True)

            self.start_subtest("the switch of the pilot ends the stop")
            first = len(state["track"])
            self.set_rc(2, 1300)
            self.vortex_obstacle_wait_north(state, WALL - self.VX_OBST_FARTHEST_M, 40)
            self.delay_sim_time(5)
            self.vortex_obstacle_assert_at_wall(state, WALL, 3)
            self.vortex_obstacle_assert_never_nearer(state, first, WALL)
            self.set_rc(self.VX_OBST_SWITCH, 1000)
            # 40% of the stick: 1.4 m/s/s, and 5 m/s at most. 14 m need 6 s. The switch and the lean need 1 s
            self.vortex_obstacle_wait_north(state, WALL + 10, 12)
            self.assert_mode_is("LOITER")
        finally:
            self.vortex_obstacle_close(state)

    def vortex_obstacle_speed(self, seconds):
        '''the mean of the true ground speed in the next seconds, from the positions of the simulator'''
        start = self.sim_location()
        tstart = self.get_sim_time()
        self.delay_sim_time(seconds)
        distance = self.get_distance(start, self.sim_location())
        return distance / (self.get_sim_time() - tstart)

    def VortexObstacleRangeSpeed(self):
        '''The range of the data limits the speed of LOITER. In open space, with the full stick: no more than 5.2 m/s with a
        range of 10 m (the rule gives 4.55 m/s). A wall comes into this range at the full speed, and the vehicle stops
        before it. With the switch off the speed goes above 8 m/s (positive control). The switch is on again at this speed:
        the vehicle slows to the limit with no stop. When the data stops, the limit stays while the pilot holds the stick.
        After the stick was at the middle one time, the speed goes above 8 m/s. Time: about 170 s'''
        state = None
        try:
            state = self.vortex_obstacle_open()
            self.vortex_obstacle_loiter(10)
            state["range_cm"] = 1000
            self.vortex_obstacle_track(state, 1)

            def assert_limited(when):
                speed = self.vortex_obstacle_speed(4)
                self.progress("%s: %.2f m/s" % (when, speed))
                # 4.55 m/s. The time of two messages of the simulator is not exact (0.2 s in 4 s), and the position
                # controller has a small error after the start
                if speed < 3.9 or speed > 5.2:
                    raise NotAchievedException("%s: the speed is %.2f m/s, want 3.9 to 5.2 m/s" % (when, speed))

            self.start_subtest("open space")
            self.set_rc(2, 1000)
            self.delay_sim_time(10)
            assert_limited("range 10 m")

            self.start_subtest("a wall comes into the range at this speed")
            first = len(state["track"])
            wall = state["track"][-1][0] + 20
            state["world"] = self.vortex_obstacle_wall(wall)
            self.vortex_obstacle_wait_north(state, wall - self.VX_OBST_FARTHEST_M, 30)
            self.delay_sim_time(5)
            self.vortex_obstacle_assert_at_wall(state, wall, 3)
            self.vortex_obstacle_assert_never_nearer(state, first, wall)

            self.start_subtest("no limit with the switch off")
            self.set_rc(self.VX_OBST_SWITCH, 1000)
            self.wait_groundspeed(8, 14, timeout=20)
            state["world"] = self.vortex_obstacle_clear
            self.vortex_obstacle_track(state, 1)
            self.set_rc(self.VX_OBST_SWITCH, 2000)
            # from 8 m/s or more to 5.2 m/s with 1 m/s/s, and the end is slower. No stop: the limit is not an obstacle
            self.wait_groundspeed(3, 5.2, timeout=20)
            self.delay_sim_time(3)
            assert_limited("the switch is on again")

            self.start_subtest("the data stops, and the pilot holds the stick")
            state["world"] = None
            self.vortex_fault_wait_text(self.VX_OBST_STOPPED, 3)
            self.delay_sim_time(6)
            assert_limited("the data stopped")
            self.set_rc(2, 1500)
            self.delay_sim_time(1)
            self.set_rc(2, 1000)
            self.wait_groundspeed(8, 14, timeout=20)
            state["world"] = self.vortex_obstacle_clear
            self.wait_groundspeed(3, 5.2, timeout=20)
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleShortRange(self):
        '''A sensor with a range of 2.5 m. For AVOID_MARGIN (2 m) it is too short: one text comes at each arm. The full stick
        of LOITER gives 1 m/s: the limits are 0.8 m/s and 1.4 m/s, because the speed estimate has 0.1 m/s of noise and the
        controller has a small error. A wall stops the vehicle (1 m of distance at least). Positive control: with the range of
        30 m the same stick gives more than 5 m/s. Time: about 90 s'''
        TEXT = "Obstacle range 2.5 m: slow"
        WALL = 28
        state = None
        try:
            state = self.vortex_obstacle_open()
            state["range_cm"] = 250
            self.wait_ready_to_arm()
            self.vortex_fault_mark()
            self.arm_vehicle()
            self.vortex_fault_wait_text(TEXT, 3)
            self.disarm_vehicle(force=True)
            self.vortex_obstacle_loiter(10)
            state["world"] = self.vortex_obstacle_wall(WALL)
            first = len(state["track"])
            self.set_rc(2, 1000)
            self.delay_sim_time(6)
            self.wait_groundspeed(0.8, 1.4, minimum_duration=3, timeout=6)
            self.vortex_obstacle_wait_north(state, WALL - self.VX_OBST_FARTHEST_M, 25)
            self.delay_sim_time(6)
            self.vortex_obstacle_assert_never_nearer(state, first, WALL)
            self.vortex_obstacle_assert_still(state, 3, "the wall and the stick")
            self.vortex_fault_assert_no_text(TEXT)

            self.start_subtest("positive control: a long range")
            state["world"] = self.vortex_obstacle_clear
            state["range_cm"] = self.VX_OBST_MAX_CM
            self.wait_groundspeed(5, 100, timeout=20)
            self.set_rc(2, 1500)
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleWind(self):
        '''A wind of 5 m/s with a turbulence of 1 m/s blows at the wall. The pilot holds the full stick of LOITER for 40 s. The
        vehicle comes to the margin and holds: it does not go and stop again and again. The flown speed limits the command,
        and the wind is in it. LOITER with this wind holds its place in about 0.5 m, so a movement of 0.8 m counts as one
        swing. The limit is 4 swings: the GTest with noise has 4 at most in 90 s. The pilot can fly away at once: 10 m
        against the wind need less than 15 s. Time: about 120 s'''
        WALL = 40
        state = None
        try:
            # the direction is where the wind comes from: the south
            state = self.vortex_obstacle_open({"SIM_WIND_DIR": 180, "SIM_WIND_SPD": 5, "SIM_WIND_TURB": 1})
            self.vortex_obstacle_loiter(10)
            state["world"] = self.vortex_obstacle_wall(WALL)
            first = len(state["track"])
            self.set_rc(2, 1000)
            self.vortex_obstacle_wait_north(state, WALL - self.VX_OBST_FARTHEST_M, 40)
            self.delay_sim_time(5)
            track = [north for (north, _) in self.vortex_obstacle_track(state, 40)]
            (swings, up, extreme) = (0, True, track[0])
            for north in track:
                extreme = max(extreme, north) if up else min(extreme, north)
                if abs(north - extreme) > 0.8:
                    (swings, up, extreme) = (swings + 1, not up, north)
            self.progress("the vehicle holds %.2f m to %.2f m before the wall, with %u swings" %
                          (WALL - max(track), WALL - min(track), swings))
            if swings > 4:
                raise NotAchievedException("the vehicle goes and stops again and again: %u swings" % swings)
            if WALL - min(track) > self.VX_OBST_FARTHEST_M:
                raise NotAchievedException("the vehicle went %.2f m away from the wall" % (WALL - min(track)))
            self.vortex_obstacle_assert_never_nearer(state, first, WALL)

            self.start_subtest("away from the wall")
            self.set_rc(2, 2000)
            self.vortex_obstacle_wait_north(state, WALL - 12, 15, south=True)
            self.set_rc(2, 1500)
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleClimb(self):
        '''A sensor that looks up sees a ceiling at 35 m. The pilot climbs in LOITER with the full stick: the vehicle slows and
        stops AVOID_MARGIN (2 m) below the ceiling. Then the ceiling comes 1 m nearer: the vehicle does not go down. ArduPilot
        goes down to the margin with AVOID_BACKUP_SPD (0.75 m/s). The descent is free. Positive control: with the switch of
        the pilot off, the same stick goes through the place of the ceiling.

        The distance goes to the vehicle in DISTANCE_SENSOR on the link of the station, 10 times each second: the vehicle
        refuses this message from the companion. The height above home of the vehicle gives the distance. 5 s after the last
        3 m the speed is less than 0.1 m/s. Thus the age of the distance (0.3 s) gives less than 0.1 m, and 0.4 m are for the
        noise of the height. The climb of 18 m needs about 12 s. Time: about 130 s'''
        CEILING = 35
        ceiling = {"up": None}
        state = None

        def hook(mav, m):
            if m.get_type() != "SIMSTATE" or state is None or state["pose"] is None:
                return
            distance_cm = self.VX_OBST_MAX_CM + 1
            if ceiling["up"] is not None:
                distance_cm = min(distance_cm, int(max(ceiling["up"] - state["pose"]["alt"], 0.2) * 100))
            self.mav.mav.distance_sensor_send(
                0,      # time_boot_ms
                self.VX_OBST_MIN_CM,
                self.VX_OBST_MAX_CM,
                distance_cm,
                mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,
                22,     # id
                mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_90,
                255)    # covariance

        def alts(seconds):
            self.drain_mav()
            first = len(state["poses"])
            self.vortex_obstacle_track(state, seconds)
            return [pose["alt"] for pose in state["poses"][first:]]

        def wait_alt(alt, timeout, below=False):
            tstart = self.get_sim_time()
            while (state["pose"]["alt"] > alt) if below else (state["pose"]["alt"] < alt):
                if self.get_sim_time() - tstart > timeout:
                    raise NotAchievedException("the height is %.1f m, want %s than %.1f m" %
                                               (state["pose"]["alt"], "less" if below else "more", alt))
        try:
            state = self.vortex_obstacle_open()
            self.context_set_message_rate_hz("GLOBAL_POSITION_INT", 10)
            self.install_message_hook_context(hook)
            self.vortex_obstacle_loiter(10)

            self.start_subtest("the full stick at the ceiling")
            ceiling["up"] = CEILING
            first = len(state["poses"])
            self.set_rc(3, 2000)
            wait_alt(CEILING - 3, 25)
            self.delay_sim_time(5)
            heights = alts(6)
            highest = max(pose["alt"] for pose in state["poses"][first:])
            self.progress("the vehicle holds %.2f m to %.2f m below the ceiling, the smallest distance is %.2f m" %
                          (CEILING - max(heights), CEILING - min(heights), CEILING - highest))
            if CEILING - highest < 1.5 or CEILING - min(heights) > 2.7:
                raise NotAchievedException("the vehicle does not hold 1.5 m to 2.7 m below the ceiling")

            self.start_subtest("a nearer ceiling does not push the vehicle")
            before = heights[-1]
            ceiling["up"] = CEILING - 1
            heights = alts(6)
            self.progress("the vehicle went %.2f m down and %.2f m up" % (before - min(heights), max(heights) - before))
            if before - min(heights) > 0.5 or max(heights) - before > 0.5:
                raise NotAchievedException("the vehicle does not hold its height: %.2f m to %.2f m, before %.2f m" %
                                           (min(heights), max(heights), before))

            self.start_subtest("the descent is free")
            self.set_rc(3, 1000)
            wait_alt(before - 6, 15, below=True)

            self.start_subtest("positive control: the switch of the pilot is off")
            self.set_rc(self.VX_OBST_SWITCH, 1000)
            self.set_rc(3, 2000)
            wait_alt(CEILING + 3, 25)
            self.set_rc(3, 1500)
            self.assert_mode_is("LOITER")
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleNoPush(self):
        '''The pilot moves no stick in LOITER. An obstacle comes from 10 m to 0.5 m, then obstacles are 0.5 m away on each
        side. The vehicle stays at its place. An obstacle nearer than the range of the sensor (0.05 m and 0 m, the range starts
        at 0.2 m) also stops the vehicle: the stick does not move it. Positive control: with AVOID_OBS_STOP 0 (the behaviour
        of ArduPilot) an obstacle at 0.5 m pushes the vehicle back, about 0.75 m/s. Time: about 105 s'''
        state = None
        try:
            state = self.vortex_obstacle_open()
            self.vortex_obstacle_loiter(10)
            state["world"] = self.vortex_obstacle_front(state)
            self.start_subtest("an obstacle comes nearer")
            self.drain_mav()
            start = state["track"][-1]
            for step in range(20):
                state["front"] = 10.0 - 0.5 * step
                self.delay_sim_time(0.5)
            self.vortex_obstacle_assert_still(state, 8, "an obstacle 0.5 m away")
            state["world"] = self.vortex_obstacle_all(0.5)
            self.vortex_obstacle_assert_still(state, 8, "obstacles on each side")
            end = state["track"][-1]

            self.start_subtest("an obstacle nearer than the range of the sensor stops the vehicle")
            state["world"] = self.vortex_obstacle_front(state)
            for front in (0.05, 0.0):
                state["front"] = front
                self.vortex_obstacle_track(state, 1)
                self.set_rc(2, 1300)
                self.vortex_obstacle_assert_still(state, 4, "an obstacle %.2f m away and the stick" % front)
                self.set_rc(2, 1500)
            end = state["track"][-1]
            state["front"] = 0.5
            moved = math.hypot(end[0] - start[0], end[1] - start[1])
            if moved > self.VX_OBST_HOLD_M:
                raise NotAchievedException("the vehicle moved %.2f m in all" % moved)

            self.start_subtest("positive control: the behaviour of ArduPilot")
            state["world"] = self.vortex_obstacle_front(state)
            self.set_parameter("AVOID_OBS_STOP", 0)
            # 3 m at 0.75 m/s need 4 s. The start has a limit of the acceleration
            self.vortex_obstacle_wait_north(state, end[0] - 3, 15, south=True)
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleFalseData(self):
        '''False data: 0.5 m in each direction, in flight. In LOITER the vehicle stops and no stick moves it sideways. A climb
        operates. With the switch of the pilot off, the pilot flies away. Then a low battery comes in the stop, with the
        switch on again: the vehicle returns and lands at home, with the false data all the time.

        Positive control: the first stick moves the vehicle before the false data. Time: about 170 s'''
        state = None
        try:
            state = self.vortex_obstacle_open()
            self.vortex_obstacle_loiter(20)
            self.set_rc(2, 1300)
            self.wait_groundspeed(3, 20, timeout=20)
            self.start_subtest("the vehicle stops, and no stick moves it")
            state["world"] = self.vortex_obstacle_all(0.5)
            # AVOID_ACCEL_MAX is 3 m/s/s: 5 m/s need less than 2 s
            self.wait_groundspeed(0, 0.3, timeout=10)
            self.vortex_obstacle_settle(state)
            for (channel, pwm) in ((2, 1000), (2, 2000), (1, 1000), (1, 2000)):
                self.set_rc(channel, pwm)
                self.vortex_obstacle_assert_still(state, 4, "RC%u %u" % (channel, pwm))
                self.set_rc(channel, 1500)
            self.set_rc(3, 1800)
            self.wait_altitude(20, 30, relative=True, timeout=20)
            self.set_rc(3, 1500)
            self.vortex_fault_assert_no_text("failsafe")

            self.start_subtest("the switch of the pilot")
            self.set_rc(2, 1300)
            self.vortex_obstacle_assert_still(state, 3, "before the switch")
            self.set_rc(self.VX_OBST_SWITCH, 1000)
            north = state["track"][-1][0]
            # 40% of the stick: 1.4 m/s/s, and 5 m/s at most. 10 m need 5 s. The switch and the lean need 1 s
            self.vortex_obstacle_wait_north(state, north + 10, 10)
            self.set_rc(self.VX_OBST_SWITCH, 2000)
            self.wait_groundspeed(0, 0.3, timeout=10)
            self.vortex_obstacle_settle(state)
            self.vortex_obstacle_assert_still(state, 3, "the switch is on again")
            self.set_rc(2, 1500)

            self.start_subtest("a low battery in the stop")
            self.set_parameter("SIM_BATT_VOLTAGE", 9.8)
            self.wait_mode("RTL", timeout=15)
            # 60 m at up to 10 m/s, then the landing from 25 m
            self.vortex_fence_wait_lands_at_home(state["home"], 120)
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleCriticalBattery(self):
        '''False data (0.5 m in each direction) holds the vehicle in LOITER, and the pilot has the stick forward. A critical
        battery comes: LAND starts, the vehicle goes down at its place and disarms. The false data does not stop the
        descent. Time: about 70 s'''
        state = None
        try:
            state = self.vortex_obstacle_open()
            self.vortex_obstacle_loiter(20)
            state["world"] = self.vortex_obstacle_all(0.5)
            self.vortex_obstacle_track(state, 1)
            self.set_rc(2, 1300)
            self.vortex_obstacle_assert_still(state, 3, "the stop")
            self.set_rc(2, 1500)
            place = self.sim_location()
            self.set_parameter("SIM_BATT_VOLTAGE", 9.2)
            self.wait_mode("LAND", timeout=15)
            # 15 m: 5 m at 1.5 m/s or more and 10 m at 0.5 m/s, and the land detector
            self.vortex_fence_wait_lands_at(place, "the place of the stop", 60)
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleDataStops(self):
        '''In LOITER the pilot flies slowly to a wall, and the data stops: one text, no change of the mode, and the vehicle
        flies on through the place of the wall. The data comes back: one text after 3 s, and the stop operates again.
        Time: about 120 s'''
        WALL = 45
        state = None
        try:
            state = self.vortex_obstacle_open()
            self.vortex_obstacle_loiter(10)
            state["world"] = self.vortex_obstacle_wall(WALL)

            self.start_subtest("the data stops")
            self.set_rc(2, 1400)
            self.vortex_obstacle_wait_north(state, 20, 30)
            if self.vortex_obstacle_text_count("Obstacle") != 0:
                raise NotAchievedException("a text of the obstacle data came with good data")
            with self.vortex_fence_wait_mode_guard("LOITER"):
                state["world"] = None
                # the data is old after 0.5 s, and the check runs 3 times each second
                self.vortex_fault_wait_text(self.VX_OBST_STOPPED, 3)
                self.vortex_obstacle_wait_north(state, WALL + 5, 40)
                self.set_rc(2, 1500)
                self.delay_sim_time(5)
            if self.vortex_obstacle_text_count(self.VX_OBST_STOPPED) != 1:
                raise NotAchievedException("want one text for the stop of the data, got %s" % self.vortex_fault_texts())
            self.vortex_fault_assert_no_text(self.VX_OBST_BACK)

            self.start_subtest("the data comes back")
            second_wall = state["track"][-1][0] + 30
            state["world"] = self.vortex_obstacle_wall(second_wall)
            self.delay_sim_time(2)
            self.vortex_fault_assert_no_text(self.VX_OBST_BACK)
            self.vortex_fault_wait_text(self.VX_OBST_BACK, 4)
            self.set_rc(2, 1300)
            self.vortex_obstacle_wait_north(state, second_wall - self.VX_OBST_FARTHEST_M, 40)
            self.delay_sim_time(5)
            self.vortex_obstacle_assert_at_wall(state, second_wall, 5)
            if self.vortex_obstacle_text_count("Obstacle") != 2:
                raise NotAchievedException("want two texts in all, got %s" % self.vortex_fault_texts())
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleArm(self):
        '''With no data from the companion the vehicle arms, with one text, and it flies as with no sensor. The text comes at
        each arm. With false data (0.5 m in each direction) it does not arm, and the text names the obstacle. The switch of
        the pilot permits the arm, and also the end of the data. A sensor of the autopilot with no data (PRX1_TYPE 4, a
        rangefinder that is not there) refuses the arm, as before (positive control). Time: about 150 s'''
        CLOSE = "0.50m (want > 0.6m)"
        state = None
        try:
            state = self.vortex_obstacle_open(start=False)
            self.start_subtest("no data: the vehicle arms and flies, with one text")
            self.wait_ready_to_arm()
            self.vortex_fault_mark()
            self.arm_vehicle()
            self.vortex_fault_wait_text(self.VX_OBST_ABSENT, 3)
            self.disarm_vehicle(force=True)
            self.vortex_fault_mark()
            self.vortex_fault_fly_away(15, 10)
            self.guided_achieve_heading(0)
            self.change_mode("LOITER")
            self.set_rc(2, 1300)
            self.vortex_obstacle_wait_north(state, 25, 20)
            self.set_rc(2, 1500)
            self.change_mode("LAND")
            self.wait_disarmed(timeout=60)
            texts = [text for text in self.vortex_fault_texts() if "obstacle" in text.lower()]
            if texts != [self.VX_OBST_ABSENT]:
                raise NotAchievedException("want one text at the arm and no other text, got %s" % texts)
            self.set_rc(3, 1000)
            self.change_mode("STABILIZE")

            self.start_subtest("false data refuses the arm, and the pilot can solve it")
            state["world"] = self.vortex_obstacle_all(0.5)
            self.wait_ekf_happy()
            self.vortex_obstacle_track(state, 2)
            self.assert_prearm_failure(CLOSE, timeout=20, other_prearm_failures_fatal=False)
            self.set_rc(self.VX_OBST_SWITCH, 1000)
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle(force=True)
            self.set_rc(self.VX_OBST_SWITCH, 2000)
            self.assert_prearm_failure(CLOSE, timeout=20, other_prearm_failures_fatal=False)
            # the end of the data has the same effect as the cut-off of the pilot
            state["world"] = None
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle(force=True)

            self.start_subtest("a sensor of the autopilot must have data")
            self.vortex_obstacle_release(state).close()
            self.set_parameter("PRX1_TYPE", 4)
            self.reboot_sitl()
            self.wait_ekf_happy()
            self.assert_prearm_failure("PRX1: No", timeout=20, other_prearm_failures_fatal=False)
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleDefault(self):
        '''The default AVOID_OBS_STOP 0 is the behaviour of ArduPilot. With no data the vehicle refuses the arm ("PRX1: No
        Data"). With a range of 10 m the full stick of LOITER goes above 8 m/s: VortexObstacleRangeSpeed proves a limit of
        5.2 m/s there with the value 1. The data stops at this speed: there is no text, and the speed stays. The slide and the
        push are in the upstream test AC_Avoidance_Proximity. The Return around obstacles (RTL_OBS_ENABLE 1) does not change
        this. Time: about 80 s'''
        if self.get_parameter("AVOID_OBS_STOP") != 0:
            raise NotAchievedException("the default of AVOID_OBS_STOP is not 0")
        state = None
        try:
            state = self.vortex_obstacle_open({"AVOID_OBS_STOP": 0, "RTL_OBS_ENABLE": 1})
            self.wait_ready_to_arm()
            self.start_subtest("no data refuses the arm")
            state["world"] = None
            # the data is old after 0.5 s
            self.delay_sim_time(2)
            self.assert_prearm_failure("PRX1: No Data", timeout=20, other_prearm_failures_fatal=False)
            state["world"] = self.vortex_obstacle_clear

            self.start_subtest("the range does not limit the speed")
            state["range_cm"] = 1000
            self.vortex_obstacle_loiter(10)
            self.set_rc(2, 1000)
            self.wait_groundspeed(8, 100, timeout=20)
            self.start_subtest("the end of the data gives no text")
            state["world"] = None
            self.delay_sim_time(4)
            self.wait_groundspeed(8, 100, timeout=2)
            self.set_rc(2, 1500)
            self.vortex_fault_assert_no_text(self.VX_OBST_STOPPED)
            self.vortex_fault_assert_no_text(self.VX_OBST_ABSENT)
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleGuidedVelocity(self):
        '''In GUIDED a velocity target flies the vehicle to a wall: it stops before the wall. A target away from the wall
        moves it again. The station sends one target each second: the stop must operate between two targets, and a new
        target must not push the vehicle that stands at the wall. The setpoints of the companion over DDS use the same
        function of the vehicle. Positive control: AVOID_ENABLE 1 (the fence only) flies through the wall. Time: about 110 s'''
        WALL = 40
        state = None

        def fly(north_ms, seconds):
            tstart = self.get_sim_time()
            while self.get_sim_time() - tstart < seconds:
                # a target ends after 3 s (GUID_TIMEOUT)
                self.vortex_send_guided_velocity(north_ms, 0, 0)
                self.delay_sim_time(1)
        try:
            state = self.vortex_obstacle_open()
            self.vortex_obstacle_loiter(10)
            self.change_mode("GUIDED")
            state["world"] = self.vortex_obstacle_wall(WALL)
            first = len(state["track"])
            # 28 m at 3 m/s, and the end is slower
            fly(3, 20)
            for _ in range(5):
                fly(3, 1)
                gap = WALL - state["track"][-1][0]
                self.progress("the vehicle is %.2f m before the wall" % gap)
                if gap > self.VX_OBST_FARTHEST_M:
                    raise NotAchievedException("the vehicle stopped %.2f m before the wall" % gap)
            self.vortex_obstacle_assert_never_nearer(state, first, WALL)
            # no target for 4 s (GUID_TIMEOUT is 3 s), and then a new one
            self.delay_sim_time(4)
            fly(3, 4)
            self.vortex_obstacle_assert_never_nearer(state, first, WALL)
            fly(-3, 8)
            if WALL - state["track"][-1][0] < 10:
                raise NotAchievedException("the vehicle does not fly away from the wall")
            self.start_subtest("positive control: no stop with AVOID_ENABLE 1")
            self.set_parameter("AVOID_ENABLE", 1)
            fly(3, 14)
            if state["track"][-1][0] < WALL + 5:
                raise NotAchievedException("the vehicle did not fly through the place of the wall")
        finally:
            self.vortex_obstacle_close(state)

    def VortexGuidedFenceStop(self):
        '''A velocity target of GUIDED (5 m/s north) flies the vehicle to a circle fence of 40 m. The avoidance stops it at the
        margin of 2 m, with one target each second and with fast targets. The two places are the same. The fence only
        reports (FENCE_ACTION 0), so it does not change the mode.

        The avoidance slows with 1 m/s/s and stops at 38 m. A model stops 0.1 m after this line. The limits are 1.5 m before
        it and 1 m after it, and 1 m between the two stops: the true position differs from the estimate by less than 1 m.
        Positive control: with the fence off the same target flies through its place. Time: about 130 s'''
        LINE = 38
        state = None

        def fly(north_ms, seconds, period):
            first = len(state["track"])
            tstart = self.get_sim_time()
            while self.get_sim_time() - tstart < seconds:
                self.vortex_send_guided_velocity(north_ms, 0, 0)
                self.delay_sim_time(period)
            return max(north for (north, _) in state["track"][first:])
        try:
            state = self.vortex_obstacle_open({
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 0,
                "FENCE_RADIUS": LINE + 2,
                "FENCE_MARGIN": 2,
            }, start=False)
            self.vortex_obstacle_loiter(10)
            self.change_mode("GUIDED")
            self.set_parameter("FENCE_ENABLE", 1)
            stops = {}
            for (name, period) in (("one target each second", 1), ("fast targets", 0.1)):
                self.start_subtest(name)
                # 28 m: 9 s with the start, and the end is slower
                farthest = fly(5, 22, period)
                stops[name] = farthest
                self.progress("%s: the vehicle came %.2f m north" % (name, farthest))
                if farthest < LINE - 1.5 or farthest > LINE + 1:
                    raise NotAchievedException("%s: the vehicle came %.2f m north, want %.1f m to %.1f m" %
                                               (name, farthest, LINE - 1.5, LINE + 1))
                fly(-5, 6, 0.5)
            if max(stops.values()) - min(stops.values()) > 1:
                raise NotAchievedException("the stops are not at the same place: %s" % stops)
            self.start_subtest("positive control: the fence is off")
            self.set_parameter("FENCE_ENABLE", 0)
            if fly(5, 12, 1) < LINE + 7:
                raise NotAchievedException("the vehicle did not fly through the place of the fence")
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleFenceWait(self):
        '''False data (0.5 m in each direction) comes before a stop at a fence and stays until the landing. BRAKE, the wait,
        SMART_RTL and the landing at home are the same as with no obstacle data: the wait is not longer, and the data does
        not hold the vehicle in the zone. Time: about 130 s'''
        state = None
        try:
            state = self.vortex_obstacle_open({
                "FENCE_ACTION": 4,
                "FENCE_TYPE": 4,
                "FENCE_OPTIONS": 0,
                "FENCE_BRK_WAIT": self.VX_WAIT_S,
            })
            texts = self.vortex_collect_timed_texts()
            self.wait_ready_to_arm()
            home = self.vortex_fault_zone_upload()
            self.vortex_fence_wait_hover(home)
            state["world"] = self.vortex_obstacle_all(0.5)
            self.vortex_obstacle_track(state, 1)
            self.set_rc(2, 1300)
            self.vortex_obstacle_assert_still(state, 3, "positive control: the data stops LOITER")
            self.set_rc(2, 1500)
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, self.VX_WAIT_S), 10)
            self.wait_mode("BRAKE", timeout=5)
            self.vortex_fence_wait_return(texts)
            self.vortex_fence_wait_lands_at_home(home, 120)
            self.vortex_fault_assert_no_text(self.VX_OBST_STOPPED)
        finally:
            self.disarm_vehicle(force=True)
            self.clear_fence()
            self.vortex_obstacle_close(state)

    def VortexObstacleOtherModes(self):
        '''False data (0.5 m in each direction) has no effect in POSHOLD, on a position target in GUIDED and in AUTO. RTL and
        LAND are in the battery tests, BRAKE and SMART_RTL in the fence test. Positive control: the data stops LOITER.
        Time: about 130 s'''
        mav = mavutil.mavlink
        state = None
        try:
            state = self.vortex_obstacle_open({"AUTO_OPTIONS": 3})
            self.upload_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 15),
                (mav.MAV_CMD_NAV_WAYPOINT, 20, 40, 15),
                (mav.MAV_CMD_NAV_LAND, 20, 40, 0),
            ])
            self.vortex_obstacle_loiter(10)
            state["world"] = self.vortex_obstacle_all(0.5)
            self.vortex_obstacle_track(state, 1)
            self.set_rc(2, 1300)
            self.vortex_obstacle_assert_still(state, 3, "positive control: LOITER")

            self.start_subtest("POSHOLD")
            north = state["track"][-1][0]
            self.change_mode("POSHOLD")
            self.vortex_obstacle_wait_north(state, north + 15, 20)
            self.set_rc(2, 1500)

            self.start_subtest("GUIDED, a position target")
            self.change_mode("GUIDED")
            self.fly_guided_move_local(60, 0, 15, timeout=60)

            self.start_subtest("AUTO")
            self.change_mode("AUTO")
            self.vortex_fence_wait_lands_at(self.offset_location_ne(state["home"], 20, 40), "the landing item", 150)
        finally:
            self.disarm_vehicle(force=True)
            self.clear_mission(mav.MAV_MISSION_TYPE_MISSION)
            self.vortex_obstacle_close(state)

    def VortexObstacleRefused(self):
        '''The companion sends each other message with distances, positions or traffic (rule D2), and an OBSTACLE_DISTANCE with
        one wrong value. Each is refused with a count, and the proximity sensor gets no data. A correct message gives data
        (positive control). Then, with PRX1_TYPE 0 (the default), the messages have no effect: the vehicle flies through a
        wall in LOITER, with no text and no refusal. Time: about 120 s'''
        mav = mavutil.mavlink
        state = None
        try:
            state = self.vortex_obstacle_open(start=False)
            companion = state["companion"]
            refusals = self.vortex_collect_refusal_texts()
            clear = [self.VX_OBST_MAX_CM + 1] * 72

            def refused(sends, want):
                '''the number of refusals of the link that the texts report'''
                before = refusals.count(3)
                for send in sends:
                    send()
                self.vortex_assert_answers(companion, "after the messages")
                tstart = self.get_sim_time()
                # one text at most each 5 s
                while refusals.count(3) - before < want and self.get_sim_time() - tstart < 11:
                    pass
                return refusals.count(3) - before

            # one accepted message makes the sensor healthy for 0.5 s
            self.context_set_message_rate_hz("SYS_STATUS", 10)
            health = []

            def health_hook(mav_link, m):
                if m.get_type() == "SYS_STATUS":
                    health.append((m.onboard_control_sensors_health & PROXIMITY) != 0)
            self.install_message_hook_context(health_hook)

            def assert_no_data(when):
                """the sensor was never healthy since the start"""
                self.delay_sim_time(3)
                if len(health) < 20:
                    raise NotAchievedException("test error: only %u SYS_STATUS messages" % len(health))
                if any(health):
                    raise NotAchievedException("the proximity sensor got data from %s" % when)

            self.start_subtest("the other messages")
            names = ["DISTANCE_SENSOR", "OBSTACLE_DISTANCE_3D", "ODOMETRY", "VISION_POSITION_ESTIMATE", "ADSB_VEHICLE",
                     "GLOBAL_POSITION_INT"]
            names += sorted(m.msgname for m in mav.mavlink_map.values() if m.msgname.startswith("OPEN_DRONE_ID_"))
            if len(names) < 6 + 7:
                raise NotAchievedException("test error: the dialect has only these messages: %s" % names)
            messages = [self.vortex_access_zero_message(name) for name in names]
            sends = [lambda m=message: companion.mav.send(m) for message in messages]
            if refused(sends, len(sends)) != len(sends):
                raise NotAchievedException("not each of these messages is refused: %s" % names)
            # a DISTANCE_SENSOR with good values, which the handler would use
            distance = mav.MAVLink_distance_sensor_message(0, 20, 3000, 500, 0, 1, mav.MAV_SENSOR_ROTATION_NONE, 0)
            if refused([lambda: companion.mav.send(distance)], 1) != 1:
                raise NotAchievedException("a DISTANCE_SENSOR with good values is not refused")
            assert_no_data("a message that is not permitted")

            self.start_subtest("wrong obstacle distances")
            wrong = {
                "frame": {"frame": mav.MAV_FRAME_GLOBAL},
                "width": {"increment": 0},
                "width NaN": {"increment_f": float("nan")},
                "offset NaN": {"angle_offset": float("nan")},
                "offset": {"angle_offset": 400},
                "range": {"min_distance": 3000},
                "no smallest distance": {"min_distance": 0},
                "not known": {"distances": [65535] * 72},
                "no time": {"time_usec": 0},
                # the clock of the test is up to 0.3 s wrong. The GTest has the exact limits
                "old": {"age_ms": 1500},
                "ahead": {"age_ms": -1500},
            }

            def send_wrong(changes):
                fields = {"distances": clear}
                fields.update(changes)
                companion.mav.obstacle_distance_send(**self.vortex_obstacle_message(**fields))
            sends = [lambda c=changes: send_wrong(c) for changes in wrong.values()]
            if refused(sends, len(sends)) != len(sends):
                raise NotAchievedException("not each wrong message is refused: %s" % sorted(wrong))
            assert_no_data("wrong obstacle distances")

            self.start_subtest("positive control: a correct message")
            before = refusals.count(3)
            state["world"] = self.vortex_obstacle_clear
            self.wait_sensor_state(PROXIMITY, True, True, True, timeout=5)
            self.delay_sim_time(6)
            if not any(health):
                raise NotAchievedException("test error: the hook does not see the data")
            if refusals.count(3) != before:
                raise NotAchievedException("correct distances are refused")

            self.start_subtest("PRX1_TYPE 0: no effect")
            self.vortex_obstacle_release(state).close()
            self.set_parameter("PRX1_TYPE", 0)
            self.reboot_sitl()
            self.vortex_obstacle_link(state)
            self.vortex_obstacle_loiter(10)
            before = refusals.count(3)
            state["world"] = self.vortex_obstacle_wall(30)
            self.set_rc(2, 1300)
            self.vortex_obstacle_wait_north(state, 45, 30)
            self.set_rc(2, 1500)
            self.delay_sim_time(6)
            self.vortex_fault_assert_no_text("Obstacle")
            if refusals.count(3) != before:
                raise NotAchievedException("the distances are refused with PRX1_TYPE 0")
        finally:
            self.vortex_obstacle_close(state)

    def VortexObstacleCutOff(self):
        '''The cut-off switch of the pilot (DDS_RC_CUT_CH) also stops the obstacle data of the companion. In LOITER the pilot
        holds the stick at a wall. With the cut-off on, the text comes, the vehicle flies on, and no refusal text comes. With
        the cut-off off the data comes back. Before the flight: false data refuses the arm, and with the cut-off on the
        vehicle arms, with the text "no obstacle data". This test needs a build with DDS: the cut-off belongs to it.
        Time: about 120 s'''
        WALL = 30
        self.vortex_access_need_dds()
        state = None
        try:
            state = self.vortex_obstacle_open()
            refusals = self.vortex_collect_refusal_texts()
            state["world"] = self.vortex_obstacle_all(0.5)
            self.wait_ekf_happy()
            self.vortex_obstacle_track(state, 2)
            self.assert_prearm_failure("0.50m (want > 0.6m)", timeout=20, other_prearm_failures_fatal=False)
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1900)
            self.wait_ready_to_arm()
            self.vortex_fault_mark()
            self.arm_vehicle()
            self.vortex_fault_wait_text(self.VX_OBST_ABSENT, 3)
            self.disarm_vehicle(force=True)
            state["world"] = self.vortex_obstacle_clear
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1100)
            self.wait_sensor_state(PROXIMITY, True, True, True, timeout=10)
            self.vortex_obstacle_loiter(10)
            state["world"] = self.vortex_obstacle_wall(WALL)
            self.set_rc(2, 1300)
            self.vortex_obstacle_wait_north(state, WALL - self.VX_OBST_FARTHEST_M, 40)
            self.delay_sim_time(5)
            self.vortex_obstacle_assert_at_wall(state, WALL, 3)
            before = refusals.count(3)
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1900)
            self.vortex_fault_wait_text(self.VX_OBST_STOPPED, 3)
            # the old distances end 1.75 s after the last message. 9 m with 40% of the stick need 5 s
            self.vortex_obstacle_wait_north(state, WALL + 5, 12)
            self.set_rc(2, 1500)
            self.delay_sim_time(6)
            if refusals.count(3) != before:
                raise NotAchievedException("the cut-off gives refusal texts for correct distances")
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1100)
            self.vortex_fault_wait_text(self.VX_OBST_BACK, 6)
        finally:
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1100)
            self.vortex_obstacle_close(state)

    # ---- the list for arducopter.py ----

    # the reason of the skip. A run of a test by its name ignores it
    VORTEX_OBSTACLE_DISABLED = {
        "VortexObstacleCutOff": "runs in test dds (needs --enable-DDS)",
    }

    def vortex_obstacle_tests_copter(self):
        '''the speedup is the one of the simulated sensor: refer to SENSOR_SPEEDUP'''
        return [
            Test(self.VortexObstacleLoiterStop, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleRangeSpeed, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleShortRange, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleWind, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleClimb, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleNoPush, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleFalseData, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleCriticalBattery, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleDataStops, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleArm, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleDefault, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleGuidedVelocity, speedup=SENSOR_SPEEDUP),
            Test(self.VortexGuidedFenceStop, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleFenceWait, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleOtherModes, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleRefused, speedup=SENSOR_SPEEDUP),
            Test(self.VortexObstacleCutOff, speedup=SENSOR_SPEEDUP),
        ]
