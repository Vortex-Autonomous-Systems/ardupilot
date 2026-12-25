'''
Tests of the Return around obstacles in RTL (owner rulings of 2026-12-24,
RTL_OBS_ENABLE): the companion sends the distances and can propose a way, and the
autopilot decides.

The Copter test suite uses the class VortexReturnTests as a mixin. It uses the
simulated sensor of vortex_obstacle_tests.py, the landing pad of
vortex_precland_tests.py and the helpers of arducopter.py,
vortex_fault_tests.py and vortex_fence_wait_tests.py.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import math
import types

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test
from vortex_precland_tests import LandingPad
from vortex_sensor_record import SENSOR_SPEEDUP

# VX_RETURN (AC_Avoid_Return.h): bits 0 to 3
CLEAR = 1
WAIT = 3
DETOUR = 4
BACK = 5
CLIMB = 6
RISE = 7
STRAIGHT = 8
SWITCHED_OFF = 9
# bits 8 to 11: the result of the last way
ACCEPTED = 1
FORM = 2
HEIGHT = 3
LENGTH = 4
NOT_NEARER = 5
FENCE = 6

AVOID_PROXIMITY = 40


class VortexReturnTests:
    '''mixin for the Copter test suite'''

    # The vehicle is NORTH m north of home, with the nose to home. The range of the sensor is 30 m. The Return stops when an
    # obstacle comes into the range, so it holds some metres to 28 m before the obstacle, and never nearer than
    # AVOID_MARGIN (2 m). The limit has 1 m less for the position error and the control error
    VX_RET_NEAREST_M = 1.0
    # The height. RTL_ALT_M is 15 m: there is no climb at the start
    VX_RET_ALT_M = 20

    # ---- helpers ----

    def vortex_return_box(self, south, north, west, east, top):
        '''an obstacle: north and east in m from home, top in m above home'''
        def distance(pose, angle_deg):
            if pose["alt"] > top:
                return None
            angle = pose["yaw"] + math.radians(angle_deg)
            (near, far) = (0.0, 1e6)
            for (place, step, low, high) in ((pose["north"], math.cos(angle), south, north),
                                             (pose["east"], math.sin(angle), west, east)):
                if abs(step) < 1e-6:
                    if place < low or place > high:
                        return None
                    continue
                (a, b) = sorted(((low - place) / step, (high - place) / step))
                (near, far) = (max(near, a), min(far, b))
            return near if near <= far else None
        return distance

    def vortex_return_params(self, **changes):
        parameters = {
            "RTL_OBS_ENABLE": 1,
            "RTL_OBS_WAIT": 5,
            "RTL_OBS_CLIMB": 30,
            "RTL_ALT_M": 15,
        }
        parameters.update(changes)
        return parameters

    def vortex_return_fly(self, north_m, alt=None):
        '''take off, fly north_m to the north, and hold in GUIDED with the nose to home'''
        self.wait_ready_to_arm()
        self.vortex_fault_fly_away(self.VX_RET_ALT_M if alt is None else alt, north_m)
        self.guided_achieve_heading(180)
        self.vortex_fault_mark()

    def vortex_return_values(self, state):
        '''each VX_RETURN on the link of the companion: (value, time_boot_ms)'''
        self.drain_mav()
        return [(m.value, m.time_boot_ms) for m in state["got"]
                if m.get_type() == "NAMED_VALUE_INT" and m.name == "VX_RETURN"]

    def vortex_return_wait(self, state, what, test, timeout, first=0):
        '''wait for a VX_RETURN from the number first on for which test is true. Returns its (value, time_boot_ms)'''
        tstart = self.get_sim_time()
        while True:
            values = self.vortex_return_values(state)[first:]
            for entry in values:
                if test(entry[0]):
                    self.progress("%s: VX_RETURN %#x" % (what, entry[0]))
                    return entry
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("%s: no such VX_RETURN in %u s, the last ones are %s" %
                                           (what, timeout, ["%#x" % value for (value, _) in values[-8:]]))

    def vortex_return_wait_state(self, state, number, timeout, first=0):
        return self.vortex_return_wait(state, "state %u" % number, lambda value: value & 15 == number, timeout, first)

    def vortex_return_states(self, state, first=0):
        '''the sequence of the states, each one time'''
        states = []
        for (value, _) in self.vortex_return_values(state)[first:]:
            if not states or states[-1] != value & 15:
                states.append(value & 15)
        return states

    def vortex_return_way(self, state, points, age_ms=0, valid_points=None, z=0.0):
        '''the companion proposes a way. points: north and east in m from home. z: m below the present height'''
        local = self.mav.messages["LOCAL_POSITION_NED"]
        pose = state["pose"]
        nan = float("nan")
        (x, y, down) = ([nan] * 5, [nan] * 5, [nan] * 5)
        for (i, (north, east)) in enumerate(points):
            x[i] = local.x + north - pose["north"]
            y[i] = local.y + east - pose["east"]
            down[i] = local.z + z
        none = [nan] * 5
        state["companion"].mav.trajectory_representation_waypoints_send(
            self.vortex_obstacle_time_us(age_ms),
            len(points) if valid_points is None else valid_points,
            x, y, down, none, none, none, none, none, none, none, none, [65535] * 5)

    def vortex_return_way_result(self, state, what, result, points, timeout=6, **kwargs):
        '''send the way two times each second until VX_RETURN has the result'''
        first = len(self.vortex_return_values(state))
        tstart = self.get_sim_time()
        while True:
            self.vortex_return_way(state, points, **kwargs)
            self.delay_sim_time(0.5)
            got = [(value >> 8) & 15 for (value, _) in self.vortex_return_values(state)[first:]]
            if result in got:
                self.progress("%s: result %u" % (what, result))
                return
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("%s: the results are %s, want %u" % (what, got, result))

    def vortex_return_assert_never_in(self, state, first, south, north, west, east, top, limit_m=None):
        '''from the pose first on, the true position was never in the obstacle or nearer than the limit'''
        if limit_m is None:
            limit_m = self.VX_RET_NEAREST_M
        nearest = 1e6
        for pose in state["poses"][first:]:
            if pose["alt"] > top:
                continue
            gap = math.hypot(max(south - pose["north"], 0, pose["north"] - north),
                             max(west - pose["east"], 0, pose["east"] - east))
            nearest = min(nearest, gap)
        self.progress("the smallest distance to the obstacle is %.1f m" % nearest)
        if nearest < limit_m:
            raise NotAchievedException("the vehicle came %.1f m from the obstacle, the limit is %.1f m" % (nearest, limit_m))

    def vortex_return_lands_near(self, place, limit_m, timeout):
        '''the vehicle lands at the place of the battery limit, and not at home'''
        self.wait_mode("LAND", timeout=10)
        self.wait_disarmed(timeout=timeout)
        distance = self.get_distance(self.sim_location(), place)
        self.progress("the landing is %.1f m from the place of the battery limit" % distance)
        if distance > limit_m:
            raise NotAchievedException("the landing is %.1f m from the place, the limit is %.1f m" % (distance, limit_m))

    def vortex_return_next_flight(self, state):
        '''a battery failsafe has no other end than a reboot'''
        self.vortex_obstacle_release(state).close()
        self.vortex_fault_end_flight({"SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V})
        self.vortex_obstacle_link(state)
        state["got"].clear()

    def vortex_return_battery_full(self, state):
        '''the end of a flight with a critical battery, with no reboot. The vehicle must be able to arm again: an internal
        error of the flight refuses it'''
        state["listen"] = False
        state["world"] = self.vortex_obstacle_clear
        self.set_rc(3, 1000)
        self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_FULL_V)
        self.delay_sim_time(3)
        self.run_cmd(mavutil.mavlink.MAV_CMD_BATTERY_RESET, p1=1, p2=100)
        self.wait_ready_to_arm()
        state["got"].clear()

    # ---- tests ----

    def VortexReturnOffSame(self):
        '''With RTL_OBS_ENABLE 0 (the default) RTL is the same with an obstacle on its way and with no obstacle data: the
        track, the height and the time from the start of RTL to the disarm. No VX_RETURN and no text comes.

        The two flights have the same code and no wind. The hold in GUIDED before RTL and the landing give a difference of
        less than 1 m of the place, and the land detector has steps of 1 s. The limits are 2 m, 2 m and 4 s.
        Positive control: with RTL_OBS_ENABLE 1 the same obstacle stops the vehicle for more than these 4 s.
        Time: about 210 s'''
        NORTH = 60
        BOX = (25, 27, -100, 100, 100)
        state = None

        def flight():
            self.vortex_return_fly(NORTH)
            first = len(state["poses"])
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.wait_disarmed(timeout=120)
            poses = state["poses"][first:]
            self.set_rc(3, 1000)
            return poses

        def at(poses, north):
            return min((p for p in poses if p["alt"] > self.VX_RET_ALT_M - 5), key=lambda p: abs(p["north"] - north))
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_ENABLE=0), start=False)
            self.start_subtest("no obstacle data")
            clean = flight()
            self.vortex_fault_assert_no_text("Return:")
            self.start_subtest("an obstacle on the way")
            state["world"] = self.vortex_return_box(*BOX)
            state["got"].clear()
            with_data = flight()
            self.vortex_fault_assert_no_text("Return:")
            if any(value != 0 for (value, _) in self.vortex_return_values(state)):
                raise NotAchievedException("VX_RETURN came with the function off")
            times = [poses[-1]["time"] - poses[0]["time"] for poses in (clean, with_data)]
            self.progress("the times are %.1f s and %.1f s" % tuple(times))
            if abs(times[0] - times[1]) > 4:
                raise NotAchievedException("the times of RTL are %.1f s and %.1f s" % tuple(times))
            worst = [0.0, 0.0]
            for north in range(5, NORTH - 5):
                (a, b) = (at(clean, north), at(with_data, north))
                if abs(a["north"] - north) > 2 or abs(b["north"] - north) > 2:
                    # 10 positions each second at 10 m/s
                    raise NotAchievedException("test error: no position near %u m" % north)
                worst = [max(worst[0], abs(a["east"] - b["east"])), max(worst[1], abs(a["alt"] - b["alt"]))]
            self.progress("the largest differences are %.2f m of the track and %.2f m of the height" % tuple(worst))
            if max(worst) > 2:
                raise NotAchievedException("the tracks differ %.2f m, and the heights %.2f m" % tuple(worst))

            self.start_subtest("positive control: the function is on")
            self.set_parameter("RTL_OBS_ENABLE", 1)
            self.vortex_return_fly(NORTH)
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, WAIT, 15)
            self.delay_sim_time(4)
            if state["pose"]["north"] < BOX[1]:
                raise NotAchievedException("the vehicle did not stop with the function on")
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnWayAround(self):
        '''An obstacle is on the way home. The vehicle stops, one text comes, and VX_RETURN has the state "wait". The vehicle
        refuses each wrong way of the companion with its result in VX_RETURN: a late way, a wrong count, a low height, a
        length above RTL_OBS_WAY, an end that is not nearer, and a way through an exclusion zone. The companion cannot switch
        the obstacle function off, and it cannot write its parameters. A way of the station has no effect. Then a correct way:
        the vehicle flies around the obstacle and lands at home. The mode stays RTL. Time: about 160 s'''
        BOX = (28, 30, -15, 15, 100)
        mav = mavutil.mavlink
        state = None
        try:
            # a long wait: the refused ways need about 15 s
            state = self.vortex_obstacle_open(self.vortex_return_params(
                RTL_OBS_WAIT=60, RTL_OBS_WAY=80, FENCE_TYPE=4, FENCE_ACTION=1))
            self.wait_ready_to_arm()
            home = self.home_position_as_mav_location()
            self.upload_fences_from_locations([
                (mav.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                    self.offset_location_ne(home, north, east)
                    for (north, east) in ((20, -40), (80, -40), (80, -15), (20, -15))
                ]),
            ])
            self.vortex_return_fly(60)
            self.set_message_rate_hz("LOCAL_POSITION_NED", 10)      # the reboot at the end resets it
            self.set_parameter("FENCE_ENABLE", 1)
            state["world"] = self.vortex_return_box(*BOX)
            first = len(state["poses"])
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                (_, start_ms) = self.vortex_return_wait_state(state, WAIT, 15)
                self.vortex_fault_wait_text("Return: obstacle, wait. Way out: straight home", 3)
                self.vortex_obstacle_settle(state)
                north = state["pose"]["north"]
                good = [(north, 23), (22, 23)]

                self.start_subtest("wrong ways")
                now = self.vortex_obstacle_time_us() // 1000
                # older than the wait. The gate also refuses it: it is older than 1 s
                self.vortex_return_way(state, good, age_ms=now - start_ms + 500)
                self.delay_sim_time(2)
                if any((value >> 8) & 15 for (value, _) in self.vortex_return_values(state)):
                    raise NotAchievedException("a late way has a result")
                self.vortex_return_way_result(state, "no point", FORM, good, valid_points=0)
                self.vortex_return_way_result(state, "too low", HEIGHT, good, z=5)
                self.vortex_return_way_result(state, "a way of 85 m", LENGTH, [(north, 85)])
                self.vortex_return_way_result(state, "not nearer", NOT_NEARER, [(north, 10)])
                self.vortex_return_way_result(state, "through the zone", FENCE, [(north, -23), (22, -23)])

                self.start_subtest("the companion cannot change the function")
                companion = state["companion"]
                acks = len(state["got"])
                for position in (0, 1, 2):
                    companion.mav.command_long_send(self.sysid_thismav(), 1, mav.MAV_CMD_DO_AUX_FUNCTION, 0,
                                                    AVOID_PROXIMITY, position, 0, 0, 0, 0, 0)
                for name in ("RTL_OBS_ENABLE", "RTL_OBS_WAIT", "RTL_OBS_CLIMB", "RTL_OBS_BACK", "RTL_OBS_STEP", "RTL_OBS_WAY",
                             "AVOID_OBS_DELAY"):
                    companion.mav.param_set_send(self.sysid_thismav(), 1, name.encode(), 0, mav.MAV_PARAM_TYPE_REAL32)
                self.delay_sim_time(2)
                self.drain_mav()
                answers = [m.result for m in state["got"][acks:]
                           if m.get_type() == "COMMAND_ACK" and m.command == mav.MAV_CMD_DO_AUX_FUNCTION]
                if answers != [mav.MAV_RESULT_DENIED] * 3:
                    raise NotAchievedException("the answers to the companion are %s, want 3 times DENIED" % answers)
                for (name, value) in (("RTL_OBS_ENABLE", 1), ("RTL_OBS_WAIT", 60), ("RTL_OBS_CLIMB", 30), ("RTL_OBS_BACK", 5),
                                      ("RTL_OBS_STEP", 10), ("RTL_OBS_WAY", 80), ("AVOID_OBS_DELAY", 1)):
                    self.assert_parameter_value(name, value)

                self.start_subtest("a way of the station")
                values = len(self.vortex_return_values(state))
                link = state["companion"]
                state["companion"] = self.mav
                try:
                    # the hook of the sensor reads this link too: only this one message goes to the station's link
                    self.vortex_return_way(state, good)
                finally:
                    state["companion"] = link
                self.delay_sim_time(2)
                if set(value & 15 for (value, _) in self.vortex_return_values(state)[values:]) - {WAIT}:
                    raise NotAchievedException("a way of the station ended the wait")

                self.start_subtest("a correct way")
                self.vortex_return_way_result(state, "around the obstacle", ACCEPTED, good)
                self.vortex_fault_wait_text("Return: way around the obstacle", 15)
                self.vortex_return_wait_state(state, CLEAR, 60, values)
                self.vortex_fence_wait_lands_at_home(state["home"], 90)
            self.vortex_return_assert_never_in(state, first, *BOX)
            self.delay_sim_time(2)
            if self.vortex_return_values(state)[-1][0] != 0:
                raise NotAchievedException("VX_RETURN is not 0 after the return")
        finally:
            self.disarm_vehicle(force=True)
            self.clear_fence()
            self.vortex_obstacle_close(state)

    def VortexReturnAlongWall(self):
        '''A long smooth wall is on the way home, and the way of the companion goes along it for 48 m, around its end, and back
        along its other side. The simulated sensor has coarse steps: its place has steps of 0.5 m to the north, and its angle
        has steps of 4 degrees. So its data is equal for more than 10 m of correct flight. The data must stay good: the vehicle
        flies the way and lands at home, with no text about wrong data. 0.5 m is more than the error of the controller.

        The second flight has the same wall, and in the stop the sensor stands still: it gives the last data again and again.
        The vehicle finds it on the flight back (5 m, AVOID_BACKUP_SPD 0.75 m/s) after 3 m to 3.5 m, before the first climb.
        Then it climbs to the ceiling and flies straight home (positive control). Time: about 260 s'''
        BOX = (28, 30, -100, 40, 1000)
        TEXT = "Return: wrong obstacle data, straight home"
        NOT_PLAUSIBLE = 4       # the cause in VX_RETURN
        box = self.vortex_return_box(*BOX)
        state = None

        def stop():
            '''fly north and select RTL. The wall comes into the range at 60 m, and the vehicle stops before it'''
            state["got"].clear()
            state["world"] = self.vortex_obstacle_clear
            self.vortex_return_fly(70)
            state["world"] = box
            self.change_mode("RTL")

        def step(value, start, size):
            '''the start is the middle of a step'''
            return start + size * round((value - start) / size)

        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_WAIT=10, RTL_OBS_WAY=150, RTL_OBS_CLIMB=10))

            self.start_subtest("correct data that is equal")
            first = 0
            stop()
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 30)
                self.vortex_obstacle_settle(state)
                held = dict(state["pose"])

                def coarse(pose, angle_deg):
                    '''the wall from the coarse place of the sensor. The vehicle does not fly exactly straight. With steps of
                    0.2 m and 2 deg, its small movements changed the data after 10.9 m to 13.3 m'''
                    place = dict(pose)
                    place["north"] = step(pose["north"], held["north"], 0.5)
                    place["yaw"] = held["yaw"] + math.radians(step(
                        math.degrees(math.remainder(pose["yaw"] - held["yaw"], 2 * math.pi)), 0, 4))
                    return box(place, angle_deg)
                state["world"] = coarse
                first = len(state["poses"])
                self.vortex_return_way_result(state, "along the wall", ACCEPTED, [(held["north"], 48), (22, 48), (22, 0)])
                self.vortex_fence_wait_lands_at_home(state["home"], 150)
            self.vortex_return_assert_never_in(state, first, *BOX)
            if self.vortex_obstacle_text_count("wrong obstacle data") != 0:
                raise NotAchievedException("correct data was not plausible: %s" % self.vortex_fault_texts())
            states = self.vortex_return_states(state)
            if DETOUR not in states or RISE in states or STRAIGHT in states:
                raise NotAchievedException("the vehicle did not fly the way: the states are %s" % states)
            # The vehicle is on the ground. The calculation needs some 0.1 s of the computer: this time is no gap of the data
            state["record"].stopped()
            # the test itself: the data was equal for more than the 10 m of the old rule
            (last, since, longest) = (None, None, 0)
            for pose in state["poses"][first:]:
                data = []
                for angle_deg in range(0, 360, 5):
                    distance = coarse(pose, angle_deg)
                    data.append(None if distance is None or distance * 100 > self.VX_OBST_MAX_CM else int(distance * 100))
                if data != last or not any(data):
                    (last, since) = (data, pose)
                longest = max(longest, math.hypot(pose["north"] - since["north"], pose["east"] - since["east"]))
            self.progress("the data was equal for %.1f m of the flight" % longest)
            if longest < 11:
                raise NotAchievedException("test error: the data was equal for %.1f m only, want 11 m" % longest)
            self.set_rc(3, 1000)

            self.start_subtest("positive control: the sensor stands still")
            stop()
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 30)
                self.vortex_obstacle_settle(state)
                held = dict(state["pose"])
                state["world"] = lambda pose, angle_deg: box(held, angle_deg)
                first = len(state["poses"])
                self.vortex_fault_wait_text(TEXT, 30)
                moved = abs(state["pose"]["north"] - held["north"])
                self.progress("the sensor stood still for %.1f m" % moved)
                self.vortex_return_wait(state, "not plausible", lambda value: value & 255 == RISE | NOT_PLAUSIBLE << 4, 3)
                if CLIMB in self.vortex_return_states(state):
                    raise NotAchievedException("the vehicle climbed before it found the data that stands still")
                # the text needs less than 1 s, and the brake of 0.75 m/s has 0.3 m
                if not 2.5 < moved < 4.5:
                    raise NotAchievedException("the data stood still for %.1f m, want 2.5 m to 4.5 m" % moved)
                self.vortex_fence_wait_lands_at_home(state["home"], 120)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnMount(self):
        '''The Return uses the mount of the sensor (PRX1_YAW_CORR and PRX1_ORIENT) as LOITER does. The sensor is turned 90
        degrees to the right, and then it is upside down. The nose is to the east, and an obstacle is on the way home, on the
        right side. For each mount RTL stops before the obstacle. Then the pilot flies at it in LOITER, and the vehicle stops
        too. With no use of the mount, RTL would see the obstacle in the east or in the north, and fly through its place.
        Time: about 170 s'''
        BOX = (28, 30, -100, 100, 1000)
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_WAIT=60, PRX1_YAW_CORR=90))
            # the data must have the correct mount before the arm
            state["mount"] = (90, 1)
            self.vortex_return_fly(60)
            for (name, parameters, mount) in (
                    ("turned 90 degrees", {"PRX1_YAW_CORR": 90, "PRX1_ORIENT": 0}, (90, 1)),
                    ("upside down", {"PRX1_YAW_CORR": 0, "PRX1_ORIENT": 1}, (0, -1))):
                self.start_subtest(name)
                state["world"] = self.vortex_obstacle_clear
                self.change_mode("GUIDED")
                self.fly_guided_move_local(60, 0, self.VX_RET_ALT_M, timeout=60)
                self.guided_achieve_heading(90)
                self.set_parameters(parameters)
                state["mount"] = mount
                state["world"] = self.vortex_return_box(*BOX)
                self.delay_sim_time(1)
                state["got"].clear()
                first = len(state["poses"])
                self.change_mode("RTL")
                self.vortex_return_wait_state(state, WAIT, 20)
                self.vortex_obstacle_settle(state)

                self.change_mode("LOITER")
                # the nose is to the east: the roll to the right is the flight to the south
                self.set_rc(1, 1700)
                self.vortex_obstacle_wait_north(state, BOX[1] + self.VX_OBST_FARTHEST_M, 40, south=True)
                self.delay_sim_time(5)
                self.set_rc(1, 1500)
                nearest = min(pose["north"] for pose in state["poses"][first:]) - BOX[1]
                self.progress("%s: the smallest distance to the obstacle is %.2f m" % (name, nearest))
                if nearest < self.VX_OBST_NEAREST_M:
                    raise NotAchievedException("%s: the vehicle came %.2f m from the obstacle" % (name, nearest))
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnAirframe(self):
        '''A part of the airframe is always 0.4 m from the sensor, on the right side. With no ignore zone the Return stops at
        it (positive control). With a zone (PRX1_IGN_ANG1 and PRX1_IGN_WID1) the vehicle flies home, and the equal distances of
        the part do not make the data "wrong". PRX1_MAX is 10 m, and the message has a range of 30 m: the speed is for 10 m.
        The rule gives 4.3 m/s with 2.5 m/s/s. The limits of 3.4 m/s and 5.2 m/s are for the time of two positions of the
        simulator (0.2 s in 2.5 s) and the control error. With PRX1_MAX 0 the speed goes above 6.5 m/s: the rule gives
        9.6 m/s for 30 m, and 30 m of way are sufficient. Time: about 110 s'''
        def airframe(pose, angle_deg):
            return 0.4 if abs(angle_deg - 90) <= 5 else None
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_WAIT=60, PRX1_MAX=10))
            self.vortex_return_fly(100)
            # after the arm: a distance of less than 0.6 m refuses the arm
            state["world"] = airframe
            self.delay_sim_time(1)
            state["got"].clear()

            self.start_subtest("positive control: no zone")
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, WAIT, 10)
            self.delay_sim_time(4)
            if self.vortex_return_values(state)[-1][0] & 15 != WAIT:
                raise NotAchievedException("the part of the airframe does not stop the vehicle")

            self.start_subtest("a zone, and the speed for PRX1_MAX")
            values = len(self.vortex_return_values(state))
            self.set_parameters({"PRX1_IGN_ANG1": 90, "PRX1_IGN_WID1": 20})
            self.vortex_return_wait_state(state, CLEAR, 8, values)
            values = len(self.vortex_return_values(state))
            self.vortex_obstacle_wait_north(state, 86, 20, south=True)
            speed = self.vortex_obstacle_speed(2.5)
            self.progress("PRX1_MAX 10 m: %.2f m/s" % speed)
            if speed < 3.4 or speed > 5.2:
                raise NotAchievedException("the speed is %.2f m/s, want 3.4 to 5.2 m/s" % speed)

            self.start_subtest("no PRX1_MAX")
            self.set_parameter("PRX1_MAX", 0)
            self.vortex_obstacle_wait_north(state, 40, 20, south=True)
            speed = self.vortex_obstacle_speed(1.5)
            self.progress("PRX1_MAX 0: %.2f m/s" % speed)
            if speed < 6.5:
                raise NotAchievedException("the speed is %.2f m/s, want more than 6.5 m/s" % speed)
            states = set(self.vortex_return_states(state, values))
            if states != {CLEAR}:
                raise NotAchievedException("the states of the flight home are %s, want %u only" % (states, CLEAR))
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnClimb(self):
        '''An obstacle with a height of 27 m and a width of 200 m is on the way home. No way comes from the companion. The
        vehicle waits 5 s, flies 5 m back on its own track, climbs 10 m to 30 m, sees the free way and lands at home. During
        the climb it is farther from the obstacle than at the stop. Time: about 140 s'''
        BOX = (28, 30, -100, 100, 27)
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params())
            # 10 m to the range of the sensor: the own track comes from the north
            self.vortex_return_fly(70)
            state["world"] = self.vortex_return_box(*BOX)
            first = len(state["poses"])
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 15)
                self.vortex_return_wait_state(state, BACK, 10)
                stop = min(pose["north"] for pose in state["poses"][first:])
                self.vortex_return_wait_state(state, CLIMB, 20)
                self.vortex_fault_wait_text("Return: no way, climb and try again", 3)
                north = state["pose"]["north"]
                self.progress("the vehicle flew %.1f m back" % (north - stop))
                # 5 m, less the end of the stop (up to 2 m) and the position error
                if north - stop < 2.5:
                    raise NotAchievedException("the vehicle flew only %.1f m back before the climb" % (north - stop))
                self.vortex_return_wait_state(state, CLEAR, 40, len(self.vortex_return_values(state)) - 1)
                self.vortex_fence_wait_lands_at_home(state["home"], 90)
            self.vortex_return_assert_never_in(state, first, *BOX)
            highest = max(pose["alt"] for pose in state["poses"][first:])
            # one climb of 10 m. The height error of the controller is less than 1 m
            if highest < 28 or highest > 32:
                raise NotAchievedException("the largest height is %.1f m, want 30 m" % highest)
            if self.vortex_return_states(state)[0:1] not in ([2], [CLEAR]):
                raise NotAchievedException("the first states are wrong: %s" % self.vortex_return_states(state))
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnNoWay(self):
        '''An obstacle that never ends, and no height for a climb (RTL_OBS_CLIMB 0). The vehicle holds. After 30 s the text
        says that there is no way. After 60 s the text of the wait comes again and names the way out. A low battery changes
        nothing. A critical battery lands the vehicle there. The two battery actions are SMART_RTL: with no rule of the Return
        they would change the mode. Time: about 160 s'''
        WAIT_TEXT = "Return: obstacle, wait. Way out: straight home"
        BOX = (28, 30, -100, 100, 1000)
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(
                RTL_OBS_CLIMB=0, BATT_FS_LOW_ACT=3, BATT_FS_CRT_ACT=3))
            self.vortex_return_fly(60)
            state["world"] = self.vortex_return_box(*BOX)
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 15)
                self.vortex_fault_wait_text(WAIT_TEXT, 3)
                self.vortex_obstacle_settle(state)
                self.vortex_fault_mark()
                self.vortex_fault_wait_text("Return: no way, select a mode or straight home", 32)
                self.start_subtest("a low battery changes nothing")
                self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
                self.vortex_fault_wait_text("Battery", 10)
                self.vortex_obstacle_assert_still(state, 5, "the wait with a low battery")
                self.vortex_fault_wait_text(WAIT_TEXT, 35)
                if self.vortex_return_states(state)[-1] != WAIT:
                    raise NotAchievedException("the vehicle does not wait: %s" % self.vortex_return_states(state))
            self.start_subtest("a critical battery lands the vehicle there")
            place = self.sim_location()
            self.set_parameter("SIM_BATT_VOLTAGE", 9.2)
            # the vehicle stands: the limit of the landing tests is 5 m
            self.vortex_return_lands_near(place, 5, 90)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnNoDataNoClimb(self):
        '''An obstacle stops the vehicle, the data stops, and there is no height for a climb (RTL_OBS_CLIMB 0). The vehicle
        does not fly to the obstacle: it stays in the wait, and the text names the cause and the way out.

        1. It holds for 30 s. The data comes back, and the normal wait starts. The data stops again, and the pilot selects
           "straight home": the vehicle flies through the place of the obstacle and lands at home (positive control).
        2. The same stop, and a critical battery lands the vehicle there. BATT_FS_CRT_ACT is SMART_RTL: with no rule of the
           Return it would change the mode.
        Time: about 250 s'''
        BOX = (28, 30, -100, 100, 1000)
        TEXT = "Return: no data, wait. Way out: straight home"
        NO_DATA = 2     # the cause in VX_RETURN
        state = None

        def data_stops():
            '''the text comes one time, and the state 3 stays with the cause "no data"'''
            self.vortex_fault_mark()
            first = len(self.vortex_return_values(state))
            state["listen"] = True
            state["world"] = None
            # the data is old after 0.5 s
            self.vortex_fault_wait_text(TEXT, 3)
            self.vortex_return_wait(state, "no data", lambda value: value & 255 == WAIT | NO_DATA << 4, 3, first)

        def stop_and_lose():
            self.vortex_return_fly(60)
            state["got"].clear()
            state["world"] = self.vortex_return_box(*BOX)
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, WAIT, 15)
            self.vortex_obstacle_settle(state)
            data_stops()
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_CLIMB=0, BATT_FS_CRT_ACT=3))
            self.start_subtest("the vehicle holds, and the pilot selects straight home")
            stop_and_lose()
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_obstacle_assert_still(state, 30, "the wait with no data")
                if self.vortex_return_states(state)[-1] != WAIT:
                    raise NotAchievedException("the vehicle does not wait: %s" % self.vortex_return_states(state))
                self.vortex_fault_assert_no_text("no obstacle data, straight home")
                if self.vortex_obstacle_text_count(TEXT) != 1:
                    raise NotAchievedException("want one text, got %s" % self.vortex_fault_texts())
                state["world"] = self.vortex_return_box(*BOX)
                # good data for 3 s
                self.vortex_fault_wait_text("Return: obstacle data is back, wait", 6)
                data_stops()
                self.run_auxfunc(AVOID_PROXIMITY, 0, want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED)
                self.vortex_return_wait_state(state, SWITCHED_OFF, 3)
                self.vortex_fence_wait_lands_at_home(state["home"], 90)

            self.start_subtest("a critical battery lands the vehicle there")
            state["listen"] = False
            state["world"] = self.vortex_obstacle_clear
            self.set_rc(3, 1000)
            stop_and_lose()
            self.delay_sim_time(5)
            place = self.sim_location()
            self.set_parameter("SIM_BATT_VOLTAGE", 9.2)
            # the battery failsafe itself selects LAND in a stop, so the text of the Return does not come (it comes in
            # VortexReturnCriticalStart). The vehicle stands: the limit of the landing tests is 5 m
            self.vortex_return_lands_near(place, 5, 90)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnCriticalBattery(self):
        '''A critical battery comes during the 5 m back, during a climb, and on the way of the companion: LAND starts, and the
        vehicle lands there. Three flights. The battery timer is 1 s, and the movements need more than 3 s.

        The vehicle stops from 0.75 m/s (AVOID_BACKUP_SPD), from 0 m/s, and from up to 8 m/s on the way. The way to stop is
        less than 15 m from 8 m/s with the 2.5 m/s/s of WP_ACC, and the timer adds 8 m. Time: about 240 s'''
        BOX = (8, 10, -15, 15, 1000)
        NORTH = 45
        state = None

        def flight(number, limit_m, way=False):
            self.vortex_return_fly(NORTH, alt=15)
            state["world"] = self.vortex_return_box(*BOX)
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, WAIT, 15)
            if way:
                self.vortex_return_way_result(state, "a correct way", ACCEPTED, [(state["pose"]["north"], 25), (0, 25)],
                                              timeout=4)
            self.vortex_return_wait_state(state, number, 20)
            place = self.sim_location()
            self.set_parameter("SIM_BATT_VOLTAGE", 9.2)
            self.wait_mode("LAND", timeout=8)
            # VX_RETURN has the state "battery" (11) or 0 after the last movement
            states = [n for n in self.vortex_return_states(state) if n not in (0, 11)]
            if states[-1] != number:
                raise NotAchievedException("test error: the battery limit did not come in state %u: %s" % (number, states))
            self.vortex_return_lands_near(place, limit_m, 60)
        try:
            # 9 s of wait: the way of the companion needs the time
            state = self.vortex_obstacle_open(self.vortex_return_params(BATT_LOW_TIMER=1, RTL_OBS_WAIT=9))
            self.start_subtest("on the way back")
            flight(BACK, 8)
            self.vortex_return_next_flight(state)
            self.start_subtest("in a climb")
            flight(CLIMB, 5)
            self.vortex_return_next_flight(state)
            self.start_subtest("on the way of the companion")
            self.set_message_rate_hz("LOCAL_POSITION_NED", 10)      # the reboot at the end resets it
            flight(DETOUR, 23, way=True)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnCriticalStart(self):
        '''The Return starts because the battery is critical (BATT_FS_CRT_ACT 2, RTL). With no obstacle the vehicle flies home
        and lands there: the look at the start of the return leg is no stop at an obstacle. With an obstacle on the way it
        stops, and it lands at the place of the stop. The failsafe selected RTL before, so the Return itself selects LAND.

        The vehicle stops from up to 8 m/s, so the landing is less than 23 m from the place of the text (refer to
        VortexReturnCriticalBattery). Time: about 170 s'''
        BOX = (8, 10, -15, 15, 1000)
        LANDS = "Return: battery critical, land here"
        state = None

        def start(world):
            self.vortex_return_fly(45, alt=15)
            state["got"].clear()
            state["world"] = world
            self.set_parameter("SIM_BATT_VOLTAGE", 9.2)
            self.vortex_fault_wait_text("Battery 1 is critical", 5)
            self.wait_mode("RTL", timeout=5)
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(BATT_LOW_TIMER=1, BATT_FS_CRT_ACT=2))

            self.start_subtest("no obstacle: home")
            start(self.vortex_obstacle_clear)
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, CLEAR, 15)
                self.vortex_fence_wait_lands_at_home(state["home"], 90)
            self.vortex_fault_assert_no_text(LANDS)
            self.vortex_return_battery_full(state)

            self.start_subtest("an obstacle on the way: the vehicle lands there")
            start(self.vortex_return_box(*BOX))
            first = len(state["poses"])
            self.vortex_fault_wait_text(LANDS, 20)
            place = self.sim_location()
            self.vortex_return_lands_near(place, 23, 60)
            self.vortex_return_assert_never_in(state, first, *BOX)
            self.vortex_return_battery_full(state)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnLandsItself(self):
        '''The Return itself selects LAND in each state of a stop: on the way back, in a climb, on a way of the companion, and
        in the climb after the data stopped. A low battery starts the Return (BATT_FS_LOW_ACT 2, RTL). BATT_FS_CRT_ACT is 3
        (SMART_RTL), and this action has a lower priority than RTL. So the battery monitor does not call the failsafe at the
        critical level, and no text "Battery Failsafe" comes. VortexReturnCriticalStart has the wait at the obstacle.

        In each flight the position controllers must run in the loop that changes the mode. If not, there is an internal
        error: a debug build stops, and each other build refuses the next arm. The vehicle must be able to arm after each
        landing. Then a reboot puts it back to the start: the vehicle sets its home at the arm, and it landed about 30 m
        from the start. The obstacle and the way have their places from the start.

        The limits of the place: refer to VortexReturnCriticalBattery. In the last flight the data stops while the vehicle
        brakes. The test lets it stop first, because this test is not for the way to the stop: VortexReturnStopFirst has it.
        The vehicle keeps AVOID_MARGIN (2 m) in each flight. Time: about 490 s'''
        BOX = (8, 10, -15, 15, 1000)
        MARGIN_M = 2
        state = None

        def flight(number, limit_m):
            self.set_message_rate_hz("LOCAL_POSITION_NED", 10)      # each reboot resets it
            self.vortex_return_fly(45, alt=15)
            first = len(state["poses"])
            state["got"].clear()
            state["world"] = self.vortex_return_box(*BOX)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.wait_mode("RTL", timeout=5)
            self.vortex_return_wait_state(state, WAIT, 15)
            if number == DETOUR:
                self.vortex_return_way_result(state, "a correct way", ACCEPTED, [(state["pose"]["north"], 25), (0, 25)],
                                              timeout=4)
            elif number == RISE:
                state["listen"] = True
                state["world"] = None
            self.vortex_return_wait_state(state, number, 20)
            if number == RISE:
                # from 5 m/s the brake needs 3 s, and the climb of 30 m after it 12 s
                self.wait_groundspeed(0, 0.5, timeout=8)
            self.vortex_fault_mark()
            place = self.sim_location()
            self.set_parameter("SIM_BATT_VOLTAGE", 9.2)
            self.vortex_fault_wait_text("Return: battery critical, land here", 4)
            self.vortex_fault_assert_no_text("Battery Failsafe")
            # VX_RETURN has the state "battery" (11) or 0 after the last movement
            states = [n for n in self.vortex_return_states(state) if n not in (0, 11)]
            if states[-1] != number:
                raise NotAchievedException("test error: the battery limit did not come in state %u: %s" % (number, states))
            self.vortex_return_lands_near(place, limit_m, 90)
            self.vortex_return_assert_never_in(state, first, *BOX, limit_m=MARGIN_M)
            # the vehicle can arm: there was no internal error. The reboot removes an internal error, so this comes first
            self.vortex_return_battery_full(state)
            self.vortex_return_next_flight(state)
        try:
            # 9 s of wait: the way of the companion needs the time
            state = self.vortex_obstacle_open(self.vortex_return_params(
                BATT_LOW_TIMER=1, BATT_FS_LOW_ACT=2, BATT_FS_CRT_ACT=3, RTL_OBS_WAIT=9))
            for (name, number, limit_m) in (("on the way back", BACK, 8), ("in a climb", CLIMB, 5),
                                            ("on the way of the companion", DETOUR, 23),
                                            ("in the climb with no data", RISE, 5)):
                self.start_subtest(name)
                flight(number, limit_m)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnStopFirst(self):
        '''The data stops while the vehicle brakes before an obstacle. The vehicle ends the brake first, and then it climbs.
        The way to the stop is the same as with good data.

        Two flights from the same place with about 9.6 m/s, the speed that the range of 30 m permits. The first one has good
        data. The start of wp_nav in the brake moves the target of the position to its own stopping point. With
        PSC_NE_POS_P 0.5, the smallest value, a model gives 5 m more for the data that stops 0.5 s to 1 s after the start of
        the brake, and 0.2 m with the brake first. Two messages of 0.1 s can give 1 m of difference between two flights, so
        the limit is 2.5 m. The model has 21 m for the brake: the obstacle stays more than AVOID_MARGIN (2 m) away.
        A climb that starts in the brake has more than 5 m at its end. The limit is 1 m. Time: about 170 s'''
        BOX = (8, 10, -100, 100, 1000)
        NORTH = 90
        MARGIN_M = 2
        state = None

        def approach():
            '''the Return comes to the obstacle. Returns the number of the first pose'''
            state["got"].clear()
            state["world"] = self.vortex_return_box(*BOX)
            first = len(state["poses"])
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, WAIT, 25)
            speed = self.assert_receive_message("VFR_HUD", timeout=2).groundspeed
            self.progress("the speed at the start of the brake is %.1f m/s" % speed)
            if speed < 7:
                raise NotAchievedException("test error: the vehicle has only %.1f m/s at the start of the brake" % speed)
            return first

        def nearest(first):
            '''the brake is at its end after 7 s. Returns the southernmost place'''
            self.delay_sim_time(10)
            self.drain_mav()
            north = min(pose["north"] for pose in state["poses"][first:])
            self.progress("the end of the brake is %.1f m north" % north)
            self.vortex_return_assert_never_in(state, first, *BOX, limit_m=MARGIN_M)
            return north
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_WAIT=30, PSC_NE_POS_P=0.5))
            self.set_message_rate_hz("LOCAL_POSITION_NED", 10)      # the reboot at the end resets it
            self.set_message_rate_hz("VFR_HUD", 10)

            self.start_subtest("good data")
            self.vortex_return_fly(NORTH, alt=15)
            with_data = nearest(approach())

            self.start_subtest("the data stops in the brake")
            state["world"] = self.vortex_obstacle_clear
            self.change_mode("GUIDED")
            self.fly_guided_move_local(NORTH, 0, 15, timeout=120)
            self.guided_achieve_heading(180)
            self.wait_groundspeed(0, 0.3, timeout=30)
            # the end of the way to the place: the same start as in the first flight
            self.delay_sim_time(5)
            first = approach()
            state["listen"] = True
            state["world"] = None
            self.vortex_return_wait_state(state, RISE, 3)
            speed = self.assert_receive_message("VFR_HUD", timeout=2).groundspeed
            if speed < 4:
                raise NotAchievedException("test error: the data stopped at %.1f m/s, and not in the brake" % speed)
            start_alt = state["alt"]
            no_data = nearest(first)
            if with_data - no_data > 2.5:
                raise NotAchievedException("the way to the stop is %.1f m longer with no data" % (with_data - no_data))
            stop = [pose for pose in state["poses"][first:] if pose["north"] < no_data + 1][0]
            self.progress("the climb in the brake is %.1f m" % (stop["alt"] - start_alt))
            if stop["alt"] - start_alt > 1:
                raise NotAchievedException("the vehicle climbed %.1f m before its stop" % (stop["alt"] - start_alt))
            # positive control: the climb comes after the brake
            self.wait_altitude(start_alt + 5, start_alt + 40, relative=True, timeout=20)
            self.disarm_vehicle(force=True)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnBatteryPad(self):
        """An obstacle holds the Return, and a landing pad is in view. The battery gets critical, and BATT_FS_CRT_ACT is RTL.
        The rule of the Return selects LAND all the same. This landing of a critical battery must not wait for the pad (D5).

        Positive control, in the same flight: at the same obstacle the station selects LAND with a good battery. The pad then
        stops the descent. The pad is 4.5 m from the vehicle. With PLND_LIM_SPD 0.3 m/s and PLND_XY_DIST_MAX 0.5 m the way to
        it takes 13 s, which is longer than each measurement. The Return has no height for a climb (RTL_OBS_CLIMB 0), so it
        holds at 8 m. Time: about 130 s"""
        ALT = 8
        PAD = (4.5, 0)      # to the north: away from the obstacle
        state = None
        pad = None

        def stop_at_the_obstacle():
            """RTL holds before the obstacle, and the companion sees the pad. Return the start of the next part"""
            first = len(self.vortex_return_values(state))
            pad.hide()
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, WAIT, 25, first)
            self.vortex_obstacle_settle(state)
            pad.set_start(on_ground=False)
            pad.show(PAD)
            # the estimator of the pad needs 2 s of data
            pad.run(4)
            self.assert_mode_is("RTL")
            self.vortex_pad_check("the movement in the stop with a pad in view", pad.distance(), self.VX_PAD_HOLD)
            self.vortex_fault_mark()
            return pad.mark()

        try:
            parameters = self.vortex_return_params(RTL_OBS_CLIMB=0, RTL_ALT_M=ALT, BATT_FS_CRT_ACT=2)
            parameters.update(self.analog_rangefinder_parameters())
            parameters.update({
                "PLND_ENABLED": 1,
                "PLND_TYPE": 1,
                "PLND_STRICT": 0,
                "PLND_RET_MAX": 0,
                "PLND_LIM_SPD": 0.3,
                "PLND_XY_DIST_MAX": 0.5,
            })
            state = self.vortex_obstacle_open(parameters)
            # the pad needs a position of the vehicle: LOCAL_POSITION_NED starts when the EKF uses the GPS, after home is set
            self.wait_ready_to_arm()
            # the simulated sensor reads this link and keeps the messages for VX_RETURN, so the pad must not read it
            pad = LandingPad(self, types.SimpleNamespace(mav=state["companion"].mav, recv_msg=lambda: None,
                                                         message_hooks=state["companion"].message_hooks))
            self.vortex_return_fly(30, alt=ALT)
            state["world"] = self.vortex_return_box(8, 10, -15, 15, 1000)

            self.start_subtest("a good battery: the descent waits for the pad")
            mark = stop_at_the_obstacle()
            height = pad.height()
            self.change_mode("LAND")
            pad.run(5)
            # with no wait: 2.5 m in 5 s (LAND_SPD_MS 0.5)
            self.vortex_pad_check("the descent in 5 s", height - pad.height(), 1.0)
            # 5 s at 0.3 m/s are 1.5 m, less the start of the movement
            if pad.farthest(mark) < 0.7:
                raise NotAchievedException("test error: the landing did not use the pad")
            self.vortex_fault_assert_no_text("straight down")

            self.start_subtest("a critical battery: the descent does not wait")
            mark = stop_at_the_obstacle()
            self.assert_parameter_value("BATT_FS_CRT_ACT", 2)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery 1 is critical", 10)
            self.wait_mode("LAND", timeout=5)
            # a LAND of the battery waits 4 s before the descent (LAND_WITH_DELAY_MS), also with no pad
            pad.run(5)
            height = pad.height()
            pad.run(5)
            fell = height - pad.height()
            self.progress("the vehicle went down %.1f m in 5 s, %.1f m from the pad" % (fell, pad.distance(*PAD)))
            if fell < 2:
                raise NotAchievedException("the pad stopped the landing of a critical battery: %.1f m in 5 s" % fell)
            if pad.farthest(mark) < 0.7:
                raise NotAchievedException("test error: the landing did not use the pad")
            self.assert_mode_is("LAND")
            self.wait_disarmed(timeout=60)
            # the vehicle never goes farther than the pad, and home is 30 m away
            self.vortex_pad_check("the landing from the place of the stop", pad.farthest(mark), 4.5 + self.VX_PAD_MARGIN)
        finally:
            if pad is not None:
                pad.hide()
            self.vortex_obstacle_close(state)

    def VortexReturnMovingPad(self):
        """An obstacle stops the Return, the battery gets critical, and the vehicle lands there on a pad that moves
        (PLND_OPTIONS bit 0). Then the pad is lost. PLND_MOV_BATT 1 selects a return after a lost pad, but the battery stopped
        a return in this flight. So the vehicle lands, and there is no second return to the same obstacle.

        Positive control: the first flight has no return before the landing. There the same loss with the same parameters
        starts RTL. Without AC_PrecLand_Lost::battery_ends_return() the second flight does the same.

        The pad is 2 m from the vehicle, away from the obstacle. The vehicle stops 12 m or more from home, and with
        PLND_LIM_DIST 5 home is then a different place. Time: about 180 s"""
        ALT = 8
        PAD = (2, 0)
        state = None
        pad = None

        def land_and_lose(text):
            """the battery selected LAND. The vehicle uses the pad, and then the pad is lost at 4.5 m"""
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery 1 is critical", 10)
            self.wait_mode("LAND", timeout=5)
            # LAND of a failsafe waits 4 s before the descent
            pad.wait("the stop", 10, lambda: pad.now()[4] < 0.3)
            north = state["pose"]["north"]
            if north < 11:
                raise NotAchievedException("test error: the vehicle lands %.1f m from home" % north)
            pad.set_start(on_ground=False)
            pad.show(PAD)
            pad.wait("the descent to 4.5 m", 40, lambda: pad.height() < 4.5)
            if pad.distance(*PAD) > 0.8:
                raise NotAchievedException("test error: the landing did not use the pad")
            self.vortex_fault_assert_no_text("straight down", "PrecLand: pad")
            pad.hide()
            self.vortex_fault_wait_text(text, 5)

        try:
            parameters = self.vortex_return_params(RTL_OBS_CLIMB=0, RTL_ALT_M=ALT, BATT_FS_CRT_ACT=1)
            parameters.update(self.analog_rangefinder_parameters())
            parameters.update({
                "PLND_ENABLED": 1,
                "PLND_TYPE": 1,
                "PLND_STRICT": 0,
                "PLND_RET_MAX": 0,
                "PLND_OPTIONS": 1,
                # above this height a landing with no pad goes down, also with a critical battery. The way from 8 m to 5 m
                # takes 6 s, and the estimator and the track need 3 s
                "PLND_ALT_MAX": 5,
                "PLND_LIM_DIST": 5,
                "PLND_MOV_SPD": 2,
                "PLND_MOV_DIST": 50,
                "PLND_MOV_LOST": 4,
                "PLND_MOV_BATT": 1,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 250,
                "FENCE_ACTION": 1,
            })
            state = self.vortex_obstacle_open(parameters)
            self.set_parameter("FENCE_ENABLE", 1)
            # refer to VortexReturnBatteryPad
            self.wait_ready_to_arm()
            pad = LandingPad(self, types.SimpleNamespace(mav=state["companion"].mav, recv_msg=lambda: None,
                                                         message_hooks=state["companion"].message_hooks))

            self.start_subtest("control: no return before the landing")
            self.vortex_return_fly(30, alt=ALT)
            land_and_lose("PrecLand: pad lost, return")
            self.wait_mode("RTL", timeout=2)
            # No obstacle is on the way, so the vehicle flies home, also with a critical battery. At home there is no pad
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_fence_wait_lands_at_home(state["home"], 90)
            self.vortex_fault_assert_no_text("Return: battery critical")
            self.set_rc(3, 1000)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_FULL_V)
            pad.run(3)
            self.run_cmd(mavutil.mavlink.MAV_CMD_BATTERY_RESET, p1=1, p2=100)

            self.start_subtest("the critical battery at the obstacle")
            pad.set_start()
            self.vortex_return_fly(30, alt=ALT)
            state["world"] = self.vortex_return_box(8, 10, -15, 15, 1000)
            first = len(self.vortex_return_values(state))
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, WAIT, 25, first)
            self.vortex_obstacle_settle(state)
            self.assert_mode_is("RTL")
            self.vortex_fault_mark()
            land_and_lose("PrecLand: pad lost, straight down")
            self.wait_disarmed(timeout=60)
            self.assert_mode_is("LAND")
            self.vortex_fault_assert_no_text("PrecLand: pad lost, return")
            self.vortex_pad_check("the landing place from the pad", pad.distance(*PAD), self.VX_PAD_HOLD)
        finally:
            if pad is not None:
                pad.hide()
            self.vortex_obstacle_close(state)

    def VortexReturnNoData(self):
        '''The data stops in the return leg: one text, and the vehicle flies straight home with no stop. Then the data stops
        while an obstacle holds the vehicle: the vehicle climbs first (10 m, RTL_OBS_CLIMB), and then it flies straight home.
        The cut-off of the pilot has the same effect as this stop of the data (VortexObstacleCutOff). Time: about 210 s'''
        TEXT = "Return: no obstacle data, straight home"
        BOX = (28, 30, -100, 100, 1000)
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_CLIMB=10, RTL_OBS_WAIT=30))
            self.start_subtest("in flight")
            self.vortex_return_fly(70)
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, CLEAR, 15)
                self.vortex_obstacle_wait_north(state, 55, 20, south=True)
                state["listen"] = True
                state["world"] = None
                self.vortex_fault_wait_text(TEXT, 3)
                self.vortex_return_wait_state(state, STRAIGHT, 3)
                # 55 m at 5 m/s or more: a stop would need more time
                self.vortex_obstacle_wait_north(state, 5, 12, south=True)
                self.vortex_fence_wait_lands_at_home(state["home"], 60)
            if self.vortex_obstacle_text_count("obstacle data") != 1:
                raise NotAchievedException("want one text, got %s" % self.vortex_fault_texts())
            state["listen"] = False
            self.set_rc(3, 1000)

            self.start_subtest("in a stop")
            state["world"] = self.vortex_obstacle_clear
            self.vortex_return_fly(60)
            state["got"].clear()
            state["world"] = self.vortex_return_box(*BOX)
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 15)
                self.vortex_obstacle_settle(state)
                north = state["pose"]["north"]
                state["listen"] = True
                state["world"] = None
                self.vortex_fault_wait_text(TEXT, 3)
                self.vortex_return_wait_state(state, RISE, 3)
                self.vortex_return_wait_state(state, STRAIGHT, 35)
                (alt, now) = (state["alt"], state["pose"]["north"])
                # the climb ends at 30 m, and the controller has less than 1 m of error
                if alt < self.VX_RET_ALT_M + 8:
                    raise NotAchievedException("the vehicle climbed only to %.1f m" % alt)
                if abs(now - north) > 3:
                    raise NotAchievedException("the vehicle moved %.1f m in the climb" % abs(now - north))
                self.vortex_fence_wait_lands_at_home(state["home"], 90)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnStraightHome(self):
        '''"Straight home" (the auxiliary function 40 with the value 0 from the station) acts only on the present Return.

        1. In LOITER before an obstacle and in BRAKE the answer is DENIED, with one text, and the vehicle still stops.
        2. In a Return the answer is ACCEPTED. LOITER comes next: the vehicle stops before the obstacle.
        3. The next Return stops at the obstacle: the choice ended. The value 1 is DENIED, and 2 and 0 are ACCEPTED. With 0
           the vehicle flies through the place of the obstacle and lands at home (positive control).
        4. With the RC switch low the value 2 is DENIED.
        The critical battery has no action in this test: the text and VX_RETURN name the time limit of 5 minutes.
        Time: about 230 s'''
        BOX = (28, 30, -100, 100, 1000)
        TEXT = "Straight home: only in a Return"
        DENIED = mavutil.mavlink.MAV_RESULT_DENIED
        state = None

        def command(position, want):
            self.run_auxfunc(AVOID_PROXIMITY, position, want_result=want)

        def assert_loiter_stops(when):
            '''the full stick to the south, to the obstacle'''
            first = len(state["poses"])
            self.set_rc(2, 1300)
            self.vortex_obstacle_wait_north(state, BOX[1] + self.VX_OBST_FARTHEST_M, 40, south=True)
            self.delay_sim_time(5)
            gaps = [pose["north"] - BOX[1] for pose in state["poses"][first:]]
            self.progress("%s: %.2f m from the obstacle, the smallest distance is %.2f m" % (when, gaps[-1], min(gaps)))
            if min(gaps) < self.VX_OBST_NEAREST_M:
                raise NotAchievedException("%s: the vehicle came %.2f m from the obstacle" % (when, min(gaps)))
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_WAIT=60, BATT_FS_CRT_ACT=0))
            self.vortex_return_fly(50)
            state["world"] = self.vortex_return_box(*BOX)

            self.start_subtest("LOITER and BRAKE")
            self.change_mode("LOITER")
            for position in (0, 1, 2):
                command(position, DENIED)
            if self.vortex_obstacle_text_count(TEXT) != 3:
                raise NotAchievedException("want one text for each command, got %s" % self.vortex_fault_texts())
            self.change_mode("BRAKE")
            command(0, DENIED)
            self.change_mode("LOITER")
            assert_loiter_stops("after the refused commands")
            self.set_rc(2, 1500)

            self.start_subtest("a Return, and then LOITER")
            # to the start again
            self.change_mode("GUIDED")
            self.fly_guided_move_local(70, 0, self.VX_RET_ALT_M, timeout=60)
            self.guided_achieve_heading(180)
            self.vortex_fault_mark()
            state["got"].clear()
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, CLEAR, 15)
            command(0, mavutil.mavlink.MAV_RESULT_ACCEPTED)
            self.vortex_return_wait_state(state, SWITCHED_OFF, 3)
            self.vortex_fault_wait_text("Return: straight home, no avoidance", 3)
            self.change_mode("LOITER")
            assert_loiter_stops("LOITER after straight home")
            self.set_rc(2, 1500)

            self.start_subtest("the next Return stops again")
            self.change_mode("GUIDED")
            self.fly_guided_move_local(60, 0, self.VX_RET_ALT_M, timeout=60)
            self.guided_achieve_heading(180)
            self.vortex_fault_mark()
            state["got"].clear()
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 15)
                self.vortex_fault_wait_text("Return: no battery limit, straight home in", 3)
                self.vortex_return_wait(state, "the time limit in s", lambda value: 285 <= (value >> 20) & 511 <= 300, 3)
                self.vortex_obstacle_settle(state)
                command(1, DENIED)
                command(2, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                self.vortex_obstacle_assert_still(state, 3, "the wait")
                command(0, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                self.vortex_return_wait_state(state, SWITCHED_OFF, 3)
                self.vortex_obstacle_wait_north(state, BOX[0] - 5, 20, south=True)
                self.set_rc(self.VX_OBST_SWITCH, 1000)
                self.delay_sim_time(1)
                command(2, DENIED)
                self.vortex_fence_wait_lands_at_home(state["home"], 90)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnTotalLimit(self):
        '''The companion has a fault: it reports an obstacle on the way home at each place, and it proposes one way after the
        other. Each way has 25 m, and RTL_OBS_WAY is 60 m.
        1. With a circle fence the vehicle flies three ways, 75 m together. Then the fence goes off, and the next way is
           refused: the ways before count.
        2. The next flight, with no fence: the disarm started the sum again. The vehicle flies two ways, and it refuses the
           third one. LOITER and a new RTL do not start the sum again. Each text comes one time.
        "Straight home" ends the two flights.

        The end of a way has the radius of 2 m of WP_RADIUS_M, and the position error is less than 1 m. Thus two ways have
        44 m to 56 m, and the rest of 4 m to 16 m has no place for 22 m. Time: about 270 s'''
        WAYS = ((65, 20), (50, 0), (35, 20), (20, 0))
        FENCE_OFF = "Return: fence off, all ways together max 60 m"
        AT_LIMIT = "Return: ways at limit. Way out: straight home"
        state = None

        def false_obstacle(pose, angle_deg):
            '''12 m from the vehicle in the direction to home. The distance changes, so that the data does not stand still'''
            to_home = math.atan2(-pose["east"], -pose["north"])
            away = math.degrees(pose["yaw"] + math.radians(angle_deg) - to_home)
            if abs((away + 180) % 360 - 180) > 10:
                return None
            return 12 + 0.1 * (int(pose["time"] * 10) % 3)

        def start():
            state["world"] = self.vortex_obstacle_clear
            self.vortex_return_fly(80)
            state["world"] = false_obstacle
            self.delay_sim_time(1)
            state["got"].clear()

        def fly_way(point):
            '''the vehicle takes the way, flies it, and stops at the next false obstacle'''
            first = len(self.vortex_return_values(state))
            tstart = self.get_sim_time()
            while DETOUR not in self.vortex_return_states(state, first):
                if self.get_sim_time() - tstart > 10:
                    raise NotAchievedException("the vehicle does not fly the way to %s" % str(point))
                self.vortex_return_way(state, [point])
                self.delay_sim_time(0.5)
            self.vortex_return_wait_state(state, WAIT, 40, len(self.vortex_return_values(state)))
            gap = math.hypot(state["pose"]["north"] - point[0], state["pose"]["east"] - point[1])
            self.progress("the way to %s ends %.1f m from its point" % (str(point), gap))
            # the radius of 2 m, the position error, and 1 m of movement in the time of the test
            if gap > 4:
                raise NotAchievedException("the way ends %.1f m from its point" % gap)

        def want_texts(text, count):
            got = self.vortex_obstacle_text_count(text)
            if got != count:
                raise NotAchievedException("want the text (%s) %u times, got %u" % (text, count, got))

        def straight_home():
            self.run_auxfunc(AVOID_PROXIMITY, 0, want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED)
            self.vortex_return_wait_state(state, SWITCHED_OFF, 3)
            self.vortex_fence_wait_lands_at_home(state["home"], 90)
            self.set_rc(3, 1000)
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(
                RTL_OBS_WAIT=60, RTL_OBS_WAY=60, FENCE_TYPE=2, FENCE_RADIUS=300, FENCE_ACTION=1))
            self.set_message_rate_hz("LOCAL_POSITION_NED", 10)      # the reboot at the end resets it

            self.start_subtest("a circle fence: 75 m of ways")
            start()
            self.set_parameter("FENCE_ENABLE", 1)
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 15)
                for point in WAYS[:3]:
                    fly_way(point)
                want_texts(FENCE_OFF, 0)
                want_texts(AT_LIMIT, 0)

                self.start_subtest("the fence goes off: the ways before count")
                self.set_parameter("FENCE_ENABLE", 0)
                self.vortex_return_way_result(state, "the fourth way", LENGTH, [WAYS[3]])
                self.vortex_fault_wait_text(AT_LIMIT, 3)
                straight_home()

            self.start_subtest("no fence: two ways, and no third one")
            start()
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 15)
                for point in WAYS[:2]:
                    fly_way(point)
                want_texts(FENCE_OFF, 1)
                want_texts(AT_LIMIT, 0)
                self.vortex_return_way_result(state, "the third way", LENGTH, [WAYS[2]])
                self.vortex_fault_wait_text(AT_LIMIT, 3)

            self.start_subtest("a new RTL does not start the sum again")
            self.change_mode("LOITER")
            self.delay_sim_time(2)
            state["got"].clear()
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, WAIT, 15)
                self.vortex_return_way_result(state, "the third way, again", LENGTH, [WAYS[2]])
                self.vortex_obstacle_assert_still(state, 3, "the wait")
                want_texts(FENCE_OFF, 1)
                want_texts(AT_LIMIT, 1)
                straight_home()
        finally:
            self.vortex_obstacle_close(state)

    # ---- the third part: a gap of the data, the heights, and a second failure in a stop ----

    def vortex_return_stop(self, state, north_m, world, alt=None):
        '''fly north_m to the north and select RTL. The vehicle stops before the obstacle, and the test needs 5 s of the wait
        for the end of the brake. Returns the number of the first pose of the return'''
        self.vortex_return_fly(north_m, alt=alt)
        state["got"].clear()
        state["world"] = world
        first = len(state["poses"])
        self.change_mode("RTL")
        self.vortex_return_wait_state(state, WAIT, 25)
        self.vortex_obstacle_settle(state)
        return first

    def vortex_return_heights(self, state, first, south=-1e6, north=1e6):
        '''the heights above home from the pose first on, between two places in m north of home'''
        self.drain_mav()
        heights = [pose["alt"] for pose in state["poses"][first:] if south <= pose["north"] <= north]
        if not heights:
            raise NotAchievedException("test error: no pose between %.0f m and %.0f m" % (south, north))
        return heights

    def vortex_return_assert_heights(self, what, heights, lowest, highest):
        self.progress("%s: the height is %.1f m to %.1f m" % (what, min(heights), max(heights)))
        if min(heights) < lowest or max(heights) > highest:
            raise NotAchievedException("%s: the height is %.1f m to %.1f m, want %.1f m to %.1f m" %
                                       (what, min(heights), max(heights), lowest, highest))

    def VortexReturnDataGap(self):
        '''The data has a gap of 1.5 s in the flight home, and a wall comes into the range soon after it. The vehicle stops as
        with no gap: it does not wait 3 s for more good data.

        The numbers: 9.6 m/s is the speed for the range of 30 m. The gap starts 88 m north of home, and the data is back at
        73 m. The wall comes into the range at 60 m, 1.4 s later. With a brake of 18 m the vehicle stops 9 m to 10 m before
        the wall. A reaction after 3 s starts at 44 m, and the brake then ends in the wall. The limit is AVOID_MARGIN (2 m).
        Time: about 100 s'''
        BOX = (28, 30, -100, 100, 1000)
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_WAIT=60))
            self.vortex_return_fly(120)
            state["world"] = self.vortex_return_box(*BOX)
            first = len(state["poses"])
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_obstacle_wait_north(state, 88, 25, south=True)
                speed = self.assert_receive_message("VFR_HUD", timeout=2).groundspeed
                self.progress("the speed at the start of the gap is %.1f m/s" % speed)
                if speed < 8:
                    raise NotAchievedException("test error: the vehicle has only %.1f m/s" % speed)
                state["listen"] = True
                state["world"] = None
                self.delay_sim_time(1.5)
                north = state["pose"]["north"]
                self.progress("the data is back %.1f m before the wall" % (north - BOX[1]))
                if north < BOX[1] + 32:
                    raise NotAchievedException("test error: the wall is in the range at the end of the gap")
                state["world"] = self.vortex_return_box(*BOX)
                self.vortex_return_wait_state(state, WAIT, 3)
                states = self.vortex_return_states(state)
                if states[-2:] != [STRAIGHT, WAIT]:
                    raise NotAchievedException("test error: the stop did not come in the flight with no check: %s" % states)
                # the end of the brake
                self.delay_sim_time(10)
            self.vortex_return_assert_never_in(state, first, *BOX, limit_m=2)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnOverTop(self):
        '''The top of an obstacle is 0.7 m below the end of the first climb. The vehicle does not fly over it with 0.7 m: it
        climbs until it is AVOID_MARGIN (2 m) above the last height at which it saw the obstacle.

        1. RTL_OBS_CLIMB 30: the vehicle climbs to 30 m, then to 31.3 m, and lands at home. The limit is 1 m above the top:
           the rule accepts 0.3 m less than the margin, and the height has an error of up to 0.3 m. With no rule the vehicle
           has 0.7 m. The highest place is less than 34 m: the age of the height (0.3 s at 2.5 m/s) can add 0.8 m.
        2. RTL_OBS_CLIMB 10: the ceiling is 30 m. The way is free, and the vehicle waits with its own text. Then the station
           permits more height, and the vehicle flies over the obstacle and lands at home.
        Time: about 300 s'''
        TOP = 29.3
        BOX = (28, 30, -100, 100, TOP)
        TOO_LOW = "Return: ceiling too low, select a mode"
        state = None

        def crosses(first):
            '''home, and the height above the obstacle'''
            self.vortex_obstacle_wait_north(state, 20, 60, south=True)
            heights = self.vortex_return_heights(state, first, 26, 32)
            self.vortex_return_assert_heights("above the obstacle", heights, TOP + 1, 34)
            self.vortex_fence_wait_lands_at_home(state["home"], 90)
            self.set_rc(3, 1000)
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params())
            self.context_set_message_rate_hz("GLOBAL_POSITION_INT", 10)
            box = self.vortex_return_box(*BOX)

            self.start_subtest("sufficient height")
            self.vortex_return_fly(70)
            state["world"] = box
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, CLIMB, 40)
                first = len(state["poses"])
                self.vortex_fault_wait_text("Return: way is free, climb above the obstacle", 20)
                crosses(first)

            self.start_subtest("the ceiling is too low")
            self.set_parameter("RTL_OBS_CLIMB", 10)
            state["world"] = self.vortex_obstacle_clear
            self.vortex_return_fly(70)
            state["got"].clear()
            state["world"] = box
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_fault_wait_text(TOO_LOW, 60)
                first = len(state["poses"])
                self.vortex_obstacle_assert_still(state, 20, "the wait below the necessary height")
                # the step ends at 30 m. The controller has less than 1 m of error
                self.vortex_return_assert_heights("the wait", self.vortex_return_heights(state, first), 29, 31)
                if self.vortex_return_states(state)[-1] != WAIT:
                    raise NotAchievedException("the vehicle does not wait: %s" % self.vortex_return_states(state))
                self.set_parameter("RTL_OBS_CLIMB", 30)
                crosses(first)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnFenceLock(self):
        '''FENCE_OPTIONS bit 0 refuses each mode change in a breach, also the ones of a person. The LAND of a critical battery
        passes this lock.
        1. A breach of the circle fence gives RTL, and a wall outside the fence stops it. LOITER of the station is refused
           (control). The battery gets critical: the vehicle lands at the place of the stop.
        2. The same with no wall: LAND comes in the flight home, outside the fence. RTL_SPEED_MS is 2 m/s: the vehicle is
           40 m outside the circle of 30 m, and the battery failsafe needs less than 10 s, so 20 m.
        A stop has less than 1 m of movement. The landing is less than 5 m from it (the limit of the landing tests).
        Time: about 230 s'''
        state = None

        def breach(world):
            '''RTL of the fence, 70 m north of home'''
            self.set_parameter("FENCE_ENABLE", 0)
            self.vortex_return_fly(70, alt=15)
            state["got"].clear()
            state["world"] = world
            self.vortex_fault_mark()
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_fault_wait_text("Circle fence breached", 10)
            self.wait_mode("RTL", timeout=5)

        def critical():
            self.vortex_fault_assert_no_text("Fence breach cleared")
            self.set_parameter("SIM_BATT_VOLTAGE", 9.2)
            self.vortex_fault_wait_text("Battery 1 is critical", 10)
            self.wait_mode("LAND", timeout=3)
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(
                RTL_OBS_WAIT=60, FENCE_TYPE=2, FENCE_RADIUS=30, FENCE_ACTION=1, FENCE_OPTIONS=1))

            self.start_subtest("a stop at an obstacle")
            # the wall comes into the range at 60 m, and the vehicle stops outside the circle
            breach(self.vortex_return_box(28, 30, -100, 100, 1000))
            with self.vortex_fence_wait_mode_guard("RTL", "LAND"):
                self.vortex_return_wait_state(state, WAIT, 25)
                self.vortex_obstacle_settle(state)
                self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE, p1=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                             p2=self.get_mode_from_mode_mapping("LOITER"), want_result=mavutil.mavlink.MAV_RESULT_FAILED)
                self.vortex_fault_wait_text("in fence recovery", 3)
                place = self.sim_location()
                critical()
                self.vortex_return_lands_near(place, 5, 90)
            self.set_parameter("FENCE_ENABLE", 0)
            self.vortex_return_next_flight(state)

            self.start_subtest("in the flight home")
            self.set_parameter("RTL_SPEED_MS", 2)
            breach(self.vortex_obstacle_clear)
            with self.vortex_fence_wait_mode_guard("RTL", "LAND"):
                critical()
                north = state["pose"]["north"]
                self.progress("LAND came %.1f m from home" % north)
                if north < 32:
                    raise NotAchievedException("test error: the vehicle is in the fence again")
                self.vortex_return_lands_near(self.sim_location(), 5, 90)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnLandingStays(self):
        '''The battery gets critical at an obstacle, and the Return selects LAND. BATT_FS_CRT_ACT is 2 (RTL), and FS_OPTIONS
        has no bit 3. Then the RC link is lost, the station is lost, the fence has a breach, and a second battery gets low with
        the action RTL. The landing continues each time, at its place, and the height never gets larger.

        Then the pilot takes over with LOITER, and an RC loss gives RTL: the rule is only for this landing (positive control).

        The numbers: the vehicle lands from 40 m. The descent has 1.5 m/s down to 10 m and 0.5 m/s below it, so it is in the
        air for 40 s. The second battery has the same voltage and a timer of 28 s: the vehicle is then about 9 m high. The
        limit for the climb is 1 m, the error of the height. A return leaves the place with up to 10 m/s.
        Time: about 140 s'''
        CONTINUES = "Failsafe - Continuing Landing"
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(
                RTL_OBS_WAIT=60, FS_OPTIONS=16, BATT_FS_CRT_ACT=2,
                BATT2_MONITOR=4, BATT2_LOW_VOLT=10, BATT2_CRT_VOLT=0, BATT2_LOW_TIMER=28, BATT2_FS_LOW_ACT=2,
                FENCE_TYPE=2, FENCE_RADIUS=300, FENCE_ACTION=1, FENCE_OPTIONS=0,
                FS_GCS_TIMEOUT=3, MAV_GCS_SYSID=self.mav.source_system))
            self.context_set_message_rate_hz("GLOBAL_POSITION_INT", 10)
            self.vortex_return_stop(state, 60, self.vortex_return_box(28, 30, -100, 100, 1000), alt=40)
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_fault_mark()
            place = self.sim_location()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.wait_mode("LAND", timeout=10)
            with self.vortex_fence_wait_mode_guard("LAND"):
                first = len(state["poses"])
                self.vortex_fault_wait_lower(self.vortex_fault_true_alt(), 2, 20)

                self.start_subtest("the RC link")
                self.set_parameter("SIM_RC_FAIL", 1)
                self.vortex_fault_wait_text("Radio + Battery " + CONTINUES, 10)
                self.start_subtest("the station")
                self.set_parameter("FS_GCS_ENABLE", 1)
                self.set_heartbeat_rate(0)
                self.vortex_fault_wait_text("GCS + Battery " + CONTINUES, 10)
                self.set_heartbeat_rate(self.speedup)
                self.start_subtest("the fence")
                self.set_parameter("FENCE_RADIUS", 30)
                self.vortex_fault_wait_text("Fence " + CONTINUES, 10)
                self.start_subtest("the second battery")
                self.vortex_fault_wait_text("Battery 2 is low", 30)
                self.delay_sim_time(1)
                # the complete text: the ones of the two links have the same words at their end
                if "Battery " + CONTINUES not in self.vortex_fault_texts():
                    raise NotAchievedException("no text of the second battery: %s" % self.vortex_fault_texts())
                self.vortex_fault_wait_lower(self.vortex_fault_true_alt(), 2, 20)

            heights = self.vortex_return_heights(state, first)
            climb = max(height - min(heights[:i + 1]) for (i, height) in enumerate(heights))
            moved = self.get_distance(self.sim_location(), place)
            self.progress("the largest climb is %.2f m, and the vehicle is %.1f m from the place" % (climb, moved))
            if climb > 1 or moved > 5:
                raise NotAchievedException("the landing did not continue: %.2f m up, %.1f m away" % (climb, moved))

            self.start_subtest("positive control: the pilot takes over")
            self.vortex_fault_wait_text("GCS Failsafe Cleared", 10)
            self.set_parameters({"FENCE_ENABLE": 0, "FS_GCS_ENABLE": 0, "SIM_RC_FAIL": 0})
            self.vortex_fault_wait_text("Radio Failsafe Cleared", 10)
            self.set_rc(3, 1500)
            self.change_mode("LOITER")
            self.vortex_fault_hold(3, "LOITER")
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=10)
        finally:
            self.set_heartbeat_rate(self.speedup)
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_obstacle_close(state)

    def VortexReturnRoomGone(self):
        '''The vehicle climbed 10 m at a first obstacle, and a second obstacle stops it. In the flight back the station sets
        RTL_OBS_CLIMB to 0: the ceiling is now 10 m below the vehicle. The vehicle waits at its height. It does not go down.

        The flight back has 5 m with 0.75 m/s, so 7 s. The hold of 25 s is longer than the time limit of a climb. The error
        of the height is less than 1 m, and a wrong climb goes 10 m down. Time: about 150 s'''
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params())
            self.context_set_message_rate_hz("GLOBAL_POSITION_INT", 10)
            boxes = [self.vortex_return_box(58, 60, -100, 100, 27), self.vortex_return_box(8, 10, -100, 100, 1000)]

            def world(pose, angle_deg):
                distances = [distance for distance in (box(pose, angle_deg) for box in boxes) if distance is not None]
                return min(distances) if distances else None
            self.vortex_return_fly(100)
            state["world"] = world
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, CLIMB, 40)
                self.vortex_return_wait_state(state, CLEAR, 40, len(self.vortex_return_values(state)) - 1)
                second = len(self.vortex_return_values(state))
                self.vortex_return_wait_state(state, BACK, 40, second)
                self.set_parameter("RTL_OBS_CLIMB", 0)
                first = len(state["poses"])
                height = state["pose"]["alt"]
                if height < 28:
                    raise NotAchievedException("test error: the height is only %.1f m" % height)
                self.vortex_return_wait_state(state, WAIT, 20, len(self.vortex_return_values(state)) - 1)
                self.delay_sim_time(25)
                self.vortex_return_assert_heights("after the flight back", self.vortex_return_heights(state, first),
                                                  height - 1, height + 1)
                states = self.vortex_return_states(state, second)
                if CLIMB in states or states[-1] != WAIT:
                    raise NotAchievedException("the vehicle does not wait: %s" % states)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnAltitudeFence(self):
        '''The altitude fence limits the climb at an obstacle: 30 m less the margin of 2 m. The start is at 20 m, the wall has
        no end, and RTL_OBS_CLIMB is 30 m. The vehicle climbs to 28 m and holds there. The error of the height is less
        than 1 m, so no breach of the fence comes. With no fence the climbs go to 50 m. Time: about 130 s'''
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(
                FENCE_TYPE=1, FENCE_ALT_MAX=30, FENCE_MARGIN=2, FENCE_ACTION=1))
            self.context_set_message_rate_hz("GLOBAL_POSITION_INT", 10)
            self.vortex_return_fly(60)
            self.set_parameter("FENCE_ENABLE", 1)
            state["world"] = self.vortex_return_box(28, 30, -100, 100, 1000)
            first = len(state["poses"])
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, CLIMB, 40)
                self.vortex_fault_wait_text("Return: no way, select a mode or straight home", 60)
                self.vortex_return_assert_heights("the hold at the ceiling",
                                                  self.vortex_return_heights(state, len(state["poses"]) - 20), 27, 29)
                self.vortex_return_assert_heights("the full stop", self.vortex_return_heights(state, first), 18.5, 29)
            self.vortex_fault_assert_no_text("breached")
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnSensorUp(self):
        '''A sensor that looks up limits the climb at an obstacle to AVOID_MARGIN (2 m) below the obstacle above the vehicle.
        The start is at 20 m, and the wall has no end.
        1. The obstacle above is at 26 m, and the sensor sees it from the start: the vehicle climbs to 24 m and holds.
        2. The obstacle above is at 30 m, and the sensor sees it only when the vehicle is at 22 m: the climb of 10 m stops,
           and the next one ends at 28 m. With no new check the first climb ends at 30 m, at the obstacle.
        The error of the height is less than 1 m. The message comes as in VortexObstacleClimb. Time: about 210 s'''
        ceiling = {"up": None, "from": 0.0}
        state = None

        def hook(mav, m):
            if m.get_type() != "SIMSTATE" or state is None or state["pose"] is None:
                return
            distance_cm = self.VX_OBST_MAX_CM + 1
            if state["pose"]["alt"] >= ceiling["from"] and ceiling["up"] is not None:
                ceiling["from"] = 0.0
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
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params())
            self.context_set_message_rate_hz("GLOBAL_POSITION_INT", 10)
            self.install_message_hook_context(hook)
            box = self.vortex_return_box(28, 30, -100, 100, 1000)
            self.vortex_return_fly(60)
            for (name, up, seen_from) in (("seen from the start", 26, 0.0), ("seen in the climb", 30, 22.0)):
                self.start_subtest(name)
                state["world"] = self.vortex_obstacle_clear
                ceiling["up"] = None
                self.change_mode("GUIDED")
                self.fly_guided_move_local(60, 0, self.VX_RET_ALT_M, timeout=60)
                self.guided_achieve_heading(180)
                self.vortex_fault_mark()
                state["got"].clear()
                state["world"] = box
                ceiling.update({"up": up, "from": seen_from})
                first = len(state["poses"])
                self.change_mode("RTL")
                with self.vortex_fence_wait_mode_guard("RTL"):
                    self.vortex_return_wait_state(state, CLIMB, 40)
                    self.vortex_fault_wait_text("Return: no way, select a mode or straight home", 70)
                    self.vortex_return_assert_heights("the hold at the ceiling",
                                                      self.vortex_return_heights(state, len(state["poses"]) - 20),
                                                      up - 3, up - 1)
                    self.vortex_return_assert_heights("the full stop", self.vortex_return_heights(state, first),
                                                      18.5, up - 1)
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnFenceInStop(self):
        '''A fence breach while an obstacle holds the Return: the station switches on a zone around the vehicle.
        1. FENCE_ACTION 1 (RTL): RTL and the wait at the obstacle stay, and the vehicle does not move.
        2. FENCE_ACTION 4 with the same zone: a return that the fence started continues, with a text.
        3. The station selects RTL, so it is the return of a person: BRAKE, the wait of 10 s, and SMART_RTL to home.
           SMART_RTL has no check of obstacles, so the test removes the wall.
        The vehicle stops 35 m to 58 m north of home, and the zone is 32 m to 64 m north. Time: about 170 s'''
        WAIT_S = 10
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(
                RTL_OBS_WAIT=60, FENCE_TYPE=4, FENCE_ACTION=1, FENCE_OPTIONS=0, FENCE_BRK_WAIT=WAIT_S))
            texts = self.vortex_collect_timed_texts()
            self.wait_ready_to_arm()
            self.upload_fences_from_locations([
                (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                    self.offset_location_ne(state["home"], north, east)
                    for (north, east) in ((32, -40), (64, -40), (64, 40), (32, 40))
                ]),
            ])
            self.vortex_return_stop(state, 70, self.vortex_return_box(28, 30, -100, 100, 1000))
            north = state["pose"]["north"]
            if north < 34 or north > 62:
                raise NotAchievedException("test error: the vehicle is not in the zone (%.1f m)" % north)

            self.start_subtest("FENCE_ACTION 1")
            values = len(self.vortex_return_values(state))
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.set_parameter("FENCE_ENABLE", 1)
                self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 10)
                self.vortex_obstacle_assert_still(state, 5, "the wait with a breach")
                states = self.vortex_return_states(state, values)
                if states != [WAIT]:
                    raise NotAchievedException("the states are %s, want the wait only" % states)
                self.set_parameters({"FENCE_ENABLE": 0, "FENCE_ACTION": 4})

                self.start_subtest("FENCE_ACTION 4 in the return of the fence")
                self.vortex_fault_mark()
                self.set_parameter("FENCE_ENABLE", 1)
                self.vortex_fault_wait_text("Fence: return continues, no stop", 10)
                self.vortex_obstacle_assert_still(state, 2, "the wait with a second breach")
                self.vortex_fault_assert_no_text(self.VX_WAIT_START)
                self.set_parameter("FENCE_ENABLE", 0)
                # the same mode again: only its reason changes
                self.change_mode("RTL")

            self.start_subtest("FENCE_ACTION 4 in the return of the station")
            self.vortex_fault_mark()
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, WAIT_S), 10)
            self.wait_mode("BRAKE", timeout=5)
            state["world"] = self.vortex_obstacle_clear
            self.vortex_fence_wait_return(texts, WAIT_S)
            self.vortex_fence_wait_lands_at_home(state["home"], 120)
        finally:
            self.disarm_vehicle(force=True)
            self.clear_fence()
            self.vortex_obstacle_close(state)

    def VortexReturnPositionLoss(self):
        '''The GPS is lost while an obstacle holds the Return, with the values of the fleet (FS_EKF_ACTION 2).
        1. The EKF failsafe selects ALT_HOLD. The position comes back, and no person acts: BRAKE and a wait of 300 s come
           after 5 s (FENCE_BRK_WAIT), and the vehicle does not fly to the wall.
        2. The station selects RTL, and the obstacle stops it again. The RC link is lost: RTL stays. Then the GPS is lost:
           the EKF failsafe selects LAND.
        The vehicle stops more than 5 m before the wall. The EKF failsafe comes about 9 s after the loss, and in this time
        the vehicle can move slowly. No wind blows. Time: about 200 s'''
        BOX = (28, 30, -100, 100, 1000)
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_CLIMB=0, RTL_OBS_WAIT=60))
            first = self.vortex_return_stop(state, 60, self.vortex_return_box(*BOX))

            self.start_subtest("ALT_HOLD")
            with self.vortex_fence_wait_mode_guard("RTL", "ALT_HOLD"):
                self.vortex_fence_wait_lose_position()
            with self.vortex_fence_wait_mode_guard("ALT_HOLD", "BRAKE"):
                self.vortex_fence_wait_find_position()
                self.vortex_fault_wait_text("Nav: position good, home in 300 s, select mode", 10)
                self.wait_mode("BRAKE", timeout=5)
                self.vortex_fault_hold(5, "BRAKE")
            self.vortex_return_assert_never_in(state, first, *BOX)

            self.start_subtest("LAND with a lost RC link")
            self.vortex_fault_mark()
            values = len(self.vortex_return_values(state))
            self.change_mode("RTL")
            self.vortex_return_wait_state(state, WAIT, 25, values)
            self.vortex_obstacle_settle(state)
            with self.vortex_fence_wait_mode_guard("RTL", "LAND"):
                self.set_parameter("SIM_RC_FAIL", 1)
                self.vortex_fault_wait_text("Radio Failsafe", 10)
                self.vortex_obstacle_assert_still(state, 3, "the wait with a lost RC link")
                self.set_parameter("SIM_GPS1_ENABLE", 0)
                self.vortex_fault_wait_text("EKF Failsafe: changed to Land Mode", 25)
                self.wait_mode("LAND", timeout=5)
                self.vortex_fault_wait_lower(self.vortex_fault_true_alt(), 3, 20)
            self.vortex_return_assert_never_in(state, first, *BOX)
        finally:
            self.set_parameters({"SIM_RC_FAIL": 0, "SIM_GPS1_ENABLE": 1})
            self.vortex_obstacle_close(state)

    def VortexReturnLinkLoss(self):
        '''The RC link and the station are lost in each part of a stop at an obstacle: in the wait both, in the flight back the
        RC link, and in the climb the station. RTL stays, the steps of the stop continue, and the vehicle flies over the
        obstacle and lands at home.

        The numbers: a radio failsafe comes after about 1 s, and the station failsafe after 2 s (FS_GCS_TIMEOUT). The wait has
        25 s: 5 s for the end of the brake, and the two losses with their ends. The flight back has 7 s, and the climb of
        10 m has 5 s at least. The top of the obstacle is 24 m, so the climb to 30 m has the margin above it, and no other
        climb comes.
        Time: about 170 s'''
        BOX = (28, 30, -100, 100, 24)
        state = None

        def lose(name, start, text):
            '''the failsafe comes in this state, and it changes nothing'''
            self.vortex_fault_mark()
            start()
            self.vortex_fault_wait_text(text, 10)
            got = self.vortex_return_states(state)[-1]
            if got != name:
                raise NotAchievedException("test error: the failsafe came in the state %u, want %u" % (got, name))

        def rc_fails():
            self.set_parameter("SIM_RC_FAIL", 1)

        def station_fails():
            # only now: a slow test must not lose the station by itself
            self.set_parameter("FS_GCS_ENABLE", 1)
            self.set_heartbeat_rate(0)

        def links_are_back():
            self.vortex_fault_mark()
            self.set_heartbeat_rate(self.speedup)
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_fault_wait_text("Radio Failsafe Cleared", 10)
            self.vortex_fault_wait_text("GCS Failsafe Cleared", 10)
            self.set_parameter("FS_GCS_ENABLE", 0)
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(
                RTL_OBS_WAIT=25, FS_GCS_TIMEOUT=2, MAV_GCS_SYSID=self.mav.source_system))
            first = self.vortex_return_stop(state, 70, self.vortex_return_box(*BOX))
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.start_subtest("in the wait")
                lose(WAIT, rc_fails, "Radio Failsafe")
                lose(WAIT, station_fails, "GCS Failsafe")
                links_are_back()
                self.start_subtest("in the flight back")
                self.vortex_return_wait_state(state, BACK, 25)
                lose(BACK, rc_fails, "Radio Failsafe")
                self.start_subtest("in the climb")
                self.vortex_return_wait_state(state, CLIMB, 15)
                lose(CLIMB, station_fails, "GCS Failsafe")
                self.vortex_return_wait_state(state, CLEAR, 40, len(self.vortex_return_values(state)) - 1)
                links_are_back()
                self.vortex_fence_wait_lands_at_home(state["home"], 90)
            self.vortex_return_assert_never_in(state, first, *BOX)
            states = [number for number in self.vortex_return_states(state) if number in (WAIT, BACK, CLIMB, CLEAR)]
            wanted = [WAIT, BACK, CLIMB, WAIT, CLEAR]
            if states[-len(wanted):] != wanted:
                raise NotAchievedException("the states are %s, want %s at the end" % (states, wanted))
        finally:
            self.set_heartbeat_rate(self.speedup)
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_obstacle_close(state)

    def VortexReturnAfterFenceStop(self):
        '''The return in RTL after a stop at a fence uses the obstacle function. SmartRTL is not possible (SRTL_POINTS 0), and
        the battery is good.
        1. The fence stops the vehicle above a first zone: BRAKE, the wait of 10 s, then RTL.
        2. RTL does not stop at a second zone.
        3. A wall stops it: the wait at the obstacle. The battery gets critical: LAND at this place.

        The numbers: a mode change in a breach makes the fence ignore each breach for 10 s. RTL has 3 m/s (RTL_SPEED_MS). It
        starts at 90 m and comes to the second zone (54 m) after 12 s. The wall (18 m to 20 m) comes into the range at 50 m,
        and the brake from 3 m/s has less than 4 m. Time: about 170 s'''
        WAIT_S = 10
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(
                RTL_OBS_WAIT=60, RTL_SPEED_MS=3, SRTL_POINTS=0,
                FENCE_TYPE=4, FENCE_ACTION=4, FENCE_OPTIONS=0, FENCE_BRK_WAIT=WAIT_S))
            self.wait_ready_to_arm()
            self.upload_fences_from_locations([
                (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                    self.offset_location_ne(state["home"], north, east)
                    for (north, east) in ((south, -40), (south + size, -40), (south + size, 40), (south, 40))
                ]) for (south, size) in ((75, 30), (44, 10))
            ])
            self.vortex_return_fly(90)
            state["got"].clear()
            state["world"] = self.vortex_return_box(18, 20, -100, 100, 1000)
            first = len(state["poses"])
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, WAIT_S), 10)
            self.wait_mode("BRAKE", timeout=5)
            self.vortex_fault_wait_text(self.VX_WAIT_STRAIGHT, WAIT_S + 5)
            self.wait_mode("RTL", timeout=5)
            self.vortex_fault_mark()
            with self.vortex_fence_wait_mode_guard("RTL", "LAND"):
                self.vortex_fault_wait_text(self.VX_WAIT_NO_STOP, 30)
                self.vortex_return_wait_state(state, WAIT, 15)
                self.vortex_obstacle_settle(state)
                self.vortex_fault_assert_no_text(self.VX_WAIT_START)
                place = self.sim_location()
                self.set_parameter("SIM_BATT_VOLTAGE", 9.2)
                self.vortex_return_lands_near(place, 5, 90)
            self.vortex_return_assert_never_in(state, first, 18, 20, -100, 100, 1000)
        finally:
            self.disarm_vehicle(force=True)
            self.clear_fence()
            self.vortex_obstacle_close(state)

    def VortexReturnRangefinder(self):
        '''RTL_ALT_TYPE 1 with a rangefinder, and no terrain database: the height of the return is above the ground. After a
        climb of 10 m at an obstacle (top 27 m) the vehicle keeps 30 m until it is over the obstacle.

        The return height is 20 m. A flight home that goes back to this height loses 1 m each 5 m: it has 26 m at the
        obstacle. The error of the height is less than 1 m. The range of the rangefinder is 40 m. Time: about 150 s'''
        BOX = (28, 30, -100, 100, 27)
        state = None
        try:
            parameters = self.vortex_return_params(RTL_ALT_TYPE=1, TERRAIN_ENABLE=0, WP_RFND_USE=1)
            parameters.update(self.analog_rangefinder_parameters())
            state = self.vortex_obstacle_open(parameters)
            self.context_set_message_rate_hz("GLOBAL_POSITION_INT", 10)
            self.vortex_return_fly(70)
            state["world"] = self.vortex_return_box(*BOX)
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_return_wait_state(state, CLIMB, 40)
                self.vortex_return_wait_state(state, CLEAR, 40, len(self.vortex_return_values(state)) - 1)
                first = len(state["poses"])
                self.vortex_obstacle_wait_north(state, 20, 30, south=True)
                self.vortex_return_assert_heights("on the way over the obstacle",
                                                  self.vortex_return_heights(state, first, 26), 29, 32.5)
                self.vortex_fence_wait_lands_at_home(state["home"], 90)
            # the return used the rangefinder
            self.vortex_fault_assert_no_text("using alt-above-home", "Terrain data missing", "Failsafe: Terrain")
        finally:
            self.vortex_obstacle_close(state)

    def VortexReturnLatePosition(self):
        '''The vehicle has no position at the start of the return leg. The obstacle function starts when the position is back.

        The GPS goes off at the start of RTL. The EKF loses the position about 7 s later. The climb from 15 m to 60 m needs
        18 s at least (WP_SPD_UP 2.5 m/s). So the return leg starts with no position: a text comes 1 s later. Then the GPS
        comes back. FS_EKF_ACTION is 0 (report only), so RTL continues, as BRAKE in VortexFenceWaitNoReturn. The vehicle is
        200 m from home, because it moves with no position for some seconds. No wind blows. Time: about 110 s'''
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_ALT_M=60, FS_EKF_ACTION=0, FS_DR_ENABLE=0))
            self.vortex_return_fly(200, alt=15)
            state["got"].clear()
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            self.change_mode("RTL")
            with self.vortex_fence_wait_mode_guard("RTL"):
                self.vortex_fault_wait_text("EKF Failsafe", 25)
                self.vortex_fault_wait_text("Return: no position, no check of obstacles", 40)
                if any(value != 0 for (value, _) in self.vortex_return_values(state)):
                    raise NotAchievedException("test error: the function started with no position")
                self.set_parameter("SIM_GPS1_ENABLE", 1)
                self.vortex_return_wait(state, "the start of the function", lambda value: value & 15 != 0, 60)
                self.vortex_return_wait_state(state, CLEAR, 15)
            count = self.vortex_obstacle_text_count("Return: no position")
            if count != 1:
                raise NotAchievedException("the text came %u times, want one" % count)
        finally:
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.vortex_obstacle_close(state)

    def VortexReturnHomeMoved(self):
        '''The station sets home 20 m higher while an obstacle holds the Return. The way gets free: the vehicle flies home at
        its height, and it lands at the place of the start.

        The true height changes less than 1.5 m (the error of the controller, and the start of the flight). A target above
        the new home is 20 m higher. Time: about 120 s'''
        state = None
        try:
            state = self.vortex_obstacle_open(self.vortex_return_params(RTL_OBS_WAIT=60))
            self.vortex_return_stop(state, 60, self.vortex_return_box(28, 30, -100, 100, 1000))
            height = self.vortex_fault_true_alt()
            with self.vortex_fence_wait_mode_guard("RTL"):
                home = state["home"]
                self.set_home(mavutil.location(home.lat, home.lng, home.alt + 20, 0))
                self.vortex_obstacle_assert_still(state, 3, "the wait with a new home")
                state["world"] = self.vortex_obstacle_clear
                self.vortex_return_wait_state(state, CLEAR, 10, len(self.vortex_return_values(state)) - 1)
                worst = 0.0
                while state["pose"]["north"] > 12:
                    worst = max(worst, abs(self.vortex_fault_true_alt() - height))
                self.progress("the largest change of the height is %.2f m" % worst)
                if worst > 1.5:
                    raise NotAchievedException("the height changed %.2f m" % worst)
                self.vortex_fence_wait_lands_at_home(home, 90)
        finally:
            self.vortex_obstacle_close(state)

    def vortex_return_tests_copter(self):
        '''the first part, for tests1f. The speedup is the one of the simulated sensor: refer to SENSOR_SPEEDUP'''
        return [
            Test(self.VortexReturnOffSame, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnWayAround, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnMount, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnAirframe, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnClimb, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnNoWay, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnNoDataNoClimb, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnCriticalBattery, speedup=SENSOR_SPEEDUP),
        ]

    def vortex_return_tests_copter_2(self):
        '''the second part, for tests1i'''
        return [
            Test(self.VortexReturnAlongWall, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnCriticalStart, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnLandsItself, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnStopFirst, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnBatteryPad, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnMovingPad, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnNoData, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnStraightHome, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnTotalLimit, speedup=SENSOR_SPEEDUP),
        ]

    def vortex_return_tests_copter_3(self):
        '''the third part, for tests1k'''
        return [
            Test(self.VortexReturnDataGap, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnOverTop, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnFenceLock, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnLandingStays, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnRoomGone, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnAltitudeFence, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnSensorUp, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnFenceInStop, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnPositionLoss, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnLinkLoss, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnAfterFenceStop, speedup=SENSOR_SPEEDUP),
        ]

    def vortex_return_tests_copter_4(self):
        '''the fourth part, for tests1m'''
        return [
            Test(self.VortexReturnRangefinder, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnLatePosition, speedup=SENSOR_SPEEDUP),
            Test(self.VortexReturnHomeMoved, speedup=SENSOR_SPEEDUP),
        ]
