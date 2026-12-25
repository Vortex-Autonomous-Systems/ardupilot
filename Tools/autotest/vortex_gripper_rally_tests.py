'''
Tests of small rules of the vehicle: the limits of a vertical correction, a
rally point outside the fence, the values of a gripper command, a payload place
that releases nothing, the mission item DO_GRIPPER, the message WIND, and the
search for a gimbal and a camera.

The Copter test suite uses the class VortexGripperRallyTests as a mixin. It uses the
helpers of arducopter.py, vehicle_test_suite.py and vortex_fault_tests.py.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test
from vortex_fault_tests import accept_first_refuse_second
from vortex_fault_tests import ACCEPTED
from vortex_fault_tests import DENIED
from vortex_fault_tests import GRAB
from vortex_fault_tests import PlaceFlight
from vortex_fault_tests import RELEASE


class VortexGripperRallyTests:
    '''mixin for the Copter test suite'''

    # ---- the limits of a vertical correction ----

    def vortex_vertical_log(self, windows):
        '''read PSCD in the current onboard log. windows is a list of (name, start, end) in s of vehicle time. Returns for
        each name the largest correction of the position controller up and down (the target speed less the desired speed),
        and the largest climb and descent, all in m/s, and the lowest and the highest height'''
        self.assert_log_has_no_dropped_blocks(self.current_onboard_log_filepath())
        dfreader = self.dfreader_for_current_onboard_log()
        result = {name: {"up": 0.0, "down": 0.0, "climb": 0.0, "descent": 0.0, "heights": []} for (name, _, _) in windows}
        while True:
            m = dfreader.recv_match(type="PSCD")
            if m is None:
                break
            for (name, start_s, end_s) in windows:
                if not start_s <= m.TimeUS * 1.0e-6 <= end_s:
                    continue
                values = result[name]
                correction = m.TVD - m.DVD
                values["up"] = max(values["up"], -correction)
                values["down"] = max(values["down"], correction)
                values["climb"] = max(values["climb"], -m.VD)
                values["descent"] = max(values["descent"], m.VD)
                values["heights"].append(-m.PD)
        for (name, values) in result.items():
            if len(values["heights"]) < 20:
                raise NotAchievedException("test error: %s: only %u records of PSCD" % (name, len(values["heights"])))
            self.progress("%s: correction up %.2f m/s, down %.2f m/s. Climb %.2f m/s, descent %.2f m/s. Height %.1f m to "
                          "%.1f m" % (name, values["up"], values["down"], values["climb"], values["descent"],
                                      min(values["heights"]), max(values["heights"])))
        return result

    def vortex_vertical_assert(self, what, value, low, high):
        if not low <= value <= high:
            raise NotAchievedException("%s: %.2f m/s, want %.2f m/s to %.2f m/s" % (what, value, low, high))

    def VortexVerticalCorrection(self):
        '''The correction of the height has the climb speed as its limit up, and the descent speed as its limit down
        (AC_VerticalLimits). The climb is 2.5 m/s and the descent 1.5 m/s, for LOITER and for GUIDED.

        1. A wait in LOITER with no wind: the correction stays small.
        2. An updraft lifts the vehicle 4 m, and then it stops. The correction down is 1.5 m/s at most.
        3. A downdraft pushes the vehicle 5 m down with the full throttle, and then it stops. The correction up is 2.5 m/s.
        4. A fast descent and a fast climb in GUIDED have the two speeds, with a small correction.
        5. LAND: the vehicle lands and disarms.

        The largest correction is the positive control: in the parts 2 and 3 the correction must come to its limit. The two
        limits are 1 m/s apart, and the test permits 0.15 m/s. A model of the controller with the forces of the simulator
        gives: part 2 correction 1.50 m/s and descent 1.24 m/s. Part 3 correction 2.50 m/s and climb 1.9 m/s. Part 4 descent
        1.59 m/s, climb 2.56 m/s, correction 0.08 m/s. Time: about 220 s'''
        (CLIMB, DESCENT) = (2.5, 1.5)
        self.context_push()
        try:
            self.set_parameters({
                "PILOT_SPD_UP": CLIMB,
                "PILOT_SPD_DN": DESCENT,
                "WP_SPD_UP": CLIMB,
                "WP_SPD_DN": DESCENT,
                "RNGFND1_TYPE": 0,
                # no check for a lost motor: part 3 needs the full throttle in a descent
                "FLIGHT_OPTIONS": 1,
                "SIM_WIND_T": 1,        # the same wind at every altitude
                "SIM_WIND_SPD": 0,
                "SIM_WIND_DIR_Z": 90,   # straight up
            })
            self.context_collect("STATUSTEXT")
            self.takeoff(60, mode="LOITER")
            self.delay_sim_time(10, reason="the end of the climb")

            def height():
                return self.get_altitude(relative=True)

            def part(name, seconds):
                '''a window of the log, seconds long'''
                start_s = self.get_sim_time()
                self.delay_sim_time(seconds, reason=name)
                windows.append((name, start_s, self.get_sim_time()))

            def gust(name, speeds_ms, moved, seconds):
                '''the wind blows until moved(the change of the height) is true. The next speed comes after 12 s'''
                (start_s, start_m) = (self.get_sim_time(), height())
                try:
                    for speed_ms in speeds_ms:
                        self.set_parameter("SIM_WIND_SPD", speed_ms)
                        tstart = self.get_sim_time()
                        while self.get_sim_time() - tstart < 12 and not moved(height() - start_m):
                            pass
                        if moved(height() - start_m):
                            break
                    else:
                        raise NotAchievedException("test error: %s: the wind moved the vehicle only %.1f m" %
                                                   (name, height() - start_m))
                finally:
                    self.set_parameter("SIM_WIND_SPD", 0)
                self.delay_sim_time(seconds, reason="%s: the vehicle comes back" % name)
                windows.append((name, start_s, self.get_sim_time()))

            windows = []
            part("wait", 10)
            # 18 m/s lifts the vehicle with 2.6 m/s. The wind has a time constant of 5 s
            gust("updraft", (18, 18, 19), lambda change: change > 4, 25)

            self.set_parameters({"SIM_WIND_DIR_Z": -90, "SIM_WIND_TC": 1})      # straight down
            self.delay_sim_time(10, reason="the new direction of the wind")
            self.set_parameter("SIM_WIND_TC", 5)
            # in the model 20 m/s is more than the full throttle can hold, and the vehicle then goes down with 3 m/s
            gust("downdraft", (20, 23, 26), lambda change: change < -5, 30)

            self.change_mode("GUIDED")
            for (name, alt) in (("fast descent", 25), ("fast climb", 55), ("descent for the landing", 12)):
                start_s = self.get_sim_time()
                loc = self.mav.location()
                self.send_set_position_target_global_int(int(loc.lat * 1e7), int(loc.lng * 1e7), alt)
                self.wait_altitude(alt - 0.5, alt + 0.5, relative=True, timeout=60, minimum_duration=3)
                windows.append((name, start_s, self.get_sim_time()))

            start_s = self.get_sim_time()
            self.change_mode("LAND")
            self.wait_disarmed(timeout=60)
            windows.append(("landing", start_s, self.get_sim_time()))
            self.delay_sim_time(2, reason="the log gets its last records")

            log = self.vortex_vertical_log(windows)
            check = self.vortex_vertical_assert
            # with no wind the noise of SITL gives an error of less than 0.3 m
            for name in ("up", "down"):
                check("wait, correction %s" % name, log["wait"][name], 0, 0.5)
            check("updraft, correction down", log["updraft"]["down"], DESCENT - 0.15, DESCENT + 0.15)
            check("updraft, descent", log["updraft"]["descent"], 0.5, DESCENT + 0.2)
            check("downdraft, correction up", log["downdraft"]["up"], CLIMB - 0.15, CLIMB + 0.15)
            # more than the descent speed: only the limit for a climb permits this
            check("downdraft, climb", log["downdraft"]["climb"], DESCENT + 0.1, CLIMB + 0.3)
            check("fast descent, descent", log["fast descent"]["descent"], DESCENT - 0.2, DESCENT + 0.3)
            check("fast climb, climb", log["fast climb"]["climb"], CLIMB - 0.2, CLIMB + 0.3)
            for name in ("fast descent", "fast climb"):
                check("%s, correction up" % name, log[name]["up"], 0, 0.5)
                check("%s, correction down" % name, log[name]["down"], 0, 0.5)
            check("landing, descent", log["landing"]["descent"], 0.3, DESCENT + 0.3)
        finally:
            self.set_rc(3, 1000)
            self.context_pop()
            if self.armed():
                self.disarm_vehicle(force=True)
            self.reboot_sitl()

    # ---- the values of a gripper command ----

    def VortexGripperValues(self):
        '''Only exactly 0 (release) and exactly 1 (grab) move the gripper (GCS_ExactParam). Each other action gives DENIED,
        and the servo keeps its place: 0.5, -0.5, 1.5, 2, 256, 257, and a value that is no number. The number of the gripper is
        0 or 1. The paths: COMMAND_LONG, COMMAND_INT, the switch function 19, the upload of a mission, and a script.
        Positive control: the values 0 and 1 move the servo on each path. A disarmed vehicle on the ground. Time: about
        100 s'''
        mav = mavutil.mavlink
        NAN = float("nan")
        (GRIPPER, AUX, SERVO) = (mav.MAV_CMD_DO_GRIPPER, mav.MAV_CMD_DO_AUX_FUNCTION, 8)
        (RELEASED, GRABBED) = (1000, 2000)      # the outputs GRIP_RELEASE and GRIP_GRAB
        (ACCEPTED, DENIED) = (mav.MAV_RESULT_ACCEPTED, mav.MAV_RESULT_DENIED)
        BAD_ACTIONS = (0.5, -0.5, 1.5, 2, 256, 257, NAN)

        def servo_stays(what, want):
            '''0.5 s is more than the time of one servo output at 50 Hz'''
            self.delay_sim_time(0.5)
            self.drain_mav()
            got = self.assert_receive_message("SERVO_OUTPUT_RAW", timeout=5).servo8_raw
            if got != want:
                raise NotAchievedException("%s: the servo is at %u, it must stay at %u" % (what, got, want))

        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameters({
                "GRIP_ENABLE": 1,
                "GRIP_TYPE": 1,
                "GRIP_GRAB": GRABBED,
                "GRIP_RELEASE": RELEASED,
                "GRIP_AUTOCLOSE": 0,
                "SERVO8_FUNCTION": 28,
                "SERVO8_MIN": 1000,
                "SERVO8_MAX": 2000,
                "SCR_ENABLE": 1,
            })
            self.install_test_script_context("vortex_gripper_values.lua")
            self.reboot_sitl()
            self.wait_statustext("VortexGripperValues: started", check_context=True, timeout=30)

            for (form, command) in (("COMMAND_LONG", self.run_cmd), ("COMMAND_INT", self.run_cmd_int)):
                for (action, place) in ((mav.GRIPPER_ACTION_GRAB, GRABBED), (mav.GRIPPER_ACTION_RELEASE, RELEASED)):
                    self.start_subtest("%s, the servo is at %u" % (form, place))
                    command(GRIPPER, p1=action, p2=action, want_result=ACCEPTED)
                    self.wait_servo_channel_value(SERVO, place, timeout=5)
                    for bad in BAD_ACTIONS:
                        command(GRIPPER, p1=1, p2=bad, want_result=DENIED)
                    # the other action is good, but the number of the gripper is not
                    for number in (0.5, 2, 256, NAN):
                        command(GRIPPER, p1=number, p2=1 - action, want_result=DENIED)
                    servo_stays(form, place)

                for (position, place) in ((2, GRABBED), (0, RELEASED)):
                    self.start_subtest("the switch function 19 with %s, the servo is at %u" % (form, place))
                    command(AUX, p1=19, p2=position, want_result=ACCEPTED)
                    self.wait_servo_channel_value(SERVO, place, timeout=5)
                    for bad in (0.5, -0.5, 1.5, 3, 256, NAN):
                        command(AUX, p1=19, p2=bad, want_result=DENIED)
                    for function in (19.5, NAN):
                        command(AUX, p1=function, p2=2 - position, want_result=DENIED)
                    servo_stays("the switch function", place)

            self.start_subtest("the upload of a mission")

            def mission(command, p1, p2):
                return [
                    self.create_MISSION_ITEM_INT(mav.MAV_CMD_NAV_WAYPOINT, seq=0),
                    self.create_MISSION_ITEM_INT(mav.MAV_CMD_NAV_TAKEOFF, seq=1, z=10),
                    # the last item: the vehicle refuses the upload with its answer to this item
                    self.create_MISSION_ITEM_INT(command, seq=2, p1=p1, p2=p2),
                ]
            for (command, p1) in ((GRIPPER, 0), (AUX, 19)):
                for good in (0, 1):
                    self.upload_using_mission_protocol(mav.MAV_MISSION_TYPE_MISSION, mission(command, p1, good))
                for bad in (0.5, -0.5, 1.5, 3, 256, NAN):
                    try:
                        self.upload_using_mission_protocol(mav.MAV_MISSION_TYPE_MISSION, mission(command, p1, bad))
                    except NotAchievedException as e:
                        if "MAV_MISSION_INVALID_PARAM2" not in str(e):
                            raise
                        continue
                    raise NotAchievedException("the vehicle took a mission with the value %s" % bad)

            self.start_subtest("a script")

            def script(number, want_result):
                # no read-back: the script sets SCR_USER1 to 0 at once
                self.send_set_parameter_direct("SCR_USER1", number)
                self.wait_statustext("VortexGripperValues: %u gives %u" % (number, want_result),
                                     check_context=True, timeout=10)
            script(7, ACCEPTED)
            self.wait_servo_channel_value(SERVO, GRABBED, timeout=5)
            for number in range(1, 7):
                script(number, DENIED)
            servo_stays("the script", GRABBED)
            script(8, ACCEPTED)
            self.wait_servo_channel_value(SERVO, RELEASED, timeout=5)
        finally:
            self.clear_mission(mav.MAV_MISSION_TYPE_MISSION)
            self.context_pop()
            self.reboot_sitl()

    # ---- a rally point outside the fence ----

    def VortexRallyOutsideFence(self):
        '''RTL refuses a rally point outside the fence (AP_Rally::best_rally_refused()). It gives one text in each Return, and
        the text names the place of the return. The vehicle starts 40 m north of home, the rally point is at 75 m north, and
        the circle fence has 60 m. The rally point is thus 35 m from the vehicle, nearer than home.
        1. Positive control: with no fence the vehicle flies to the rally point, with no text.
        2. With the fence the vehicle flies home, with one text. A second RTL gives the text again.
        3. A second rally point in the fence, 37 m from the vehicle: the vehicle flies there. The text says "to next".
        4. The second rally point is 20 m from the vehicle: it is the best one, so there is no text.
        Time: about 170 s'''
        TEXT = "RTL: rally point outside fence"
        (START_M, ALT_M) = (40, 20)
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameters({
                "FENCE_ENABLE": 0,
                "FENCE_TYPE": 2,        # the circle
                "FENCE_RADIUS": 60,
                "RALLY_LIMIT_KM": 0.3,
                "RALLY_INCL_HOME": 1,
                "RTL_ALT_M": ALT_M,
                "RTL_LOIT_TIME": 30000,
            })
            self.wait_ready_to_arm()
            home = self.home_position_as_mav_location()

            def upload(*places):
                points = []
                for (north, east) in places:
                    point = self.offset_location_ne(home, north, east)
                    point.alt = ALT_M       # above home
                    points.append(point)
                self.upload_rally_points_from_locations(points)
                return points

            def rtl(what, place, want_texts):
                '''RTL from the start to the place. want_texts are the texts about the rally point'''
                self.start_subtest(what)
                self.change_mode("GUIDED")
                self.fly_guided_move_local(START_M, 0, ALT_M, timeout=60)
                self.wait_groundspeed(0, 1, timeout=30)
                self.vortex_fault_mark()
                self.change_mode("RTL")
                self.wait_location(place, accuracy=3, height_accuracy=None, timeout=60)
                self.delay_sim_time(3, reason="a text that comes again")
                self.assert_mode_is("RTL")
                got = [text for text in self.vortex_fault_texts() if TEXT in text]
                if got != want_texts:
                    raise NotAchievedException("%s: the texts are %s, want %s" % (what, got, want_texts))

            (rally,) = upload((75, 0))
            self.takeoff(ALT_M, mode="GUIDED")
            rtl("no fence", rally, [])
            self.change_mode("GUIDED")
            self.fly_guided_move_local(START_M, 0, ALT_M, timeout=60)
            self.set_parameter("FENCE_ENABLE", 1)
            rtl("the point is outside the fence", home, [TEXT + ", flies home"])
            rtl("the next Return", home, [TEXT + ", flies home"])

            # 54 m from home
            (rally, second) = upload((75, 0), (START_M, 37))
            rtl("a second point in the fence", second, [TEXT + ", flies to next"])
            (rally, second) = upload((75, 0), (START_M, 20))
            rtl("the second point is the best one", second, [])
        finally:
            self.disarm_vehicle(force=True)
            self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_RALLY)
            self.context_pop()
            self.reboot_sitl()

    # ---- a payload place with an open gripper ----

    def VortexPlaceOpenGripper(self):
        '''A payload place that starts with an open gripper delivers nothing. It gives the text "not released", and the mission
        continues (AP_Gripper_Place::Delivery). A correct delivery never gives this text.
        1. Servo gripper, open before the mission: the text comes, the place releases nothing, and the next item starts.
        2. Servo gripper, closed before the mission: a correct delivery. In the climb after the release a person selects
           LOITER and then AUTO, and the place item starts again with the open gripper: no text. The second place of the
           mission then has no load: the text comes there, one time.
        3. EPM gripper, closed before the mission: a correct delivery, with no text.
        Positive control: the parts 1 and 2 have the text, with the same check. Time: about 330 s'''
        mav = mavutil.mavlink
        TEXT = "PayloadPlace: not released, gripper is open"
        (ALT_M, PLACE, NEXT, SECOND_PLACE, AFTER_SECOND) = (10, 2, 3, 4, 5)

        def count(text):
            return len([x for x in self.vortex_fault_texts() if text in x])

        def fly(gripper_position, text):
            '''move the gripper with the switch function 19, and start the mission'''
            self.run_auxfunc(19, gripper_position)
            self.vortex_fault_wait_text(text, 10)
            self.delay_sim_time(2, reason="the movement of the gripper")
            self.vortex_fault_mark()
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, ALT_M),
                (mav.MAV_CMD_NAV_PAYLOAD_PLACE, 0, 0, 0),
                (mav.MAV_CMD_NAV_WAYPOINT, 15, 0, ALT_M),
                (mav.MAV_CMD_NAV_PAYLOAD_PLACE, 0, 0, 0),
                (mav.MAV_CMD_NAV_WAYPOINT, 30, 0, ALT_M),
                (mav.MAV_CMD_NAV_LAND, 0, 0, 0),
            ])

        def end():
            self.change_mode("LAND")
            # part 2 has the stick at the centre for LOITER. The next arm needs a low stick
            self.set_rc(3, 1000)
            self.wait_disarmed(timeout=60)
            self.change_mode("STABILIZE")

        def assert_texts(what, releases, not_released):
            got = (count("PayloadPlace: Releasing the gripper"), count(TEXT))
            if got != (releases, not_released):
                raise NotAchievedException("%s: %u releases and %u texts, want %u and %u" %
                                           ((what,) + got + (releases, not_released)))

        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_analog_rangefinder_parameters()
            self.set_servo_gripper_parameters()
            self.set_parameters({
                "GRIP_AUTOCLOSE": 0,
                "GRIP_REGRAB": 0,
                "PLDP_SPEED_DN": 1,
                "PLDP_DELAY": 0,
                "MIS_RESTART": 0,       # AUTO starts the present item again
            })
            self.reboot_sitl()

            self.start_subtest("servo gripper, open before the mission")
            fly(0, "Gripper load released")
            self.wait_current_waypoint(NEXT, timeout=60)
            assert_texts("the first place", 0, 1)
            if self.get_altitude(relative=True) < ALT_M - 2:
                raise NotAchievedException("the vehicle descended with no load")
            end()

            self.start_subtest("servo gripper, a correct delivery")
            fly(2, "Gripper load grabbed")
            self.vortex_fault_wait_text("PayloadPlace: Releasing the gripper", 90)
            self.wait_altitude(4, ALT_M, relative=True, timeout=30)
            self.set_rc(3, 1500)
            self.change_mode("LOITER")
            self.delay_sim_time(2, reason="a hold in the climb")
            self.change_mode("AUTO")
            self.wait_current_waypoint(NEXT, timeout=30)
            if count("Mission: %u PayloadPlace" % PLACE) != 2:
                raise NotAchievedException("test error: the place item did not start again")
            assert_texts("the item that starts again", 1, 0)
            self.wait_current_waypoint(AFTER_SECOND, timeout=60)
            assert_texts("the second place", 1, 1)
            texts = self.vortex_fault_texts()
            if texts.index(TEXT) < texts.index("Mission: %u PayloadPlace" % SECOND_PLACE):
                raise NotAchievedException("the text came before the second place")
            end()

            self.start_subtest("EPM gripper, a correct delivery")
            self.set_parameter("GRIP_TYPE", 2)
            self.reboot_sitl()
            fly(2, "Gripper load grabbing")
            self.vortex_fault_wait_text("PayloadPlace: Releasing the gripper", 90)
            self.wait_current_waypoint(NEXT, timeout=60)
            assert_texts("the EPM gripper", 1, 0)
            end()
        finally:
            self.set_rc(3, 1000)
            self.disarm_vehicle(force=True)
            self.clear_mission(mav.MAV_MISSION_TYPE_MISSION)
            self.context_pop()
            self.reboot_sitl()

    def VortexPlaceLoadOnBoard(self):
        '''A payload place can end with no release before the ground. It then climbs, gives the text "not released, load on
        board", and the mission continues with the load (owner ruling of 2026-12-25).
        1. The largest descent (param1) is 3 m, and the start is at 10 m. The vehicle does not go below 6 m.
        2. PLDP_RNG_MAX is set and there is no rangefinder. PLDP_THRESH 2 ends the thrust check at once, so the vehicle
           comes to this rule in the air.
        3. Positive control: the same mission with no limit releases the load, and the text does not come.
        Time: about 200 s'''
        mav = mavutil.mavlink
        TEXT = "PayloadPlace: not released, load on board"
        RELEASING = "PayloadPlace: Releasing the gripper"
        (ALT_M, NEXT) = (10, 3)
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_analog_rangefinder_parameters()
            self.set_servo_gripper_parameters()
            self.set_parameters({"GRIP_AUTOCLOSE": 0, "PLDP_SPEED_DN": 1, "PLDP_DELAY": 0})
            self.reboot_sitl()
            for (what, max_descent_m, parameters, reason, lowest_m) in (
                    ("maximum descent", 3, {}, "PayloadPlace: Reached maximum descent", 6),
                    ("no limit", 0, {}, None, None),
                    ("no rangefinder", 0, {"RNGFND1_TYPE": 0, "PLDP_RNG_MAX": 2, "PLDP_THRESH": 2},
                     # a long text comes in two parts
                     "PLDP_RNG_MAX set and rangefinder", 3)):
                self.start_subtest(what)
                self.set_parameters(parameters)
                if parameters:
                    self.reboot_sitl()
                self.run_auxfunc(19, 2)
                self.vortex_fault_wait_text("Gripper load grabbed", 10)
                self.vortex_fault_mark()
                self.start_flying_simple_relhome_mission([
                    (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, ALT_M),
                    (mav.MAV_CMD_NAV_PAYLOAD_PLACE, 0, 0, 0, {"p1": max_descent_m}),
                    (mav.MAV_CMD_NAV_WAYPOINT, 15, 0, ALT_M),
                    (mav.MAV_CMD_NAV_LAND, 0, 0, 0),
                ])
                self.vortex_fault_wait_text("Mission: %u PayloadPlace" % (NEXT - 1), 60)
                lowest = ALT_M
                tstart = self.get_sim_time()
                while self.mav.messages["MISSION_CURRENT"].seq != NEXT:
                    if self.get_sim_time() - tstart > 60:
                        raise NotAchievedException("%s: the mission did not continue" % what)
                    lowest = min(lowest, self.get_altitude(relative=True))
                texts = self.vortex_fault_texts()
                count = (texts.count(RELEASING), texts.count(TEXT))
                self.progress("%s: the lowest height is %.1f m, releases and texts: %s" % (what, lowest, count))
                if count != ((1, 0) if reason is None else (0, 1)):
                    raise NotAchievedException("%s: releases and texts are %s: %s" % (what, count, texts))
                if reason is not None:
                    if not any(reason in text for text in texts):
                        raise NotAchievedException("%s: no reason in %s" % (what, texts))
                    if lowest < lowest_m:
                        raise NotAchievedException("%s: the vehicle went down to %.1f m" % (what, lowest))
                self.wait_disarmed(timeout=90)
                self.change_mode("STABILIZE")
        finally:
            self.disarm_vehicle(force=True)
            self.clear_mission(mav.MAV_MISSION_TYPE_MISSION)
            self.context_pop()
            self.reboot_sitl()

    def VortexPlaceClimbHangs(self):
        '''The climb after a failed release in the air, with a line between the vehicle and the ground (SIM_TETH).
        1. Positive control: the line is 100 m long. The vehicle climbs to the start height and holds.
        2. The line is 0.5 m longer than the height at the release. The vehicle pulls and does not climb. After 60 s with no
           progress it stops the mission and holds 0.3 m lower. The thrust goes back to the thrust of a hover, and the
           vehicle does not land.
        Time: about 260 s'''
        policy = accept_first_refuse_second
        TEXT = "PayloadPlace: no climb, mission stopped, holding"
        place = None
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            # the line of the simulator connects to the TCP port 5763. So the payload board gets a different port
            self.customise_SITL_commandline(["--serial2=tcp:9"])
            self.VORTEX_PAYLOAD_PORT = 5769
            place = PlaceFlight(self, {"SIM_TETH_ENABLE": 1})
            # The thrust of the simulator is about 4 times the weight of 3 kg, so the pull is about 100 N. A line with
            # 600 N/m then gets 0.2 m longer, which is less than the 0.3 m of the hold.
            # With a damping of 40 the vehicle is at rest on the line in less than 1 s
            self.set_parameters({"SIM_TETH_LINELEN": 100, "SIM_TETH_SPGCNST": 600, "SIM_TETH_DMPCNST": 40})
            place.connect_board()

            self.start_subtest("a long line: the climb is good")
            place.start_release_in_air()
            place.wait_failure("long line", policy)
            place.check_climbs_and_holds("long line", policy)
            if place.seen("no climb"):
                raise NotAchievedException("a good climb has the text of a climb with no progress")
            place.end_flight(policy)

            self.start_subtest("a short line: the climb hangs")
            ground_m = self.vortex_fault_true_alt()
            place.start_release_in_air()
            # the vehicle holds its height for the 5 s of the release
            self.set_parameter("SIM_TETH_LINELEN", place.rel_alt() + 0.5)
            place.wait_failure("short line", policy)
            failure_t = place.seen("release failed")[0]

            def throttle(seconds):
                '''the mean of VFR_HUD.throttle in percent'''
                values = []
                for _ in range(0, seconds * 2):
                    place.run(0.5, policy)
                    values.append(self.mav.messages["VFR_HUD"].throttle)
                return sum(values) / len(values)

            hover = 100 * self.get_parameter("MOT_THST_HOVER")
            place.run(20, policy)
            pull = throttle(10)
            pull_alt = place.rel_alt()
            true_alt = self.vortex_fault_true_alt() - ground_m
            self.progress("the pull: height estimate %.2f m, true height %.2f m" % (pull_alt, true_alt))
            # the start height is 1.7 m above the end of the line. An error of this size ends the climb as a good one
            if abs(pull_alt - true_alt) > 1:
                raise NotAchievedException("test error: the height estimate is %.2f m, the true height is %.2f m" %
                                           (pull_alt, true_alt))
            if place.seen("mission stopped"):
                raise NotAchievedException("the climb stopped before the 60 s")
            place.wait("the climb did not stop", 60, policy, lambda: place.seen(TEXT))
            took = place.seen(TEXT)[0] - failure_t
            place.run(5, policy)
            alts = [place.rel_alt()]
            hold = throttle(5)
            alts.append(place.rel_alt())
            # the land detector needs 10 s with a constant height
            place.run(15, policy)
            alts.append(place.rel_alt())
            self.progress("stop after %.1f s, throttle: hover %.0f, pull %.0f, hold %.0f; heights: pull %.2f m, hold %s" %
                          (took, hover, pull, hold, pull_alt, alts))
            # 60 s from the last progress. The check of the ground takes at most 3 s, and the climb of about 1 m to the end
            # of the line takes less than 5 s
            if took < 59 or took > 75:
                raise NotAchievedException("the climb stopped after %.1f s" % took)
            if pull < hover + 30:
                raise NotAchievedException("the vehicle did not pull: this test shows nothing")
            # the weight of the line is 4 % of the weight of the vehicle
            if hold > hover + 10:
                raise NotAchievedException("the vehicle pulls in the hold")
            # 0.3 m, and 0.7 m for the noise of the height
            if min(alts) < pull_alt - 1 or max(alts) > pull_alt + 0.5:
                raise NotAchievedException("the vehicle does not hold its height")
            place.check_mission_stopped("short line")
            if not place.armed() or place.mode() != place.auto or place.seen("on the ground"):
                raise NotAchievedException("the vehicle does not hold in AUTO")
            place.end_flight(policy)
        finally:
            self.VORTEX_PAYLOAD_PORT = type(self).VORTEX_PAYLOAD_PORT
            self.vortex_fault_place_end(place)

    # ---- the mission item DO_GRIPPER ----

    def VortexMissionGripperTexts(self):
        '''The item DO_GRIPPER says only what is true (AP_Gripper_Mission), and the mission always continues.
        1. A payload board, one flight with five items: a confirmed release, a refused release, a release with no answer, a
           refused grab and a confirmed grab.
        2. A payload board that never had a link: "NOT released", and nothing is sent.
        3. A servo gripper with no servo output: "NOT released".
        The text "Gripper Released" never comes. Each flight goes to its last item and lands: this shows that the mission
        continues. Positive control: the confirmed release and grab have no warning. The texts of a servo gripper are in
        TestGripperMission. Time: about 260 s'''
        mav = mavutil.mavlink
        ALT_M = 10
        NOT_RELEASED = "Mission: load NOT released"
        place = None

        def policy(number, action):
            return (ACCEPTED, DENIED, None, DENIED, ACCEPTED)[min(number, 5) - 1]

        def fly(actions, seconds):
            '''a mission with a hold of 6 s after each gripper item: the board has 3 s for its answer'''
            place.new_board_state()
            del place.texts[:]
            items = [(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, ALT_M)]
            for (i, action) in enumerate(actions):
                items.append(self.create_MISSION_ITEM_INT(mav.MAV_CMD_DO_GRIPPER, p1=1, p2=action))
                items.append((mav.MAV_CMD_NAV_WAYPOINT, 5 * (i + 1), 0, ALT_M, {"p1": 6}))
            items.append((mav.MAV_CMD_NAV_LAND, 0, 0, 0))
            self.start_flying_simple_relhome_mission(items)
            place.wait("the mission did not come to its last item", seconds, policy,
                       lambda: place.current() is not None and place.current()[0] == len(items))
            place.wait("the vehicle did not land and disarm", 60, policy, lambda: not place.armed())
            self.change_mode("STABILIZE")

        def assert_texts(what, want):
            '''the texts of the mission and of the gripper, in their sequence'''
            got = [x for (_, x) in place.texts if "ripper" in x and not x.startswith("Mission: ") or "Mission: load" in x]
            self.progress("%s: %s" % (what, got))
            if got != want:
                raise NotAchievedException("%s: the texts are %s, want %s" % (what, got, want))

        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.start_subtest("a payload board with different answers")
            place = PlaceFlight(self)
            place.connect_board()
            place.run(2, policy)        # the vehicle needs a HEARTBEAT of the board
            fly((RELEASE, RELEASE, RELEASE, GRAB, GRAB), 150)
            if place.actions() != [RELEASE, RELEASE, RELEASE, GRAB, GRAB]:
                raise NotAchievedException("the board got %s" % place.st["commands"])
            assert_texts("the board", [
                "Gripper load releasing", "Gripper release sent", "Gripper load released",
                "Gripper load releasing", "Gripper release sent", "Gripper: payload board refused (2)", NOT_RELEASED,
                "Gripper load releasing", "Gripper release sent", "Gripper: no answer from payload board 26",
                "Mission: load release not confirmed",
                "Gripper load grabbing", "Gripper grab sent", "Gripper: payload board refused (2)",
                "Mission: load NOT grabbed",
                "Gripper load grabbing", "Gripper grab sent", "Gripper load grabbed",
            ])

            self.start_subtest("a payload board with no link")
            place.disconnect_board()
            self.reboot_sitl()          # the route to the board ends only with a reboot
            fly((RELEASE,), 60)
            assert_texts("no link", ["Gripper: no link to payload board 26", NOT_RELEASED])

            self.start_subtest("a servo gripper with no servo output")
            self.set_parameters({"GRIP_TYPE": 1, "SERVO8_FUNCTION": 0})
            self.reboot_sitl()
            fly((RELEASE,), 60)
            assert_texts("no output", [NOT_RELEASED])
        finally:
            if place is not None:
                place.close()
            self.disarm_vehicle(force=True)
            self.clear_mission(mav.MAV_MISSION_TYPE_MISSION)
            self.context_pop()
            self.reboot_sitl()

    # ---- the message WIND ----

    def VortexWindMessage(self):
        '''The vehicle sends WIND only with a present estimate (GCS_MAVLINK_Copter::present_wind()).
        1. No drag parameters: the EKF estimates no wind, so there is no WIND in the air.
        2. With the drag parameters: no WIND on the ground, and WIND in the air (the positive control).
        3. Dead reckoning after the loss of the GPS uses an old wind: no WIND. The GPS comes back, and WIND comes again.
        4. After the landing: no WIND.
        The wind is 5 m/s. The drag values are the values of the simulator model. Time: about 230 s'''
        SILENCE_S = 5       # WIND has 5 Hz

        def assert_silent(what):
            self.start_subtest("no WIND: %s" % what)
            self.drain_mav()
            self.assert_not_receive_message("WIND", timeout=SILENCE_S)

        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameters({
                "EK3_DRAG_BCOEF_X": 0,
                "EK3_DRAG_BCOEF_Y": 0,
                "EK3_DRAG_MCOEF": 0,
                "SIM_WIND_DIR": 0,
                "SIM_WIND_SPD": 5,
                "FS_DR_ENABLE": 0,      # no change of the mode
            })
            self.reboot_sitl()
            self.context_set_message_rate_hz("WIND", 5)
            self.takeoff(20, mode="LOITER")
            self.delay_sim_time(10)
            assert_silent("in the air with no drag parameters")
            self.land_and_disarm()

            self.set_parameters({
                "EK3_DRAG_BCOEF_X": 9.5,
                "EK3_DRAG_BCOEF_Y": 9.5,
                "EK3_DRAG_MCOEF": 0.082,
            })
            self.reboot_sitl()
            self.context_set_message_rate_hz("WIND", 5)
            self.wait_ready_to_arm()
            assert_silent("on the ground before the flight")
            self.takeoff(20, mode="LOITER")
            self.delay_sim_time(30, reason="the EKF learns the wind from the drag")
            wind = self.assert_receive_message("WIND", timeout=5)
            self.progress("the wind is %.1f m/s from %.0f deg" % (wind.speed, wind.direction))
            # the first value of the EKF is 0. The accuracy is not a part of this test
            if not 2 <= wind.speed <= 8:
                raise NotAchievedException("the wind is %.1f m/s, want about 5 m/s" % wind.speed)

            self.vortex_fault_mark()
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            self.vortex_fault_wait_text("Dead Reckoning started", 40)
            assert_silent("in dead reckoning")
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.assert_receive_message("WIND", timeout=60)

            self.land_and_disarm()
            assert_silent("after the landing")
        finally:
            self.set_rc(3, 1000)
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    # ---- the search for a gimbal and a camera ----

    def VortexDeviceSearchInFlight(self):
        '''The drivers of the MAVLink gimbal (MNT1_TYPE 6) and of the MAVLink camera (CAM1_TYPE 6) search each 10 s in flight
        while no device answered (GCS_DeviceSearch). The two devices start 70 s after the boot, with the vehicle in the air.
        1. The vehicle asks each device for its information: the first time in 10 s, and again after 10 s with no answer.
        2. After the answer of the devices the vehicle gives their names, and it moves the gimbal.
        3. Then it asks no more.
        Positive control: the answers in part 2 show that the test reads the requests of part 3. Time: about 160 s'''
        mav = mavutil.mavlink
        GIMBAL = (mav.MAV_COMP_ID_GIMBAL, mav.MAV_TYPE_GIMBAL, mav.MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION)
        CAMERA = (mav.MAV_COMP_ID_CAMERA, mav.MAV_TYPE_CAMERA, mav.MAVLINK_MSG_ID_CAMERA_INFORMATION)
        devices = None
        requests = {GIMBAL[0]: [], CAMERA[0]: []}   # the times of the requests to each device
        attitudes = []                              # the times of the commands that move the gimbal

        def run(seconds, until=None):
            '''the devices send their HEARTBEAT and read their messages for seconds of vehicle time, or until until() is
            true. Returns True if until() became true'''
            tstart = self.get_sim_time()
            last_beat = None
            while True:
                now = self.get_sim_time()
                if now - tstart > seconds:
                    return False
                if last_beat is None or now - last_beat >= 1:
                    last_beat = now
                    for (compid, mav_type, _) in (GIMBAL, CAMERA):
                        devices.mav.srcComponent = compid
                        devices.mav.heartbeat_send(mav_type, mav.MAV_AUTOPILOT_INVALID, 0, 0, mav.MAV_STATE_ACTIVE)
                while True:
                    m = devices.recv_match(blocking=False)
                    if m is None:
                        break
                    if m.get_type() == "GIMBAL_DEVICE_SET_ATTITUDE":
                        attitudes.append(now)
                    if m.get_type() != "COMMAND_LONG" or m.command != mav.MAV_CMD_REQUEST_MESSAGE:
                        continue
                    for (compid, _, message) in (GIMBAL, CAMERA):
                        if m.target_component == compid and int(m.param1) == message:
                            requests[compid].append(now)
                if until is not None and until():
                    return True

        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            # a gimbal that did not answer stops the arm ("Mount: not healthy"). This flight starts with no gimbal, so the
            # check of the camera and the gimbal (bit 16) is off
            self.set_parameters({"MNT1_TYPE": 6, "CAM1_TYPE": 6, "ARMING_SKIPCHK": 1 << 16})
            self.reboot_sitl()
            self.takeoff(10, mode="LOITER")
            now = self.get_sim_time()
            if now < 70:
                self.delay_sim_time(70 - now, reason="the end of the first search")
            devices = self.vortex_link(5762, compid=GIMBAL[0])

            self.start_subtest("the vehicle asks the devices")
            if not run(35, until=lambda: min(len(times) for times in requests.values()) >= 2):
                raise NotAchievedException("want two requests for each device in 35 s, got %s" % requests)
            for (compid, times) in requests.items():
                self.progress("component %u: requests at %s s" % (compid, times[:2]))
                # 10 s, and the time between two reads of the test
                if not 8.5 <= times[1] - times[0] <= 12:
                    raise NotAchievedException("component %u: %.1f s between two requests, want 10 s" %
                                               (compid, times[1] - times[0]))
            if attitudes:
                raise NotAchievedException("the vehicle moves a gimbal that did not answer")

            self.start_subtest("the devices answer")
            NAN = float("nan")
            devices.mav.srcComponent = GIMBAL[0]
            devices.mav.gimbal_device_information_send(
                time_boot_ms=0, vendor_name=b"VxTest", model_name=b"Gimbal", custom_name=b"", firmware_version=1,
                hardware_version=0, uid=0, cap_flags=0, custom_cap_flags=0, roll_min=NAN, roll_max=NAN, pitch_min=NAN,
                pitch_max=NAN, yaw_min=NAN, yaw_max=NAN)
            devices.mav.srcComponent = CAMERA[0]

            def name(text):
                return list(text.encode().ljust(32, b"\0"))
            devices.mav.camera_information_send(
                time_boot_ms=0, vendor_name=name("VxTest"), model_name=name("Camera"), firmware_version=1, focal_length=0,
                sensor_size_h=0, sensor_size_v=0, resolution_h=0, resolution_v=0, lens_id=0, flags=0,
                cam_definition_version=0, cam_definition_uri=b"")
            self.vortex_fault_wait_text("Mount: VxTest Gimbal", 5)
            self.vortex_fault_wait_text("Camera: VxTest Camera", 5)
            if not run(5, until=lambda: attitudes):
                raise NotAchievedException("the vehicle does not move the gimbal")

            self.start_subtest("no more requests")
            # a request can be on its way at the time of the answer
            run(2)
            for times in requests.values():
                times.clear()
            run(25)
            if any(requests.values()):
                raise NotAchievedException("the vehicle asks a device that it found: %s" % requests)
        finally:
            if devices is not None:
                devices.close()
            self.set_rc(3, 1000)
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    # ---- the lists for the test suites ----

    def vortex_gripper_rally_tests_copter(self):
        '''the time limits are in vehicle time. At speedup 10 the delay of the computer is a small part of them'''
        return [
            Test(self.VortexVerticalCorrection, speedup=10),
            Test(self.VortexGripperValues, speedup=10),
            Test(self.VortexRallyOutsideFence, speedup=10),
            Test(self.VortexPlaceOpenGripper, speedup=10),
            Test(self.VortexPlaceLoadOnBoard, speedup=10),
            Test(self.VortexPlaceClimbHangs, speedup=10),
            Test(self.VortexMissionGripperTexts, speedup=10),
            Test(self.VortexWindMessage, speedup=10),
            Test(self.VortexDeviceSearchInFlight, speedup=10),
        ]
