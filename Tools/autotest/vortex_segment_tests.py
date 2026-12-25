'''
Tests of a companion segment of a mission (DO_GUIDED_LIMITS and NAV_GUIDED_ENABLE), and of the wait before the return
(DDS_LOSS_WAIT), on each vehicle type.

The vehicle test suites of Copter, Rover and Plane use the class VortexSegmentTests as a mixin. The tests that are only for
Copter are in vortex_fault_tests.py, and the test of all the limits of Plane is VortexPlaneNavGuided.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

from vortex_dds_agent import DDSAgent


class SegmentVehicle:
    '''the values of one vehicle type. The heights are above home, and the EKF origin is at home in SITL'''

    def __init__(self, pause_mode, alt=0, takeoff=False, distance=40, far=150, distance_margins=(3, 25), alt_max=None,
                 alt_far=None):
        self.pause_mode = pause_mode
        self.alt = alt
        self.takeoff = takeoff
        self.distance = distance                # the distance limit
        self.far = far                          # the target of the station for the distance limit
        self.distance_margins = distance_margins    # below and above the limit
        self.alt_max = alt_max                  # the highest height, None for a vehicle with no height limits
        self.alt_far = alt_far                  # the target of the station for the height limit


class VortexSegmentTests:
    '''mixin for a vehicle test suite'''

    # The distance above the limit: a Copter flies 10 m/s, and with 2.5 m/s/s it stops in 20 m. A Rover is slower. The
    # distance below the limit is the noise of the position. A Copter climbs 2.5 m/s
    VX_SEGMENT_COPTER = SegmentVehicle("LOITER", alt=20, takeoff=True, alt_max=30, alt_far=60)
    VX_SEGMENT_ROVER = SegmentVehicle("HOLD")
    # A plane flies 22 m/s, and the test sees the start and the end of the segment 1.5 s late at most. It loiters with a
    # radius of 80 m, so a small distance limit trips with no target. It climbs less than 6 m/s
    VX_SEGMENT_PLANE = SegmentVehicle("LOITER", alt=60, takeoff=True, distance=400, far=1200,
                                      distance_margins=(40, 60), alt_max=80, alt_far=110)

    # the time limits of the two first segments, s. The usual error gives the time of the other segment, no end, or the
    # default 60 s of Plane. Each of them is far from the correct time
    VX_SEGMENT_SHORT_S = 12
    VX_SEGMENT_MIDDLE_S = 40
    VX_SEGMENT_LONG_S = 600

    # the items of the mission. After each segment the vehicle waits in a NAV_LOITER_UNLIM item
    (VX_PARK, VX_SHORT, VX_MIDDLE, VX_NO_LIMITS, VX_DISTANCE, VX_HEIGHT) = (2, 4, 7, 9, 12, 15)

    def vortex_segment_mission(self, vehicle, middle_s=VX_SEGMENT_MIDDLE_S):
        mav = mavutil.mavlink

        def limits(timeout, alt_min=0, alt_max=0, distance=0):
            return self.create_MISSION_ITEM_INT(mav.MAV_CMD_DO_GUIDED_LIMITS, p1=timeout, p2=alt_min, p3=alt_max, p4=distance)
        enable = (mav.MAV_CMD_NAV_GUIDED_ENABLE, 0, 0, vehicle.alt, {"p1": 1})
        park = (mav.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, vehicle.alt)
        if vehicle.takeoff:
            first = (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, vehicle.alt)
        else:
            first = (mav.MAV_CMD_NAV_WAYPOINT, 10, 0, 0)
        (alt_min, alt_max) = (0, 0)
        if vehicle.alt_max is not None:
            (alt_min, alt_max) = (vehicle.alt / 4, vehicle.alt_max)
        return [
            first,
            park,
            limits(self.VX_SEGMENT_SHORT_S),
            enable,                             # 4: the short time
            park,
            limits(middle_s),
            enable,                             # 7: the middle time
            park,
            enable,                             # 9: no limits item
            park,
            limits(self.VX_SEGMENT_LONG_S, alt_min=alt_min, distance=vehicle.distance),
            enable,                             # 12: the distance
            park,
            limits(self.VX_SEGMENT_LONG_S, alt_min=alt_min, alt_max=alt_max, distance=5000),
            enable,                             # 15: the height
            park,
        ]

    def vortex_segment_times(self):
        '''a message hook that keeps each change of the mission item as (sim time, item)'''
        got = []

        def hook(mav, m):
            if m.get_type() == "MISSION_CURRENT" and (not got or got[-1][1] != m.seq):
                got.append((self.get_sim_time_cached(), m.seq))
        self.install_message_hook_context(hook)
        return got

    def vortex_segment_wait_end(self, times, segment, timeout):
        '''wait for the end of the segment, and return the time of the end. The vehicle goes to the item after it'''
        tstart = self.get_sim_time()
        while times[-1][1] == segment:
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("the segment %u continues after %u s" % (segment, timeout))
        if times[-1][1] != segment + 1:
            raise NotAchievedException("the item after the segment %u is %u" % (segment, times[-1][1]))
        return times[-1][0]

    def vortex_segment_check_time(self, start, end, limit_s, what):
        '''the test sees the start and the end of a segment in 1 s, and 3 s more are for a slow computer'''
        took = end - start
        self.progress("%s: the segment ended after %.1f s, the limit is %u s" % (what, took, limit_s))
        if took < limit_s - 2 or took > limit_s + 4:
            raise NotAchievedException("%s: the segment ended after %.1f s, want %u s" % (what, took, limit_s))

    def vortex_segment_jump(self, times, item):
        '''the station selects an item. Return the time of its start'''
        self.set_current_waypoint(item, check_afterwards=False)
        self.vortex_segment_wait_item(times, item)
        return times[-1][0]

    def vortex_segment_wait_item(self, times, item, timeout=10):
        tstart = self.get_sim_time()
        while not times or times[-1][1] != item:
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("the mission does not go to the item %u: %s" % (item, times[-3:]))

    def vortex_segment_target(self, north, alt):
        '''the station sends a target north of the vehicle'''
        mav = mavutil.mavlink
        loc = self.offset_location_ne(self.mav.location(), north, 0)
        if self.is_plane():
            self.run_cmd_int(mav.MAV_CMD_DO_REPOSITION, p1=-1, p2=0, p5=int(loc.lat * 1e7), p6=int(loc.lng * 1e7), p7=alt,
                             frame=mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)
            return
        POSITION_ONLY = 0b110111111000      # ignore the velocity, the acceleration, the yaw and the yaw rate
        self.mav.mav.set_position_target_global_int_send(
            0, 1, 1, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, POSITION_ONLY, int(loc.lat * 1e7), int(loc.lng * 1e7), alt,
            0, 0, 0, 0, 0, 0, 0, 0)

    def vortex_segment_limits(self, vehicle):
        mav = mavutil.mavlink
        NEW_LIMITS = "Guided segment: new limits"
        self.context_push()
        self.context_collect("STATUSTEXT")
        texts = self.vortex_collect_timed_texts()
        times = self.vortex_segment_times()

        def text_time(text):
            self.wait_statustext(text, timeout=10, check_context=True)
            return [t for (t, x) in texts if text in x][-1]

        def forget_texts():
            self.drain_mav()
            self.context_clear_collection("STATUSTEXT")

        def assert_no_text(text):
            self.drain_mav()
            if self.statustext_in_collections(text):
                raise NotAchievedException("the text (%s) must not come" % text)

        def pause():
            self.change_mode(vehicle.pause_mode)

        def upload(middle_s):
            self.upload_simple_relhome_mission(self.vortex_segment_mission(vehicle, middle_s))
        try:
            if self.is_copter():
                self.set_parameter("AUTO_OPTIONS", 3)
            upload(self.VX_SEGMENT_MIDDLE_S)
            self.change_mode("AUTO")
            self.wait_ready_to_arm()
            self.arm_vehicle()
            if self.is_copter():
                self.run_cmd(mav.MAV_CMD_MISSION_START)
            self.vortex_segment_wait_item(times, self.VX_PARK, timeout=120)
            if self.is_copter():
                # LOITER holds the altitude
                self.set_rc(3, 1500)

            self.start_subtest("a jump to the segment item: the limits item before it does not start")
            start = self.vortex_segment_jump(times, self.VX_SHORT)
            end = self.vortex_segment_wait_end(times, self.VX_SHORT, 90)
            self.vortex_segment_check_time(start, end, self.VX_SEGMENT_SHORT_S, "after the jump")

            self.start_subtest("a jump from a different segment: it does not give its limits")
            self.vortex_segment_jump(times, self.VX_MIDDLE)
            # longer than the limit of the segment before it
            self.delay_sim_time(self.VX_SEGMENT_SHORT_S + 8)
            self.vortex_segment_wait_item(times, self.VX_MIDDLE, timeout=1)
            start = self.vortex_segment_jump(times, self.VX_SHORT)
            end = self.vortex_segment_wait_end(times, self.VX_SHORT, 90)
            self.vortex_segment_check_time(start, end, self.VX_SEGMENT_SHORT_S, "after the other segment")

            self.start_subtest("a segment with no limits item")
            forget_texts()
            self.vortex_segment_jump(times, self.VX_NO_LIMITS)
            if self.is_plane():
                text_time("Guided segment: default time limit 60 s")
            else:
                text_time("Guided segment: no limits")
            self.delay_sim_time(self.VX_SEGMENT_SHORT_S + 8)
            self.vortex_segment_wait_item(times, self.VX_NO_LIMITS, timeout=1)

            self.start_subtest("a pause: the time counts from the first start")
            forget_texts()
            start = self.vortex_segment_jump(times, self.VX_MIDDLE)
            self.delay_sim_time(10)
            pause()
            # with a new start the end is 20 s later than this
            self.delay_sim_time(10)
            self.change_mode("AUTO")
            end = self.vortex_segment_wait_end(times, self.VX_MIDDLE, 90)
            self.vortex_segment_check_time(start, end, self.VX_SEGMENT_MIDDLE_S, "after the pause")
            assert_no_text(NEW_LIMITS)

            self.start_subtest("an upload with a new limit in a pause")
            self.vortex_segment_jump(times, self.VX_MIDDLE)
            self.delay_sim_time(3)
            pause()
            upload(self.VX_SEGMENT_SHORT_S)
            forget_texts()
            self.change_mode("AUTO")
            start = text_time(NEW_LIMITS)
            end = self.vortex_segment_wait_end(times, self.VX_MIDDLE, 90)
            self.vortex_segment_check_time(start, end, self.VX_SEGMENT_SHORT_S, "after the upload in the pause")

            self.start_subtest("an upload with a new limit while the segment runs")
            # the upload can need more time than the middle limit
            upload(self.VX_SEGMENT_LONG_S)
            self.vortex_segment_jump(times, self.VX_MIDDLE)
            self.delay_sim_time(3)
            forget_texts()
            upload(self.VX_SEGMENT_SHORT_S)
            start = text_time(NEW_LIMITS)
            end = self.vortex_segment_wait_end(times, self.VX_MIDDLE, 90)
            self.vortex_segment_check_time(start, end, self.VX_SEGMENT_SHORT_S, "after the upload in the segment")

            self.start_subtest("a jump to a segment with a distance limit")
            self.vortex_segment_jump(times, self.VX_DISTANCE)
            origin = self.sim_location()
            self.vortex_segment_target(vehicle.far, vehicle.alt)
            self.vortex_segment_wait_end(times, self.VX_DISTANCE, 120)
            distance = self.get_distance(self.sim_location(), origin)
            self.progress("the segment ended %.1f m from its start, the limit is %u m" % (distance, vehicle.distance))
            (below, above) = vehicle.distance_margins
            if distance < vehicle.distance - below or distance > vehicle.distance + above:
                raise NotAchievedException("the segment ended %.1f m from its start" % distance)

            if vehicle.alt_max is not None:
                self.start_subtest("a jump to a segment with height limits")
                self.wait_altitude(vehicle.alt - 5, vehicle.alt + 5, relative=True, timeout=60)
                self.vortex_segment_jump(times, self.VX_HEIGHT)
                self.vortex_segment_target(vehicle.distance / 2, vehicle.alt_far)
                self.vortex_segment_wait_end(times, self.VX_HEIGHT, 120)
                alt = self.get_altitude(relative=True)
                self.progress("the segment ended at %.1f m, the limit is %u m" % (alt, vehicle.alt_max))
                # 2 m are for the noise of the barometer, and 9 m for 1.5 s of climb
                if alt < vehicle.alt_max - 2 or alt > vehicle.alt_max + 9:
                    raise NotAchievedException("the segment ended at %.1f m, want %u m" % (alt, vehicle.alt_max))
            self.assert_mode_is("AUTO")
        finally:
            if self.is_copter():
                self.set_rc(3, 1000)
            self.disarm_vehicle(force=True)
            self.clear_mission(mav.MAV_MISSION_TYPE_MISSION)
            self.context_pop()
            self.reboot_sitl()

    def VortexSegmentLimits(self):
        '''the limits of a companion segment belong to the segment: at each start of the NAV_GUIDED_ENABLE item the vehicle
        reads its DO_GUIDED_LIMITS item from the mission. No companion flies, and the station sends the targets.

        1. The station jumps to the segment item: the time limit applies.
        2. The same after a different segment with a longer limit, and that segment does not have the shorter limit.
        3. A segment with no limits item has no limit (Plane: 60 s), and a text tells it.
        4. A pause with a different mode: the time counts from the first start.
        5. An upload in a pause, and an upload while the segment runs: with a new limit it is a new segment.
        6. The distance limit, and the highest height (not on Rover), after a jump to the segment item.

        Source: AP_Mission::find_guided_limits(), AP_ExternalControl_SegmentRun and do_nav_guided_enable() of each vehicle'''
        if self.is_plane():
            self.vortex_segment_limits(self.VX_SEGMENT_PLANE)
        elif self.is_rover():
            self.vortex_segment_limits(self.VX_SEGMENT_ROVER)
        else:
            self.vortex_segment_limits(self.VX_SEGMENT_COPTER)

    # ---- the wait before the return ----

    VX_LOSS_WAIT_S = 20         # DDS_LOSS_WAIT
    VX_LOSS_TIMEOUT_S = 5       # DDS_HB_TIMEOUT

    def VortexCompanionWait(self):
        '''DDS_LOSS_WAIT with a companion that sends its heartbeat over DDS (vortex_dds_agent.py) and its commands on MAVLink.
        Copter uses LOITER, Plane LOITER and Rover HOLD.

        1. The companion selects the hold itself, and its heartbeat stops: only the text of the wait comes, and the vehicle
           returns at the end of the wait.
        2. The same, and the heartbeat comes back: the wait ends, and the mode stays.
        3. The same, and the station selects the same mode again: the wait ends, and no return comes.
        4. The fence goes off while the companion has the control in GUIDED: the wait and the return.
        5. The same after a target of the station: no wait.
        6. The companion stops in a segment of a mission. It selects its segment again on MAVLink: the return comes at the
           end of the first wait, and no second wait starts.
        7. The same, and the station selects the segment: the wait ends.
        8. The station gives a target in a segment: the companion cannot select an item, start the mission again, or write or
           clear the mission. After the station selected the next item it can (positive control).

        Source: AP_ExternalControl_LossWait, AP_ExternalControl::update() and note_mission_jump() of GCS_MAVLINK. This test
        needs a build with DDS'''
        mav = mavutil.mavlink
        if not self.vortex_parameter_exists("DDS_LOSS_WAIT"):
            raise NotAchievedException("this test needs a build with DDS: use --waf-configure-args=--enable-DDS")
        WAIT_S = self.VX_LOSS_WAIT_S
        LOST = "ExtCtrl: companion lost, holding, home in %u s" % WAIT_S
        LOST_RETURN = "ExtCtrl: companion lost, returning"
        FENCE = "ExtCtrl: fence off, holding, home in %u s" % WAIT_S
        FENCE_RETURN = "ExtCtrl: fence off, returning"
        ENDED = "ExtCtrl: wait ended, no return"
        SILENT = "ExtCtrl: no heartbeat from the companion"
        # a time for a text: the time limit of the heartbeat, and 5 s for a slow computer
        SOON_S = self.VX_LOSS_TIMEOUT_S + 5
        SEGMENT = 3
        hold_mode = "HOLD" if self.is_rover() else "LOITER"
        alt = {True: 60, False: 20}[self.is_plane()]
        self.context_push()
        self.context_collect("STATUSTEXT")
        texts = self.vortex_collect_timed_texts()
        companion = None
        agent = DDSAgent()

        def wait_for(condition, what, timeout):
            tstart = self.get_sim_time()
            while not condition():
                if self.get_sim_time() - tstart > timeout:
                    raise NotAchievedException("no %s in %u s" % (what, timeout))

        def forget_texts():
            self.drain_mav()
            self.context_clear_collection("STATUSTEXT")
            del texts[:]

        def wait_text(text, timeout):
            self.wait_statustext(text, timeout=timeout, check_context=True)

        def count(text):
            self.drain_mav()
            return len([x for (_, x) in texts if text in x])

        def assert_no_text(*words):
            for word in words:
                if count(word) != 0:
                    raise NotAchievedException("the text (%s) must not come: %s" % (word, texts))

        def assert_mode_stays(mode, seconds):
            tend = self.get_sim_time() + seconds
            while self.get_sim_time() < tend:
                if not self.mode_is(mode, cached=True):
                    raise NotAchievedException("the mode is %u, it must stay %s" % (self.get_mode(cached=True), mode))

        def assert_return(first, last):
            '''the return comes at the end of the wait. The two texts have the same path. A text needs less than 1 s of
            vehicle time, and 2 s more are for a slow computer'''
            wait_text(last, WAIT_S + 10)
            seconds = [t for (t, x) in texts if last in x][-1] - [t for (t, x) in texts if first in x][0]
            self.progress("(%s) came %.1f s after (%s)" % (last, seconds, first))
            if seconds < WAIT_S - 1 or seconds > WAIT_S + 3:
                raise NotAchievedException("the return came after %.1f s, want %u s" % (seconds, WAIT_S))
            returns = [self.get_mode_from_mode_mapping("RTL")]
            if not self.is_plane():
                returns.append(self.get_mode_from_mode_mapping("SMART_RTL"))
            wait_for(lambda: self.get_mode() in returns, "return", 5)

        def give_control():
            '''the station selects GUIDED, and the companion operates'''
            agent.beating = True
            self.change_mode("GUIDED")
            self.delay_sim_time(2)
            forget_texts()

        def own_hold():
            give_control()
            number = self.get_mode_from_mode_mapping(hold_mode)
            result = self.vortex_command_result(companion, mav.MAV_CMD_DO_SET_MODE,
                                                mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number)
            if result != mav.MAV_RESULT_ACCEPTED:
                raise NotAchievedException("the %s of the companion gave %s" % (hold_mode, result))
            self.wait_mode(hold_mode, timeout=5)
            agent.beating = False
            wait_text(LOST, SOON_S)

        def companion_in_segment():
            '''the companion stops in the segment. The wait of 5 s before the jump is far from the time of the return'''
            give_control()
            self.change_mode("AUTO")
            self.set_current_waypoint(SEGMENT, check_afterwards=False)
            self.wait_current_waypoint(SEGMENT, timeout=10)
            self.delay_sim_time(2)
            agent.beating = False
            wait_text(LOST, SOON_S)
            self.delay_sim_time(5)
        try:
            companion = self.vortex_access_open({
                "FENCE_ENABLE": 1,
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 1,
                # A plane circles with a radius of 80 m
                "FENCE_RADIUS": 2000,
                "DDS_LOSS_ACT": 0,
                "DDS_LOSS_WAIT": WAIT_S,
            })
            # vortex_access_open() sets the largest time limit of the heartbeat
            self.set_parameter("DDS_HB_TIMEOUT", self.VX_LOSS_TIMEOUT_S * 1000)
            agent.start()
            wait_for(agent.connected, "DDS session", 120)
            wait_for(agent.heard, "companion heartbeat", 30)

            def limits(timeout):
                return self.create_MISSION_ITEM_INT(mav.MAV_CMD_DO_GUIDED_LIMITS, p1=timeout)
            self.upload_simple_relhome_mission([
                (mav.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, alt),
                limits(600),
                (mav.MAV_CMD_NAV_GUIDED_ENABLE, 0, 0, alt, {"p1": 1}),
                (mav.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, alt),
            ])
            if self.is_plane():
                self.takeoff(alt, mode="TAKEOFF", timeout=60)
            elif self.is_rover():
                self.change_mode("GUIDED")
                self.wait_ready_to_arm()
                self.arm_vehicle()
            else:
                self.takeoff(alt, mode="GUIDED")
                self.hover()

            self.start_subtest("the companion stops in its own %s" % hold_mode)
            own_hold()
            assert_mode_stays(hold_mode, WAIT_S - 5)
            assert_return(LOST, LOST_RETURN)
            if count(LOST) != 1:
                raise NotAchievedException("want one text of the wait")
            assert_no_text(SILENT)

            self.start_subtest("the heartbeat comes back")
            own_hold()
            agent.beating = True
            wait_text(ENDED, SOON_S)
            assert_mode_stays(hold_mode, 5)
            assert_no_text(SILENT, "companion heartbeat is back")

            self.start_subtest("the station selects the same mode")
            own_hold()
            self.change_mode(hold_mode)
            wait_text(ENDED, 5)
            # longer than the complete wait
            assert_mode_stays(hold_mode, WAIT_S + 5)
            assert_no_text(LOST_RETURN, SILENT)

            self.start_subtest("the fence goes off in GUIDED")
            give_control()
            self.do_fence_disable()
            wait_text(FENCE, 5)
            assert_mode_stays("GUIDED", WAIT_S - 5)
            assert_return(FENCE, FENCE_RETURN)
            self.do_fence_enable()

            self.start_subtest("the fence goes off after a target of the station")
            give_control()
            loc = self.offset_location_ne(self.mav.location(), 30, 0)
            self.run_cmd_int(mav.MAV_CMD_DO_REPOSITION, p1=-1, p2=0, p5=int(loc.lat * 1e7), p6=int(loc.lng * 1e7), p7=alt,
                             frame=mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)
            self.do_fence_disable()
            assert_mode_stays("GUIDED", WAIT_S + 5)
            assert_no_text("home in", FENCE_RETURN)
            self.do_fence_enable()

            self.start_subtest("the lost companion selects its segment again")
            companion_in_segment()
            result = self.vortex_command_result(companion, mav.MAV_CMD_DO_SET_MISSION_CURRENT, SEGMENT)
            if result != mav.MAV_RESULT_ACCEPTED:
                raise NotAchievedException("the jump of the companion gave %s" % result)
            assert_return(LOST, LOST_RETURN)
            if count("companion lost, holding") != 1:
                raise NotAchievedException("the jump of the companion started a new wait")

            self.start_subtest("the station selects the segment")
            companion_in_segment()
            jump_s = self.get_sim_time()
            self.set_current_waypoint(SEGMENT, check_afterwards=False)
            if self.is_plane():
                # the segment that runs continues, and its companion stays lost
                wait_text(ENDED, 5)
                assert_mode_stays("AUTO", WAIT_S + 5)
                assert_no_text(LOST_RETURN)
            else:
                # a new segment. The companion does not come, so a new wait starts after DDS_HB_TIMEOUT
                wait_for(lambda: count(LOST) == 2, "new wait", SOON_S)
                self.progress("the new wait started %.1f s after the jump" % (self.get_sim_time() - jump_s))
                assert_no_text(LOST_RETURN)

            self.start_subtest("a target of the station in the segment: the companion does not start a new segment")
            give_control()
            self.change_mode("AUTO")
            self.set_current_waypoint(SEGMENT, check_afterwards=False)
            self.wait_current_waypoint(SEGMENT, timeout=10)
            self.delay_sim_time(2)
            loc = self.offset_location_ne(self.mav.location(), 30, 0)
            self.run_cmd_int(mav.MAV_CMD_DO_REPOSITION, p1=-1, p2=0, p5=int(loc.lat * 1e7), p6=int(loc.lng * 1e7), p7=alt,
                             frame=mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT)
            self.vortex_rule_mission_refused(companion, SEGMENT,
                                             self.vortex_access_items([(mav.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, alt)]),
                                             "after a target of the station in the segment")
            assert_mode_stays("AUTO", 2)
            self.set_current_waypoint(SEGMENT + 1, check_afterwards=False)
            self.wait_current_waypoint(SEGMENT + 1, timeout=10)
            self.vortex_rule_select_accepted(companion, SEGMENT, "after the end of the segment")
        finally:
            agent.stop()
            if self.is_copter():
                self.set_rc(3, 1000)
            self.vortex_access_close(companion, mission=True)

    # ---- the list for rover.py, arducopter.py and arduplane.py ----

    # the reason of the skip. A run of a test by its name ignores it
    VORTEX_SEGMENT_DISABLED = {
        "VortexCompanionWait": "runs in test dds (needs --enable-DDS)",
    }

    def vortex_segment_tests(self):
        return [
            # the limits are times: a jump and an upload must not come late in vehicle time
            Test(self.VortexSegmentLimits, speedup=10),
            # the DDS session ends after 1.5 s of vehicle time with no answer of the agent of the test
            Test(self.VortexCompanionWait, speedup=2),
        ]
