'''
Tests of a mission upload in flight (Vortex R4).

An upload is all or nothing: the vehicle replaces its mission in one step
when it has each item of the new mission. The vehicle test suites use the
class VortexMissionTests as a mixin.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import struct

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

MISSION = mavutil.mavlink.MAV_MISSION_TYPE_MISSION
TAKEOFF = mavutil.mavlink.MAV_CMD_NAV_TAKEOFF
WAYPOINT = mavutil.mavlink.MAV_CMD_NAV_WAYPOINT

ACCEPTED = mavutil.mavlink.MAV_MISSION_ACCEPTED
CANCELLED = mavutil.mavlink.MAV_MISSION_OPERATION_CANCELLED

NOT_STARTED = 2     # MISSION_STATE_NOT_STARTED: also a mission that stopped
ACTIVE = 3          # MISSION_STATE_ACTIVE
PAUSED = 4          # MISSION_STATE_PAUSED

TIMEOUT_TEXT = "Mission upload timeout, mission not changed"


class VortexMissionTests:
    '''mixin for a vehicle test suite'''

    # ---- helpers ----

    def vortex_mission_send(self, items, stop_at=None, partial=None, start=True, timeout=60):
        '''upload items with the mission protocol; return the type of the
        MISSION_ACK. With stop_at, send no answer to the request for this
        item and return None. With partial (first, last), change only these
        items; items is then the complete new mission. With start=False,
        continue an upload that the vehicle already expects'''
        if start:
            self.drain_mav()
            if partial is None:
                self.mav.mav.mission_count_send(1, 1, len(items), MISSION)
            else:
                self.mav.mav.mission_write_partial_list_send(1, 1, partial[0], partial[1], MISSION)
        sent = set()
        tstart = self.get_sim_time_cached()
        while self.get_sim_time_cached() - tstart < timeout:
            m = self.mav.recv_match(type=['MISSION_REQUEST', 'MISSION_ACK'], blocking=True, timeout=1)
            if m is None or m.mission_type != MISSION:
                continue
            if m.get_type() == 'MISSION_ACK':
                self.progress("MISSION_ACK type %u after %u items" % (m.type, len(sent)))
                return m.type
            if m.seq == stop_at:
                self.progress("The upload stops before item %u" % m.seq)
                return None
            if m.seq in sent:
                continue
            sent.add(m.seq)
            self.mav.mav.send(items[m.seq])
        raise NotAchievedException("No MISSION_ACK for the upload")

    def vortex_mission_upload(self, items, partial=None):
        '''a complete upload that the vehicle must accept'''
        result = self.vortex_mission_send(items, partial=partial)
        if result != ACCEPTED:
            raise NotAchievedException("The vehicle refused a correct upload (%s)" % result)
        self.vortex_mission_assert_stored(self.vortex_mission_content(items), "after the upload")

    def vortex_mission_content(self, items):
        '''the content of each item but home, for a comparison'''
        return [(m.seq, m.command, m.param1, m.param2, m.param3, m.param4, m.x, m.y, round(m.z, 2)) for m in items[1:]]

    def vortex_mission_read(self):
        '''the content of the mission that the vehicle has'''
        return self.vortex_mission_content(self.download_using_mission_protocol(MISSION))

    def vortex_mission_assert_stored(self, want, when):
        got = self.vortex_mission_read()
        if got != want:
            raise NotAchievedException("Wrong mission in the vehicle %s: got=%s want=%s" % (when, got, want))

    def vortex_mission_items(self, points, alt=20, before=None):
        '''a mission: before (default: a takeoff), then a waypoint for each
        (north, east) in metres from home'''
        if before is None:
            before = [(TAKEOFF, 0, 0, alt)]
        return self.create_simple_relhome_mission(before + [(WAYPOINT, n, e, alt) for (n, e) in points])

    def vortex_mission_location(self, north, east):
        return self.offset_location_ne(self.home_position_as_mav_location(), north, east)

    def vortex_mission_wait_near(self, north, east, accuracy=15, timeout=120, minimum_duration=None):
        self.wait_location(self.vortex_mission_location(north, east),
                           accuracy=accuracy,
                           height_accuracy=None,
                           timeout=timeout,
                           minimum_duration=minimum_duration)

    def vortex_mission_assert_auto(self):
        if not self.mode_is("AUTO"):
            raise NotAchievedException("The vehicle left AUTO")

    def vortex_mission_start_copter(self, points):
        '''fly to the first waypoint (item 2) of a mission'''
        self.set_parameter("AUTO_OPTIONS", 3)
        self.context_collect('STATUSTEXT')
        items = self.vortex_mission_items(points)
        # this function adds home
        self.start_flying_simple_relhome_mission(items[1:])
        self.wait_current_waypoint(2, timeout=60)
        return items

    def vortex_mission_end_copter(self):
        self.change_mode("RTL")
        self.wait_disarmed(timeout=300)

    # ---- Copter tests ----

    def VortexMissionUploadStopped(self):
        '''R4: an upload that stops in flight leaves the old mission, and the flight continues'''
        # a long first leg: each stop takes 8 s or more
        self.vortex_mission_start_copter([(700, 0), (700, 300), (0, 300), (0, 0)])
        before = self.vortex_mission_read()
        new = self.vortex_mission_items([(700, 0), (700, -300), (0, -300), (0, -50), (0, 0)])

        # full lists with a stop at the start, in the middle and at the
        # last item, and a partial list
        for (stop_at, partial) in ((0, None), (3, None), (6, None), (4, (3, 5))):
            self.start_subtest("Stop at item %u (partial=%s)" % (stop_at, partial))
            self.context_clear_collection('STATUSTEXT')
            if self.vortex_mission_send(new, stop_at=stop_at, partial=partial) is not None:
                raise NotAchievedException("The upload did not stop")
            m = self.assert_receive_message('MISSION_ACK', timeout=20)
            if m.type != CANCELLED:
                raise NotAchievedException("Want OPERATION_CANCELLED, got %u" % m.type)
            self.wait_statustext(TIMEOUT_TEXT, check_context=True)
            self.vortex_mission_assert_stored(before, "after a stopped upload")
            self.vortex_mission_assert_auto()

        self.start_subtest("The vehicle flies the old mission")
        self.wait_current_waypoint(4, timeout=200)
        self.vortex_mission_wait_near(700, 300, accuracy=30)
        self.vortex_mission_wait_near(0, 300)

        self.start_subtest("Positive control: the complete upload changes the mission")
        self.vortex_mission_upload(new)
        if self.vortex_mission_read() == before:
            raise NotAchievedException("The two missions are equal, the test proves nothing")
        self.vortex_mission_end_copter()

    def VortexMissionUploadNewPath(self):
        '''R4: a complete upload in flight changes the path ahead'''
        self.vortex_mission_start_copter([(150, 0), (300, 0), (300, 200), (0, 200)])
        self.wait_current_waypoint(3, timeout=120)

        self.progress("The old path goes east at item 4, the new path goes west")
        east = []
        home = self.home_position_as_mav_location()

        def hook(mav, m):
            if m.get_type() == 'GLOBAL_POSITION_INT':
                here = mavutil.location(m.lat * 1e-7, m.lon * 1e-7, 0, 0)
                side = self.get_distance(mavutil.location(here.lat, home.lng, 0, 0), here)
                east.append(side if here.lng > home.lng else -side)

        self.install_message_hook_context(hook)
        self.vortex_mission_upload(self.vortex_mission_items([(150, 0), (300, 0), (300, -200), (0, -200)]))
        self.wait_statustext("Auto mission changed, restarted command", check_context=True)
        self.wait_current_waypoint(5, timeout=120)
        self.vortex_mission_wait_near(300, -200, accuracy=30)
        self.vortex_mission_wait_near(0, -200)
        self.progress("The path went from %.0f m to %.0f m east" % (min(east), max(east)))
        if max(east) > 20:
            raise NotAchievedException("The vehicle flew to the old waypoint (%.0f m east)" % max(east))
        if min(east) > -150:
            raise NotAchievedException("The vehicle did not fly the new path")

        self.start_subtest("A partial list changes the last item")
        new = self.vortex_mission_items([(150, 0), (300, 0), (300, -200), (0, -100)])
        self.vortex_mission_upload(new, partial=(5, 5))
        self.vortex_mission_end_copter()

    def VortexMissionAppendCutJoin(self):
        '''R4: append, cut, join and select items in flight'''
        points = [(100, 0), (200, 0)]
        self.vortex_mission_start_copter(points)

        self.start_subtest("Append: the vehicle flies the item after the old end")
        points.append((200, 150))
        self.vortex_mission_upload(self.vortex_mission_items(points))
        self.wait_current_waypoint(4, timeout=120)

        self.start_subtest("Cut after the present item: the vehicle flies to it and holds")
        points.append((0, 150))
        self.vortex_mission_upload(self.vortex_mission_items(points))
        self.vortex_mission_upload(self.vortex_mission_items(points[:3]))
        self.vortex_mission_wait_near(200, 150, accuracy=5, minimum_duration=15)
        self.vortex_mission_assert_auto()

        self.start_subtest("Join a second mission and select its first item")
        # the mission is complete, thus param2 is 1 (reset and start again)
        joined = points[:3] + [(100, 150), (100, 50), (0, 50)]
        self.vortex_mission_upload(self.vortex_mission_items(joined))
        self.set_current_waypoint_using_mav_cmd_do_set_mission_current(5, reset=1)
        self.vortex_mission_wait_near(100, 150, accuracy=20)
        self.wait_current_waypoint(6, timeout=60)

        self.start_subtest("Select an item while the mission runs")
        self.vortex_mission_upload(self.vortex_mission_items(joined + [(0, 150), (200, 150)]))
        self.set_current_waypoint(9)
        self.vortex_mission_wait_near(200, 100, accuracy=60)

        self.start_subtest("Cut before the present item: the vehicle flies to its target and holds")
        self.context_clear_collection('STATUSTEXT')
        self.vortex_mission_upload(self.vortex_mission_items(points[:1]))
        self.wait_statustext("no item 9, stop at target", check_context=True)
        self.vortex_mission_wait_near(200, 150, accuracy=5, minimum_duration=15)
        self.vortex_mission_assert_auto()

        self.start_subtest("An empty mission: the vehicle flies to its target and holds")
        self.vortex_mission_upload(self.vortex_mission_items([(200, 150), (50, 150), (0, 0)]))
        self.set_current_waypoint_using_mav_cmd_do_set_mission_current(3, reset=1)
        self.delay_sim_time(5, reason="the vehicle flies to item 3")
        if self.vortex_mission_send([]) != ACCEPTED:
            raise NotAchievedException("The vehicle refused an empty mission")
        self.vortex_mission_wait_near(50, 150, accuracy=5, minimum_duration=15)
        self.vortex_mission_assert_auto()
        self.vortex_mission_end_copter()

    def VortexMissionUploadBadItem(self):
        '''R4: a wrong item, a wrong jump target, too many items or a second source do not change the mission'''
        points = [(700, 0), (700, 300), (0, 300), (0, 0)]
        self.vortex_mission_start_copter(points)
        before = self.vortex_mission_read()
        # the paths have different points, so that an accepted item shows
        other = [(700, 0), (700, -300), (0, -300), (0, 0)]

        def with_item(seq, command, **kwargs):
            items = self.vortex_mission_items(other)
            items[seq] = self.create_MISSION_ITEM_INT(command, seq=seq, **kwargs)
            return items

        JUMP = mavutil.mavlink.MAV_CMD_DO_JUMP
        FENCE_CIRCLE = mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION
        for (name, items, partial, want) in (
                ("a command that is not a mission item", with_item(3, FENCE_CIRCLE), None,
                 mavutil.mavlink.MAV_MISSION_UNSUPPORTED),
                ("a jump after the last item", with_item(4, JUMP, p1=6, p2=1), None,
                 mavutil.mavlink.MAV_MISSION_ERROR),
                ("a jump to home", with_item(4, JUMP, p1=0, p2=1), None,
                 mavutil.mavlink.MAV_MISSION_ERROR),
                ("a wrong item in a partial list", with_item(4, JUMP, p1=6, p2=1), (3, 5),
                 mavutil.mavlink.MAV_MISSION_ERROR),
        ):
            self.start_subtest("Refused: %s" % name)
            self.context_clear_collection('STATUSTEXT')
            result = self.vortex_mission_send(items, partial=partial)
            if result != want:
                raise NotAchievedException("%s: want result %u, got %s" % (name, want, result))
            self.wait_statustext("refused, mission not changed", check_context=True)
            self.vortex_mission_assert_stored(before, "after %s" % name)

        self.start_subtest("Refused: too many items")
        self.drain_mav()
        self.mav.mav.mission_count_send(1, 1, 60000, MISSION)
        m = self.assert_receive_message('MISSION_ACK', timeout=5)
        if m.type != mavutil.mavlink.MAV_MISSION_NO_SPACE:
            raise NotAchievedException("Want NO_SPACE, got %u" % m.type)
        self.vortex_mission_assert_stored(before, "after a count that is too large")

        self.start_subtest("A second source cannot stop or change an upload")
        good = self.vortex_mission_items(other)
        self.vortex_mission_send(good, stop_at=0)
        old_system = self.mav.mav.srcSystem
        self.mav.mav.srcSystem = 243
        try:
            self.mav.mav.mission_count_send(1, 1, 3, MISSION)
            m = self.assert_receive_message('MISSION_ACK', timeout=5)
        finally:
            self.mav.mav.srcSystem = old_system
        if m.type != mavutil.mavlink.MAV_MISSION_DENIED or m.target_system != 243:
            raise NotAchievedException("The second source was not refused (%s)" % m)

        self.progress("Positive control: the first source completes its upload")
        result = self.vortex_mission_send(good, start=False)
        if result != ACCEPTED:
            raise NotAchievedException("The first source got result %s" % result)
        self.vortex_mission_assert_stored(self.vortex_mission_content(good), "after the upload")
        self.vortex_mission_assert_auto()
        self.vortex_mission_end_copter()

    def vortex_mission_send_file(self, items, options=0, start=0, length=None):
        '''write items (with home) to @MISSION/mission.dat over MAVLink FTP;
        return True if the vehicle took the file. With length, the file
        stops after this number of bytes'''
        mav = mavutil.mavlink
        data = struct.pack("<HHHHH", 0x763d, MISSION, options, start, len(items))
        for m in items:
            data += struct.pack("<ffffiifHHBBBBBB",
                                m.param1, m.param2, m.param3, m.param4, m.x, m.y, m.z, m.seq, m.command,
                                m.target_system, m.target_component, m.frame, m.current, m.autocontinue, MISSION)
        data = data[:length]
        (op, _) = self.vortex_ftp(self.mav, mav.MAV_FTP_OPCODE_OPENFILEWO, b"@MISSION/mission.dat", timeout=5)
        if op != mav.MAV_FTP_OPCODE_ACK:
            raise NotAchievedException("The vehicle did not open the mission file (%s)" % op)
        for offset in range(0, len(data), 200):
            (op, _) = self.vortex_ftp(self.mav, mav.MAV_FTP_OPCODE_WRITEFILE, data[offset:offset + 200],
                                      offset=offset, timeout=5)
            if op != mav.MAV_FTP_OPCODE_ACK:
                raise NotAchievedException("The vehicle did not take the data (%s)" % op)
        (op, _) = self.vortex_ftp(self.mav, mav.MAV_FTP_OPCODE_TERMINATESESSION, timeout=5)
        if op not in (mav.MAV_FTP_OPCODE_ACK, mav.MAV_FTP_OPCODE_NAK):
            raise NotAchievedException("No answer to the end of the mission file (%s)" % op)
        return op == mav.MAV_FTP_OPCODE_ACK

    def VortexMissionUploadFile(self):
        '''R4: a mission file over FTP in flight is all or nothing'''
        self.vortex_mission_start_copter([(700, 0), (700, 300), (0, 300), (0, 0)])
        before = self.vortex_mission_read()
        # shorter than the old mission: no old item must stay at the end
        new = self.vortex_mission_items([(700, 0), (700, -300), (0, -300)])
        bad = self.vortex_mission_items([(700, 0), (700, -300), (0, -300)])
        bad[3] = self.create_MISSION_ITEM_INT(mavutil.mavlink.MAV_CMD_DO_JUMP, seq=3, p1=len(bad), p2=1)

        for (name, items, length) in (
                ("a bad item in the middle", bad, None),
                ("a file that stops in the middle", new, 10 + 38 * 2 + 20),
                ("a file that stops in the last item", new, 10 + 38 * len(new) - 4),
        ):
            self.start_subtest("Refused: %s" % name)
            self.context_clear_collection('STATUSTEXT')
            if self.vortex_mission_send_file(items, length=length):
                raise NotAchievedException("The vehicle took %s" % name)
            self.wait_statustext("Mission file refused, mission not changed", check_context=True)
            self.vortex_mission_assert_stored(before, "after %s" % name)
            self.vortex_mission_assert_auto()

        self.start_subtest("A complete file replaces the mission")
        if not self.vortex_mission_send_file(new):
            raise NotAchievedException("The vehicle refused a correct file")
        self.vortex_mission_assert_stored(self.vortex_mission_content(new), "after the file")

        self.start_subtest("A part of the mission (option 1: the other items stay)")
        part = self.vortex_mission_items([(700, 0), (700, -300), (0, -200)])
        if not self.vortex_mission_send_file(part[4:5], options=1, start=4):
            raise NotAchievedException("The vehicle refused a correct part")
        self.vortex_mission_assert_stored(self.vortex_mission_content(part), "after the part")

        self.start_subtest("The vehicle flies the new mission")
        self.vortex_mission_wait_near(700, -300, accuracy=30, timeout=200)
        self.vortex_mission_wait_near(0, -200, accuracy=5, minimum_duration=15)
        self.vortex_mission_assert_auto()
        self.vortex_mission_end_copter()

    def VortexMissionUploadLarge(self):
        '''R4: an upload of 250 items in flight does not make a long loop'''
        # the time in SITL is the time of the simulation. Thus this test
        # finds a wait or a lock in the main loop. It does not measure the
        # processor time on a real board
        points = [(700, 0), (700, 300), (0, 300), (0, 0)]
        self.vortex_mission_start_copter(points)
        self.delay_sim_time(25, reason="the log gets PM messages before the upload")

        upload_start = self.get_sim_time()
        large = points + [(10 * (i % 20), 5 * (i % 30)) for i in range(250 - 2 - len(points))]
        items = self.vortex_mission_items(large)
        if len(items) != 250:
            raise NotAchievedException("Want 250 items, got %u" % len(items))
        if self.vortex_mission_send(items, timeout=300) != ACCEPTED:
            raise NotAchievedException("The vehicle refused the large mission")
        self.delay_sim_time(12, reason="the log gets a PM message after the upload")
        upload_end = self.get_sim_time()
        self.vortex_mission_assert_auto()
        self.vortex_mission_assert_stored(self.vortex_mission_content(items), "after the large upload")
        self.vortex_mission_end_copter()

        before = []
        during = []
        dfreader = self.dfreader_for_current_onboard_log()
        while True:
            m = dfreader.recv_match(type='PM')
            if m is None:
                break
            t = m.TimeUS * 1e-6
            if upload_start - 22 < t < upload_start:
                before.append(m.MaxT)
            elif upload_start < t <= upload_end + 1:
                during.append(m.MaxT)
        self.progress("PM.MaxT before the upload: %s, with the upload: %s" % (before, during))
        if not before or not during:
            raise NotAchievedException("No PM message in the log for one of the two times")
        # two loops at 400 Hz, or the longest loop of the flight before
        limit_us = max(5000, max(before))
        if max(during) > limit_us:
            raise NotAchievedException("A loop of %u us with the upload (limit %u us)" % (max(during), limit_us))

    # ---- Plane test ----

    def VortexMissionUploadPlane(self):
        '''R4: a mission upload in flight on Plane is all or nothing'''
        self.context_collect('STATUSTEXT')
        takeoff = [(TAKEOFF, 0, 0, 40, {"p1": 15})]
        old = self.vortex_mission_items([(1500, 0), (1500, 800), (0, 800), (0, 0)], alt=60, before=takeoff)
        # this function adds home
        self.start_flying_simple_relhome_mission(old[1:])
        self.wait_current_waypoint(2, timeout=120)
        before = self.vortex_mission_read()

        self.start_subtest("A stopped upload leaves the old mission")
        new = self.vortex_mission_items([(1500, 0), (1500, -800), (0, -800), (0, 0)], alt=60, before=takeoff)
        if self.vortex_mission_send(new, stop_at=4) is not None:
            raise NotAchievedException("The upload did not stop")
        self.wait_statustext(TIMEOUT_TEXT, check_context=True, timeout=20)
        self.vortex_mission_assert_stored(before, "after a stopped upload")
        self.vortex_mission_assert_auto()

        self.start_subtest("A complete upload changes the path ahead")
        self.vortex_mission_upload(new)
        self.wait_current_waypoint(4, timeout=300)
        self.vortex_mission_wait_near(1500, -800, accuracy=150)
        self.vortex_mission_assert_auto()

        self.start_subtest("An empty mission: the plane flies to its target and then returns")
        self.context_clear_collection('STATUSTEXT')
        if self.vortex_mission_send([]) != ACCEPTED:
            raise NotAchievedException("The vehicle refused an empty mission")
        self.vortex_mission_assert_auto()
        self.wait_mode("RTL", timeout=200)
        self.wait_statustext("Mission complete, changing mode to RTL", check_context=True)
        self.fly_home_land_and_disarm(timeout=300)

    # ---- lists for the vehicle test suites ----

    # speedup: at a high speedup the 8 s of the upload timeout are only some
    # milliseconds for the test program

    def vortex_mission_wait_state(self, state, what):
        '''MISSION_CURRENT gives this mission state, and it stays for 3 s of vehicle time'''
        self.drain_mav()
        tstart = self.get_sim_time()
        since = None
        while True:
            m = self.assert_receive_message("MISSION_CURRENT", timeout=10)
            now = self.get_sim_time_cached()
            if m.mission_state != state:
                since = None
            elif since is None:
                since = now
            elif now - since > 3:
                self.progress("%s: the mission state is %u" % (what, state))
                return
            if now - tstart > 10:
                raise NotAchievedException("%s: the mission state is %u, want %u" % (what, m.mission_state, state))

    def VortexMissionPausedState(self):
        '''MISSION_CURRENT gives "paused" only while AUTO is the flight mode. After a pause and then BRAKE or GUIDED the
        state is not "paused". A pause in AUTO is "paused", and a resume makes the mission active (positive control)'''
        self.context_push()
        try:
            self.vortex_mission_start_copter([(600, 0), (600, 100)])
            self.wait_groundspeed(5, 100, timeout=30)
            self.vortex_mission_wait_state(ACTIVE, "in AUTO")

            self.start_subtest("a pause in AUTO, and a resume")
            self.send_pause_command()
            self.wait_groundspeed(0, 1, timeout=20)
            self.vortex_mission_wait_state(PAUSED, "after the pause")
            self.send_resume_command()
            self.wait_groundspeed(5, 100, timeout=20)
            self.vortex_mission_wait_state(ACTIVE, "after the resume")

            for mode in ("BRAKE", "GUIDED"):
                self.start_subtest("a pause, and then %s" % mode)
                self.send_pause_command()
                self.vortex_mission_wait_state(PAUSED, "after the pause")
                self.change_mode(mode)
                self.vortex_mission_wait_state(NOT_STARTED, "in %s" % mode)
                self.change_mode("AUTO")
                self.wait_groundspeed(5, 100, timeout=20)
                self.vortex_mission_wait_state(ACTIVE, "again in AUTO")
            self.vortex_mission_end_copter()
        finally:
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    def vortex_mission_tests_copter_1f(self):
        return [
            Test(self.VortexMissionPausedState, speedup=8),
        ]

    def vortex_mission_tests_copter(self):
        return [
            Test(self.VortexMissionUploadStopped, speedup=8),
            Test(self.VortexMissionUploadNewPath, speedup=8),
            Test(self.VortexMissionAppendCutJoin, speedup=8),
            Test(self.VortexMissionUploadBadItem, speedup=8),
            Test(self.VortexMissionUploadFile, speedup=8),
            Test(self.VortexMissionUploadLarge, speedup=8),
        ]

    def vortex_mission_tests_plane(self):
        return [
            Test(self.VortexMissionUploadPlane, speedup=8),
        ]
