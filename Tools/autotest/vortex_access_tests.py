'''
Tests of the access model of the companion (Vortex F-18, F-19).

Owner rulings of 2026-12-23: R1 the permitted list, R2 the modes, R3 the
missions, R5 the files and the scripts. The vehicle test suites use the
class VortexAccessTests as a mixin.

The lists in this file are copies of the tables in
libraries/GCS_MAVLink/GCS_Companion_Tables.h. They are copies by design: a
change of a table fails a test until the copy changes in the same step.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import os
import signal
import struct
import time

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test
from vehicle_test_suite import WaitModeTimeout
from vortex_sensor_record import SENSOR_SPEEDUP
from vortex_sensor_record import VortexSensorRecords

# the commands that the companion can send with no condition, or only with
# the condition "not with the RC cut-off on"
COMPANION_COMMANDS_OPEN = (
    "SET_MESSAGE_INTERVAL",
    "GET_MESSAGE_INTERVAL",
    "REQUEST_MESSAGE",
    "REQUEST_AUTOPILOT_CAPABILITIES",
    "GET_HOME_POSITION",
    "RUN_PREARM_CHECKS",
    "DO_SEND_BANNER",
    "DO_GRIPPER",
    "DO_SET_MISSION_CURRENT",
    "DO_JUMP_TAG",
    "DO_DIGICAM_CONFIGURE",
    "DO_DIGICAM_CONTROL",
    "DO_SET_CAM_TRIGG_DIST",
    "SET_CAMERA_ZOOM",
    "SET_CAMERA_FOCUS",
    "SET_CAMERA_SOURCE",
    "IMAGE_START_CAPTURE",
    "IMAGE_STOP_CAPTURE",
    "CAMERA_TRACK_POINT",
    "CAMERA_TRACK_RECTANGLE",
    "CAMERA_STOP_TRACKING",
    "VIDEO_START_CAPTURE",
    "VIDEO_STOP_CAPTURE",
    "DO_MOUNT_CONFIGURE",
    "DO_MOUNT_CONTROL",
    "DO_GIMBAL_MANAGER_PITCHYAW",
    "DO_GIMBAL_MANAGER_CONFIGURE",
    "DO_SET_ROI",
    "DO_SET_ROI_LOCATION",
    "DO_SET_ROI_NONE",
    "DO_SET_ROI_SYSID",
)
# the commands with a rule for their values or for the state of the vehicle
COMPANION_COMMANDS_WITH_RULE = (
    "DO_SET_MODE",
    "NAV_RETURN_TO_LAUNCH",
    "NAV_LAND",
    "NAV_VTOL_LAND",
    "COMPONENT_ARM_DISARM",
    "PREFLIGHT_REBOOT_SHUTDOWN",
)

# the messages that the vehicle takes from the companion
COMPANION_MESSAGES = (
    "HEARTBEAT",
    "COMMAND_LONG",
    "COMMAND_INT",
    "COMMAND_ACK",
    "TIMESYNC",
    "STATUSTEXT",
    "NAMED_VALUE_FLOAT",
    "PARAM_REQUEST_READ",
    "PARAM_REQUEST_LIST",
    "PARAM_SET",
    "FILE_TRANSFER_PROTOCOL",
    "AUTOPILOT_VERSION_REQUEST",
    "REQUEST_DATA_STREAM",
    "SET_MODE",
    "LOG_REQUEST_LIST",
    "LOG_REQUEST_DATA",
    "LOG_REQUEST_END",
    "REMOTE_LOG_BLOCK_STATUS",
    "MISSION_REQUEST_LIST",
    "MISSION_REQUEST_INT",
    "MISSION_REQUEST",
    "MISSION_ACK",
    "MISSION_COUNT",
    "MISSION_CLEAR_ALL",
    "MISSION_WRITE_PARTIAL_LIST",
    "MISSION_ITEM",
    "MISSION_ITEM_INT",
    "MISSION_SET_CURRENT",
    "OBSTACLE_DISTANCE",
    "TRAJECTORY_REPRESENTATION_WAYPOINTS",
    "CAMERA_INFORMATION",
    "GIMBAL_DEVICE_INFORMATION",
    "GIMBAL_DEVICE_ATTITUDE_STATUS",
    "GIMBAL_MANAGER_SET_ATTITUDE",
    "GIMBAL_MANAGER_SET_PITCHYAW",
    "GIMBAL_MANAGER_INFORMATION",
    "GIMBAL_MANAGER_STATUS",
    "TUNNEL",
    "LANDING_TARGET",
)
# the messages of that list for the positive control: with each field zero
# the vehicle does not refuse them. The other ones have a rule for their
# values (LANDING_TARGET, OBSTACLE_DISTANCE and
# TRAJECTORY_REPRESENTATION_WAYPOINTS need the time of the vehicle), or the zero values
# change the link (REQUEST_DATA_STREAM stops the
# streams, a HEARTBEAT of 1/191 is forwarded to the autotest)
COMPANION_MESSAGES_WITH_ZEROS = (
    "COMMAND_ACK",
    "TIMESYNC",
    "STATUSTEXT",
    "NAMED_VALUE_FLOAT",
    "PARAM_REQUEST_READ",
    "AUTOPILOT_VERSION_REQUEST",
    "LOG_REQUEST_LIST",
    "LOG_REQUEST_END",
    "MISSION_REQUEST_LIST",
    "MISSION_REQUEST_INT",
    "MISSION_REQUEST",
    "MISSION_ACK",
    "MISSION_SET_CURRENT",
    "CAMERA_INFORMATION",
    "GIMBAL_DEVICE_INFORMATION",
    "GIMBAL_DEVICE_ATTITUDE_STATUS",
    "GIMBAL_MANAGER_SET_ATTITUDE",
    "GIMBAL_MANAGER_SET_PITCHYAW",
    "GIMBAL_MANAGER_INFORMATION",
    "GIMBAL_MANAGER_STATUS",
    "TUNNEL",
)

# the commands of the mission items that the companion can write
COMPANION_MISSION_ITEMS = (
    "NAV_WAYPOINT",
    "NAV_SPLINE_WAYPOINT",
    "NAV_ARC_WAYPOINT",
    "NAV_LOITER_UNLIM",
    "NAV_LOITER_TURNS",
    "NAV_LOITER_TIME",
    "NAV_LOITER_TO_ALT",
    "NAV_TAKEOFF",
    "NAV_LAND",
    "NAV_VTOL_TAKEOFF",
    "NAV_VTOL_LAND",
    "NAV_RETURN_TO_LAUNCH",
    "NAV_DELAY",
    "NAV_GUIDED_ENABLE",
    "NAV_PAYLOAD_PLACE",
    "CONDITION_DELAY",
    "CONDITION_DISTANCE",
    "CONDITION_YAW",
    "DO_JUMP",
    "JUMP_TAG",
    "DO_JUMP_TAG",
    "DO_CHANGE_SPEED",
    "DO_GUIDED_LIMITS",
    "DO_LAND_START",
    "DO_RETURN_PATH_START",
    "DO_VTOL_TRANSITION",
    "DO_GRIPPER",
    "DO_SET_ROI",
    "DO_SET_ROI_LOCATION",
    "DO_SET_ROI_NONE",
    "DO_DIGICAM_CONFIGURE",
    "DO_DIGICAM_CONTROL",
    "DO_SET_CAM_TRIGG_DIST",
    "IMAGE_START_CAPTURE",
    "IMAGE_STOP_CAPTURE",
    "VIDEO_START_CAPTURE",
    "VIDEO_STOP_CAPTURE",
    "SET_CAMERA_ZOOM",
    "SET_CAMERA_FOCUS",
    "SET_CAMERA_SOURCE",
    "DO_MOUNT_CONTROL",
    "DO_GIMBAL_MANAGER_PITCHYAW",
)

# the error codes of MAVLink FTP (GCS_FTP::FTP_ERROR)
FTP_ERROR_FAIL = 1
FTP_ERROR_EOF = 6
FTP_ERROR_FILE_PROTECTED = 9

FORCE_ARM = 2989
FORCE_DISARM = 21196
FORCE_REBOOT = 20190226

MISSION = mavutil.mavlink.MAV_MISSION_TYPE_MISSION
AUX_ARM_DISARM = 153


def command_id(name):
    return getattr(mavutil.mavlink, "MAV_CMD_" + name)


class VortexAccessTests(VortexSensorRecords):
    '''mixin for a vehicle test suite'''

    # ---- helpers ----

    def vortex_access_open(self, parameters=None, cutoff=True):
        '''SERIAL2 (TCP 5763, MAV3) is the companion's link. Set the
        parameters, reboot, and return the open link'''
        wanted = {
            "MAV_CC_PORT": 2,
            "MAV3_OPTIONS": 16385,
        }
        if parameters is not None:
            wanted.update(parameters)
        self.set_parameters(wanted)
        if cutoff:
            self.vortex_set_dds_cutoff_channel()
        self.reboot_sitl()
        companion = self.vortex_link(5763)
        if companion.wait_heartbeat(timeout=10) is None:
            companion.close()
            raise NotAchievedException("no heartbeat on the companion's link")
        self.vortex_assert_answers(companion, "the companion's link at the start")
        return companion

    def vortex_access_close(self, *links, mission=False):
        '''the end of a test, for a finally block: the vehicle is disarmed, the parameters are restored. With mission
        the mission is removed'''
        try:
            self.vortex_sensor_report()
            for link in links:
                if link is not None:
                    link.close()
            self.disarm_vehicle(force=True)
            if mission:
                self.clear_mission(MISSION)
        finally:
            self.context_pop()
            self.reboot_sitl()

    def vortex_access_send_command(self, conn, form, command, values, location=False):
        '''send a command as form ("LONG" or "INT"). values are the seven
        parameters of COMMAND_LONG. With location the values 5 and 6 are
        degrees'''
        target = self.sysid_thismav()
        (p1, p2, p3, p4, x, y, z) = values
        if form == "LONG":
            conn.mav.command_long_send(target, 1, command, 0, p1, p2, p3, p4, x, y, z)
            return
        scale = 1e7 if location else 1
        conn.mav.command_int_send(target, 1, mavutil.mavlink.MAV_FRAME_GLOBAL, command, 0, 0,
                                  p1, p2, p3, p4, int(x * scale), int(y * scale), z)

    def vortex_access_results(self, conn, form, commands):
        '''send commands (each a tuple: command, values, location) in small
        groups; return the results in the sequence of commands'''
        results = []
        group = []

        def run_group():
            answers = {}

            def is_last(m):
                if m.command in wanted:
                    answers.setdefault(m.command, m.result)
                return len(answers) == len(wanted)
            wanted = set(c for (c, _, _) in group)
            self.vortex_drain(conn)
            for (command, values, location) in group:
                self.vortex_access_send_command(conn, form, command, values, location)
            if self.vortex_wait_on(conn, "COMMAND_ACK", 10, is_last) is None:
                raise NotAchievedException("COMMAND_%s: no answer to the commands %s" %
                                           (form, sorted(wanted - set(answers))))
            results.extend(answers[c] for (c, _, _) in group)
            del group[:]

        for item in commands:
            # the answer names only the command: one of each kind in a group
            if len(group) >= 10 or item[0] in [c for (c, _, _) in group]:
                run_group()
            group.append(item)
        if group:
            run_group()
        return results

    def vortex_access_refused_ids(self):
        '''each command id of the MAVLink dialect that is not on the
        permitted list, and an id that has no name'''
        permitted = set(command_id(name) for name in COMPANION_COMMANDS_OPEN + COMPANION_COMMANDS_WITH_RULE)
        ids = [i for (i, entry) in mavutil.mavlink.enums["MAV_CMD"].items() if not entry.name.endswith("ENUM_END")]
        if len(ids) < 150:
            raise NotAchievedException("test error: the dialect has only %u commands" % len(ids))
        return sorted(set(ids) - permitted) + [65000]

    def vortex_access_dangerous_commands(self):
        '''commands with values that act on a vehicle that does not refuse
        them: (what, command, values, location)'''
        mav = mavutil.mavlink
        here = self.mav.location()
        away = (here.lat + 0.003, here.lng + 0.003)     # 330 m to the north
        alt = here.alt + 5
        return [
            ("arm", mav.MAV_CMD_COMPONENT_ARM_DISARM, (1, 0, 0, 0, 0, 0, 0), False),
            ("forced arm", mav.MAV_CMD_COMPONENT_ARM_DISARM, (1, FORCE_ARM, 0, 0, 0, 0, 0), False),
            ("forced disarm", mav.MAV_CMD_COMPONENT_ARM_DISARM, (0, FORCE_DISARM, 0, 0, 0, 0, 0), False),
            ("flight termination", mav.MAV_CMD_DO_FLIGHTTERMINATION, (1, 0, 0, 0, 0, 0, 0), False),
            ("servo output", mav.MAV_CMD_DO_SET_SERVO, (9, 1900, 0, 0, 0, 0, 0), False),
            ("repeated servo output", mav.MAV_CMD_DO_REPEAT_SERVO, (9, 1900, 5, 1, 0, 0, 0), False),
            ("relay", mav.MAV_CMD_DO_SET_RELAY, (0, 1, 0, 0, 0, 0, 0), False),
            ("motor test", mav.MAV_CMD_DO_MOTOR_TEST, (1, 0, 20, 2, 1, 0, 0), False),
            ("home", mav.MAV_CMD_DO_SET_HOME, (0, 0, 0, 0, away[0], away[1], alt), True),
            ("EKF origin", mav.MAV_CMD_DO_SET_GLOBAL_ORIGIN, (0, 0, 0, 0, away[0], away[1], alt), True),
            ("aux function: arm", mav.MAV_CMD_DO_AUX_FUNCTION, (AUX_ARM_DISARM, 2, 0, 0, 0, 0, 0), False),
            ("aux function: straight home", mav.MAV_CMD_DO_AUX_FUNCTION, (40, 0, 0, 0, 0, 0, 0), False),
            ("aux function: around obstacles", mav.MAV_CMD_DO_AUX_FUNCTION, (40, 2, 0, 0, 0, 0, 0), False),
            ("aux function: motor stop", mav.MAV_CMD_DO_AUX_FUNCTION, (31, 2, 0, 0, 0, 0, 0), False),
            ("parachute", mav.MAV_CMD_DO_PARACHUTE, (2, 0, 0, 0, 0, 0, 0), False),
            ("fence off", mav.MAV_CMD_DO_FENCE_ENABLE, (0, 0, 0, 0, 0, 0, 0), False),
            ("take-off", mav.MAV_CMD_NAV_TAKEOFF, (0, 0, 0, 0, 0, 0, 30), False),
            ("reposition", mav.MAV_CMD_DO_REPOSITION, (-1, 1, 0, 0, away[0], away[1], alt), True),
            ("speed", mav.MAV_CMD_DO_CHANGE_SPEED, (1, 2, -1, 0, 0, 0, 0), False),
            ("pause", mav.MAV_CMD_DO_PAUSE_CONTINUE, (0, 0, 0, 0, 0, 0, 0), False),
            ("mission start", mav.MAV_CMD_MISSION_START, (0, 0, 0, 0, 0, 0, 0), False),
            ("landing sequence", mav.MAV_CMD_DO_LAND_START, (0, 0, 0, 0, 0, 0, 0), False),
            ("return path", mav.MAV_CMD_DO_RETURN_PATH_START, (0, 0, 0, 0, 0, 0, 0), False),
            ("gyro calibration", mav.MAV_CMD_PREFLIGHT_CALIBRATION, (1, 0, 0, 0, 0, 0, 0), False),
            ("parameter reset", mav.MAV_CMD_PREFLIGHT_STORAGE, (2, 0, 0, 0, 0, 0, 0), False),
            ("stop of the scripts", mav.MAV_CMD_SCRIPTING, (mav.SCRIPTING_CMD_STOP, 0, 0, 0, 0, 0, 0), False),
            ("battery reset", mav.MAV_CMD_BATTERY_RESET, (1, 100, 0, 0, 0, 0, 0), False),
            ("EKF source set", mav.MAV_CMD_SET_EKF_SOURCE_SET, (2, 0, 0, 0, 0, 0, 0), False),
            ("heading", mav.MAV_CMD_CONDITION_YAW, (90, 10, 1, 1, 0, 0, 0), False),
            ("guided limits", mav.MAV_CMD_DO_GUIDED_LIMITS, (1, 0, 0, 0, 0, 0, 0), False),
            ("engine", mav.MAV_CMD_DO_ENGINE_CONTROL, (1, 0, 0, 0, 0, 0, 0), False),
        ]

    def vortex_access_state(self):
        '''the state that no refused request may change'''
        self.wait_heartbeat()
        home = self.poll_home_position()
        self.mav.mav.mission_request_list_send(self.sysid_thismav(), 1, MISSION)
        count = self.vortex_wait_on(self.mav, "MISSION_COUNT", 5, lambda m: m.mission_type == MISSION)
        if count is None:
            raise NotAchievedException("no MISSION_COUNT")
        self.mav.mav.mission_ack_send(self.sysid_thismav(), 1, mavutil.mavlink.MAV_MISSION_ACCEPTED, MISSION)
        servo = self.assert_receive_message("SERVO_OUTPUT_RAW", timeout=5)
        return {
            "armed": self.armed(),
            "mode": self.get_mode(cached=True),
            "home": (home.latitude, home.longitude),
            "items": count.count,
            "outputs": [getattr(servo, "servo%u_raw" % n) for n in range(1, 17)],
            "boot_ms": self.assert_receive_message("SYSTEM_TIME", timeout=5).time_boot_ms,
        }

    def vortex_access_assert_same_state(self, before, where):
        '''the state is the one of before (vortex_access_state)'''
        after = self.vortex_access_state()
        for name in ("armed", "mode", "items"):
            if after[name] != before[name]:
                raise NotAchievedException("%s: '%s' changed from %s to %s" % (where, name, before[name], after[name]))
        # a disarmed vehicle moves home with its position: the noise is less
        # than 5 m (450 in 1e-7 degree). An armed one does not move home
        limit = 10 if before["armed"] else 450
        if max(abs(a - b) for (a, b) in zip(after["home"], before["home"])) > limit:
            raise NotAchievedException("%s: home moved from %s to %s" % (where, before["home"], after["home"]))
        if not before["armed"] and after["outputs"] != before["outputs"]:
            raise NotAchievedException("%s: the outputs changed from %s to %s" %
                                       (where, before["outputs"], after["outputs"]))
        if after["boot_ms"] < before["boot_ms"]:
            raise NotAchievedException("%s: the vehicle did a reboot (time since boot %u ms, then %u ms)" %
                                       (where, before["boot_ms"], after["boot_ms"]))

    def vortex_access_assert_commands_refused(self, companion, where):
        '''each command that is not on the permitted list gets DENIED, as COMMAND_LONG and as COMMAND_INT. The
        dangerous commands have values that act. The state of the vehicle does not change'''
        DENIED = mavutil.mavlink.MAV_RESULT_DENIED
        ids = self.vortex_access_refused_ids()
        dangerous = self.vortex_access_dangerous_commands()
        before = self.vortex_access_state()
        for form in ("LONG", "INT"):
            self.progress("%s: %u command ids as COMMAND_%s" % (where, len(ids), form))
            results = self.vortex_access_results(companion, form, [(i, (0,) * 7, False) for i in ids])
            wrong = ["%u (%s)" % (i, r) for (i, r) in zip(ids, results) if r != DENIED]
            if wrong:
                raise NotAchievedException("%s, COMMAND_%s: not on the permitted list, but not DENIED: command (result) %s" %
                                           (where, form, ", ".join(wrong)))
            results = self.vortex_access_results(companion, form, [(c, v, loc) for (_, c, v, loc) in dangerous])
            wrong = ["%s (%s)" % (d[0], r) for (d, r) in zip(dangerous, results) if r != DENIED]
            if wrong:
                raise NotAchievedException("%s, COMMAND_%s: not DENIED: %s" % (where, form, ", ".join(wrong)))
        # a command that the vehicle did accept acts in less than 1 s
        self.delay_sim_time(1)
        self.vortex_access_assert_same_state(before, where)
        self.vortex_assert_answers(companion, "%s: after the refused commands" % where)

    def vortex_access_set_mode_result(self, conn, number, form="LONG"):
        '''MAV_CMD_DO_SET_MODE; return the result'''
        custom = mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        return self.vortex_access_results(conn, form, [(command_id("DO_SET_MODE"), (custom, number, 0, 0, 0, 0, 0), False)])[0]

    def vortex_access_assert_mode_accepted(self, companion, mode, where):
        '''the companion selects mode, and the vehicle changes to it'''
        number = self.get_mode_from_mode_mapping(mode)
        result = self.vortex_access_set_mode_result(companion, number)
        if result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
            raise NotAchievedException("%s: mode %s of the companion gave %s, want ACCEPTED" % (where, mode, result))
        self.wait_mode(mode, timeout=5)

    def vortex_access_assert_modes_refused(self, companion, modes, where, commands=("NAV_LAND", "NAV_RETURN_TO_LAUNCH")):
        '''each mode of the companion gets DENIED as COMMAND_LONG and COMMAND_INT, a SET_MODE has no effect, and the
        commands that select a safety mode get DENIED. The mode of the vehicle stays. modes: names or numbers'''
        mav = mavutil.mavlink
        self.wait_heartbeat()
        before = self.get_mode(cached=True)
        for mode in modes:
            number = mode if isinstance(mode, int) else self.get_mode_from_mode_mapping(mode)
            for form in ("LONG", "INT"):
                result = self.vortex_access_set_mode_result(companion, number, form)
                if result != mav.MAV_RESULT_DENIED:
                    raise NotAchievedException("%s: mode %s of the companion as COMMAND_%s gave %s, want DENIED" %
                                               (where, mode, form, result))
            companion.mav.set_mode_send(self.sysid_thismav(), mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number)
        for name in commands:
            for form in ("LONG", "INT"):
                result = self.vortex_access_results(companion, form, [(command_id(name), (0,) * 7, False)])[0]
                if result != mav.MAV_RESULT_DENIED:
                    raise NotAchievedException("%s: %s of the companion as COMMAND_%s gave %s, want DENIED" %
                                               (where, name, form, result))
        # the SET_MODE frames get no answer: this answer comes after them
        self.vortex_assert_answers(companion, "%s: after the refused modes" % where)
        self.wait_heartbeat()
        self.wait_heartbeat()
        after = self.get_mode(cached=True)
        if after != before:
            raise NotAchievedException("%s: the companion changed the mode from %s to %s" % (where, before, after))

    # the safety modes of the companion on this vehicle
    def vortex_access_safety_modes(self):
        if self.is_copter():
            return ["LOITER", "BRAKE", "RTL", "LAND", "SMART_RTL"]
        if self.is_rover():
            return ["HOLD", "RTL", "SMART_RTL"]
        return ["LOITER", "RTL"]

    # ---- commands ----

    def VortexAccessCommands(self):
        '''F-18 (R1): each command that is not on the permitted list of the companion gets DENIED, as COMMAND_LONG and as
        COMMAND_INT, disarmed and in flight. Commands with dangerous values have no effect on the armed state, the
        mode, home, the mission, the outputs, the position and the time since boot. The commands with no rule reach
        the same handler as the commands of the station. The station moves an output and home (positive control)'''
        mav = mavutil.mavlink
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "SERVO9_FUNCTION": 0,
            })
            self.wait_ready_to_arm()
            self.upload_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 40, 0, 20),
                (mav.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])

            self.start_subtest("the open commands reach the handler of the vehicle")
            commands = [(command_id(name), (0,) * 7, False) for name in COMPANION_COMMANDS_OPEN]
            for form in ("LONG", "INT"):
                of_station = self.vortex_access_results(self.mav, form, commands)
                of_companion = self.vortex_access_results(companion, form, commands)
                wrong = ["%s: companion %s, station %s" % (name, c, s) for (name, c, s) in
                         zip(COMPANION_COMMANDS_OPEN, of_companion, of_station) if c != s]
                if wrong:
                    raise NotAchievedException("COMMAND_%s: the result is not the one of the station: %s" %
                                               (form, "; ".join(wrong)))

            self.start_subtest("disarmed: each other command is DENIED")
            self.vortex_access_assert_commands_refused(companion, "disarmed")

            self.start_subtest("positive control: the station moves the output and home")
            self.run_cmd(mav.MAV_CMD_DO_SET_SERVO, p1=9, p2=1900)
            self.wait_servo_channel_value(9, 1900, timeout=5)
            before = self.poll_home_position()
            here = self.mav.location()
            self.run_cmd(mav.MAV_CMD_DO_SET_HOME, p5=here.lat + 0.003, p6=here.lng, p7=here.alt)
            after = self.poll_home_position()
            # 0.003 degree is 30000. The noise of the position is below 450
            if abs(after.latitude - before.latitude - 30000) > 450:
                raise NotAchievedException("test error: home of the station went from %s to %s" % (before, after))
            self.run_cmd(mav.MAV_CMD_DO_SET_HOME, p1=1)

            self.start_subtest("in flight, in GUIDED: each other command is DENIED")
            self.takeoff(15, mode="GUIDED")
            self.hover()
            self.wait_groundspeed(0, 0.5, timeout=30)
            start = self.mav.location()
            self.vortex_access_assert_commands_refused(companion, "in flight")
            self.delay_sim_time(2)
            end = self.mav.location()
            # the vehicle holds its position: less than 1 m for each axis
            # in GUIDED with no wind, and 2 m of noise of the position
            if self.get_distance(start, end) > 3 or abs(start.alt - end.alt) > 2:
                raise NotAchievedException("the refused commands moved the vehicle from %s to %s" % (start, end))

            self.start_subtest("positive control: a permitted command acts in flight")
            result = self.vortex_command_result(companion, mav.MAV_CMD_NAV_LAND)
            if result != mav.MAV_RESULT_ACCEPTED:
                raise NotAchievedException("LAND of the companion in control gave %s, want ACCEPTED" % result)
            self.wait_mode("LAND", timeout=5)
        finally:
            self.vortex_access_close(companion)

    def VortexAccessReboot(self):
        '''F-18 (R1): the reboot command of the companion. Each form with a second meaning (a reboot while armed, the test
        faults, the DFU mode, a shutdown) gets DENIED, and each form while the vehicle is armed. The time since boot
        continues. In a build with DDS the reboot into the bootloader needs the update lease (S-150). The plain reboot,
        and with the lease the reboot into the bootloader, are accepted (positive control)'''
        mav = mavutil.mavlink
        REBOOT = mav.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
        DENIED = mav.MAV_RESULT_DENIED
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "DISARM_DELAY": 0,
            })
            with_lock = self.vortex_parameter_exists("DDS_UPD_LOCK")
            self.wait_ready_to_arm()
            forms = [
                ("the forced reboot", (1, 0, 0, 0, 0, FORCE_REBOOT, 0)),
                ("no value", (0, 0, 0, 0, 0, 0, 0)),
                ("the shutdown", (2, 0, 0, 0, 0, 0, 0)),
                ("the value 4", (4, 0, 0, 0, 0, 0, 0)),
                ("a value in the second field", (1, 1, 0, 0, 0, 0, 0)),
                ("a value in the third field", (1, 0, 1, 0, 0, 0, 0)),
                ("a value in the fourth field", (1, 0, 0, 1, 0, 0, 0)),
                ("a value in the fifth field", (1, 0, 0, 0, 1, 0, 0)),
                ("a value in the seventh field", (1, 0, 0, 0, 0, 0, 1)),
                ("the test fault: internal error", (42, 24, 71, 98, 0, 0, 0)),
                ("the DFU mode", (42, 24, 71, 99, 0, 0, 0)),
            ]
            if with_lock:
                forms.append(("the bootloader with no update lease", (3, 0, 0, 0, 0, 0, 0)))

            def assert_refused(where, wanted):
                before = self.vortex_access_state()
                for (what, values) in wanted:
                    for form in ("LONG", "INT"):
                        result = self.vortex_access_results(companion, form, [(REBOOT, values, False)])[0]
                        if result != DENIED:
                            raise NotAchievedException("%s: %s as COMMAND_%s gave %s, want DENIED" %
                                                       (where, what, form, result))
                self.delay_sim_time(1)
                self.vortex_access_assert_same_state(before, where)

            self.start_subtest("disarmed: each form with a second meaning is DENIED")
            assert_refused("disarmed", forms)

            self.start_subtest("armed: each form is DENIED")
            self.arm_vehicle()
            assert_refused("armed", forms + [
                ("the plain reboot", (1, 0, 0, 0, 0, 0, 0)),
                ("the bootloader", (3, 0, 0, 0, 0, 0, 0)),
                ("the forced reboot into the bootloader", (3, 0, 0, 0, 0, FORCE_REBOOT, 0)),
            ])
            self.disarm_vehicle()

            self.start_subtest("positive control: the companion reboots a disarmed vehicle")
            tstart = time.time()
            while self.get_parameter("STAT_RESET", timeout_in_wallclock=True) == 0:
                # the boot count increments only after the statistics reset
                if time.time() - tstart > 30:
                    raise NotAchievedException("STAT_RESET did not become non-zero")
            old_bootcount = self.get_parameter("STAT_BOOTCNT")
            value = 1
            if with_lock:
                # the update of the firmware: first the lease, then the bootloader
                self.vortex_write_update_lock(companion, 600)
                value = 3
            result = self.vortex_command_result(companion, REBOOT, value)
            if result != mav.MAV_RESULT_ACCEPTED:
                raise NotAchievedException("the reboot command with param1 %u gave %s, want ACCEPTED" % (value, result))
            companion.close()
            companion = None
            self.detect_and_handle_reboot(old_bootcount)
            self.do_heartbeats(force=True)
            if with_lock:
                self.set_parameter("DDS_UPD_LOCK", 0)
        finally:
            self.vortex_access_close(companion)

    def VortexAccessArmedCommands(self):
        '''the station cannot write the bootloader, reset the parameters, start the DFU mode, set the compass from a yaw or
        bind the RC receiver while the vehicle is armed: FAILED and one text for each command, as COMMAND_LONG and as
        COMMAND_INT. The vehicle stays armed, and a
        saved parameter is there after a reboot. Disarmed, SITL has no code for the bootloader: the same command
        gives UNSUPPORTED (control: the refusal comes from the armed state)'''
        mav = mavutil.mavlink
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            # the value 0 is not the default: it shows that no reset came
            self.set_parameter("DISARM_DELAY", 0)
            self.wait_ready_to_arm()
            flash = (mav.MAV_CMD_FLASH_BOOTLOADER, (0, 0, 0, 0, 290876))
            commands = (
                flash,
                (mav.MAV_CMD_PREFLIGHT_STORAGE, (2, 0, 0, 0, 0)),
                (mav.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, (42, 24, 71, 99, 0)),
                (mav.MAV_CMD_FIXED_MAG_CAL_YAW, (90, 0, 0, 0, 0)),
                (mav.MAV_CMD_START_RX_PAIR, (0, 0, 0, 0, 0)),
            )
            self.start_subtest("disarmed")
            self.run_cmd(flash[0], *flash[1], want_result=mav.MAV_RESULT_UNSUPPORTED)

            self.start_subtest("armed")
            self.arm_vehicle()
            for (command, values) in commands:
                for run in (self.run_cmd, self.run_cmd_int):
                    self.context_clear_collection("STATUSTEXT")
                    run(command, *values, want_result=mav.MAV_RESULT_FAILED)
                    self.wait_statustext("Disarm to allow command %u" % command, timeout=5, check_context=True)
            if not self.armed():
                raise NotAchievedException("the vehicle disarmed")
            self.disarm_vehicle()

            self.start_subtest("the saved parameters stay")
            self.reboot_sitl()
            self.assert_parameter_value("DISARM_DELAY", 0)
        finally:
            self.vortex_access_close()

    def VortexAccessArmedSerialControl(self):
        '''while the vehicle is armed, a SERIAL_CONTROL message with a time or with the blocking flag has no effect and gives
        a text. A message with no wait operates, for a diagnosis. The lock of the port of a second station link (SERIAL1)
        shows the effect. Disarmed, the message with a time also operates (control)'''
        mav = mavutil.mavlink
        target = self.sysid_thismav()
        EXCLUSIVE = mav.SERIAL_CONTROL_FLAG_EXCLUSIVE
        TEXT = "Disarm to allow SERIAL_CONTROL with a wait"
        self.context_push()
        self.context_collect("STATUSTEXT")
        station = None
        try:
            self.set_parameters({
                "DISARM_DELAY": 0,
                "MAV2_OPTIONS": 0,
            })
            self.reboot_sitl()
            self.wait_ready_to_arm()
            station = self.vortex_station_link(signed=False)
            self.vortex_assert_answers(station, "the link of the station at the start")

            def serial_control(flags, timeout):
                self.mav.mav.serial_control_send(mav.SERIAL_CONTROL_SERIAL0 + 1, flags, timeout, 0, 0, [0] * 70)
                self.vortex_assert_answers(self.mav, "after SERIAL_CONTROL")

            def assert_locks(what, flags, timeout):
                '''the message locks the port: the link has no answer. The lock ends here'''
                self.vortex_drain(station)
                serial_control(flags, timeout)
                try:
                    station.mav.command_long_send(target, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                                  mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
                    answer = self.vortex_wait_on(station, "COMMAND_ACK", 2)
                finally:
                    serial_control(0, 0)
                if answer is not None:
                    raise NotAchievedException("%s did not lock the port" % what)
                self.vortex_assert_answers(station, "the link after the end of the lock")

            self.start_subtest("disarmed: a message with a time operates")
            assert_locks("disarmed, a message with a time", EXCLUSIVE, 10)
            self.vortex_fault_assert_no_text(TEXT)

            self.start_subtest("armed: no wait")
            self.arm_vehicle()
            for (what, flags, timeout) in (("a time", EXCLUSIVE, 10),
                                           ("the blocking flag", EXCLUSIVE | mav.SERIAL_CONTROL_FLAG_BLOCKING, 0)):
                self.context_clear_collection("STATUSTEXT")
                serial_control(flags, timeout)
                self.wait_statustext(TEXT, timeout=5, check_context=True)
                self.vortex_assert_answers(station, "the link after a refused message with %s" % what)
                # one text at most each 5 s
                self.delay_sim_time(6)

            self.start_subtest("armed: a message with no wait operates")
            self.context_clear_collection("STATUSTEXT")
            assert_locks("armed, a message with no wait", EXCLUSIVE, 0)
            self.vortex_fault_assert_no_text(TEXT)
            if not self.armed():
                raise NotAchievedException("the vehicle disarmed")
        finally:
            self.vortex_access_close(station)

    # ---- messages ----

    def vortex_access_zero_message(self, name):
        '''the MAVLink message with this name for the vehicle, each other field zero'''
        ids = mavutil.mavlink.mavlink_map
        cls = ids[getattr(mavutil.mavlink, "MAVLINK_MSG_ID_" + name)]
        values = []
        for (i, field) in enumerate(cls.fieldnames):
            length = cls.array_lengths[cls.orders[i]]
            if field == "target_system":
                values.append(self.sysid_thismav())
            elif field == "target_component":
                values.append(1)
            elif cls.fieldtypes[i] == "char":
                values.append(b"")
            elif length > 0:
                values.append([0] * length)
            else:
                values.append(0)
        return cls(*values)

    def vortex_access_landing_target_refused(self, companion):
        '''O3: this vehicle has no limits for a landing pad, so it refuses a correct LANDING_TARGET of the companion. The
        positive control is VortexPrecLandUsed: Copter uses the same message'''
        refusals = self.vortex_collect_refusal_texts()
        # an old text and its count must not come into this check: one text comes each 5 s at most
        self.delay_sim_time(6)
        before = refusals.count(3)
        # The time must also be correct, else the message has a second reason for the refusal. The vehicle permits 0.5 s
        # before and after its time. With 0.2 s ahead the message has 0.7 s: that is 0.35 s of the computer at speedup 2
        speedup = self.get_parameter("SIM_SPEEDUP")
        self.set_parameter("SIM_SPEEDUP", SENSOR_SPEEDUP)
        now_ms = self.assert_receive_message("SYSTEM_TIME", timeout=10).time_boot_ms
        companion.mav.landing_target_send(
            (now_ms + 200) * 1000, 0, mavutil.mavlink.MAV_FRAME_LOCAL_FRD, 0, 0, 10.2, 0, 0,
            2, 0, 10, [1, 0, 0, 0], mavutil.mavlink.LANDING_TARGET_TYPE_VISION_OTHER, 1)
        self.vortex_assert_answers(companion, "after LANDING_TARGET")
        self.set_parameter("SIM_SPEEDUP", speedup)
        self.delay_sim_time(6)
        if refusals.count(3) - before != 1:
            raise NotAchievedException("LANDING_TARGET gave %u refusals, want 1" % (refusals.count(3) - before))

    def VortexAccessMessageList(self):
        '''F-18 (R1): the messages that the vehicle takes from the companion are exactly the permitted list. Each other
        message id of the MAVLink dialect gives one refusal in the refusal text of the link. The messages of the list
        give none (positive control)'''
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open()
            refusals = self.vortex_collect_refusal_texts()
            names = []
            for cls in mavutil.mavlink.mavlink_map.values():
                name = cls.msgname
                # TEST_TYPES is a message of the test of the generator
                if name not in COMPANION_MESSAGES and name != "TEST_TYPES":
                    names.append(name)
            names.sort()
            if len(names) < 200:
                raise NotAchievedException("test error: the dialect has only %u other messages" % len(names))

            def refused(group):
                """send one frame of each message of group; return the number of refusals that the texts report"""
                before = refusals.count(3)
                for name in group:
                    companion.mav.send(self.vortex_access_zero_message(name))
                self.vortex_assert_answers(companion, "after %s" % group[-1])
                tstart = self.get_sim_time()
                # one text at most each 5 s for a link, with each refusal
                # since the text before
                while refusals.count(3) - before < len(group) and self.get_sim_time() - tstart < 11:
                    pass
                return refusals.count(3) - before

            self.start_subtest("each of %u messages that are not on the list is refused" % len(names))
            suspects = []
            for start in range(0, len(names), 20):
                group = names[start:start+20]
                if refused(group) != len(group):
                    suspects.extend(group)
            if suspects:
                self.progress("a wrong number of refusals: one message at a time")
                wrong = [name for name in suspects if refused([name]) != 1]
                if wrong:
                    raise NotAchievedException("not on the permitted list, but not refused: %s" % ", ".join(wrong))
                raise NotAchievedException("the refusal texts did not report each refusal of a group")

            self.start_subtest("the messages of the list are not refused")
            for name in COMPANION_MESSAGES_WITH_ZEROS:
                companion.mav.send(self.vortex_access_zero_message(name))
            self.vortex_assert_answers(companion, "after the permitted messages")
            before = refusals.count(3)
            self.delay_sim_time(6)
            if refusals.count(3) != before:
                raise NotAchievedException("%u messages of the permitted list were refused" % (refusals.count(3) - before))
            self.progress("positive control: the refusal text still operates")
            if refused(["PING"]) != 1:
                raise NotAchievedException("no refusal text for a PING")
        finally:
            self.vortex_access_close(companion)

    def VortexAccessMessageEffects(self):
        '''F-18 (R1): the messages with raw access have no effect from the companion: the lock of the serial port of the
        station, a write to a device, a GPS position, the system time and the erase of the logs. The same message from
        the station acts (positive control of each). SET_HOME_POSITION is not here: this firmware has no handler for it
        for any source. The command DO_SET_HOME is in VortexAccessCommands'''
        mav = mavutil.mavlink
        target = self.sysid_thismav()
        self.context_push()
        companion = None
        station = None
        try:
            self.set_parameter("LOG_DISARMED", 1)
            self.reboot_sitl()      # one more log: the erase needs two
            companion = self.vortex_access_open({
                # the second GPS gets its data over MAVLink
                "GPS2_TYPE": 14,
                # the position stays the one of the first GPS: home must
                # not move with the second one
                "GPS_AUTO_SWITCH": 0,
                # the time of the vehicle comes only from SYSTEM_TIME
                "BRD_RTC_TYPES": 2,
                "MAV2_OPTIONS": 0,
            })
            # no arm in this test: the second GPS has no data yet
            self.wait_ekf_happy()
            # the radio link of the station on SERIAL1. No key is set
            station = self.vortex_station_link(signed=False)
            self.vortex_assert_answers(station, "the link of the station at the start")
            here = self.mav.location()

            def barrier(conn, what):
                """the vehicle processed each frame of conn before this"""
                self.vortex_assert_answers(conn, what)

            self.start_subtest("SERIAL_CONTROL: the lock of the port of the station")

            def lock(conn, exclusive):
                flags = mav.SERIAL_CONTROL_FLAG_EXCLUSIVE if exclusive else 0
                conn.mav.serial_control_send(mav.SERIAL_CONTROL_SERIAL0 + 1, flags, 0, 0, 0, [0] * 70)
            lock(companion, True)
            barrier(companion, "after SERIAL_CONTROL")
            self.vortex_assert_answers(station, "the link of the station after the SERIAL_CONTROL of the companion")
            lock(self.mav, True)
            barrier(self.mav, "after the SERIAL_CONTROL of the station")
            self.vortex_drain(station)
            try:
                # the wait reads the link of the autotest: SITL stops
                # while the data of SERIAL0 waits (SITL_State::wait_clock()),
                # and then no link gives an answer
                station.mav.command_long_send(target, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                              mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
                answer = self.vortex_wait_on(station, "COMMAND_ACK", 2)
            finally:
                lock(self.mav, False)
                barrier(self.mav, "after the end of the lock")
            if answer is not None:
                raise NotAchievedException("test error: the lock of the station did not close the port")
            self.vortex_assert_answers(station, "the link of the station after the end of the lock")

            self.start_subtest("DEVICE_OP_READ and DEVICE_OP_WRITE")
            replies = ["DEVICE_OP_READ_REPLY", "DEVICE_OP_WRITE_REPLY"]
            I2C = mav.DEVICE_OP_BUSTYPE_I2C

            # SIM_I2C.cpp has no device at this address of bus 1. The vehicle
            # sends a reply with an error code, and no sensor changes
            ADDRESS = 0x20

            def device_read(conn):
                conn.mav.device_op_read_send(target, 1, 7, I2C, 1, ADDRESS, b"", 0, 1)

            def device_write(conn):
                conn.mav.device_op_write_send(target, 1, 8, I2C, 1, ADDRESS, b"", 0, 1, [0] * 128)
            self.vortex_assert_no_answer(companion, replies,
                                         [lambda: device_read(companion), lambda: device_write(companion)],
                                         "a device access of the companion")
            for (send, reply) in ((device_read, replies[0]), (device_write, replies[1])):
                send(station)
                if self.vortex_wait_on(station, reply, 5) is None:
                    raise NotAchievedException("no %s to the station" % reply)

            self.start_subtest("GPS_INPUT")
            fixes = []

            def gps_hook(conn, m):
                if m.get_type() == "GPS2_RAW" and m.fix_type >= 3:
                    fixes.append(m)
            self.install_message_hook_context(gps_hook)

            def gps_input(conn, seconds):
                """a position 1 km to the north, at 5 Hz. True if the vehicle uses it"""
                del fixes[:]
                tstart = self.get_sim_time()
                while self.get_sim_time() - tstart < seconds and not fixes:
                    conn.mav.gps_input_send(0, 1, 0, 0, 0, 3, int((here.lat + 0.01) * 1e7), int(here.lng * 1e7),
                                            here.alt, 1, 1, 0, 0, 0, 0.1, 0.1, 0.1, 15)
                    self.delay_sim_time(0.2)
                return len(fixes) > 0
            if gps_input(companion, 4):
                raise NotAchievedException("the vehicle uses the GPS position of the companion")
            if not gps_input(station, 10):
                raise NotAchievedException("the vehicle does not use the GPS position of the station")

            self.start_subtest("SYSTEM_TIME")

            def unix_time():
                return self.assert_receive_message("SYSTEM_TIME", timeout=5).time_unix_usec
            if unix_time() != 0:
                raise NotAchievedException("test error: the vehicle has a time already")
            now_us = int(time.time() * 1000000)
            companion.mav.system_time_send(now_us, 0)
            barrier(companion, "after SYSTEM_TIME")
            self.delay_sim_time(2)
            if unix_time() != 0:
                raise NotAchievedException("the companion set the time of the vehicle")
            station.mav.system_time_send(now_us, 0)
            tstart = self.get_sim_time()
            while unix_time() < now_us:
                if self.get_sim_time() - tstart > 5:
                    raise NotAchievedException("the station did not set the time of the vehicle")

            self.start_subtest("LOG_ERASE")
            count = len(self.log_list())
            if count < 2:
                raise NotAchievedException("test error: only %u logs" % count)
            companion.mav.log_erase_send(target, 1)
            barrier(companion, "after LOG_ERASE")
            # an erase of the station is complete in less time (below)
            self.delay_sim_time(10)
            if len(self.log_list()) < count:
                raise NotAchievedException("the companion erased the logs: %u of %u stay" % (len(self.log_list()), count))
            station.mav.log_erase_send(target, 1)
            tstart = self.get_sim_time()
            while len(self.log_list()) >= count:
                if self.get_sim_time() - tstart > 60:
                    raise NotAchievedException("the station did not erase the logs")
                self.delay_sim_time(1)
        finally:
            self.vortex_access_close(companion, station)

    # ---- missions ----

    def vortex_access_mission(self):
        '''the content of the mission in the vehicle but home'''
        return [(m.seq, m.command, m.param1, m.param2, m.param3, m.param4, m.x, m.y, round(m.z, 2))
                for m in self.download_using_mission_protocol(MISSION)[1:]]

    def vortex_access_items(self, commands):
        '''mission items for vortex_mission_upload_result(): home, then
        (command, north, east, alt) with zero parameters'''
        home = self.home_position_as_mav_location()
        RELATIVE = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        items = [(mavutil.mavlink.MAV_FRAME_GLOBAL_INT, mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0,
                  int(home.lat * 1e7), int(home.lng * 1e7), home.alt)]
        for (command, north, east, alt) in commands:
            (x, y) = (0, 0)
            if north != 0 or east != 0:
                loc = self.offset_location_ne(home, north, east)
                (x, y) = (int(loc.lat * 1e7), int(loc.lng * 1e7))
            items.append((RELATIVE, command, 0, 0, 0, 0, x, y, alt))
        return items

    def vortex_access_upload(self, conn, items):
        '''upload items on conn; return the result. The positive control at
        the end also reads each other answer of the upload'''
        result = self.vortex_mission_upload_result(conn, MISSION, items)
        self.vortex_assert_answers(conn, "after a mission upload")
        return result

    def VortexAccessMissionItems(self):
        '''F-18 (R3): the mission items that the companion can write are exactly the permitted list. An upload with an item
        of each other command of the MAVLink dialect gets DENIED, and the old mission stays. An upload with a
        permitted item has the same result as the upload of the station (positive control)'''
        mav = mavutil.mavlink
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open()
            self.wait_ready_to_arm()
            permitted = [command_id(name) for name in COMPANION_MISSION_ITEMS]

            def mission_with(command):
                return self.vortex_access_items([
                    (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                    (mav.MAV_CMD_NAV_WAYPOINT, 30, 10, 20),
                    (command, 0, 0, 0),
                ])

            self.start_subtest("each permitted item: the result of the station")
            accepted = 0
            for (name, command) in zip(COMPANION_MISSION_ITEMS, permitted):
                of_station = self.vortex_access_upload(self.mav, mission_with(command))
                of_companion = self.vortex_access_upload(companion, mission_with(command))
                if of_station != of_companion:
                    raise NotAchievedException("%s: the upload of the companion gave %s, the one of the station %s" %
                                               (name, of_companion, of_station))
                if of_companion == mav.MAV_MISSION_ACCEPTED:
                    accepted += 1
            self.progress("%u of %u permitted items are items of this vehicle" % (accepted, len(permitted)))
            if accepted < 15:
                raise NotAchievedException("only %u permitted items were accepted" % accepted)

            self.start_subtest("each other item: DENIED, and the old mission stays")
            self.upload_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 25),
                (mav.MAV_CMD_NAV_WAYPOINT, 40, 5, 25),
                (mav.MAV_CMD_NAV_WAYPOINT, 40, 50, 25),
                (mav.MAV_CMD_NAV_WAYPOINT, 0, 50, 25),
                (mav.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])
            old = self.vortex_access_mission()
            ids = [i for (i, entry) in mav.enums["MAV_CMD"].items()
                   if i not in permitted and not entry.name.endswith("ENUM_END")]
            wrong = []
            for command in sorted(ids) + [65000]:
                result = self.vortex_access_upload(companion, mission_with(command))
                count = self.vortex_download_count(companion, MISSION)
                if result != mav.MAV_MISSION_DENIED or count != len(old) + 1:
                    wrong.append("%u (result %s, then %s items)" % (command, result, count))
            if wrong:
                raise NotAchievedException("items that are not on the list: %s" % ", ".join(wrong))
            if self.vortex_access_mission() != old:
                raise NotAchievedException("a refused upload changed the mission: %s, want %s" %
                                           (self.vortex_access_mission(), old))

            self.start_subtest("the other forms of a mission write")
            target = self.sysid_thismav()
            RELATIVE = mav.MAV_FRAME_GLOBAL_RELATIVE_ALT
            # one item of the old mission, with the message of MAVLink 1
            companion.mav.mission_write_partial_list_send(target, 1, 2, 2, MISSION)
            if self.vortex_wait_on(companion, ["MISSION_REQUEST", "MISSION_REQUEST_INT"], 5) is None:
                raise NotAchievedException("the vehicle did not ask for the item of a partial list")
            companion.mav.mission_item_send(target, 1, 2, RELATIVE, mav.MAV_CMD_DO_SET_SERVO, 0, 1,
                                            9, 1900, 0, 0, 0, 0, 0, MISSION)
            m = self.vortex_wait_on(companion, "MISSION_ACK", 5)
            if m is None or m.type != mav.MAV_MISSION_DENIED:
                raise NotAchievedException("a servo item in a partial list gave %s, want DENIED" % m)
            self.vortex_assert_answers(companion, "after the partial list")
            if self.vortex_access_mission() != old:
                raise NotAchievedException("the refused partial list changed the mission")
            # the fence is the work of the operator (D-97)
            result = self.vortex_mission_upload_result(companion, mav.MAV_MISSION_TYPE_FENCE, [
                (mav.MAV_FRAME_GLOBAL_INT, mav.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, 20, 0, 0, 0, -353600000, 1491600000, 0)])
            if result != mav.MAV_MISSION_DENIED:
                raise NotAchievedException("a fence upload of the companion gave %s, want DENIED" % result)
        finally:
            self.vortex_access_close(companion, mission=True)

    def VortexAccessMissionFlight(self):
        '''F-18 (R3): while the vehicle flies a mission, the companion replaces it with permitted items and selects an
        item. The flight in AUTO continues. An upload with a refused item gets DENIED, and the mission, the item
        and the mode stay'''
        mav = mavutil.mavlink
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "AUTO_OPTIONS": 3,
            })
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 800, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 800, 300, 20),
                (mav.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])
            self.wait_current_waypoint(2, timeout=120)
            old = self.vortex_access_mission()

            self.start_subtest("a mission with a refused item: nothing changes")
            path = [
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 800, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 800, -200, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 0, -200, 20),
                (mav.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ]
            for name in ("DO_SET_SERVO", "DO_AUX_FUNCTION", "DO_PARACHUTE", "DO_FENCE_ENABLE", "DO_SET_HOME"):
                bad = path[:3] + [(command_id(name), 0, 0, 0)] + path[3:]
                result = self.vortex_access_upload(companion, self.vortex_access_items(bad))
                if result != mav.MAV_MISSION_DENIED:
                    raise NotAchievedException("a mission with %s in flight gave %s, want DENIED" % (name, result))
            if self.vortex_access_mission() != old:
                raise NotAchievedException("a refused upload in flight changed the mission")
            self.assert_mode_is("AUTO")
            self.wait_current_waypoint(2, timeout=5)

            self.start_subtest("a permitted mission replaces the old one, and the flight continues")
            result = self.vortex_access_upload(companion, self.vortex_access_items(path))
            if result != mav.MAV_MISSION_ACCEPTED:
                raise NotAchievedException("the upload in flight gave %s, want ACCEPTED" % result)
            new = self.vortex_access_mission()
            if [m[1] for m in new] != [p[0] for p in path]:
                raise NotAchievedException("the mission after the upload is %s" % new)
            self.assert_mode_is("AUTO")
            self.wait_groundspeed(3, 20, timeout=20)

            self.start_subtest("the companion selects items")
            companion.mav.mission_set_current_send(self.sysid_thismav(), 1, 3)
            self.wait_current_waypoint(3, timeout=10)
            result = self.vortex_command_result(companion, mav.MAV_CMD_DO_SET_MISSION_CURRENT, 4)
            if result != mav.MAV_RESULT_ACCEPTED:
                raise NotAchievedException("the selection of an item gave %s, want ACCEPTED" % result)
            self.wait_current_waypoint(4, timeout=10)
            self.assert_mode_is("AUTO")
        finally:
            self.vortex_access_close(companion, mission=True)

    def VortexAccessMissionFailsafe(self):
        '''F-18 (R2, R3): an RC loss flies the landing part of the mission (FS_THR_ENABLE 6, DO_LAND_START). While the
        failsafe flies it, the companion changes no mission, selects no item and no mode, and the vehicle returns. After
        the station takes the vehicle, the companion can write the mission again (positive control)

        Source: AP_ExternalControl::companion_mission_rule(): a mission with a failsafe reason belongs to the failsafe'''
        mav = mavutil.mavlink
        target = self.sysid_thismav()
        LANDING_ITEM = 4     # the item after DO_LAND_START
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "AUTO_OPTIONS": 3,
                "FS_THR_ENABLE": 6,
                "FS_OPTIONS": 0,
            })
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 800, 0, 20),
                (mav.MAV_CMD_DO_LAND_START, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 30, 0, 20),
                (mav.MAV_CMD_NAV_LAND, 0, 0, 0),
            ])
            self.wait_distance_to_home(300, 500, timeout=120)
            old = self.vortex_access_mission()
            new = self.vortex_access_items([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 900, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 900, 100, 20),
            ])
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("AUTO_RTL", timeout=10)
            self.wait_current_waypoint(LANDING_ITEM, timeout=10)
            distance = self.distance_to_home()

            self.start_subtest("the failsafe flies the mission: the companion does not change it")
            result = self.vortex_access_upload(companion, new)
            if result != mav.MAV_MISSION_DENIED:
                raise NotAchievedException("an upload in the failsafe mission gave %s, want DENIED" % result)
            companion.mav.mission_clear_all_send(target, 1, MISSION)
            m = self.vortex_wait_on(companion, "MISSION_ACK", 5)
            if m is None or m.type != mav.MAV_MISSION_DENIED:
                raise NotAchievedException("a clear in the failsafe mission gave %s, want DENIED" % m)
            companion.mav.mission_set_current_send(target, 1, 2)
            for (name, value) in (("DO_SET_MISSION_CURRENT", 2), ("DO_JUMP_TAG", 1)):
                result = self.vortex_command_result(companion, command_id(name), value)
                if result != mav.MAV_RESULT_DENIED:
                    raise NotAchievedException("%s in the failsafe mission gave %s, want DENIED" % (name, result))
            self.vortex_access_assert_modes_refused(companion, self.vortex_access_safety_modes() + ["GUIDED", "AUTO"],
                                                    "in the failsafe mission")
            if self.vortex_access_mission() != old:
                raise NotAchievedException("the companion changed the mission of the failsafe")
            self.assert_current_waypoint(LANDING_ITEM)
            self.vortex_access_wait_returns(distance, mode="AUTO_RTL")

            self.start_subtest("positive control: the station has the vehicle, the companion writes the mission")
            self.set_parameter("SIM_RC_FAIL", 0)
            self.set_rc(3, 1500)
            self.change_mode("LOITER")
            result = self.vortex_access_upload(companion, new)
            if result != mav.MAV_MISSION_ACCEPTED:
                raise NotAchievedException("the upload in LOITER gave %s, want ACCEPTED" % result)
            # vortex_access_mission() has no home: the first item of new
            got = [(command, x, y, z) for (_, command, _, _, _, _, x, y, z) in self.vortex_access_mission()]
            want = [(command, x, y, z) for (_, command, _, _, _, _, x, y, z) in new[1:]]
            if got != want:
                raise NotAchievedException("the vehicle does not have the new mission: %s, want %s" % (got, want))
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_access_close(companion, mission=True)

    def vortex_access_watch_return(self, what, requests):
        '''the vehicle is in RTL. At each distance from home of requests, (distance, function), call the function. The
        vehicle must come nearer to home all the time, land at home and disarm'''
        self.poll_home_position()
        nearest = self.distance_to_home(use_cached_home=True)
        self.progress("%s: the return starts %.0f m from home" % (what, nearest))
        requests = list(requests)
        tstart = self.get_sim_time()
        while self.armed(cached=True):
            distance = self.distance_to_home(use_cached_home=True)
            # the target of the refused start is far on the other side. A
            # vehicle that returns does not go back: 5 m is the noise
            if distance > nearest + 5:
                raise NotAchievedException("%s: the vehicle left its path to home: %.0f m, then %.0f m from home" %
                                           (what, nearest, distance))
            nearest = min(nearest, distance)
            if not self.mode_is("RTL", cached=True):
                raise NotAchievedException("%s: the mode is not RTL but %u" % (what, self.get_mode(cached=True)))
            if requests and distance < requests[0][0]:
                (_, request) = requests.pop(0)
                request()
            if self.get_sim_time_cached() - tstart > 240:
                raise NotAchievedException("%s: the vehicle did not land" % what)
        if requests:
            raise NotAchievedException("test error: %u requests were not sent" % len(requests))
        distance = self.distance_to_home(use_cached_home=True)
        if distance > 5:
            raise NotAchievedException("%s: the vehicle landed %.1f m from home" % (what, distance))

    def VortexAccessMissionRestart(self):
        '''F-18 (R2): DO_SET_MISSION_CURRENT with "reset mission" (param2 1) changes no flight that is not a mission. In
        the RTL of an RC loss the companion sends it, and in the RTL of the pilot the station sends it, as COMMAND_LONG
        and COMMAND_INT. The item is 500 m away on the other side. The vehicle continues to home, lands there and
        disarms: the test measures the path, because the mode also stays RTL when the target changes. In AUTO, after
        the mission completed, the same command starts the mission again (positive control)

        Source: handle_command_do_set_mission_current() (GCS_Common.cpp). The item started in each mode before, and an
        item that starts writes the target of the waypoint controller, which RTL uses also'''
        mav = mavutil.mavlink
        COMPLETE = 5    # MISSION_STATE_COMPLETE
        FAR_ITEM = 2
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "AUTO_OPTIONS": 3,
                "FS_THR_ENABLE": 1,
                "FS_OPTIONS": 0,
            })
            self.set_rc(5, 1800)
            self.wait_ready_to_arm()
            self.upload_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 500, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 500, 100, 20),
            ])

            def restart(conn, form, item):
                values = (item, 1, 0, 0, 0, 0, 0)
                result = self.vortex_access_results(conn, form, [(mav.MAV_CMD_DO_SET_MISSION_CURRENT, values, False)])[0]
                # the item is selected, so the command did its work
                if result != mav.MAV_RESULT_ACCEPTED:
                    raise NotAchievedException("DO_SET_MISSION_CURRENT %u with a reset, as COMMAND_%s, gave %s" %
                                               (item, form, result))
                self.wait_current_waypoint(item, timeout=5)

            def requests(conn):
                return ((150, lambda: restart(conn, "LONG", FAR_ITEM)), (90, lambda: restart(conn, "INT", FAR_ITEM)))

            self.start_subtest("the companion, in the RTL of an RC loss")
            self.vortex_fault_fly_away(20, 200)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=10)
            self.vortex_access_watch_return("the companion", requests(companion))
            self.set_parameter("SIM_RC_FAIL", 0)

            self.start_subtest("the station, in the RTL of the pilot")
            self.vortex_fault_fly_away(20, 200)
            self.set_rc(5, 1425)        # FLTMODE3 is RTL
            self.wait_mode("RTL", timeout=10)
            self.vortex_access_watch_return("the station", requests(self.mav))
            self.set_rc(5, 1800)

            self.start_subtest("positive control: in AUTO, after the end of the mission, the command starts it again")
            self.set_rc(3, 1000)
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 60, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 60, 60, 20),
            ])

            def wait_complete():
                tstart = self.get_sim_time()
                while self.assert_receive_message("MISSION_CURRENT", timeout=5).mission_state != COMPLETE:
                    if self.get_sim_time() - tstart > 120:
                        raise NotAchievedException("the mission did not complete")
            wait_complete()
            first = self.offset_location_ne(self.home_position_as_mav_location(), 60, 0)
            if self.get_distance(self.mav.location(), first) < 50:
                raise NotAchievedException("test error: the vehicle is not at the last item")
            restart(companion, "LONG", 2)
            tstart = self.get_sim_time()
            while self.get_distance(self.mav.location(), first) > 5:
                if self.get_sim_time() - tstart > 60:
                    raise NotAchievedException("the vehicle did not fly to the item again")
            wait_complete()
            self.assert_mode_is("AUTO")
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.set_rc(5, 1800)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion, mission=True)

    def VortexAccessUploadStation(self):
        '''F-18 (R3, R4): the station has the higher rank for a mission upload. The companion starts an upload and sends no
        item. The station then uploads or clears at once: ACCEPTED, the companion gets MISSION_ACK "operation cancelled",
        and the vehicle has the mission of the station. The other way, a companion that starts an upload or a clear
        while the station uploads gets DENIED, also with the ids of the station (M-19), and the upload of the
        station completes

        Source: station_takes_upload() and companion_upload_refused() (GCS_Common.cpp). An upload with no item ends by
        itself after 8 s, so each check has a limit of 6 s of vehicle time'''
        mav = mavutil.mavlink
        target = self.sysid_thismav()
        CANCELLED = mav.MAV_MISSION_OPERATION_CANCELLED
        DENIED = mav.MAV_MISSION_DENIED
        self.context_push()
        companion = None
        acks = []

        def hook(conn, m):
            if m.get_type() == "MISSION_ACK":
                acks.append(m.type)
        try:
            companion = self.vortex_access_open()
            self.wait_ready_to_arm()
            companion.message_hooks.append(hook)

            def wait_acks(want, what):
                tstart = self.get_sim_time()
                while acks != want:
                    if self.get_sim_time() - tstart > 5:
                        raise NotAchievedException("%s: the companion got the acknowledgements %s, want %s" %
                                                   (what, acks, want))
                    self.vortex_drain(companion)

            def path(north):
                return self.vortex_mission_items([(north, 0), (north, 100), (0, 100)])

            def companion_starts():
                self.vortex_drain(companion)
                del acks[:]
                companion.mav.mission_count_send(target, 1, 5, MISSION)
                if self.vortex_wait_on(companion, ["MISSION_REQUEST", "MISSION_REQUEST_INT"], 5) is None:
                    raise NotAchievedException("the vehicle did not ask the companion for an item")
                return self.get_sim_time()

            def assert_no_timeout(start):
                took = self.get_sim_time() - start
                if took > 6:
                    raise NotAchievedException("test error: %.1f s after the start, the upload can have ended by itself" %
                                               took)

            self.start_subtest("the station uploads while the companion holds an upload open")
            of_station = path(200)
            start = companion_starts()
            result = self.vortex_mission_send(of_station)
            if result != mav.MAV_MISSION_ACCEPTED:
                raise NotAchievedException("the upload of the station gave %s, want ACCEPTED" % result)
            assert_no_timeout(start)
            wait_acks([CANCELLED], "after the upload of the station")
            self.vortex_mission_assert_stored(self.vortex_mission_content(of_station), "after the upload of the station")

            self.progress("an item of the cancelled upload changes nothing")
            del acks[:]
            (frame, command, p1, p2, p3, p4, x, y, z) = self.vortex_access_items([(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 33)])[1]
            companion.mav.mission_item_int_send(target, 1, 0, frame, command, 0, 1, p1, p2, p3, p4, x, y, z, MISSION)
            wait_acks([mav.MAV_MISSION_ERROR], "after a late item")
            self.vortex_mission_assert_stored(self.vortex_mission_content(of_station), "after a late item")

            self.start_subtest("the station clears the mission while the companion holds an upload open")
            start = companion_starts()
            self.drain_mav()
            self.mav.mav.mission_clear_all_send(target, 1, MISSION)
            m = self.assert_receive_message("MISSION_ACK", timeout=5)
            if m.type != mav.MAV_MISSION_ACCEPTED:
                raise NotAchievedException("the clear of the station gave %s, want ACCEPTED" % m)
            assert_no_timeout(start)
            wait_acks([CANCELLED], "after the clear of the station")
            count = self.vortex_download_count(self.mav, MISSION)
            # some versions keep home as the item 0
            if count is None or count > 1:
                raise NotAchievedException("the mission has %s items after the clear" % count)

            self.start_subtest("the companion does not stop an upload of the station")
            of_station = path(-200)
            if self.vortex_mission_send(of_station, stop_at=2) is not None:
                raise NotAchievedException("test error: the upload of the station ended")
            own_ids = (companion.mav.srcSystem, companion.mav.srcComponent)
            try:
                for ids in (own_ids, (self.mav.mav.srcSystem, self.mav.mav.srcComponent)):
                    (companion.mav.srcSystem, companion.mav.srcComponent) = ids
                    del acks[:]
                    companion.mav.mission_count_send(target, 1, 3, MISSION)
                    wait_acks([DENIED], "a count of the companion with the ids %s" % str(ids))
                    companion.mav.mission_clear_all_send(target, 1, MISSION)
                    wait_acks([DENIED, DENIED], "a clear of the companion with the ids %s" % str(ids))
            finally:
                (companion.mav.srcSystem, companion.mav.srcComponent) = own_ids
            result = self.vortex_mission_send(of_station, start=False)
            if result != mav.MAV_MISSION_ACCEPTED:
                raise NotAchievedException("the upload of the station gave %s, want ACCEPTED" % result)
            self.vortex_mission_assert_stored(self.vortex_mission_content(of_station), "after the two attempts")

            self.start_subtest("positive control: with no other upload the companion uploads")
            result = self.vortex_access_upload(companion, self.vortex_access_items([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 50, 0, 20),
            ]))
            if result != mav.MAV_MISSION_ACCEPTED:
                raise NotAchievedException("the upload of the companion gave %s, want ACCEPTED" % result)
        finally:
            self.vortex_access_close(companion, mission=True)

    # ---- modes ----

    def vortex_access_assert_ground_modes(self, companion, accepted, last_mode):
        '''R2, disarmed: each mode number that is not a safety mode or GUIDED is refused, the modes of accepted are
        accepted, and the present mode is refused'''
        numbers = [self.get_mode_from_mode_mapping(mode) for mode in self.vortex_access_ground_modes()]
        if self.armed():
            raise NotAchievedException("test error: the vehicle is armed")
        self.vortex_access_assert_modes_refused(
            companion, [n for n in range(0, last_mode + 1) if n not in numbers], "disarmed", commands=())
        for mode in accepted:
            self.vortex_access_assert_mode_accepted(companion, mode, "disarmed")
        self.vortex_access_assert_modes_refused(companion, [accepted[-1]], "disarmed, the present mode", commands=())
        if self.armed():
            raise NotAchievedException("a mode selection armed the vehicle")

    def vortex_access_ground_modes(self):
        return self.vortex_access_safety_modes() + ["GUIDED"]

    def VortexAccessModesGround(self):
        '''F-19 (R2): on the ground the companion selects only a safety mode or GUIDED, over MAVLink. In a GUIDED that the
        companion selected, the sticks, an RC switch and an aux function do not arm. The station arms. After a mode
        selection of the pilot the sticks arm. In a GUIDED of the station the sticks arm (positive control)'''
        ARM_CHANNEL = 10
        REFUSAL = "Companion selected GUIDED"
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "RC%u_OPTION" % ARM_CHANNEL: AUX_ARM_DISARM,
                # bit 0: the pilot can arm in GUIDED. Only the owner of
                # the mode then decides
                "GUID_OPTIONS": 1,
            })
            self.set_rc(ARM_CHANNEL, 1000)
            self.wait_ready_to_arm()

            self.start_subtest("each other mode is refused")
            self.change_mode("STABILIZE")
            self.vortex_access_assert_ground_modes(companion, ("LOITER", "BRAKE", "RTL", "LAND", "GUIDED"), 29)

            self.start_subtest("the pilot does not arm in the GUIDED of the companion")
            self.zero_throttle()
            self.vortex_assert_arm_refused("the sticks", self.vortex_stick_arm_attempt, REFUSAL)
            self.vortex_assert_arm_refused("the RC switch", lambda: self.set_rc(ARM_CHANNEL, 2000), REFUSAL)
            self.set_rc(ARM_CHANNEL, 1000)
            self.vortex_assert_arm_refused("the aux function", lambda: self.vortex_try_aux_function_arm(AUX_ARM_DISARM),
                                           REFUSAL)

            self.start_subtest("the station arms in the GUIDED of the companion")
            self.arm_vehicle()
            self.assert_mode_is("GUIDED")
            self.disarm_vehicle()

            self.start_subtest("after a mode selection of the pilot the sticks arm")
            # FLTMODE5 is LOITER
            self.set_rc(5, 1650)
            self.wait_mode("LOITER", timeout=5)
            self.arm_motors_with_rc_input()
            self.disarm_vehicle()

            self.start_subtest("positive control: the sticks and the switch arm in the GUIDED of the station")
            self.change_mode("GUIDED")
            self.arm_motors_with_rc_input()
            self.disarm_vehicle()
            self.arm_motors_with_switch(ARM_CHANNEL)
            self.disarm_vehicle()
        finally:
            self.set_rc(ARM_CHANNEL, 1000)
            self.set_rc(5, 1800)
            self.vortex_access_close(companion)

    def VortexAccessModesFlight(self):
        '''F-19 (R2): in flight the companion selects a safety mode in GUIDED, and a different safety mode from its own
        one, over MAVLink. It selects no safety mode in a LOITER of the station or of the pilot, and no other mode at
        any time. A safety mode from before the arm is not its own mode'''
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open()
            safety = self.vortex_access_safety_modes()
            numbers = [self.get_mode_from_mode_mapping(mode) for mode in safety]

            self.start_subtest("in GUIDED: each mode but a safety mode is refused")
            self.takeoff(20, mode="GUIDED")
            self.hover()
            self.vortex_access_assert_modes_refused(companion, [n for n in range(0, 30) if n not in numbers],
                                                    "in GUIDED", commands=())

            self.start_subtest("in GUIDED a safety mode is accepted, and from its own mode the next one")
            for mode in ("LOITER", "RTL", "BRAKE", "LAND", "LOITER"):
                self.vortex_access_assert_mode_accepted(companion, mode, "in GUIDED or in an own mode")
            self.vortex_access_assert_modes_refused(companion, ["GUIDED", "AUTO"], "in the LOITER of the companion",
                                                    commands=())
            self.progress("the message SET_MODE has the same rule")
            companion.mav.set_mode_send(self.sysid_thismav(), mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                        self.get_mode_from_mode_mapping("RTL"))
            self.wait_mode("RTL", timeout=5)

            self.start_subtest("in a LOITER of the station each mode is refused")
            self.change_mode("LOITER")
            self.vortex_access_assert_modes_refused(companion, safety + ["GUIDED", "AUTO"], "in the LOITER of the station")

            self.start_subtest("in a LOITER of the pilot each mode is refused")
            self.change_mode("GUIDED")
            self.set_rc(5, 1650)        # FLTMODE5 is LOITER
            self.wait_mode("LOITER", timeout=5)
            self.vortex_access_assert_modes_refused(companion, safety + ["GUIDED", "AUTO"], "in the LOITER of the pilot")
            self.disarm_vehicle(force=True)
            self.set_rc(5, 1800)
            self.set_rc(3, 1000)
            companion.close()
            companion = None
            self.reboot_sitl()

            self.start_subtest("a LOITER of the companion from before the arm belongs to the station that armed in it")
            companion = self.vortex_link(5763)
            self.change_mode("STABILIZE")
            self.wait_ready_to_arm()
            self.vortex_access_assert_mode_accepted(companion, "LOITER", "disarmed")
            self.takeoff_in_present_mode(10)
            self.vortex_access_assert_modes_refused(companion, safety, "in the LOITER from before the arm")
        finally:
            self.set_rc(5, 1800)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def takeoff_in_present_mode(self, alt):
        '''the station arms, and the sticks take the vehicle to alt m. No mode change'''
        self.zero_throttle()
        self.arm_vehicle()
        self.set_rc(3, 1700)
        self.wait_altitude(alt - 1, alt + 5, relative=True, timeout=60)
        self.hover()

    def vortex_access_wait_returns(self, start, distance=10, timeout=60, mode="RTL"):
        '''the vehicle comes nearer to home in mode: distance m less than start'''
        tstart = self.get_sim_time()
        while self.distance_to_home() > start - distance:
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("the vehicle does not return: %.1f m, then %.1f m from home" %
                                           (start, self.distance_to_home()))
        self.assert_mode_is(mode)

    def vortex_access_wait_descends(self, start, timeout=20):
        '''the vehicle lands: 2 m less altitude than start. LAND descends with 0.5 m/s or more'''
        tstart = self.get_sim_time()
        while self.get_altitude(relative=True) > start - 2:
            if self.get_sim_time() - tstart > timeout:
                raise NotAchievedException("the vehicle does not land: %.1f m, then %.1f m" %
                                           (start, self.get_altitude(relative=True)))
        self.assert_mode_is("LAND")

    def VortexAccessModesFailsafe(self):
        '''F-19 (R2): the companion does not stop a failsafe. RC loss (RTL), a low battery (RTL), a critical battery (LAND)
        and a fence breach (RTL): LOITER, BRAKE, RTL, LAND, SMART_RTL, GUIDED and AUTO of the companion get DENIED, and
        the action continues. The same is true when the failsafe starts in a LOITER of the companion'''
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        clear = {"SIM_RC_FAIL": 0, "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V, "FENCE_ENABLE": 0}
        modes = self.vortex_access_safety_modes() + ["GUIDED", "AUTO"]
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(self.vortex_fault_battery_params())
            parameters.update({
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
                "FENCE_ACTION": 1,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 250,
                "AVOID_ENABLE": 0,
            })
            companion = self.vortex_access_open(parameters)

            def start(own_mode, alt=20):
                self.vortex_fault_fly_away(alt, 300)
                if own_mode:
                    # positive control: before the failsafe the companion selects a mode
                    self.vortex_access_assert_mode_accepted(companion, "LOITER", "before the failsafe")
                self.vortex_fault_mark()

            def end():
                """a new flight needs a clean vehicle. The link of the companion starts again after the reboot"""
                companion.close()
                self.vortex_fault_end_flight(clear)
                link = self.vortex_link(5763)
                link.wait_heartbeat(timeout=10)
                return link

            for own_mode in (False, True):
                self.start_subtest("RC loss%s" % (" in a LOITER of the companion" if own_mode else ""))
                start(own_mode)
                self.set_parameter("SIM_RC_FAIL", 1)
                self.vortex_fault_wait_text("Radio Failsafe", 20)
                self.wait_mode("RTL", timeout=10)
                distance = self.distance_to_home()
                self.vortex_access_assert_modes_refused(companion, modes, "in the RTL of the RC loss")
                self.vortex_access_wait_returns(distance)
                companion = end()

            self.start_subtest("a low battery, then a critical battery")
            # from 60 m the landing takes about 50 s: the checks end before it
            start(True, alt=60)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V)
            self.vortex_fault_wait_text("Battery Failsafe", 40)
            self.wait_mode("RTL", timeout=10)
            distance = self.distance_to_home()
            self.vortex_access_assert_modes_refused(companion, modes, "in the RTL of the low battery")
            self.vortex_access_wait_returns(distance)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery 1 is critical", 40)
            self.wait_mode("LAND", timeout=10)
            alt = self.get_altitude(relative=True)
            self.vortex_access_assert_modes_refused(companion, modes, "in the LAND of the critical battery")
            self.vortex_access_wait_descends(alt)
            companion = end()

            self.start_subtest("a fence breach")
            start(False)
            # the vehicle is 300 m from home: 50 m outside the circle. At
            # more than 100 m the action is LAND (AC_FENCE_GIVE_UP_DISTANCE)
            self.set_parameter("FENCE_ENABLE", 1)
            self.wait_mode("RTL", timeout=10)
            distance = self.distance_to_home()
            self.vortex_access_assert_modes_refused(companion, modes, "in the RTL of the fence")
            self.vortex_access_wait_returns(distance)
        finally:
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    # ---- update lock and cut-off (a build with DDS) ----

    def vortex_access_need_dds(self):
        if not self.vortex_parameter_exists("DDS_UPD_LOCK"):
            raise NotAchievedException("this test needs a build with DDS: use --waf-configure-args=--enable-DDS")

    def VortexAccessUpdateLockSources(self):
        '''S-150: while the update lease is above 0 no source starts a motor: the station, a forced arm, the sticks, an RC
        switch, an aux function, a Lua script, the motor test, the turtle mode, the motor compass calibration, and an
        ESC calibration that was requested before a reboot. After the lease each source of an arm, the motor test, the
        turtle mode and the motor compass calibration operate (positive control). A lease of the station that starts
        in the motor compass calibration ends it. This test needs a build with DDS'''
        mav = mavutil.mavlink
        self.vortex_access_need_dds()
        ARM_CHANNEL = 10
        REFUSAL = "Update in progress"
        # the script tries one arm each time that SCR_USER1 becomes 1. It saves the 0: with only set() the 1 of the station
        # stays in the storage, and the script then tries an arm in the start of the vehicle after the power cycle
        script = """
local request = Parameter('SCR_USER1')
local function update()
    if request:get() == 1 then
        request:set_and_save(0)
        arming:arm()
        gcs:send_text(6, "vx arm script done")
    end
    return update, 100
end
return update, 1000
"""
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            self.install_script_content_context("vx_arm.lua", script)
            companion = self.vortex_access_open({
                "RC%u_OPTION" % ARM_CHANNEL: AUX_ARM_DISARM,
                "SCR_ENABLE": 1,
                "SERVO_DSHOT_ESC": 0,
                "DISARM_DELAY": 0,
            })
            self.set_rc(ARM_CHANNEL, 1000)
            self.zero_throttle()
            self.change_mode("STABILIZE")
            self.wait_ready_to_arm()

            def arm_command(force):
                return lambda: self.send_cmd(mav.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=force)

            def script_arm():
                self.context_clear_collection("STATUSTEXT")
                # one message, and no read of the value: the script sets it back to 0 at once, and set_parameter() then
                # sends it again and again
                self.send_set_parameter("SCR_USER1", 1)
                self.wait_statustext("vx arm script done", timeout=20, check_context=True)
            sources = (
                ("the station", arm_command(0)),
                ("the forced arm", arm_command(FORCE_ARM)),
                ("the sticks", self.vortex_stick_arm_attempt),
                ("the RC switch", lambda: self.set_rc(ARM_CHANNEL, 2000)),
                ("the aux function", lambda: self.vortex_try_aux_function_arm(AUX_ARM_DISARM)),
                ("the script", script_arm),
            )

            def motor_test():
                """return the result, and the largest output of the motors in the next 2 s"""
                result = self.vortex_command_result(self.mav, mav.MAV_CMD_DO_MOTOR_TEST, 1, 0, 20, 1, 1)
                return (result, self.vortex_access_largest_output(range(1, 5), 2))

            def compassmot():
                """start the motor compass calibration, return the result. The throttle stays at zero: the motors have their
                lowest output. A COMMAND_ACK of the station ends the calibration"""
                self.context_clear_collection("STATUSTEXT")
                return self.vortex_command_result(self.mav, mav.MAV_CMD_PREFLIGHT_CALIBRATION, 0, 0, 0, 0, 0, 1, 0)

            idle = self.vortex_access_largest_output(range(1, 5), 1)
            self.start_subtest("in the lease no source starts a motor")
            # a value above the limit becomes 1800
            self.vortex_write_update_lock(companion, 3600)
            for (what, attempt) in sources:
                self.progress("in the lease: %s" % what)
                self.vortex_assert_arm_refused(what, attempt, REFUSAL)
            self.set_rc(ARM_CHANNEL, 1000)
            self.context_clear_collection("STATUSTEXT")
            (result, largest) = motor_test()
            if result != mav.MAV_RESULT_FAILED or largest > idle:
                raise NotAchievedException("the motor test in the lease: result %s, output %u (idle %u)" %
                                           (result, largest, idle))
            self.wait_statustext("Motor Test: Update in progress", timeout=5, check_context=True)
            # the turtle mode needs a DShot ESC type
            self.set_parameter("SERVO_DSHOT_ESC", 1)
            try:
                self.change_mode("TURTLE", timeout=5)
                raise NotAchievedException("the turtle mode started in the lease")
            except WaitModeTimeout:
                pass
            self.wait_statustext("Turtle Mode: Update in progress", timeout=5, check_context=True)
            self.assert_mode_is("STABILIZE")
            result = compassmot()
            if result != mav.MAV_RESULT_TEMPORARILY_REJECTED:
                self.mav.mav.command_ack_send(0, 1)
                raise NotAchievedException("the motor compass calibration in the lease: result %s" % result)
            self.wait_statustext("Update in progress", timeout=5, check_context=True)
            largest = self.vortex_access_largest_output(range(1, 5), 1)
            if largest > idle or self.armed():
                raise NotAchievedException("the motor compass calibration in the lease: output %u (idle %u)" % (largest, idle))

            self.start_subtest("positive control: after the lease each source starts the motors")
            self.vortex_write_update_lock(companion, 0)
            self.wait_ready_to_arm()
            for (what, attempt) in sources:
                self.progress("after the lease: %s" % what)
                self.wait_ready_to_arm()
                attempt()
                self.wait_armed()
                self.disarm_vehicle()
            self.set_rc(ARM_CHANNEL, 1000)
            (result, largest) = motor_test()
            if result != mav.MAV_RESULT_ACCEPTED or largest <= idle:
                raise NotAchievedException("the motor test after the lease: result %s, output %u (idle %u)" %
                                           (result, largest, idle))
            self.wait_disarmed()
            # the turtle mode needs each stick at its trim. A throttle that
            # is not at its trim then starts the motors
            self.set_rc(3, 1500)
            self.change_mode("TURTLE", timeout=10)
            self.change_mode("STABILIZE")
            self.zero_throttle()
            self.set_parameter("SERVO_DSHOT_ESC", 0)

            self.start_subtest("a lease that starts in the motor compass calibration ends it")
            result = compassmot()
            if result != mav.MAV_RESULT_ACCEPTED:
                raise NotAchievedException("the motor compass calibration after the lease: result %s" % result)
            self.wait_statustext("Starting calibration", timeout=5, check_context=True)
            # it sends this message only while it operates
            self.assert_receive_message("COMPASSMOT_STATUS", timeout=5)
            try:
                # the vehicle is armed in this calibration, thus only the
                # station can write a lease above 0 (VortexAccessLeaseInFlight)
                self.vortex_write_update_lock(self.mav, 1800)
                # the throttle stayed at zero: the calibration has no result
                self.wait_statustext("Failed", timeout=5, check_context=True)
            except Exception:
                self.mav.mav.command_ack_send(0, 1)
                raise
            self.wait_disarmed()

            self.start_subtest("a saved lease stops the ESC calibration of the next boot")
            # 3 is the automatic calibration: full throttle with no pilot.
            # Copter refuses a reboot command with this value, thus only a
            # power cycle starts the calibration. With no lock the vehicle
            # stays in the calibration and this test does not get its
            # messages. The text of the refusal can come before the
            # autotest listens: no check of it. No lease before had this
            # value: an answer to a write before this one does not count
            self.vortex_write_update_lock(companion, 1200)
            before = self.vortex_access_saved_int8(3)
            self.set_parameter("ESC_CALIBRATION", 3)
            # a power cycle does not wait for the save of a parameter. With
            # no saved request the next boot has nothing to refuse
            tstart = self.get_sim_time()
            while not self.vortex_access_saved_int8(3) - before:
                if self.get_sim_time() - tstart > 10:
                    raise NotAchievedException("the vehicle did not save ESC_CALIBRATION 3")
            self.start_subtest("the station cannot reboot into the ESC calibration")
            result = self.vortex_command_result(self.mav, mav.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1)
            if result != mav.MAV_RESULT_FAILED:
                raise NotAchievedException("the reboot with ESC_CALIBRATION 3: result %s" % result)
            self.start_subtest("a power cycle with a saved lease: no calibration")
            companion.close()
            companion = None
            self.customise_SITL_commandline([])
            largest = self.vortex_access_largest_output(range(1, 5), 5)
            if largest > idle:
                raise NotAchievedException("a motor output is %u after the boot (idle %u)" % (largest, idle))
            self.assert_parameter_value("ESC_CALIBRATION", 0)
            lease = self.get_parameter("DDS_UPD_LOCK")
            if lease <= 0:
                raise NotAchievedException("test error: the lease after the power cycle is %s, thus it was not saved" % lease)
        finally:
            self.set_rc(ARM_CHANNEL, 1000)
            self.set_parameter("DDS_UPD_LOCK", 0)
            self.set_parameter("ESC_CALIBRATION", 0)
            self.vortex_access_close(companion)

    def vortex_access_station_lease(self, seconds):
        '''the station writes an update lease. The wait ends when the lease counts down: the vehicle then saw the write
        and asked for its save (AP_ExternalControl::update_lock_update())'''
        self.vortex_write_update_lock(self.mav, seconds)
        tstart = self.get_sim_time()
        while not 0 < self.get_parameter("DDS_UPD_LOCK", verbose=False) < seconds:
            if self.get_sim_time() - tstart > 10:
                raise NotAchievedException("the lease of %u s does not count down" % seconds)

    def VortexAccessLeaseInFlight(self):
        '''S-150, R1: the companion starts an update lease only while the vehicle is disarmed. In flight each value that is
        not 0 is refused over MAVLink: PARAM_ERROR, and the lease stays 0. In flight the companion ends a lease of the
        station with the value 0. After the landing the vehicle arms again. While it is disarmed the companion starts a
        lease, and that lease stops the arm (positive control). This test needs a build with DDS'''
        mav = mavutil.mavlink
        self.vortex_access_need_dds()
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            companion = self.vortex_access_open({
                "DDS_UPD_LOCK": 0,
            })
            self.takeoff(10, mode="LOITER")

            self.start_subtest("in flight: each lease of the companion is refused")
            errors = []

            def hook(conn, m):
                if m.get_type() == "PARAM_ERROR" and m.param_id == "DDS_UPD_LOCK":
                    errors.append(m.error)
            companion.message_hooks.append(hook)
            try:
                # a value below 0 is not a request to end the lease
                for value in (600, 1, 0.5, -5):
                    del errors[:]
                    self.vortex_assert_param_write_refused(companion, "DDS_UPD_LOCK", value, "a lease in flight")
                    # the vehicle sends PARAM_ERROR before the PARAM_VALUE of a refused write
                    if errors != [mav.MAV_PARAM_ERROR_PERMISSION_DENIED]:
                        raise NotAchievedException("the lease %s in flight gave the errors %s, want PERMISSION_DENIED" %
                                                   (value, errors))
            finally:
                companion.message_hooks.remove(hook)

            self.start_subtest("in flight: the value 0 of the companion ends a lease")
            # the station can write a lease at all times
            self.vortex_access_station_lease(600)
            self.context_clear_collection("STATUSTEXT")
            self.vortex_write_update_lock(companion, 0)
            self.wait_statustext("Update lock cleared", timeout=5, check_context=True)
            self.assert_parameter_value("DDS_UPD_LOCK", 0)
            if not self.armed():
                raise NotAchievedException("a write of the lease disarmed the vehicle in flight")

            self.start_subtest("after the landing the vehicle arms again")
            self.land_and_disarm()
            self.zero_throttle()
            self.change_mode("STABILIZE")
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle()

            self.start_subtest("positive control: the companion starts a lease while the vehicle is disarmed")
            self.vortex_write_update_lock(companion, 600)
            self.vortex_assert_arm_refused("the station in the lease",
                                           lambda: self.send_cmd(mav.MAV_CMD_COMPONENT_ARM_DISARM, p1=1),
                                           "Update in progress")
            self.vortex_write_update_lock(companion, 0)
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle()
        finally:
            self.set_parameter("DDS_UPD_LOCK", 0)
            self.vortex_access_close(companion)

    def VortexAccessLeaseWatchdog(self):
        '''S-150: a watchdog reset of an armed vehicle clears a saved update lease at the boot: the text "Update lock
        cleared" comes, the lease is 0, and the forced arm of the station starts the motors. A watchdog reset of a
        disarmed vehicle keeps the lease, and the same forced arm is refused (control). This test needs a build with DDS

        SITL makes a watchdog reset with SIGALRM: the process starts again and reads the persistent data, which has the
        armed state. The physics also starts again, with the vehicle on the ground at its start position. Thus this test
        does not show an arm of a vehicle that falls. The normal arm is not possible on a Copter: the watchdog reset is an
        internal error, and only Plane has a bypass of the pre-arm checks (AP_Arming_Plane.cpp). The test shows that the
        lease is not a cause of that refusal'''
        mav = mavutil.mavlink
        self.vortex_access_need_dds()
        if self.gdb or self.valgrind or self.callgrind:
            # the process of the autotest is not the process of the vehicle
            raise NotAchievedException("this test cannot run under a debugger")
        LEASE = 1800
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameters({
                "BRD_OPTIONS": 1,       # bit 0: the watchdog
                # the lock operates with no DDS (AP_DDS_Client::start())
                "DDS_ENABLE": 0,
                "DDS_UPD_LOCK": 0,
                "DISARM_DELAY": 0,
            })
            # the end of the process does not wait for the storage thread
            self.delay_sim_time(1)

            def arm_command(force):
                return lambda: self.send_cmd(mav.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=force)

            for in_flight in (False, True):
                what = "a watchdog reset in flight" if in_flight else "a watchdog reset of a disarmed vehicle"
                self.start_subtest(what)
                # a new process each time: a process that had a watchdog
                # reset keeps the mark of it, and does not save the armed
                # state again (AP_HAL::Util::set_soft_armed())
                self.customise_SITL_commandline([])
                self.zero_throttle()
                self.change_mode("STABILIZE")
                self.wait_ready_to_arm()
                idle = self.vortex_access_largest_output(range(1, 5), 1)
                if in_flight:
                    self.takeoff(10, mode="LOITER")
                self.vortex_access_station_lease(LEASE)
                # SITL saves the persistent data each 0.1 s of vehicle time,
                # and the storage thread writes a parameter in that time
                self.delay_sim_time(1)
                if self.armed() != in_flight:
                    raise NotAchievedException("test error: the armed state before the reset is %s" % self.armed())
                old_bootcount = self.get_parameter("STAT_BOOTCNT")
                self.context_clear_collection("STATUSTEXT")
                os.kill(self.sitl.pid, signal.SIGALRM)
                self.detect_and_handle_reboot(old_bootcount)
                # the reset was a watchdog reset: the vehicle sends this text
                # each 10 s
                self.wait_statustext("WDG:", timeout=30, check_context=True)
                if self.armed():
                    raise NotAchievedException("%s: the vehicle is armed after the boot" % what)
                self.zero_throttle()
                self.wait_mode("STABILIZE")
                # the mandatory checks of a forced arm need the EKF
                self.wait_ekf_happy()

                lease = self.get_parameter("DDS_UPD_LOCK")
                if not in_flight:
                    # the control: the lease was saved, and it stops the
                    # forced arm
                    if not 0 < lease <= LEASE:
                        raise NotAchievedException("%s: the lease is %s, want 1 to %u" % (what, lease, LEASE))
                    self.vortex_assert_arm_refused("the forced arm after " + what, arm_command(FORCE_ARM),
                                                   "Update in progress")
                    if self.statustext_in_collections("Update lock cleared"):
                        raise NotAchievedException("%s cleared the lease" % what)
                    self.set_parameter("DDS_UPD_LOCK", 0)
                    self.wait_statustext("Update lock cleared", timeout=5, check_context=True)
                    self.delay_sim_time(1)
                    continue

                if lease != 0:
                    raise NotAchievedException("%s: the lease is %s, want 0" % (what, lease))
                self.wait_statustext("Update lock cleared", timeout=5, check_context=True)
                self.context_clear_collection("STATUSTEXT")
                self.progress("the normal arm: the lease is not a cause of a refusal")
                result = self.vortex_command_result(self.mav, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                if result == mav.MAV_RESULT_ACCEPTED:
                    self.wait_armed()
                    self.disarm_vehicle(force=True)
                else:
                    # the text of the periodic check starts with "PreArm: "
                    self.wait_statustext("Arm: ", timeout=5, check_context=True, regex=True)
                self.progress("the forced arm starts the motors")
                self.arm_vehicle(force=True)
                largest = self.vortex_access_largest_output(range(1, 5), 3)
                if largest <= idle:
                    raise NotAchievedException("%s: the largest output after the forced arm is %u (idle %u)" %
                                               (what, largest, idle))
                if self.statustext_in_collections("Update in progress"):
                    raise NotAchievedException("%s: the lease is a cause of a refusal" % what)
                self.disarm_vehicle(force=True)
        finally:
            # each boot of a process that had a watchdog reset has the
            # internal error: only a new process removes it
            self.customise_SITL_commandline([])
            self.set_parameter("DDS_UPD_LOCK", 0)
            self.vortex_access_close()

    def vortex_access_saved_int8(self, value):
        '''the places in the storage file of SITL that have a parameter with value, of the type INT8 and not in a
        group. ESC_CALIBRATION is such a parameter'''
        with open("eeprom.bin", "rb") as fh:
            data = fh.read()
        places = set()
        for i in range(0, len(data) - 4):
            # AP_Param.h, Param_header: key 8 bits, type 5 bits (INT8 is 1),
            # key 1 bit, group element 18 bits (0). The value follows
            if data[i + 4] == value and data[i + 1] & 0xDF == 1 and data[i + 2] == 0 and data[i + 3] == 0:
                places.add(i)
        return places

    def vortex_access_largest_output(self, channels, seconds):
        '''the largest value of the outputs in the next seconds'''
        largest = [0]

        def hook(conn, m):
            if m.get_type() == "SERVO_OUTPUT_RAW":
                largest[0] = max([largest[0]] + [getattr(m, "servo%u_raw" % n) for n in channels])
        self.install_message_hook(hook)
        try:
            self.assert_receive_message("SERVO_OUTPUT_RAW", timeout=5)
            self.delay_sim_time(seconds)
        finally:
            self.remove_message_hook(hook)
        return largest[0]

    def VortexAccessCutOff(self):
        '''F-19 (R2, R3, S-101): with the RC cut-off on, the companion moves no gripper, selects no mode, writes no mission,
        selects no item, turns no vehicle and does not disarm, over MAVLink. The reads stay open. The station keeps
        each right. At the end of the cut-off each request is accepted (positive control). This test needs a build with
        DDS: the cut-off belongs to it'''
        mav = mavutil.mavlink
        self.vortex_access_need_dds()
        DENIED = mav.MAV_RESULT_DENIED
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "GRIP_ENABLE": 1,
                "GRIP_TYPE": 1,
                "GRIP_GRAB": 2000,
                "GRIP_RELEASE": 1000,
                "SERVO8_FUNCTION": 28,
                "SERVO8_MIN": 1000,
                "SERVO8_MAX": 2000,
                "AUTO_OPTIONS": 3,
                "DISARM_DELAY": 0,
            })
            target = self.sysid_thismav()
            self.wait_ready_to_arm()

            def cut_off(on):
                self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1900 if on else 1100)
                # the vehicle reads the channel 20 times in a second. The
                # end of the cut-off needs 0.5 s of low values
                self.delay_sim_time(1)

            def gripper(conn, action):
                return self.vortex_command_result(conn, mav.MAV_CMD_DO_GRIPPER, 1, action)

            def expect(what, got, want):
                if got != want:
                    raise NotAchievedException("%s gave %s, want %s" % (what, got, want))

            self.start_subtest("on the ground: the disarm of the companion (S-101, S-125)")
            self.arm_vehicle()
            cut_off(True)
            expect("a disarm with the cut-off on",
                   self.vortex_command_result(companion, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0), DENIED)
            self.delay_sim_time(1)
            if not self.armed():
                raise NotAchievedException("the companion disarmed the vehicle with the cut-off on")
            cut_off(False)
            expect("a disarm after the cut-off",
                   self.vortex_command_result(companion, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0), mav.MAV_RESULT_ACCEPTED)
            self.wait_disarmed()

            expect("the grab", gripper(companion, mav.GRIPPER_ACTION_GRAB), mav.MAV_RESULT_ACCEPTED)
            self.wait_servo_channel_value(8, 2000, timeout=5)
            self.start_flying_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 500, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 500, 500, 20),
                (mav.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])
            self.wait_current_waypoint(2, timeout=120)
            old = self.vortex_access_mission()
            new = self.vortex_access_items([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 500, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 500, 0, 25),
            ])

            self.start_subtest("the cut-off is on, in AUTO")
            cut_off(True)
            expect("the release", gripper(companion, mav.GRIPPER_ACTION_RELEASE), mav.MAV_RESULT_TEMPORARILY_REJECTED)
            expect("a mission upload", self.vortex_access_upload(companion, new), mav.MAV_MISSION_DENIED)
            companion.mav.mission_clear_all_send(target, 1, MISSION)
            m = self.vortex_wait_on(companion, "MISSION_ACK", 5)
            expect("a mission clear", None if m is None else m.type, mav.MAV_MISSION_DENIED)
            companion.mav.mission_set_current_send(target, 1, 3)
            for (name, value) in (("DO_SET_MISSION_CURRENT", 3), ("DO_JUMP_TAG", 1), ("DO_SET_ROI_NONE", 0),
                                  ("DO_SET_ROI", 0), ("DO_SET_ROI_LOCATION", 0), ("DO_MOUNT_CONTROL", 0)):
                expect(name, self.vortex_command_result(companion, command_id(name), value), DENIED)
            self.delay_sim_time(2)
            if self.vortex_access_mission() != old:
                raise NotAchievedException("the companion changed the mission with the cut-off on")
            self.wait_current_waypoint(2, timeout=5)
            self.assert_mode_is("AUTO")
            if self.assert_receive_message("SERVO_OUTPUT_RAW", timeout=5).servo8_raw != 2000:
                raise NotAchievedException("the gripper moved with the cut-off on")

            self.start_subtest("the cut-off is on, in GUIDED: no safety mode")
            self.change_mode("GUIDED")
            self.vortex_access_assert_modes_refused(companion, self.vortex_access_safety_modes(), "with the cut-off on")
            self.progress("the reads stay open, and the station keeps its rights")
            if self.vortex_download_count(companion, MISSION) != len(old) + 1:
                raise NotAchievedException("the companion cannot read the mission with the cut-off on")
            expect("the release of the station", gripper(self.mav, mav.GRIPPER_ACTION_RELEASE), mav.MAV_RESULT_ACCEPTED)
            self.wait_servo_channel_value(8, 1000, timeout=5)

            self.start_subtest("positive control: the cut-off is off")
            cut_off(False)
            expect("the grab after the cut-off", gripper(companion, mav.GRIPPER_ACTION_GRAB), mav.MAV_RESULT_ACCEPTED)
            self.wait_servo_channel_value(8, 2000, timeout=5)
            expect("the upload after the cut-off", self.vortex_access_upload(companion, new), mav.MAV_MISSION_ACCEPTED)
            self.vortex_access_assert_mode_accepted(companion, "LOITER", "after the cut-off")
        finally:
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1500)
            self.vortex_access_close(companion, mission=True)

    def VortexAccessFenceRule(self):
        '''owner ruling 2026-12-24: the companion has control only while a fence limits the distance. With the fence off the
        station arms, takes off and flies in GUIDED as before, and it gets no text about the companion.

        A companion segment of a mission with no time limit always has an end. No companion sends a heartbeat here.
        - The fence is off at the start of the segment: the vehicle skips the item, and the mission goes to its end. The
          station sends nothing after the arm.
        - The fence goes off in the segment, and DDS_LOSS_ACT is RTL: the return comes after DDS_HB_TIMEOUT.
        - The same with DDS_LOSS_ACT "hold": the vehicle holds. The station switches the fence on: the control starts, and
          the watchdog of the companion operates (positive control). This test needs a build with DDS'''
        self.vortex_access_need_dds()
        # the time for the station to switch the fence off at speedup 20
        HB_TIMEOUT_S = 20
        SKIPPED = "Guided segment: fence off, skipped"
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameters({
                "AUTO_OPTIONS": 3,
                "FS_GCS_ENABLE": 0,
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 1,
                "FENCE_RADIUS": 300,
            })
            self.vortex_set_dds_cutoff_channel()

            def start(fence, loss_action):
                self.set_parameters({
                    "FENCE_ENABLE": 1 if fence else 0,
                    "DDS_LOSS_ACT": loss_action,
                    "DDS_HB_TIMEOUT": HB_TIMEOUT_S * 1000,
                })
                self.reboot_sitl()
                self.wait_ready_to_arm()
                self.vortex_fault_mark()

            self.start_subtest("the fence is off: the station flies in GUIDED")
            start(False, 1)
            self.change_mode("GUIDED")
            self.arm_vehicle()
            self.user_takeoff(alt_min=10)
            self.fly_guided_move_local(40, 0, 10)
            self.assert_mode_is("GUIDED")
            self.vortex_fault_assert_no_text("Companion:", "ExtCtrl")
            self.change_mode("LAND")
            self.wait_disarmed(timeout=60)

            self.start_subtest("the fence is off at the start of the segment: the mission goes to its end")
            start(False, 1)
            self.vortex_fault_segment(wait=False)
            self.set_heartbeat_rate(0)
            self.vortex_fault_wait_text(SKIPPED, 60)
            self.wait_disarmed(timeout=120)
            self.set_heartbeat_rate(1)
            self.vortex_fault_assert_no_text("ExtCtrl", "Companion:")
            count = len([text for text in self.vortex_fault_texts() if SKIPPED in text])
            if count != 1:
                raise NotAchievedException("the station got the text of the skip %u times, want 1" % count)

            self.start_subtest("the fence goes off in the segment, with the action RTL")
            start(True, 1)
            self.vortex_fault_segment()
            self.do_fence_disable()
            self.set_heartbeat_rate(0)
            self.vortex_fault_wait_text("ExtCtrl: fence off, returning", HB_TIMEOUT_S + 5)
            self.wait_disarmed(timeout=120)
            self.set_heartbeat_rate(1)
            self.vortex_fault_assert_no_text("companion lost", SKIPPED)

            self.start_subtest("the fence goes off in the segment, with the action hold")
            start(True, 0)
            self.vortex_fault_segment()
            self.do_fence_disable()
            self.vortex_fault_hold(HB_TIMEOUT_S + 5, "AUTO", alt_ref=self.vortex_fault_true_alt(), alt_limit=2, dist_limit=3)
            self.assert_current_waypoint(2)
            self.vortex_fault_assert_no_text("ExtCtrl")
            self.progress("positive control: the fence is on again, and the watchdog operates")
            self.do_fence_enable()
            self.vortex_fault_wait_text("ExtCtrl: companion lost, holding", HB_TIMEOUT_S + 5)
        finally:
            self.set_heartbeat_rate(1)
            self.set_rc(3, 1000)
            self.vortex_access_close(mission=True)

    # ---- files ----

    def vortex_access_ftp_error(self, conn, opcode, path):
        '''send one MAVLink FTP request; return the error code of its NAK, or None for an ACK. An open file is closed'''
        mav = mavutil.mavlink
        (op, data) = self.vortex_ftp(conn, opcode, path)
        if op is None:
            raise NotAchievedException("no answer to the FTP request %u for %s" % (opcode, path))
        if op == mav.MAV_FTP_OPCODE_NAK:
            if len(data) < 1:
                raise NotAchievedException("a NAK with no error code")
            return data[0]
        if opcode in (mav.MAV_FTP_OPCODE_OPENFILERO, mav.MAV_FTP_OPCODE_OPENFILEWO, mav.MAV_FTP_OPCODE_CREATEFILE):
            self.vortex_ftp(conn, mav.MAV_FTP_OPCODE_TERMINATESESSION)
        return None

    def vortex_access_ftp_read(self, conn, path):
        '''read a complete file with MAVLink FTP'''
        mav = mavutil.mavlink
        (op, data) = self.vortex_ftp(conn, mav.MAV_FTP_OPCODE_OPENFILERO, path)
        if op != mav.MAV_FTP_OPCODE_ACK:
            raise NotAchievedException("the open of %s gave opcode %s data %s" % (path, op, list(data)))
        content = b""
        try:
            while True:
                (op, data) = self.vortex_ftp(conn, mav.MAV_FTP_OPCODE_READFILE, offset=len(content), size=200)
                if op == mav.MAV_FTP_OPCODE_NAK and len(data) > 0 and data[0] == FTP_ERROR_EOF:
                    return content
                if op != mav.MAV_FTP_OPCODE_ACK or len(data) == 0:
                    raise NotAchievedException("the read of %s at %u gave opcode %s data %s" %
                                               (path, len(content), op, list(data)))
                content += data
        finally:
            self.vortex_ftp(conn, mav.MAV_FTP_OPCODE_TERMINATESESSION)

    def VortexAccessFiles(self):
        '''F-18 (R1, R5): the files of the companion over MAVLink FTP. It reads the logs, the scripts, @PARAM, @MISSION,
        @ROMFS and the reports of @SYS, but not the storage, the flash, the crash dump and the vehicle's own files. It
        writes only in the scripts folder, and only while the vehicle is disarmed. A path with "..", "//", "/./", "~", a
        backslash or a dot at the end is refused. Each refusal is the NAK "file protected". USB reads the storage, and the
        companion makes, reads, changes and removes a script (positive control)'''
        mav = mavutil.mavlink
        PROTECTED = FTP_ERROR_FILE_PROTECTED
        self.context_push()
        companion = None
        work = "scripts/vx_access"
        local = [os.path.join("scripts", "vx_access"), "vx_outside.txt", os.path.join("logs", "vx_outside.txt")]

        def clean():
            for path in local:
                if os.path.isdir(path):
                    for name in os.listdir(path):
                        os.unlink(os.path.join(path, name))
                    os.rmdir(path)
                elif os.path.exists(path):
                    os.unlink(path)
        try:
            os.makedirs("scripts", exist_ok=True)
            clean()
            companion = self.vortex_access_open({
                "LOG_DISARMED": 1,
                "DISARM_DELAY": 0,
            })
            self.wait_ready_to_arm()

            def error(opcode, path, conn=None):
                return self.vortex_access_ftp_error(companion if conn is None else conn, opcode, path.encode("latin-1"))

            def expect_protected(where, requests):
                wrong = []
                for (opcode, path) in requests:
                    got = error(opcode, path)
                    if got != PROTECTED:
                        wrong.append("opcode %u for %s (%s)" % (opcode, path.replace("\0", " to "), got))
                if wrong:
                    raise NotAchievedException("%s: not refused with 'file protected': %s" % (where, "; ".join(wrong)))

            reads = (mav.MAV_FTP_OPCODE_OPENFILERO, mav.MAV_FTP_OPCODE_CALCFILECRC)
            writes = (mav.MAV_FTP_OPCODE_OPENFILEWO, mav.MAV_FTP_OPCODE_CREATEFILE, mav.MAV_FTP_OPCODE_TRUNCATEFILE,
                      mav.MAV_FTP_OPCODE_REMOVEFILE, mav.MAV_FTP_OPCODE_CREATEDIRECTORY, mav.MAV_FTP_OPCODE_REMOVEDIRECTORY)
            log = os.path.basename(self.log_list()[-1])

            self.start_subtest("the reads that are refused")
            secret = ("@SYS/storage.bin", "@SYS/flash.bin", "@SYS/crash_dump.bin", "@SYS/persistent.parm",
                      "@sys/STORAGE.BIN", "/@SYS/storage.bin", "@SYS//storage.bin", "@SYS/./storage.bin",
                      "eeprom.bin", "/eeprom.bin", "../eeprom.bin", "scripts/../eeprom.bin", "scripts/../../eeprom.bin",
                      "scripts//a.lua", "scripts/./a.lua", "./scripts/a.lua", "scripts/a~1.lua", "scripts/a.lua.",
                      "scripts\\a.lua", "logs/../eeprom.bin", "logsx/a", "scriptsx/a.lua")
            expect_protected("read", [(opcode, path) for path in secret for opcode in reads])
            expect_protected("list", [(mav.MAV_FTP_OPCODE_LISTDIRECTORY, path) for path in ("..", "scripts/..", "logs//")])

            self.start_subtest("positive control: the reads that are open")
            (op, _) = self.vortex_ftp(self.mav, mav.MAV_FTP_OPCODE_OPENFILERO, b"@SYS/storage.bin")
            self.vortex_ftp(self.mav, mav.MAV_FTP_OPCODE_TERMINATESESSION)
            if op != mav.MAV_FTP_OPCODE_ACK:
                raise NotAchievedException("USB cannot open @SYS/storage.bin: opcode %s" % op)
            for path in ("@PARAM/param.pck", "@MISSION/mission.dat", "@ROMFS/locations.txt", "@SYS/tasks.txt", "logs/" + log):
                got = error(mav.MAV_FTP_OPCODE_OPENFILERO, path)
                if got is not None:
                    raise NotAchievedException("the companion cannot open %s: error %s" % (path, got))
            for path in ("/", "logs", "scripts", "@SYS", "@ROMFS"):
                got = error(mav.MAV_FTP_OPCODE_LISTDIRECTORY, path)
                if got not in (None, FTP_ERROR_EOF):
                    raise NotAchievedException("the companion cannot list '%s': error %s" % (path, got))

            self.start_subtest("the writes that are refused while disarmed")
            outside = ("vx_outside.txt", "logs/vx_outside.txt", "logs/" + log, "@PARAM/param.pck", "@MISSION/mission.dat",
                       "@MISSION/fence.dat", "@ROMFS/locations.txt", "scripts", "scripts/", "scripts/../vx_outside.txt",
                       "eeprom.bin", "@SYS/tasks.txt")
            expect_protected("write", [(opcode, path) for path in outside for opcode in writes])
            size = os.path.getsize(os.path.join("logs", log))
            for path in local[1:]:
                if os.path.exists(path):
                    raise NotAchievedException("the companion made %s" % path)

            self.start_subtest("positive control: the companion makes, reads, changes and removes a script")

            def expect_ack(what, opcode, path):
                got = error(opcode, path)
                if got is not None:
                    raise NotAchievedException("%s: error %s" % (what, got))

            def write_script(path, content):
                (op, data) = self.vortex_ftp(companion, mav.MAV_FTP_OPCODE_CREATEFILE, path.encode())
                if op != mav.MAV_FTP_OPCODE_ACK:
                    raise NotAchievedException("the companion cannot make %s: %s %s" % (path, op, list(data)))
                (op, data) = self.vortex_ftp(companion, mav.MAV_FTP_OPCODE_WRITEFILE, content)
                if op != mav.MAV_FTP_OPCODE_ACK:
                    raise NotAchievedException("the companion cannot write %s: %s %s" % (path, op, list(data)))
            expect_ack("mkdir", mav.MAV_FTP_OPCODE_CREATEDIRECTORY, work)
            write_script(work + "/a.txt", b"-- access")
            self.vortex_ftp(companion, mav.MAV_FTP_OPCODE_TERMINATESESSION)
            if self.vortex_access_ftp_read(companion, (work + "/a.txt").encode()) != b"-- access":
                raise NotAchievedException("the script has the wrong content")
            expect_ack("CRC", mav.MAV_FTP_OPCODE_CALCFILECRC, work + "/a.txt")
            expect_ack("a slash at the start", mav.MAV_FTP_OPCODE_CALCFILECRC, "/" + work + "/a.txt")
            expect_ack("rename", mav.MAV_FTP_OPCODE_RENAME, work + "/a.txt\0" + work + "/b.txt")
            # the rule permits it, but this vehicle has no truncate: GCS_FTP.cpp answers "fail" for each source
            got = error(mav.MAV_FTP_OPCODE_TRUNCATEFILE, work + "/b.txt")
            if got != FTP_ERROR_FAIL:
                raise NotAchievedException("a truncate in the scripts folder gave the error %s, want %u" %
                                           (got, FTP_ERROR_FAIL))

            self.start_subtest("a rename needs two paths in the scripts folder")
            expect_protected("rename", [
                (mav.MAV_FTP_OPCODE_RENAME, work + "/b.txt\0vx_outside.txt"),
                (mav.MAV_FTP_OPCODE_RENAME, "logs/" + log + "\0" + work + "/c.txt"),
                (mav.MAV_FTP_OPCODE_RENAME, work + "/b.txt\0" + work + "/../../vx_outside.txt"),
                (mav.MAV_FTP_OPCODE_RENAME, work + "/b.txt"),
            ])
            if not os.path.exists(os.path.join(local[0], "b.txt")) or os.path.exists(local[1]):
                raise NotAchievedException("a refused rename moved the file")

            self.start_subtest("armed: no write, also not in an open file. The reads stay open")
            # the file is open for a write before the arm
            write_script(work + "/open.txt", b"before")
            self.arm_vehicle()
            (op, data) = self.vortex_ftp(companion, mav.MAV_FTP_OPCODE_WRITEFILE, b"after!", offset=6)
            if op != mav.MAV_FTP_OPCODE_NAK or data[0] != PROTECTED:
                raise NotAchievedException("a write in an open file while armed gave opcode %s data %s" % (op, list(data)))
            self.vortex_ftp(companion, mav.MAV_FTP_OPCODE_TERMINATESESSION)
            expect_protected("armed", [(opcode, work + "/b.txt") for opcode in writes] +
                             [(mav.MAV_FTP_OPCODE_CREATEFILE, work + "/new.txt"),
                              (mav.MAV_FTP_OPCODE_CREATEDIRECTORY, work + "/new"),
                              (mav.MAV_FTP_OPCODE_RENAME, work + "/b.txt\0" + work + "/c.txt")])
            if sorted(os.listdir(local[0])) != ["b.txt", "open.txt"]:
                raise NotAchievedException("the folder changed while armed: %s" % os.listdir(local[0]))
            with open(os.path.join(local[0], "open.txt"), "rb") as fh:
                if fh.read() != b"before":
                    raise NotAchievedException("the open file changed while armed")
            if self.vortex_access_ftp_read(companion, (work + "/b.txt").encode()) != b"-- access":
                raise NotAchievedException("the read of a script while armed gave the wrong content")
            if not self.armed():
                raise NotAchievedException("test error: the vehicle did not stay armed")
            self.disarm_vehicle()

            self.start_subtest("positive control: after the disarm the companion removes its files")
            expect_ack("remove", mav.MAV_FTP_OPCODE_REMOVEFILE, work + "/b.txt")
            expect_ack("remove", mav.MAV_FTP_OPCODE_REMOVEFILE, work + "/open.txt")
            expect_ack("rmdir", mav.MAV_FTP_OPCODE_REMOVEDIRECTORY, work)
            if os.path.exists(local[0]):
                raise NotAchievedException("the folder of the companion is still there")
            if os.path.getsize(os.path.join("logs", log)) < size:
                raise NotAchievedException("a refused write changed the log %s" % log)
        finally:
            clean()
            self.vortex_access_close(companion)

    # ---- the signing key ----

    def vortex_access_logged_file(self, content, name):
        '''the content of a file that the vehicle put in its log (messages FILE), from the raw bytes of the log. The
        name has at most 16 characters. Returns {offset: data}'''
        # the FMT message of FILE: header, type 128, then the type, the
        # length and the name of the message that it describes
        at = content.find(b"\xa3\x95\x80")
        kind = None
        while at >= 0:
            if content[at+5:at+9] == b"FILE":
                kind = content[at+3]
                break
            at = content.find(b"\xa3\x95\x80", at + 1)
        if kind is None:
            return {}
        # LogStructure.h, log_File: filename 16, offset 4, length 1, data 64
        prefix = bytes([0xa3, 0x95, kind]) + name.encode().ljust(16, b"\0")
        parts = {}
        at = content.find(prefix)
        while at >= 0 and at + 19 + 69 <= len(content):
            (offset, length) = struct.unpack("<IB", content[at+19:at+24])
            parts[offset] = content[at+24:at+24+length]
            at = content.find(prefix, at + 1)
        return parts

    def VortexAccessSigningKey(self):
        '''F-18: the signing key does not leave the vehicle. The bytes of a known key are not in @SYS/storage.bin and not
        in the log of an armed vehicle, but the bytes of a waypoint are in both (control of the search). The
        companion cannot read the storage. A SETUP_SIGNING of the station for each component does not go to the
        companion's link, but a command for the companion does (positive control)'''
        mav = mavutil.mavlink
        # no sequence of numbers: 32 bytes that occur one time only
        key = bytes((i * 37 + 11) % 256 for i in range(32))
        KEY_OFFSET = 8064   # the area StorageKeys of StorageManager
        target = self.sysid_thismav()
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "DISARM_DELAY": 0,
                "MAV2_OPTIONS": 0,
            })
            self.wait_ready_to_arm()
            self.upload_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 123, 45, 20),
            ])
            waypoint = self.download_using_mission_protocol(MISSION)[2]
            # the storage has the latitude and the longitude one after the other
            known = struct.pack("<ii", waypoint.x, waypoint.y)

            self.start_subtest("the key operates")
            self.vortex_set_signing_key(key)
            if not self.vortex_link_answers(5762, signed=True, key=key):
                raise NotAchievedException("test error: the vehicle does not use the key")
            if self.vortex_link_answers(5762, signed=False, seconds=1):
                raise NotAchievedException("test error: the vehicle does not check the signature")

            self.start_subtest("the key is not in @SYS/storage.bin")

            def check(content, where):
                if known not in content:
                    raise NotAchievedException("%s: the search does not find the waypoint" % where)
                # a part of the key is a fault too
                for start in range(0, 32, 8):
                    if key[start:start+8] in content:
                        raise NotAchievedException("%s has the signing key" % where)
            storage = self.vortex_access_ftp_read(self.mav, b"@SYS/storage.bin")
            check(storage, "@SYS/storage.bin")
            if len(storage) < KEY_OFFSET + 64 or any(storage[KEY_OFFSET:KEY_OFFSET + 64]):
                raise NotAchievedException("the area of the key in @SYS/storage.bin is not zero, or is not there")
            # the FILE messages that prove the search and the key area
            needed = (storage.find(known) // 64 * 64, KEY_OFFSET)
            for name in (b"@SYS/storage.bin", b"@SYS/flash.bin", b"@SYS/crash_dump.bin"):
                for opcode in (mav.MAV_FTP_OPCODE_OPENFILERO, mav.MAV_FTP_OPCODE_CALCFILECRC):
                    got = self.vortex_access_ftp_error(companion, opcode, name)
                    if got != FTP_ERROR_FILE_PROTECTED:
                        raise NotAchievedException("the companion: FTP opcode %u of %s gave %s" % (opcode, name, got))

            self.start_subtest("the key is not in the log")
            self.arm_vehicle()
            path = self.current_onboard_log_filepath()
            tstart = self.get_sim_time()
            while True:
                with open(path, "rb") as fh:
                    raw = fh.read()
                parts = self.vortex_access_logged_file(raw, "@SYS/storage.bin")
                if all(offset in parts for offset in needed):
                    break
                if self.get_sim_time() - tstart > 600:
                    raise NotAchievedException("the parts %s of the storage are not in the log, only %u parts" %
                                               (needed, len(parts)))
                self.delay_sim_time(10)
            check(b"".join(parts[offset] for offset in sorted(parts)), "the storage in the log")
            check(raw, "the log")
            if any(parts[KEY_OFFSET]):
                raise NotAchievedException("the area of the key in the log is not zero")
            self.disarm_vehicle()

            self.start_subtest("a SETUP_SIGNING for each component stays in the vehicle")
            got = []

            def hook(conn, m):
                if m.get_type() in ("SETUP_SIGNING", "COMMAND_LONG"):
                    got.append(m.get_type())
            # the vehicle needs a route to the companion for a forward
            companion.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.vortex_assert_answers(companion, "after the heartbeat of the companion")
            companion.message_hooks.append(hook)
            try:
                for (sysid, compid) in ((target, 0), (0, 0), (target, 191)):
                    self.mav.mav.setup_signing_send(sysid, compid, key, self.vortex_signing_timestamp())
                # positive control on the same way: a command for the companion
                self.mav.mav.command_long_send(target, 191, mav.MAV_CMD_USER_1, 0, 0, 0, 0, 0, 0, 0, 0)
                tstart = self.get_sim_time()
                while "COMMAND_LONG" not in got:
                    if self.get_sim_time() - tstart > 10:
                        raise NotAchievedException("a command for the companion did not reach its link")
                    self.vortex_drain(companion)
                self.delay_sim_time(1)
                self.vortex_drain(companion)
            finally:
                companion.message_hooks.remove(hook)
            if "SETUP_SIGNING" in got:
                raise NotAchievedException("the signing key went to the companion's link")
        finally:
            # 32 zeros remove the key
            self.vortex_set_signing_key(bytes(32))
            self.vortex_access_close(companion)

    # ---- scripts ----

    def vortex_access_assert_sd_refused(self, found, pin, marker):
        '''after a reboot: the vehicle refuses the scripts of the SD card. No script sends the marker in 10 s (a script sends
        its text each second), and the arm check gives the checksum. After a restart of the scripts the result is the same,
        and the text of the refusal comes.

        The vehicle sends this text one time at each start of the scripts. The text of the boot is not a certain proof: the
        vehicle sends no text on a link from which it received no message since the boot. At the restart the link is ready'''
        refused = "Lua: SD scripts refused: %u want %u" % (found, pin)

        def assert_no_marker(first):
            self.delay_sim_time(10)
            texts = [m.text for m in self.context_collection("STATUSTEXT")]
            after = texts[texts.index(first):] if first is not None else texts
            if any(marker in text for text in after):
                raise NotAchievedException("a script of a refused set runs: %s" % after)

        self.progress("the scripts of the boot")
        # reboot_sitl() received answers of the new process, so each text after this point is from it
        self.context_clear_collection("STATUSTEXT")
        assert_no_marker(None)
        # the text has more than 50 characters with "PreArm: ", so it
        # comes in two parts. The vehicle writes the number with capitals
        texts = self.vortex_collect_timed_texts()
        self.assert_prearm_failure("Scripting: loaded CRC incorrect want: 0x", other_prearm_failures_fatal=False)
        want = "PreArm: Scripting: loaded CRC incorrect want: 0x%X" % found
        tstart = self.get_sim_time()
        while want not in [text for (_, text) in texts]:
            if self.get_sim_time() - tstart > 5:
                raise NotAchievedException("no text '%s', only %s" % (want, [text for (_, text) in texts]))

        self.progress("the scripts after a restart")
        self.context_clear_collection("STATUSTEXT")
        self.scripting_restart()
        self.wait_statustext(refused, timeout=30, check_context=True)
        assert_no_marker(refused)

    def VortexAccessScriptPin(self):
        '''R5: with the pin SCR_LD_CHECKSUM, a script of the SD card that somebody changed does not run, and the vehicle
        does not arm. The companion cannot write the pin or another SCR_ parameter. When the station writes the new
        pin and restarts the scripts, the script runs. A second restart keeps the checksum correct. With one more
        script on the card, no script of the card runs'''
        NAME = "vx_pin.lua"
        EXTRA = "vx_extra.lua"

        def script(marker):
            return """
local function update()
    gcs:send_text(6, "vx pin marker %s")
    return update, 1000
end
return update, 1000
""" % marker
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        try:
            self.set_parameter("SCR_ENABLE", 1)
            self.install_script_content_context(NAME, script("A"))
            path = self.installed_script_path(NAME)
            pin_a = self.vortex_script_checksum([path])
            companion = self.vortex_access_open({
                "SCR_LD_CHECKSUM": pin_a,
                "SCR_RUN_CHECKSUM": -1,
                "SCR_DEBUG_OPTS": 0,
            })

            self.start_subtest("the correct pin: the script runs, and the vehicle arms")
            self.wait_statustext("vx pin marker A", timeout=30, check_context=True)
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle()

            self.start_subtest("the companion writes no script parameter")
            for (name, value) in (("SCR_LD_CHECKSUM", -1), ("SCR_RUN_CHECKSUM", 5), ("SCR_ENABLE", 0),
                                  ("SCR_DEBUG_OPTS", 32), ("SCR_DIR_DISABLE", 1), ("SCR_USER1", 1)):
                self.vortex_assert_param_write_refused(companion, name, value, "companion link")
            companion.close()
            companion = None

            self.start_subtest("a changed script with the old pin does not run")
            self.install_script_content(NAME, script("B"))
            pin_b = self.vortex_script_checksum([path])
            if pin_a == pin_b:
                raise NotAchievedException("test error: the two scripts have the same checksum")
            self.reboot_sitl()
            self.vortex_access_assert_sd_refused(pin_b, pin_a, "vx pin marker")
            self.try_arm(result=False, expect_msg="loaded CRC incorrect")

            self.start_subtest("positive control: the station writes the new pin and restarts the scripts")
            self.set_parameter("SCR_LD_CHECKSUM", pin_b)
            # the scripts of the card run only after a restart
            self.assert_prearm_failure("Scripting: SD scripts refused, restart", other_prearm_failures_fatal=False)
            for number in (1, 2):
                self.progress("restart %u" % number)
                self.context_clear_collection("STATUSTEXT")
                self.scripting_restart()
                # the old scripts send the marker until they stop. The vehicle sends this text between their stop and
                # the start of the new ones, so only a marker after it is a proof
                restarted = "Scripting: restarted"
                self.wait_statustext(restarted, timeout=30, check_context=True)
                tstart = self.get_sim_time()
                while True:
                    texts = [m.text for m in self.context_collection("STATUSTEXT")]
                    if "vx pin marker B" in texts[texts.index(restarted):]:
                        break
                    if self.get_sim_time() - tstart > 30:
                        raise NotAchievedException("restart %u: the script does not run, only %s" % (number, texts))
                self.wait_ready_to_arm()
                self.arm_vehicle()
                self.disarm_vehicle()
                for m in self.context_collection("STATUSTEXT"):
                    if "SD scripts refused" in m.text:
                        raise NotAchievedException("the restart gave a wrong checksum: %s" % m.text)

            self.start_subtest("the pin of the scripts that run has the same recipe")
            self.set_parameter("SCR_RUN_CHECKSUM", pin_b)
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle()
            self.set_parameter("SCR_RUN_CHECKSUM", -1)

            self.start_subtest("one more script on the card: no script of the card runs, and no arm")
            self.install_script_content_context(EXTRA, script("extra"))
            found = self.vortex_script_checksum([path, self.installed_script_path(EXTRA)])
            self.reboot_sitl()
            self.vortex_access_assert_sd_refused(found, pin_b, "vx pin marker")
            self.try_arm(result=False, expect_msg="loaded CRC incorrect")
        finally:
            self.vortex_access_close(companion)

    def VortexAccessScriptPinRomfs(self):
        '''R5: with a wrong pin of the script set, a script of ROMFS runs and a script of the SD card does not, and the
        vehicle does not arm. The fleet image has no script in ROMFS. This test needs a SITL build with an applet of
        ArduPilot there (waf configure --embed-copter_terrain_brake)'''
        mav = mavutil.mavlink
        APPLET = "copter_terrain_brake.lua"
        # the applet makes this parameter when it runs
        APPLET_PARAMETER = "TERR_BRK_ENABLE"
        SD_NAME = "vx_sd.lua"
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            (op, _) = self.vortex_ftp(self.mav, mav.MAV_FTP_OPCODE_OPENFILERO, b"@ROMFS/scripts/" + APPLET.encode("ascii"))
            self.vortex_ftp(self.mav, mav.MAV_FTP_OPCODE_TERMINATESESSION)
            if op != mav.MAV_FTP_OPCODE_ACK:
                raise NotAchievedException("this test needs %s in ROMFS: configure with --embed-copter_terrain_brake" % APPLET)
            applet = self.script_applet_source_path(APPLET)
            pin = self.vortex_script_checksum([applet])
            self.set_parameters({
                "SCR_ENABLE": 1,
                "SCR_LD_CHECKSUM": pin,
                "SCR_RUN_CHECKSUM": -1,
            })
            self.reboot_sitl()

            self.start_subtest("the correct pin: only the script of ROMFS")
            self.wait_ready_to_arm()
            if not self.vortex_parameter_exists(APPLET_PARAMETER):
                raise NotAchievedException("the script of ROMFS does not run")
            self.arm_vehicle()
            self.disarm_vehicle()

            self.start_subtest("one more script on the SD card: the script of ROMFS runs, the other does not")
            self.install_script_content_context(SD_NAME, """
local function update()
    gcs:send_text(6, "vx sd marker")
    return update, 1000
end
return update, 1000
""")
            wrong = self.vortex_script_checksum([applet, self.installed_script_path(SD_NAME)])
            self.reboot_sitl()
            # before the restart of the scripts: the parameter stays until the next boot
            self.delay_sim_time(10)
            if not self.vortex_parameter_exists(APPLET_PARAMETER):
                raise NotAchievedException("with a wrong pin the script of ROMFS does not run")
            self.vortex_access_assert_sd_refused(wrong, pin, "vx sd marker")
            self.try_arm(result=False, expect_msg="loaded CRC incorrect")
        finally:
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.reboot_sitl()

    # ---- the other vehicles ----

    def VortexAccessRover(self):
        '''F-18, F-19 (R1, R2) on a Rover: disarmed, the companion selects only HOLD, RTL, SMART_RTL and GUIDED, and each
        command that is not on its list gets DENIED, disarmed and armed. In GUIDED it selects a safety mode, and
        then a different one. It does not replace a mode of the station or the RTL of an RC loss'''
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "FS_THR_ENABLE": 1,
                "FS_ACTION": 1,         # RTL
                "FS_TIMEOUT": 1.5,
            })
            self.wait_ready_to_arm()
            safety = self.vortex_access_safety_modes()

            self.start_subtest("disarmed")
            self.change_mode("MANUAL")
            self.vortex_access_assert_commands_refused(companion, "disarmed")
            self.vortex_access_assert_ground_modes(companion, ("HOLD", "RTL", "GUIDED"), 16)
            self.vortex_access_landing_target_refused(companion)

            self.start_subtest("armed, in GUIDED: a safety mode, and then a different one")
            self.change_mode("GUIDED")
            self.arm_vehicle()
            target = self.offset_location_ne(self.home_position_as_mav_location(), 100, 0)
            self.drive_to_location(target, tolerance=5, timeout=120)
            self.vortex_access_assert_commands_refused(companion, "armed, in GUIDED")
            numbers = [self.get_mode_from_mode_mapping(mode) for mode in safety]
            self.vortex_access_assert_modes_refused(companion, [n for n in range(0, 17) if n not in numbers],
                                                    "in GUIDED", commands=())
            for mode in ("HOLD", "RTL", "HOLD"):
                self.vortex_access_assert_mode_accepted(companion, mode, "in GUIDED or in an own mode")

            self.start_subtest("a mode of the station stays")
            for mode in ("LOITER", "HOLD"):
                self.change_mode(mode)
                self.vortex_access_assert_modes_refused(companion, safety + ["GUIDED", "AUTO"],
                                                        "in the %s of the station" % mode, commands=("NAV_RETURN_TO_LAUNCH",))

            self.start_subtest("the RTL of an RC loss continues")
            self.change_mode("GUIDED")
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=15)
            start = self.distance_to_home()
            self.vortex_access_assert_modes_refused(companion, safety + ["GUIDED", "AUTO"], "in the RTL of the RC loss",
                                                    commands=("NAV_RETURN_TO_LAUNCH",))
            self.vortex_access_wait_returns(start)
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_access_close(companion)

    def VortexAccessPlane(self):
        '''F-18, F-19 (R1, R2) on a Plane: disarmed, the companion selects only RTL, LOITER and GUIDED, and each command
        that is not on its list gets DENIED, disarmed and in flight. In GUIDED it selects LOITER, and then RTL. It does
        not replace a mode of the station or the RTL of an RC loss'''
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "THR_FAILSAFE": 1,
                "FS_SHORT_ACTN": 3,     # no short action
                "FS_LONG_ACTN": 1,      # RTL
                "FS_LONG_TIMEOUT": 5,
            })
            self.wait_ready_to_arm()
            safety = self.vortex_access_safety_modes()
            # 19 to 21 are the safety modes of a QuadPlane: the rule permits
            # them, and an aircraft with no VTOL refuses them itself
            other = [n for n in range(0, 27) if n not in (11, 12, 15, 19, 20, 21)]

            self.start_subtest("disarmed")
            self.change_mode("MANUAL")
            # in MANUAL the control surfaces do not move by themselves
            self.vortex_access_assert_commands_refused(companion, "disarmed")
            self.vortex_access_assert_modes_refused(companion, other, "disarmed", commands=())
            for mode in ("LOITER", "RTL", "GUIDED"):
                self.vortex_access_assert_mode_accepted(companion, mode, "disarmed")
            self.vortex_access_landing_target_refused(companion)

            self.start_subtest("in flight, in GUIDED: a safety mode, and then a different one")
            self.takeoff(60, mode="TAKEOFF", timeout=60)
            self.change_mode("GUIDED")
            self.vortex_access_assert_commands_refused(companion, "in flight, in GUIDED")
            self.vortex_access_assert_modes_refused(companion, other + ["GUIDED"], "in GUIDED", commands=())
            for mode in ("LOITER", "RTL", "LOITER"):
                self.vortex_access_assert_mode_accepted(companion, mode, "in GUIDED or in an own mode")

            self.start_subtest("a mode of the station stays")
            for mode in ("CRUISE", "LOITER"):
                self.change_mode(mode)
                self.vortex_access_assert_modes_refused(companion, safety + ["GUIDED", "AUTO"],
                                                        "in the %s of the station" % mode, commands=("NAV_RETURN_TO_LAUNCH",))

            self.start_subtest("the RTL of an RC loss continues")
            self.change_mode("GUIDED")
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=30)
            self.vortex_access_assert_modes_refused(companion, safety + ["GUIDED", "AUTO"], "in the RTL of the RC loss",
                                                    commands=("NAV_RETURN_TO_LAUNCH",))
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_access_close(companion)

    def VortexAccessQuadPlane(self):
        '''F-19 (R2) on a QuadPlane: in VTOL flight, in GUIDED, the companion selects the VTOL safety modes QLOITER, QRTL
        and QLAND, one from the other. It does not replace a QLOITER of the station. Each other mode is refused'''
        SAFETY = ["QLOITER", "QRTL", "QLAND"]
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({
                "Q_GUIDED_MODE": 1,
            })
            self.start_subtest("in GUIDED")
            self.takeoff(20, mode="QLOITER", timeout=60)
            self.change_mode("GUIDED")
            permitted = [self.get_mode_from_mode_mapping(mode) for mode in SAFETY + ["LOITER", "RTL"]]
            self.vortex_access_assert_modes_refused(companion, [n for n in range(0, 27) if n not in permitted],
                                                    "in GUIDED", commands=())
            for mode in ("QLOITER", "QRTL", "QLAND", "QLOITER"):
                self.vortex_access_assert_mode_accepted(companion, mode, "in GUIDED or in an own mode")

            self.start_subtest("the QLOITER of the station stays")
            self.change_mode("QHOVER")
            self.change_mode("QLOITER")
            self.vortex_access_assert_modes_refused(companion, SAFETY + ["LOITER", "RTL", "GUIDED", "AUTO"],
                                                    "in the QLOITER of the station", commands=("NAV_RETURN_TO_LAUNCH",))
        finally:
            self.vortex_access_close(companion)

    # ---- the lists for the vehicle files ----

    # the reasons of the skips. A run of a test by its name ignores them
    VORTEX_ACCESS_DISABLED = {
        "VortexAccessUpdateLockSources": "runs in test dds (needs --enable-DDS)",
        "VortexAccessLeaseInFlight": "runs in test dds (needs --enable-DDS)",
        "VortexAccessLeaseWatchdog": "runs in test dds (needs --enable-DDS)",
        "VortexAccessCutOff": "runs in test dds (needs --enable-DDS)",
        "VortexAccessFenceRule": "runs in test dds (needs --enable-DDS)",
        "VortexAccessScriptPinRomfs": "runs in test dds (needs --embed-copter_terrain_brake)",
    }

    def vortex_access_tests_plane(self):
        return [
            Test(self.VortexAccessPlane, speedup=20),
        ]

    def vortex_access_tests_quadplane(self):
        return [
            Test(self.VortexAccessQuadPlane, speedup=20),
        ]

    def vortex_access_tests_rover(self):
        return [
            Test(self.VortexAccessRover, speedup=20),
        ]

    def vortex_access_tests_copter(self):
        '''a companion needs some milliseconds for each request. At speedup 100 that is about one second of the
        flight, so the tests with a time or a distance in flight run slower'''
        return [
            self.VortexAccessCommands,
            self.VortexAccessReboot,
            self.VortexAccessArmedCommands,
            Test(self.VortexAccessArmedSerialControl, speedup=10),
            self.VortexAccessMessageList,
            self.VortexAccessMissionItems,
            Test(self.VortexAccessMissionFlight, speedup=10),
            Test(self.VortexAccessMissionFailsafe, speedup=20),
            Test(self.VortexAccessMissionRestart, speedup=20),
            Test(self.VortexAccessUploadStation, speedup=5),
            self.VortexAccessModesGround,
            Test(self.VortexAccessModesFlight, speedup=20),
            Test(self.VortexAccessModesFailsafe, speedup=20),
            self.VortexAccessFiles,
            self.VortexAccessSigningKey,
            self.VortexAccessScriptPin,
            self.VortexAccessScriptPinRomfs,
            self.VortexAccessUpdateLockSources,
            Test(self.VortexAccessLeaseInFlight, speedup=20),
            Test(self.VortexAccessLeaseWatchdog, speedup=10),
            Test(self.VortexAccessCutOff, speedup=20),
            Test(self.VortexAccessFenceRule, speedup=20),
            # the last one: it erases the logs of the tests before it
            self.VortexAccessMessageEffects,
        ]
