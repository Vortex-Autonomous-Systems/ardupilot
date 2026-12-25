'''
Copter tests of rules that had no test or only a weak test: a fence action with no position, a first breach far
outside, the bits of real failsafes, the load in the gripper, the links with no VX_FWAIT, the missions of the
companion, the signing key text, the limits of the safety parameters, the build identity, and each way that ends a
hold after a companion loss.

The Copter test suite uses the class VortexSafetyTests as a mixin. It uses the helpers of the other Vortex mixins. The
class VortexVehicleSafetyTests (vortex_vehicle_safety_tests.py) has the same rules for the other vehicles, and helpers.

Each time in a check is vehicle time.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import hashlib
import json
import re

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test

from vortex_dds_agent import DDSAgent
from vortex_status_tests import StatusLinks
from vortex_vehicle_safety_tests import DDS_REASON
from vortex_vehicle_safety_tests import VortexVehicleSafetyTests

RELEASE = mavutil.mavlink.GRIPPER_ACTION_RELEASE
GRAB = mavutil.mavlink.GRIPPER_ACTION_GRAB

# VX_FSAFE (failsafe_bits.yaml of the contract)
BIT_NAVIGATION = 0x08
BIT_TERRAIN = 0x40

# The parameters of the safety functions that each Copter build has: name, lowest and highest value of the documentation,
# the meaning of 0. VortexRuleParameterNaN uses the names, and the other tests of the limits use the values:
#
# parameter          range              0                          wrong value                        test
# FENCE_BRK_WAIT     10 to 900          off: BRAKE stays           below 0: the arm is refused, and   VortexAccessSetupValues,
#                                                                  300 s in flight. 1 to 9: 10 s      VortexRuleFenceWaitLimits
# DDS_SP_TIMEOUT     1 to 1000 ms       the arm is refused, and in flight the default operates        VortexAccessTimeLimits
# DDS_HB_TIMEOUT     1 to 10000 ms      the arm is refused, and in flight the default operates        VortexAccessTimeLimits,
#                                                                                                     VortexFaultCompanionSilent
# GRIP_MAV_COMPID    25 to 99           with GRIP_TYPE 3 the arm is refused, also above 99            VortexAccessSetupValues
# AVOID_OBS_DELAY    above 0 to 5       with an obstacle function the arm is refused                  VortexAccessSetupValues
# FENCE_RADIUS       30 to 10000        the arm is refused         below 0: the arm is refused        VortexRuleFenceLimits
# FENCE_ALT_MAX      10 to 1000         the arm is refused         below 0: the arm is refused        VortexRuleFenceLimits
# FENCE_MARGIN       1 to 10            permitted                  below 0: the arm is refused        VortexRuleFenceLimits
# FENCE_TYPE         a bit mask         with the fence on: refused -                                  VortexRuleFenceLimits
# DDS_LOSS_WAIT      10 to 900          off: the hold stays        below 0: 900 s, 1 to 9: 10 s       VortexRuleLossWaitLimits
# DDS_RC_CUT_CH      1 to 16            the arm is refused         -                                  the companion flights
# DDS_UPD_LOCK       0 to 1800, 30000   off                        each other value above 1800: 1800 VortexAccessUpdateLockHold
SAFETY_PARAMETERS = (
    "FENCE_ENABLE", "FENCE_ACTION", "FENCE_TYPE", "FENCE_RADIUS", "FENCE_ALT_MAX", "FENCE_ALT_MIN", "FENCE_MARGIN",
    "FENCE_OPTIONS", "FENCE_AUTOENABLE", "FENCE_BRK_WAIT",
    "FS_THR_ENABLE", "FS_THR_VALUE", "FS_GCS_ENABLE", "FS_GCS_TIMEOUT", "FS_OPTIONS", "FS_EKF_ACTION", "FS_EKF_THRESH",
    "FS_DR_ENABLE", "FS_DR_TIMEOUT", "FS_CRASH_CHECK",
    "BATT_FS_LOW_ACT", "BATT_FS_CRT_ACT", "BATT_LOW_VOLT", "BATT_CRT_VOLT", "BATT_LOW_TIMER", "BATT_LOW_MAH", "BATT_CRT_MAH",
    "RTL_ALT_M", "RTL_ALT_FINAL_M", "ARMING_RUDDER", "ARMING_SKIPCHK", "MAV_CC_PORT", "MAV_PAY_PORTS", "MAV_ADSB_PORT",
    "MAV_GCS_SYSID", "SCR_LD_CHECKSUM", "GUID_LAND_HOLD", "GRIP_ENABLE",
)
# in a build with DDS only
SAFETY_PARAMETERS_DDS = (
    "DDS_ENABLE", "DDS_OPTIONS", "DDS_SP_TIMEOUT", "DDS_HB_TIMEOUT", "DDS_LOSS_ACT", "DDS_LOSS_WAIT", "DDS_RC_CUT_CH",
    "DDS_SERVO_MASK", "DDS_ALT_MIN", "DDS_UPD_LOCK",
)


class GripperWatch:
    '''The drop board on SERIAL2. A hook of the autotest's own link serves it all the time, so no command is lost: it sends
    the HEARTBEAT of the board at 1 Hz, accepts each DO_GRIPPER, and keeps its action'''

    def __init__(self, suite):
        self.suite = suite
        self.board = suite.vortex_payload_board()
        self.actions = []
        self.next_beat = 0
        suite.install_message_hook_context(self.hook)

    def hook(self, mav, m):
        if self.board is None:
            return
        now = self.suite.get_sim_time_cached()
        if now >= self.next_beat:
            self.next_beat = now + 1
            self.board.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GENERIC, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        while True:
            m = self.board.recv_match(blocking=False)
            if m is None:
                return
            if (m.get_type() == "COMMAND_LONG" and m.command == mavutil.mavlink.MAV_CMD_DO_GRIPPER and
                    m.target_component == self.board.mav.srcComponent):
                self.actions.append(int(m.param2))
                self.board.mav.command_ack_send(m.command, mavutil.mavlink.MAV_RESULT_ACCEPTED,
                                                0, 0, m.get_srcSystem(), m.get_srcComponent())

    def close(self):
        (board, self.board) = (self.board, None)
        if board is not None:
            board.close()


class VortexSafetyTests(VortexVehicleSafetyTests):
    '''mixin for the Copter test suite'''

    # ---- the fence ----

    def VortexRuleFenceNoPosition(self):
        '''with FENCE_ACTION 4, a breach with no position. BRAKE needs a position.
        1. Nobody acts: the vehicle waits 2 s for the position, and then it lands (positive control for part 2).
        2. The pilot selects ALT_HOLD in the 2 s: no landing comes, and ALT_HOLD stays.

        The breach is a new ceiling (FENCE_ALT_MAX 10 m) below the vehicle at 20 m, because the height needs no GPS. The
        mode comes in HEARTBEAT, with up to 1 s between two. So the landing must come 1 s to 4 s after the text of the breach.
        In part 2 the hold is 6 s: three times the wait. The speedup is 2: the selection must come in less than 1.5 s of
        vehicle time, and that is 0.75 s of the computer.

        Expected vehicle time: 150 s, 2 flights'''
        BREACH = "Max Alt fence breached"
        self.vortex_fence_wait_open({"FENCE_TYPE": 1, "FENCE_ALT_MAX": 100}, zone=False)
        try:
            def fly_with_no_position():
                self.set_parameter("FENCE_ALT_MAX", 100)
                self.vortex_fault_fly_away(20, 20)
                self.change_mode("LOITER")
                self.set_parameter("FENCE_ENABLE", 1)
                self.vortex_fault_mark()
                self.vortex_fence_wait_lose_position()
                self.vortex_fault_assert_no_text("breached")

            self.start_subtest("nobody acts: a landing after 2 s")
            fly_with_no_position()
            alt = self.vortex_fault_true_alt()
            with self.vortex_fence_wait_mode_guard("ALT_HOLD", "LAND"):
                self.set_parameter("FENCE_ALT_MAX", 10)
                self.vortex_fault_wait_text(BREACH, 5)
                start = self.get_sim_time()
                self.wait_mode("LAND", timeout=10)
                took = self.get_sim_time() - start
                self.progress("the landing came %.1f s after the breach" % took)
                if took < 1 or took > 4:
                    raise NotAchievedException("the landing came %.1f s after the breach, want 2 s" % took)
                self.vortex_fault_wait_lower(alt, 3, 20)
            self.vortex_fault_assert_no_text(self.VX_WAIT_START)
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.vortex_fence_wait_next_flight()

            self.start_subtest("the pilot selects a mode in the 2 s: no landing")
            fly_with_no_position()
            # a mode with no position. The middle of the throttle stick holds the height
            self.change_mode("STABILIZE")
            with self.vortex_fence_wait_mode_guard("STABILIZE", "ALT_HOLD"):
                self.set_parameter("FENCE_ALT_MAX", 10)
                self.vortex_fault_wait_text(BREACH, 5)
                start = self.get_sim_time()
                self.vortex_status_select_mode("ALT_HOLD")
                took = self.get_sim_time() - start
                if took > 1.5:
                    raise NotAchievedException("test error: the selection came %.1f s after the breach" % took)
                self.wait_mode("ALT_HOLD", timeout=5)
                self.vortex_fault_hold(6, "ALT_HOLD")
        finally:
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.vortex_fence_wait_close()

    def VortexRuleFirstBreachFar(self):
        '''a first breach of more than 100 m gives LAND at once, with FENCE_ACTION 4 (stop and wait) and with 1 (RTL): no
        BRAKE, no wait and no return. A breach of 50 m gives BRAKE and the wait (positive control).

        The vehicle is 300 m north of home, and the circle becomes active: the radius is 250 m (50 m outside) or 150 m (150 m
        outside). The limit is 100 m (AC_FENCE_GIVE_UP_DISTANCE), so each breach is 50 m from it. The position error of SITL
        is less than 2 m. The fence is off for 12 s between two parts, because the fence ignores a breach for 10 s after a
        mode change in a breach. LAND starts less than 3 s after the breach: 1 s for the HEARTBEAT, and the text.

        Expected vehicle time: 170 s'''
        self.vortex_fence_wait_open({"FENCE_TYPE": 2, "FENCE_RADIUS": 250}, zone=False)
        try:
            self.vortex_fault_fly_away(20, 300)

            def breach(action, radius):
                self.set_parameter("FENCE_ENABLE", 0)
                self.change_mode("LOITER")
                self.delay_sim_time(12)
                self.set_parameters({"FENCE_ACTION": action, "FENCE_RADIUS": radius})
                self.vortex_fault_mark()
                self.set_parameter("FENCE_ENABLE", 1)
                self.vortex_fault_wait_text("Circle fence breached", 5)

            self.start_subtest("positive control: 50 m outside, a stop and the wait")
            breach(4, 250)
            self.wait_mode("BRAKE", timeout=3)
            self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, self.VX_WAIT_S), 2)

            for (action, name) in ((4, "stop and wait"), (1, "RTL")):
                self.start_subtest("150 m outside, FENCE_ACTION %u (%s): LAND" % (action, name))
                # the change to LOITER is before the guard: breach() selects it
                self.set_parameter("FENCE_ENABLE", 0)
                self.change_mode("LOITER")
                with self.vortex_fence_wait_mode_guard("LOITER", "LAND"):
                    breach(action, 150)
                    self.wait_mode("LAND", timeout=3)
                    self.vortex_fault_landing_continues(self.sim_location())
                self.vortex_fault_assert_no_text(self.VX_WAIT_START, self.VX_WAIT_SAME_WAY, self.VX_WAIT_STRAIGHT)
        finally:
            self.vortex_fence_wait_close()

    def VortexRuleFenceWaitLimits(self):
        '''FENCE_BRK_WAIT with 0, its lowest and highest value, and wrong values. The text at the stop gives the time that the
        vehicle uses: -1 gives 300 s, 1 gives 10 s, 1000 gives 900 s. With 10 the return comes after 10 s
        (positive control). With 0 the vehicle stays in BRAKE: no wait and no return for 20 s, two times the shortest wait.

        Source: AC_Fence_BrakeWait::limit_wait_s(). The battery is good here. The rule for a low battery and the value 0 is
        not in this test. Expected vehicle time: 220 s'''
        (home, texts) = self.vortex_fence_wait_open()
        try:
            self.vortex_fence_wait_hover(home)

            def stop(value):
                self.set_parameter("FENCE_ENABLE", 0)
                self.change_mode("LOITER")
                # the manual recovery of the fence
                self.delay_sim_time(12)
                self.set_parameter("FENCE_BRK_WAIT", value)
                self.vortex_fault_mark()
                self.set_parameter("FENCE_ENABLE", 1)
                self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 5)
                self.wait_mode("BRAKE", timeout=5)

            for (value, wait_s) in ((-1, 300), (1000, 900), (900, 900), (1, 10)):
                self.start_subtest("FENCE_BRK_WAIT %d: %u s" % (value, wait_s))
                stop(value)
                self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, wait_s), 3)

            self.start_subtest("FENCE_BRK_WAIT 0: BRAKE stays")
            stop(0)
            self.vortex_fence_wait_hold("BRAKE", 20)
            self.vortex_fault_assert_no_text(self.VX_WAIT_START)

            self.start_subtest("positive control: FENCE_BRK_WAIT 10, and the return comes")
            stop(10)
            self.vortex_fault_wait_text("%s 10 s" % self.VX_WAIT_START, 3)
            self.vortex_fence_wait_return(texts, 10)
        finally:
            self.vortex_fence_wait_close()

    def VortexRuleFenceOffAndOn(self):
        '''a fence that is off has no breach. When it is on again and the vehicle is above the ceiling still, this is a new
        breach with the normal action. The ceiling is 10 m, and the vehicle holds 20 m.
        1. The first breach: the text, BRAKE and the wait (positive control).
        2. The station selects LOITER and writes FENCE_ENABLE 0. The text "Fence breach cleared" does not come, because the
           vehicle is above the ceiling, and SYS_STATUS shows no breach. FENCE_ENABLE 1 comes less than 10 s after LOITER:
           the breach comes at once. The same with the command DO_FENCE_ENABLE.
        3. With the fence on, LOITER of the station stays for 12 s: the 10 s of the pilot and 2 s more.

        VortexRuleFirstBreachFar has the circle, and VortexRuleFenceWaitLimits has the polygon.
        Expected vehicle time: 80 s'''
        BREACH = "Max Alt fence breached"
        self.vortex_fence_wait_open({"FENCE_TYPE": 1, "FENCE_ALT_MAX": 10}, zone=False)
        try:
            self.vortex_fault_fly_away(20, 20)
            self.change_mode("LOITER")

            def breach(switch_on):
                self.vortex_fault_mark()
                switch_on()
                self.vortex_fault_wait_text(BREACH, 5)
                self.wait_mode("BRAKE", timeout=3)
                self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, self.VX_WAIT_S), 2)

            self.start_subtest("the first breach")
            breach(lambda: self.set_parameter("FENCE_ENABLE", 1))

            for (name, switch_off, switch_on) in (
                    ("the parameter", lambda: self.set_parameter("FENCE_ENABLE", 0),
                     lambda: self.set_parameter("FENCE_ENABLE", 1)),
                    ("the command", self.do_fence_disable, self.do_fence_enable),
            ):
                self.start_subtest("%s switches the fence off and on" % name)
                start = self.get_sim_time()
                self.change_mode("LOITER")
                self.vortex_fault_mark()
                switch_off()
                self.delay_sim_time(2)
                self.vortex_fault_assert_no_text("Fence breach cleared")
                self.assert_mode_is("LOITER")
                m = self.assert_receive_message("SYS_STATUS")
                bit = mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE
                self.vortex_safe_expect("the fence in SYS_STATUS, enabled", m.onboard_control_sensors_enabled & bit, 0)
                self.vortex_safe_expect("the fence in SYS_STATUS, good", m.onboard_control_sensors_health & bit, bit)
                took = self.get_sim_time() - start
                if took > 8:
                    raise NotAchievedException("test error: %.1f s after the change to LOITER, want less than 10 s" % took)
                breach(switch_on)

            self.start_subtest("the fence stays on: the pilot keeps his mode")
            self.change_mode("LOITER")
            self.vortex_fault_mark()
            self.vortex_fault_hold(12, "LOITER")
            self.vortex_fault_assert_no_text("breached")
        finally:
            self.vortex_fence_wait_close()

    # AC_FENCE_MANUAL_RECOVERY_TIME_MIN, in s, and its text
    VX_RECOVERY_S = 10
    VX_RECOVERY = "Manual recovery started"

    def vortex_safe_recovery(self, texts, mode):
        '''a person selects mode in a breach. Returns the vehicle time of the start of the 10 s'''
        self.vortex_fault_mark()
        self.change_mode(mode)
        self.vortex_fault_wait_text(self.VX_RECOVERY, 5)
        return self.vortex_fence_wait_time(texts, self.VX_RECOVERY)

    def vortex_safe_kept_breach(self, texts, start, breach):
        '''the text of the kept breach comes at the end of the 10 s, and not before. The limits are as in
        vortex_fence_wait_took()'''
        self.vortex_fault_wait_text(breach, start + self.VX_RECOVERY_S + 5 - self.get_sim_time())
        took = self.vortex_fence_wait_time(texts, breach) - start
        self.progress("the text (%s) came %.1f s after the mode change" % (breach, took))
        if took < self.VX_RECOVERY_S - self.VX_WAIT_EARLY_S or took > self.VX_RECOVERY_S + self.VX_WAIT_LATE_S:
            raise NotAchievedException("(%s) came after %.1f s, want %u s" % (breach, took, self.VX_RECOVERY_S))

    def VortexRuleFenceSecondBreach(self):
        '''the owner rule of 2026-12-25: after a mode change in a breach a person has 10 s with no fence action. A second
        breach in this time has its action at the end of the 10 s, if it is still there.
        1. The vehicle is outside the circle, and it stops (BRAKE). The person selects LOITER and flies into the zone. The
           breach of the zone gives its text, BRAKE and the wait after 10 s, and not before.
        2. The same with the second breach at the circle, but it ends after 3 s: no action for 15 s. FENCE_STATUS shows
           that the breach was there. The person knows the breach of the zone, which stays: it gives no action too.
        3. The same with the second breach at the ceiling, and the RC link is lost: the RTL of the failsafe starts the 10 s
           again, and it continues after them.

        The zone starts 6 m from the vehicle, and 3 m/s are sufficient to enter it in the 10 s. In parts 2 and 3 the limit
        moves, and not the vehicle, so that the time is exact. The return has 3 m/s: 40 m need more than 10 s, so the
        vehicle does not land before the end of part 3.

        VortexRuleFenceSecondBreachThrottle has a mode with a manual throttle. Expected vehicle time: 160 s'''
        CIRCLE = "Circle fence breached"
        CEILING = "Max Alt fence breached"
        far = {"FENCE_RADIUS": 300, "FENCE_ALT_MAX": 200}
        (home, texts) = self.vortex_fence_wait_open(dict(far, FENCE_TYPE=7))
        try:
            self.vortex_fault_zone_fly_to_start(home)

            self.start_subtest("the first breach is the circle, and the person flies into the zone")
            self.set_parameter("FENCE_RADIUS", 30)
            self.vortex_fault_wait_text(CIRCLE, 5)
            self.vortex_fault_wait_text(self.VX_WAIT_START, 5)
            self.wait_mode("BRAKE", timeout=5)
            start = self.vortex_safe_recovery(texts, "LOITER")
            with self.vortex_fence_wait_mode_guard("LOITER", "BRAKE"):
                self.set_rc(2, 1650)
                while self.vortex_fault_zone_depth(home) < 2:
                    if self.get_sim_time() > start + 8:
                        raise NotAchievedException("test error: the vehicle is not in the zone after 8 s")
                self.set_rc(2, 1500)
                self.assert_mode_is("LOITER")
                self.vortex_safe_kept_breach(texts, start, self.VX_ZONE_BREACH)
                self.wait_mode("BRAKE", timeout=3)
                self.vortex_fault_wait_text("%s %u s" % (self.VX_WAIT_START, self.VX_WAIT_S), 2)
            self.vortex_fault_assert_no_text(CIRCLE)

            self.start_subtest("the second breach ends in the 10 s")
            self.set_parameters(far)
            self.delay_sim_time(1)
            start = self.vortex_safe_recovery(texts, "LOITER")
            count = self.assert_receive_message("FENCE_STATUS", timeout=3).breach_count
            with self.vortex_fence_wait_mode_guard("LOITER"):
                self.set_parameter("FENCE_RADIUS", 30)
                self.delay_sim_time(3)
                if self.assert_receive_message("FENCE_STATUS", timeout=3).breach_count <= count:
                    raise NotAchievedException("test error: FENCE_STATUS has no new breach")
                self.set_parameters(far)
                if self.get_sim_time() > start + 9:
                    raise NotAchievedException("test error: the second breach was not back in time")
                self.vortex_fault_hold(15, "LOITER")
            self.vortex_fault_assert_no_text("breached")

            self.start_subtest("the return of an RC loss continues")
            self.set_parameter("WP_SPD", 3)
            self.vortex_safe_recovery(texts, "ALT_HOLD")
            self.vortex_fault_mark()
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe", 5)
            self.vortex_fault_wait_text(self.VX_RECOVERY, 5)
            start = self.vortex_fence_wait_time(texts, self.VX_RECOVERY)
            self.wait_mode("RTL", timeout=5)
            with self.vortex_fence_wait_mode_guard("RTL"):
                # the vehicle is at 40 m
                self.set_parameter("FENCE_ALT_MAX", 20)
                self.vortex_safe_kept_breach(texts, start, CEILING)
                self.vortex_fault_wait_text(self.VX_WAIT_NO_STOP, 2)
                self.vortex_fault_hold(3, "RTL")
            self.vortex_fault_assert_no_text(self.VX_WAIT_START)
        finally:
            self.vortex_fence_wait_close()

    def VortexRuleFenceSecondBreachThrottle(self):
        '''the kept breach of VortexRuleFenceSecondBreach never stops the motors in flight. The vehicle is above the zone at
        300 m and stops (BRAKE). The person selects STABILIZE, and a second breach comes at the circle. The throttle stick
        goes to zero 1.7 s before the end of the 10 s: the vehicle falls. At the end BRAKE comes, the vehicle stays
        armed, and BRAKE stops the fall: the throttle stick stays at zero, and the vehicle holds its height.

        Positive control: the fence comes on in STABILIZE with a zero throttle, and no person had the 10 s. This is the rule
        of ArduPilot: the vehicle disarms at once. It proves that the vehicle sees a zero throttle.

        The fall: 1.7 s give less than 17 m/s and 15 m, and BRAKE then needs less than 100 m (calculated: 3 s to change the
        acceleration, at the largest speed of a fall in SITL, 19 m/s, and then 7.5 m/s/s). In the control the vehicle falls
        for less than 4 s, that is 80 m with no air drag. The vehicle needs 0.4 s to accept a zero
        throttle. The speedup is 2: the check of a stick needs 0.2 s of the computer, and the stick has 1 s.

        Expected vehicle time: 130 s'''
        (_, texts) = self.vortex_fence_wait_open({"FENCE_TYPE": 6, "FENCE_RADIUS": 300, "WP_SPD_UP": 10})
        try:
            self.set_parameter("FENCE_ENABLE", 0)
            self.vortex_fault_fly_away(300, 45)

            self.start_subtest("a zero throttle at the end of the 10 s")
            self.vortex_fault_mark()
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_fault_wait_text(self.VX_ZONE_BREACH, 5)
            self.vortex_fault_wait_text(self.VX_WAIT_START, 5)
            self.wait_mode("BRAKE", timeout=5)
            self.set_rc(3, 1500)
            start = self.vortex_safe_recovery(texts, "STABILIZE")
            with self.vortex_fence_wait_mode_guard("STABILIZE", "BRAKE"):
                self.set_parameter("FENCE_RADIUS", 30)
                # the guard examines the mode. A check of the mode here waits for a HEARTBEAT, up to 1 s
                self.delay_sim_time(start + 8.3 - self.get_sim_time())
                self.set_rc(3, 1000)
                if self.get_sim_time() > start + 9.3:
                    raise NotAchievedException("test error: the throttle stick was too late")
                self.vortex_safe_kept_breach(texts, start, "Circle fence breached")
                self.wait_mode("BRAKE", timeout=3)
                # less than the wait of 20 s
                self.vortex_fault_hold(10, "BRAKE")
                if not self.armed():
                    raise NotAchievedException("the kept breach stopped the motors in flight")
                height = self.get_altitude(relative=True)
                self.progress("the height after the fall is %.1f m" % height)
                if height < 150:
                    raise NotAchievedException("BRAKE did not stop the fall in time: the height is %.1f m" % height)
                self.vortex_fault_hold(3, "BRAKE", alt_ref=self.vortex_fault_true_alt(), alt_limit=2)

            self.start_subtest("positive control: a new breach with a zero throttle")
            self.set_parameter("FENCE_ENABLE", 0)
            self.delay_sim_time(1)
            self.set_rc(3, 1500)
            self.vortex_fault_mark()
            self.change_mode("STABILIZE")
            self.vortex_fault_assert_no_text(self.VX_RECOVERY)
            self.set_rc(3, 1000)
            self.delay_sim_time(0.7)
            self.set_parameter("FENCE_ENABLE", 1)
            self.wait_disarmed(timeout=4)
            height = self.get_altitude(relative=True)
            if height < 5:
                raise NotAchievedException("test error: the disarm came at %.1f m, it must be in flight" % height)
        finally:
            self.vortex_fence_wait_close()

    def VortexRuleFenceLimits(self):
        '''the values of the fence that limit nothing, or that are wrong, stop the arm, with a text that names the cause: a
        radius of 0 or below, a ceiling of 0 or below, a margin below 0, a margin larger than the radius, and no type. With
        the lowest correct values the vehicle arms (positive control). A text of more than 50 characters comes in parts, so
        the test looks for the start of the text. Expected vehicle time: 150 s'''
        good = {"FENCE_TYPE": 3, "FENCE_RADIUS": 30, "FENCE_ALT_MAX": 10, "FENCE_MARGIN": 2, "FENCE_ACTION": 4,
                "FENCE_BRK_WAIT": 300}
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameters(good)
            self.set_parameter("FENCE_ENABLE", 1)
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle()
            for (name, value, text) in (
                    ("FENCE_RADIUS", 0, "Circle FENCE_MARGIN is greater"),
                    ("FENCE_RADIUS", -1, "Invalid Circle FENCE_RADIUS value"),
                    ("FENCE_RADIUS", 1, "Circle FENCE_MARGIN is greater"),
                    ("FENCE_ALT_MAX", -5, "Invalid FENCE_ALT_MAX value"),
                    ("FENCE_ALT_MAX", 0, ""),       # a breach of the ceiling or of the margin: each one stops the arm
                    ("FENCE_MARGIN", -1, "Invalid FENCE_MARGIN value"),
                    ("FENCE_TYPE", 0, "Fences enabled, but none selected"),
            ):
                self.start_subtest("%s %s" % (name, value))
                self.set_parameter(name, value)
                self.delay_sim_time(1)
                self.vortex_assert_arm_refused("the station", lambda: self.send_cmd(
                    mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1), text)
                self.set_parameter(name, good[name])
                self.wait_ready_to_arm()
            self.arm_vehicle()
            self.disarm_vehicle()
        finally:
            self.set_parameter("FENCE_ENABLE", 0)
            self.vortex_access_close()

    # ---- the parameters ----

    def VortexRuleParameterNaN(self):
        '''a write of NaN and of infinity to a parameter of a safety function changes nothing, from the station also. The table
        SAFETY_PARAMETERS has the names. A write of a correct value on the same link is accepted (positive control)

        Source: GCS_MAVLINK::handle_param_set(). Expected vehicle time: 60 s'''
        names = list(SAFETY_PARAMETERS)
        if self.vortex_parameter_exists("DDS_ENABLE"):
            names += SAFETY_PARAMETERS_DDS
        self.context_push()
        try:
            before = {name: self.get_parameter(name, verbose=False) for name in names}
            for value in (float("nan"), float("inf"), float("-inf")):
                for name in names:
                    self.mav.mav.param_set_send(self.sysid_thismav(), 1, name.encode(), value,
                                                mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
                # the vehicle processes the messages of one link in their sequence
                self.vortex_assert_answers(self.mav, "after the writes of %s" % value)
                after = {name: self.get_parameter(name, verbose=False) for name in names}
                wrong = ["%s: %s, then %s" % (n, before[n], after[n]) for n in names if after[n] != before[n]]
                if wrong:
                    raise NotAchievedException("a write of %s changed: %s" % (value, "; ".join(wrong)))
            self.vortex_assert_param_write_accepted(self.mav, "FENCE_RADIUS", before["FENCE_RADIUS"] + 10, "station")
            self.set_parameter("FENCE_RADIUS", before["FENCE_RADIUS"])
        finally:
            self.context_pop()

    # ---- the status values ----

    def VortexRuleFailsafeBits(self):
        '''the bits "navigation" (8) and "terrain" (64) of VX_FSAFE come from a real failsafe, on the link of the
        companion and on the signed link of the station.
        1. The GPS is lost in LOITER: the EKF failsafe, and the bit "navigation". The GPS comes back: the value is 0 again.
        2. A mission item needs terrain data, and the terrain function is off: the terrain failsafe, and the bit "terrain".
        Before each fault the value is 0 (positive control).

        The EKF failsafe comes about 9 s after the loss (VortexFaultGPSLoss), and its end less than 60 s after the GPS is
        back. Expected vehicle time: 200 s, 2 flights'''
        mav = mavutil.mavlink
        links = None
        clear = {"SIM_GPS1_ENABLE": 1, "TERRAIN_ENABLE": 1}
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update({"AUTO_OPTIONS": 3, "FENCE_ENABLE": 0})
            links = self.vortex_status_open(parameters)

            self.start_subtest("the navigation failsafe")
            self.vortex_fault_fly_away(20, 20)
            self.change_mode("LOITER")
            links.mark()
            links.expect("VX_FSAFE", 0)
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            links.expect("VX_FSAFE", BIT_NAVIGATION, timeout=30)
            self.wait_mode("ALT_HOLD", timeout=5)
            links.mark()
            links.expect_stays("VX_FSAFE", BIT_NAVIGATION, 3)
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            links.expect("VX_FSAFE", 0, timeout=60)
            links.close()
            self.vortex_fault_end_flight(clear)

            self.start_subtest("the terrain failsafe")
            links = StatusLinks(self, signed=("station",), companion=self.vortex_link(5763),
                                station=self.vortex_signed_station())
            self.install_terrain_handlers_context()
            self.upload_simple_relhome_mission([
                (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
                (mav.MAV_CMD_NAV_WAYPOINT, 100, 0, 0, {"frame": mav.MAV_FRAME_GLOBAL_TERRAIN_ALT}),
                (mav.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])
            self.change_mode("AUTO")
            self.wait_ready_to_arm(timeout=200)
            # as in TerrainFailsafe: the arming check needs the terrain data
            self.set_parameter("TERRAIN_ENABLE", 0)
            links.mark()
            links.expect("VX_FSAFE", 0)
            self.arm_vehicle(force=True)
            self.vortex_fault_wait_text("Failsafe: Terrain", 60)
            links.expect("VX_FSAFE", BIT_TERRAIN)
        finally:
            self.set_rc(3, 1000)
            self.vortex_status_close(links, clear, mission=True)

    def VortexRuleFenceWaitLinks(self):
        '''VX_FWAIT goes only to the companion and to the signed station. In the wait at a fence these links get none:
        1. an unsigned link of the station (no signing key). The link of the companion gets the values (positive control);
        2. the port of a payload board;
        3. the port of the ADS-B receiver. In the parts 2 and 3 the signed station gets the values (positive control).
        USB is the autotest's own link (channel 0): StatusLinks fails the test for each VX_ value on it, in each part.

        In the parts 2 and 3 the port makes signatures (MAV3_OPTIONS 0), so only the class of the link stops the values. The
        test reads for 6 s of the wait of 20 s. Each link must send other messages in this time.

        Expected vehicle time: 220 s, 3 flights'''
        (home, _) = self.vortex_fence_wait_open()
        links = None
        try:
            def in_a_wait(want):
                self.vortex_fence_wait_stop(home, self.VX_WAIT_S)
                links.mark()
                before = dict(links.messages)
                self.delay_sim_time(6)
                links.check()
                self.assert_mode_is("BRAKE")
                for link in links.got:
                    if links.messages[link] == before[link]:
                        raise NotAchievedException("test error: no message on the link %s" % link)
                    count = len(links.values(link, "VX_FWAIT"))
                    self.progress("%u VX_FWAIT on the link %s" % (count, link))
                    if link in want and count < 5:
                        raise NotAchievedException("only %u VX_FWAIT in 6 s on the link %s, want 1 Hz" % (count, link))
                    if link not in want and count != 0:
                        raise NotAchievedException("VX_FWAIT on the link %s" % link)

            self.start_subtest("an unsigned link of the station")
            companion = self.vortex_access_open({"MAV2_OPTIONS": 0})
            links = StatusLinks(self, companion=companion, unsigned=self.vortex_station_link(signed=False))
            in_a_wait(("companion",))
            links.close()
            self.vortex_fence_wait_next_flight()

            self.set_parameters({"MAV_CC_PORT": -1, "MAV3_OPTIONS": 0})
            self.vortex_set_signing_key(self.VORTEX_SIGNING_KEY)
            for (what, parameters) in (
                    ("payload", {"MAV_PAY_PORTS": 1 << 2}),
                    ("adsb", {"MAV_PAY_PORTS": 0, "MAV_ADSB_PORT": 2}),
            ):
                self.start_subtest("SERIAL2 is the port: %s" % what)
                self.set_parameters(parameters)
                self.reboot_sitl()
                self.wait_ready_to_arm()
                links = StatusLinks(self, signed=("station",), station=self.vortex_signed_station(),
                                    **{what: self.vortex_link(5763)})
                self.vortex_sign(links.conns[what])
                in_a_wait(("station",))
                links.close()
                self.vortex_fence_wait_next_flight()
        finally:
            if links is not None:
                links.close()
            self.disarm_vehicle(force=True)
            self.vortex_set_signing_key(bytes(32))
            self.vortex_fence_wait_close()

    # ---- the load in the gripper ----

    def VortexRuleLoadStays(self):
        '''no failsafe and no thrust loss releases the load, with the values of the aircraft that has a drop board: the
        MAVLink gripper, GRIP_AUTOCLOSE 0, FS_OPTIONS 24 and FLIGHT_OPTIONS with no bit 2. The test plays the drop board.
        1. In one flight: an RC loss (RTL), a GPS loss (EKF failsafe, ALT_HOLD), and a critical battery (LAND) down to the
           automatic disarm. The board gets no release. Then the station releases (positive control).
        2. A motor with 50 % of its thrust, until the text of the thrust loss (VortexFaultMotor): no release. The same with
           FLIGHT_OPTIONS bit 2: the release comes (positive control of the detection).

        The text of the thrust loss and the release of bit 2 are in the same function (thrust_loss_check()), so 3 s after the
        text are sufficient. Expected vehicle time: 350 s, 3 flights'''
        clear = {
            "SIM_RC_FAIL": 0,
            "SIM_GPS1_ENABLE": 1,
            "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
            "SIM_ENGINE_FAIL": 0,
            "SIM_ENGINE_MUL": 0,
        }
        watch = None
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(self.vortex_fault_battery_params())
            parameters.update({"GRIP_AUTOCLOSE": 0, "FLIGHT_OPTIONS": 0, "BATT_LOW_TIMER": 2, "FENCE_ENABLE": 0})
            parameters.update(clear)
            self.set_parameters(parameters)
            self.vortex_payload_setup(gripper=True)

            def start():
                '''the board has the load'''
                nonlocal watch
                watch = GripperWatch(self)
                self.wait_ready_to_arm()
                self.vortex_command_result(self.mav, mavutil.mavlink.MAV_CMD_DO_GRIPPER, 1, GRAB)
                self.vortex_safe_wait("the grab at the board", lambda: GRAB in watch.actions, 10)

            def assert_no_release(what):
                self.drain_mav()
                if RELEASE in watch.actions:
                    raise NotAchievedException("the board got a release: %s" % what)

            def next_flight():
                watch.close()
                self.vortex_fault_end_flight(clear)
                self.vortex_fault_mark()

            start()
            self.vortex_fault_fly_away(20, 60)
            self.vortex_fault_mark()

            self.start_subtest("an RC loss")
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=20)
            self.delay_sim_time(5)
            assert_no_release("RC loss")
            self.set_parameter("SIM_RC_FAIL", 0)
            self.delay_sim_time(2)

            self.start_subtest("a GPS loss")
            self.change_mode("LOITER")
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            self.vortex_fault_wait_text("EKF Failsafe", 30)
            self.wait_mode("ALT_HOLD", timeout=5)
            self.delay_sim_time(3)
            assert_no_release("EKF failsafe")
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.vortex_fault_wait_text("EKF Failsafe Cleared", 60)

            self.start_subtest("a critical battery, down to the disarm")
            self.change_mode("LOITER")
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery 1 is critical", 20)
            self.wait_mode("LAND", timeout=5)
            self.wait_disarmed(timeout=120)
            assert_no_release("critical battery and landing")

            self.progress("positive control: the release of the station comes to the board")
            self.vortex_command_result(self.mav, mavutil.mavlink.MAV_CMD_DO_GRIPPER, 1, RELEASE)
            self.vortex_safe_wait("the release at the board", lambda: RELEASE in watch.actions, 10)
            next_flight()

            for (options, released) in ((0, False), (4, True)):
                self.start_subtest("a thrust loss with FLIGHT_OPTIONS %u" % options)
                self.set_parameter("FLIGHT_OPTIONS", options)
                start()
                self.takeoff(40, mode="LOITER")
                self.vortex_fault_mark()
                self.set_parameters({"SIM_ENGINE_FAIL": 1 << 1, "SIM_ENGINE_MUL": 0.5})
                self.vortex_fault_wait_text("Potential Thrust Loss (2)", 60)
                self.delay_sim_time(3)
                self.drain_mav()
                if (RELEASE in watch.actions) != released:
                    raise NotAchievedException("a thrust loss with FLIGHT_OPTIONS %u: the board got %s" %
                                               (options, watch.actions))
                next_flight()
        finally:
            if watch is not None:
                watch.close()
            self.set_parameters(clear)
            self.set_rc(3, 1000)
            self.vortex_access_close()

    # ---- the missions of the companion, and the texts of the start ----

    def VortexRuleCompanionMission(self):
        '''the companion changes the mission in flight over its restricted link. A stopped upload leaves the
        old mission, and the flight continues on its way. Then the companion joins a second path to the mission, and then it
        cuts the mission after the present item: the vehicle has each new list, AUTO and the present item stay, and the vehicle
        ends at the last item of the cut mission (positive controls of the stopped upload).

        VortexMissionUploadStopped and VortexMissionAppendCutJoin have the uploads of the station.
        Expected vehicle time: 120 s'''
        mav = mavutil.mavlink
        PRESENT = 2
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open({"AUTO_OPTIONS": 3})
            self.wait_ready_to_arm()

            def path(points):
                return self.vortex_safe_items([(mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 20)] +
                                              [(mav.MAV_CMD_NAV_WAYPOINT, n, e, 20) for (n, e) in points])
            # 500 m at 10 m/s: the three uploads come before the end of the leg
            first = [(500, 0), (500, 80)]
            self.vortex_safe_start_mission(path(first))
            self.send_cmd(mav.MAV_CMD_MISSION_START)
            self.wait_current_waypoint(PRESENT, timeout=60)

            self.start_subtest("a stopped upload")
            self.vortex_safe_stopped_upload(companion, path([(0, 500)]), "in flight")
            self.assert_mode_is("AUTO")
            self.assert_current_waypoint(PRESENT)
            self.wait_groundspeed(5, 20, timeout=10)

            self.start_subtest("a join, and a cut after the present item")
            self.vortex_safe_upload_accepted(companion, path(first + [(400, 80), (400, 0)]), "with a second path")
            self.assert_current_waypoint(PRESENT)
            self.vortex_safe_upload_accepted(companion, path(first[:1]), "that ends at the present item")
            self.assert_current_waypoint(PRESENT)
            self.assert_mode_is("AUTO")
            place = self.offset_location_ne(self.home_position_as_mav_location(), *first[0])
            self.vortex_safe_wait("5 m from the last item", lambda: self.get_distance(self.mav.location(), place) < 5, 90)
            # the old path goes on to the east: the vehicle must stay
            self.delay_sim_time(10)
            distance = self.get_distance(self.mav.location(), place)
            if distance > 5:
                raise NotAchievedException("the vehicle is %.1f m from the last item of the cut mission" % distance)
        finally:
            self.vortex_access_close(companion, mission=True)

    def VortexRuleSigningKeyText(self):
        '''with MAV_CC_PORT set and no signing key, the station gets the warning one time after the boot. With a key,
        and with no companion port, no warning comes: the waits are 20 s, and the warning came in less time in the first part.
        The vehicle is disarmed. Expected vehicle time: 80 s, 4 reboots'''
        WARNING = "No MAVLink signing key: links are not protected"
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            def boot(port):
                self.set_parameters({"MAV_CC_PORT": port, "MAV_GCS_SYSID": self.mav.source_system})
                self.vortex_fault_mark()
                self.reboot_sitl()

            self.start_subtest("a companion port and no key: the warning")
            boot(2)
            self.vortex_fault_wait_text(WARNING, 20)
            self.delay_sim_time(20)
            count = self.vortex_fault_texts().count(WARNING)
            if count != 1:
                raise NotAchievedException("the station got the warning %u times, want 1" % count)

            self.start_subtest("no companion port: no warning")
            boot(-1)
            self.delay_sim_time(20)
            self.vortex_fault_assert_no_text(WARNING)

            self.start_subtest("a companion port and a key: no warning")
            self.vortex_set_signing_key(self.VORTEX_SIGNING_KEY)
            boot(2)
            self.delay_sim_time(20)
            self.vortex_fault_assert_no_text(WARNING)
        finally:
            self.vortex_set_signing_key(bytes(32))
            self.vortex_access_close()

    def VortexRuleBuildIdentity(self):
        '''@SYS/build.json has image_sha256 null while image_hash_state is "pending", and the correct sum only
        with "done". The text "Build <sha12> img <sha12>" and the log message VBLD have the same commit and the same sum as the
        file. A VBLD message of the state pending has no sum.

        A fast computer ends the calculation before the first read. So the test does not demand the state "pending": it only
        examines it if it comes. test_build_identity_state.cpp proves that state. BuildIdentity has the other fields.
        Expected vehicle time: 30 s'''
        with open(self.binary, "rb") as f:
            want = hashlib.sha256(f.read()).hexdigest()
        self.context_push()
        self.context_collect("STATUSTEXT")
        try:
            self.set_parameter("LOG_DISARMED", 1)
            self.vortex_fault_mark()
            self.reboot_sitl()
            tstart = self.get_sim_time()
            while True:
                if self.get_sim_time() - tstart > 120:
                    raise NotAchievedException("the calculation of the sum did not end in 120 s")
                identity = json.loads(self.fetch_file_via_ftp("@SYS/build.json"))
                (state, image) = (identity["image_hash_state"], identity["image_sha256"])
                if state == "done":
                    break
                self.vortex_safe_expect("image_hash_state", state, "pending")
                self.vortex_safe_expect("image_sha256 in the state pending", image, None)
            self.vortex_safe_expect("image_sha256 in the state done", image, want)

            pattern = r"Build ([0-9a-f]{12})( dirty)? img ([0-9a-f]{12})"
            self.wait_statustext(pattern, regex=True, check_context=True, timeout=120)
            match = [found for found in (re.search(pattern, line) for line in self.vortex_fault_texts()) if found][0]
            self.delay_sim_time(5)      # the logger writes the message
            dfreader = self.dfreader_for_current_onboard_log()
            record = None
            while True:
                m = dfreader.recv_match(type="VBLD")
                if m is None:
                    break
                self.progress("VBLD: %s" % str(m))
                if m.HSt == 1:
                    record = m
                else:
                    self.vortex_safe_expect("the state in VBLD", m.HSt, 0)
                    self.vortex_safe_expect("the sum in VBLD in the state pending", m.Img, "")
            if record is None:
                raise NotAchievedException("no VBLD message with a finished calculation")
            for (what, commit, image) in (("the text", match.group(1), match.group(3)),
                                          ("VBLD", record.Src[:12], record.Img[:12])):
                self.vortex_safe_expect("the commit of %s" % what, commit, identity["source_sha"][:12])
                self.vortex_safe_expect("the sum of %s" % what, image, want[:12])
        finally:
            self.context_pop()
            self.reboot_sitl()

    # ---- with DDS ----

    def VortexRuleCutOffRally(self):
        '''with the RC cut-off on, an upload and a clear of the rally points by the companion get DENIED, and the
        points stay, disarmed and in flight. After the cut-off the companion uploads and clears them (positive control). This
        test needs a build with DDS. Expected vehicle time: 70 s'''
        mav = mavutil.mavlink
        RALLY = mav.MAV_MISSION_TYPE_RALLY
        self.vortex_access_need_dds()
        self.context_push()
        companion = None
        try:
            companion = self.vortex_access_open()
            self.wait_ready_to_arm()
            home = self.home_position_as_mav_location()

            def points(north):
                items = []
                for east in (0, 40):
                    loc = self.offset_location_ne(home, north, east)
                    items.append((mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, mav.MAV_CMD_NAV_RALLY_POINT, 0, 0, 0, 0,
                                  int(loc.lat * 1e7), int(loc.lng * 1e7), 20))
                return items

            def stored():
                return [(m.x, m.y) for m in self.download_using_mission_protocol(RALLY)]

            def clear():
                self.vortex_drain(companion)
                companion.mav.mission_clear_all_send(self.sysid_thismav(), 1, RALLY)
                m = self.vortex_wait_on(companion, "MISSION_ACK", 10, lambda m: m.mission_type == RALLY)
                return None if m is None else m.type

            old = [(p[6], p[7]) for p in points(100)]
            self.vortex_safe_expect("the upload of the station",
                                    self.vortex_mission_upload_result(self.mav, RALLY, points(100)), mav.MAV_MISSION_ACCEPTED)
            for (where, north) in (("disarmed", 200), ("in flight", 250)):
                self.start_subtest("the cut-off is on, %s" % where)
                if where == "in flight":
                    self.vortex_fault_fly_away(15, 20)
                self.vortex_safe_cut_off(True)
                self.vortex_safe_expect("an upload with the cut-off on, %s" % where,
                                        self.vortex_mission_upload_result(companion, RALLY, points(150)),
                                        mav.MAV_MISSION_DENIED)
                self.vortex_safe_expect("a clear with the cut-off on, %s" % where, clear(), mav.MAV_MISSION_DENIED)
                self.vortex_safe_expect("the rally points", stored(), old)

                self.progress("positive control: the cut-off is off")
                self.vortex_safe_cut_off(False)
                old = [(p[6], p[7]) for p in points(north)]
                self.vortex_safe_expect("an upload after the cut-off, %s" % where,
                                        self.vortex_mission_upload_result(companion, RALLY, points(north)),
                                        mav.MAV_MISSION_ACCEPTED)
                self.vortex_safe_expect("the new rally points", stored(), old)
            self.vortex_safe_expect("a clear after the cut-off", clear(), mav.MAV_MISSION_ACCEPTED)
            self.vortex_safe_expect("the rally points after the clear", stored(), [])
        finally:
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1500)
            self.set_rc(3, 1000)
            self.disarm_vehicle(force=True)
            self.clear_mission(RALLY)
            self.vortex_access_close(companion)

    def VortexRuleLossNoPosition(self):
        '''the companion is lost, and the loss action RTL is not possible, because the GPS is lost also: the vehicle
        lands (return, land, hold is the sequence). With a position the same loss gives the return (positive control).

        FS_EKF_ACTION is 0 (report only), and not the 2 of the aircraft: with 2 the EKF failsafe selects ALT_HOLD first and
        ends the control of the companion. The heartbeat comes from vortex_dds_agent.py. The loss comes 5 s
        (DDS_HB_TIMEOUT) after the last heartbeat. The position is lost before the companion stops: the test waits for the
        text of the EKF failsafe.

        LIMIT: with no position the vehicle does not hold its place, so the test stops the flight before the touchdown.
        This test needs a build with DDS. Expected vehicle time: 130 s'''
        self.vortex_access_need_dds()
        self.context_push()
        self.context_collect("STATUSTEXT")
        companion = None
        agent = DDSAgent()
        try:
            companion = self.vortex_dds_companion_open(agent)
            self.set_parameters({"DDS_LOSS_ACT": 1, "FS_EKF_ACTION": 0})
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            self.vortex_fault_fly_away(20, 60)

            self.start_subtest("positive control: with a position the vehicle returns")
            # the flight to this place was a target of the station: it ended the control of the companion
            self.vortex_safe_hold_start(agent, "ExtCtrl: companion lost, returning")
            self.vortex_fence_wait_comes_home(5)
            agent.beating = True

            self.start_subtest("with no position the vehicle lands")
            self.change_mode("LOITER")
            self.wait_groundspeed(0, 1, timeout=20)
            self.change_mode("GUIDED")
            self.delay_sim_time(3)
            self.vortex_fault_mark()
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            self.vortex_fault_wait_text("EKF Failsafe", 30)
            self.assert_mode_is("GUIDED")
            self.vortex_fault_assert_no_text("companion lost")
            alt = self.vortex_fault_true_alt()
            with self.vortex_fence_wait_mode_guard("GUIDED", "LAND"):
                agent.beating = False
                self.vortex_fault_wait_text("ExtCtrl: companion lost, landing", self.VX_SILENT_TIMEOUT_S + 5)
                self.vortex_fault_wait_text("requires position", 2)
                self.wait_mode("LAND", timeout=5)
                self.vortex_fault_wait_lower(alt, 3, 30)
            self.vortex_fault_assert_no_text("returning")
        finally:
            agent.stop()
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def vortex_safe_hold_start(self, agent, lost):
        '''the station gives the control to the companion in GUIDED, and then the companion stops: the loss action starts
        with the text lost'''
        agent.beating = True
        self.change_mode("LOITER")
        self.wait_groundspeed(0, 1, timeout=30)
        self.change_mode("GUIDED")
        # the vehicle hears the companion, and the control starts
        self.delay_sim_time(2)
        self.vortex_fault_mark()
        agent.beating = False
        self.vortex_fault_wait_text(lost, self.VX_SILENT_TIMEOUT_S + 5)

    def VortexRuleHoldEnds(self):
        '''one table: each way that ends the hold in GUIDED after a companion loss, or that does not end it. The wait
        is 15 s (DDS_LOSS_WAIT).

        A way that ends the hold with no return: the mode that the act gives stays for 5 s longer than the complete wait. Its
        text "wait ended" comes if the mode is GUIDED still. A way that gives the return: it comes at the end of the wait
        (1 s early to 3 s late: the text needs less than 1 s to come here), or at once with a low battery. "Nobody acts" is
        the positive control of each row with no return.

        VortexFaultCompanionLossWait has the wait in a segment of a mission. The setpoint of a companion that comes back is in
        the flights of Tools/ros2/companion_control_tests (an_act_ends_the_wait_after_a_loss). This test needs a build with
        DDS. Expected vehicle time: 420 s'''
        self.vortex_access_need_dds()
        WAIT_S = 15
        LOST = "ExtCtrl: companion lost, holding, home in %u s" % WAIT_S
        RETURN = "ExtCtrl: companion lost, returning"
        ENDED = "ExtCtrl: wait ended, no return"
        mav = mavutil.mavlink
        clear = {"SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V, "SIM_RC_FAIL": 0}
        self.context_push()
        self.context_collect("STATUSTEXT")
        texts = self.vortex_collect_timed_texts()
        companion = None
        agent = DDSAgent()

        def switch():
            # FLTMODE5 of the test suite is LOITER
            self.set_rc(5, 1650)

        def yaw_stick():
            self.set_rc(4, 1700)
            self.delay_sim_time(2)
            self.set_rc(4, 1500)

        def target():
            here = self.mav.location()
            self.vortex_fault_reposition(self.offset_location_ne(here, 5, 0), 20, mav.MAV_RESULT_ACCEPTED)

        def heartbeat():
            agent.beating = True

        # the way, the act, the mode after it, the text of the end, and "late", "at once" or None for the return
        table = (
            ("the time: nobody acts", None, "SMART_RTL", RETURN, "late"),
            ("the companion: its heartbeat comes back, and it sends no setpoint", heartbeat, "SMART_RTL", RETURN, "late"),
            ("a person at the station selects a mode", lambda: self.vortex_status_select_mode("LOITER"), "LOITER",
             None, None),
            ("a person at the station selects the same mode", lambda: self.vortex_status_select_mode("GUIDED"), "GUIDED",
             ENDED, None),
            ("a person at the station gives a target", target, "GUIDED", ENDED, None),
            ("the pilot moves the mode switch", switch, "LOITER", None, None),
            ("the pilot moves the yaw stick", yaw_stick, "GUIDED", ENDED, None),
            ("the RC link is lost", lambda: self.set_parameter("SIM_RC_FAIL", 1), "RTL", "Radio Failsafe", "at once"),
            # the last one: only a reboot ends a battery failsafe
            ("the battery is low", lambda: self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_LOW_V), "RTL",
             "ExtCtrl: battery low, returning", "at once"),
        )
        try:
            companion = self.vortex_dds_companion_open(agent)
            self.set_parameters(self.vortex_fault_battery_params())
            self.set_parameters({"DDS_LOSS_WAIT": WAIT_S, "BATT_FS_LOW_ACT": 0, "BATT_LOW_TIMER": 2})
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            self.vortex_fault_fly_away(20, 60)
            returned = False
            for (way, act, mode, text, return_comes) in table:
                self.start_subtest(way)
                if returned:
                    # The next return needs a way. The vehicle still flies home here, so its distance tells nothing
                    agent.beating = True
                    self.change_mode("GUIDED")
                    self.fly_guided_move_local(60, 0, 20)
                returned = return_comes is not None
                self.vortex_safe_hold_start(agent, LOST)
                self.assert_mode_is("GUIDED")
                self.delay_sim_time(2)
                if act is not None:
                    act()
                if text is not None:
                    self.vortex_fault_wait_text(text, WAIT_S + 5 if return_comes == "late" else 10)
                self.wait_mode(mode, timeout=5)
                if return_comes is None:
                    self.vortex_fault_hold(WAIT_S + 5, mode)
                    self.vortex_fault_assert_no_text(RETURN, "battery low")
                else:
                    took = self.vortex_fence_wait_time(texts, text) - self.vortex_fence_wait_time(texts, LOST)
                    self.progress("%s: the return came %.1f s after the loss" % (way, took))
                    if return_comes == "late" and not WAIT_S - 1 < took < WAIT_S + 3:
                        raise NotAchievedException("%s: the return came after %.1f s, want %u s" % (way, took, WAIT_S))
                    if return_comes == "at once" and took > WAIT_S - 2:
                        raise NotAchievedException("%s: the return came after %.1f s, want it at once" % (way, took))
                    self.vortex_fence_wait_comes_home(3)
                if way == "the RC link is lost":
                    self.set_parameter("SIM_RC_FAIL", 0)
                    self.delay_sim_time(3)
                # the mode switch goes back to its place. The station then selects the next mode
                self.set_rc(5, 1800)
                self.delay_sim_time(1)
        finally:
            agent.stop()
            self.set_parameters(clear)
            self.set_rc(5, 1800)
            self.set_rc(4, 1500)
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    def VortexRuleLossWaitLimits(self):
        '''DDS_LOSS_WAIT with 0, its lowest and highest value, and wrong values. The text of the loss gives the time that the
        vehicle uses: -1 and 1000 give 900 s, 1 gives 10 s. With 10 the return comes after 10 s (positive control). With 0 the
        vehicle holds in GUIDED: no return for 20 s, two times the shortest wait.

        Source: AP_ExternalControl_LossWait::limit_wait_s(). The heartbeat comes from vortex_dds_agent.py. This test needs a
        build with DDS. Expected vehicle time: 180 s'''
        self.vortex_access_need_dds()
        LOST = "ExtCtrl: companion lost, holding"
        self.context_push()
        self.context_collect("STATUSTEXT")
        texts = self.vortex_collect_timed_texts()
        companion = None
        agent = DDSAgent()
        try:
            companion = self.vortex_dds_companion_open(agent)
            self.vortex_dds_wait(agent.heard, "companion heartbeat", 30)
            self.vortex_fault_fly_away(20, 60)
            for (value, wait_s) in ((-1, 900), (1000, 900), (900, 900), (1, 10)):
                self.start_subtest("DDS_LOSS_WAIT %d: %u s" % (value, wait_s))
                self.set_parameter("DDS_LOSS_WAIT", value)
                self.vortex_safe_hold_start(agent, "%s, home in %u s" % (LOST, wait_s))

            self.start_subtest("DDS_LOSS_WAIT 0: the vehicle holds")
            self.set_parameter("DDS_LOSS_WAIT", 0)
            self.vortex_safe_hold_start(agent, LOST)
            self.vortex_fault_hold(20, "GUIDED", dist_limit=3)
            self.vortex_fault_assert_no_text("home in", "returning")

            self.start_subtest("positive control: DDS_LOSS_WAIT 10, and the return comes")
            self.set_parameter("DDS_LOSS_WAIT", 10)
            self.vortex_safe_hold_start(agent, "%s, home in 10 s" % LOST)
            RETURN = "ExtCtrl: companion lost, returning"
            self.vortex_fault_wait_text(RETURN, 15)
            took = self.vortex_fence_wait_time(texts, RETURN) - self.vortex_fence_wait_time(texts, LOST)
            if not 9 < took < 13:
                raise NotAchievedException("the return came after %.1f s, want 10 s" % took)
        finally:
            agent.stop()
            self.set_rc(3, 1000)
            self.vortex_access_close(companion)

    # ---- the lists for arducopter.py ----

    # the reasons of the skips. A run of a test by its name ignores them
    VORTEX_SAFETY_DISABLED = {
        "VortexRuleCutOffRally": DDS_REASON,
        "VortexRuleLossNoPosition": DDS_REASON,
        "VortexRuleHoldEnds": DDS_REASON,
        "VortexRuleLossWaitLimits": DDS_REASON,
    }

    def vortex_safety_tests_copter(self):
        return [
            # the pilot selects a mode in 2 s of vehicle time
            Test(self.VortexRuleFenceNoPosition, speedup=2),
            Test(self.VortexRuleFirstBreachFar, speedup=10),
            Test(self.VortexRuleFenceWaitLimits, speedup=10),
            Test(self.VortexRuleFenceOffAndOn, speedup=10),
            Test(self.VortexRuleFenceSecondBreach, speedup=10),
            # a stick must come in 1 s of vehicle time
            Test(self.VortexRuleFenceSecondBreachThrottle, speedup=2),
            self.VortexRuleFenceLimits,
            self.VortexRuleParameterNaN,
            Test(self.VortexRuleFailsafeBits, speedup=10),
            Test(self.VortexRuleFenceWaitLinks, speedup=10),
            Test(self.VortexRuleLoadStays, speedup=8),
            Test(self.VortexRuleCompanionMission, speedup=8),
            self.VortexRuleSigningKeyText,
            # the calculation of the sum needs time of the computer
            Test(self.VortexRuleBuildIdentity, speedup=1),
            Test(self.VortexRuleCutOffRally, speedup=10),
            # the DDS agent of the test: refer to VortexFaultCompanionSilent
            Test(self.VortexRuleLossNoPosition, speedup=2),
            Test(self.VortexRuleHoldEnds, speedup=2),
            Test(self.VortexRuleLossWaitLimits, speedup=2),
        ]
