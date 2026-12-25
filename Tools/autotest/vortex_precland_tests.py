'''
Tests of the landing pad (owner rulings O3 and O4 of 2026-12-24): the companion
sends LANDING_TARGET, and AC_PrecLand_Limit limits what a landing or a payload
place can do with it.

The Copter test suite uses the class VortexPrecLandTests as a mixin. It uses
the helpers vortex_access_* of vortex_access_tests.py and vortex_fault_* of
arducopter.py.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import math
import types

from pymavlink import mavutil

from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import Test
from vortex_landing_tests import UpdraftMissed
from vortex_sensor_record import SENSOR_SPEEDUP
from vortex_status_tests import FENCE
from vortex_status_tests import OTHER
from vortex_status_tests import RAW_FAILSAFE
from vortex_status_tests import RAW_FENCE_BREACHED
from vortex_status_tests import StatusLinks

NAN = float("nan")


def deck_model(amplitude_m, period_s, phase, descent_ms, height_m, longest_s):
    '''The calculation behind the table "A deck that moves" of section 3.10 of the developer guide: a vehicle with a simple
    vertical controller goes down to a deck that goes up and down as a sine. phase is the phase of the deck at the start, and
    height_m the height above the deck. Returns the time of the first contact, the time of the landing (None: no landing
    in longest_s) and the end of the last time in the air (None: no contact). The numbers of the vehicle are a hover
    throttle of 0.4, a thrust of 6 % of the weight at zero throttle, a motor lag of 0.05 s, and the default gains. Do not
    adjust them to a result of the simulator'''
    STEP = 0.0025
    GRAVITY = 9.81
    HOVER = 0.4
    w = 2 * math.pi / period_s

    def deck(t):
        return amplitude_m * math.sin(w * t + phase)

    def deck_speed(t):
        return amplitude_m * w * math.cos(w * t + phase)

    # up is positive
    height = deck(0) + height_m
    speed = -descent_ms
    target = height
    (accel, integrator, motors, filtered, signs_s) = (0.0, 0.0, HOVER, 0.0, 0.0)
    contact = None
    air_end = None
    t = 0.0
    while t < longest_s:
        target -= descent_ms * STEP
        speed_target = -descent_ms + min(max(target - height, -2.0), 2.0)
        error = min(max(5.0 * (speed_target - speed), -8.0), 8.0) - accel
        throttle = HOVER + 0.05 * error + integrator
        at_lower_limit = throttle <= 0
        if not (at_lower_limit and error < 0):
            integrator = min(max(integrator + 0.1 * error * STEP, -0.8), 0.8)
        motors += (min(max(throttle, 0.0), 1.0) - motors) * STEP / (STEP + 0.05)
        free = GRAVITY * (0.06 + 0.94 * motors / HOVER) - GRAVITY
        height_new = height + speed * STEP + 0.5 * free * STEP * STEP
        if height_new <= deck(t + STEP):
            accel = (deck_speed(t + STEP) - speed) / STEP
            speed = deck_speed(t + STEP)
            height = deck(t + STEP)
            if contact is None:
                contact = air_end = t
        else:
            if contact is not None:
                air_end = t
            accel = free
            speed += free * STEP
            height = height_new
        # the land detector: a filter of 1 Hz, and the signs for 1 s with no interruption
        filtered += (min(max(accel, -60.0), 60.0) - filtered) * STEP / (STEP + 1 / (2 * math.pi))
        signs = at_lower_limit and abs(filtered) <= 1 and abs(speed) < 1
        signs_s = signs_s + STEP if signs else 0.0
        if signs_s >= 1:
            return (contact, t, air_end)
        t += STEP
    return (contact, None, air_end)


class LandingPad:
    '''A landing pad and a companion that sees it. For each LOCAL_POSITION_NED of the vehicle the companion sends one
    LANDING_TARGET, with the time of that position. All positions are north and east of the start place, in m, from the
    estimate of the vehicle: this is the frame of the limits'''

    # The backend and the estimator need 2 s of data with at most 0.5 s between two messages. A camera has 10 Hz to 30 Hz
    RATE_HZ = 20

    def __init__(self, suite, conn):
        self.suite = suite
        self.conn = conn
        self.place = None       # a function: (seconds since show(), north, east of the vehicle) to the place of the pad
        self.shown_s = 0
        self.age_s = 0          # the age that the companion gives to its data
        self.values_bad = False
        self.sent = 0
        self.track = []         # (time in s, north, east, height, horizontal speed)
        self.texts = []         # (index in track, text)
        self.true_track = []    # (north, east) of the simulator
        self.zero = (0, 0, 0)
        self.true_zero = None
        self.descent_index = 0
        self.hidden_m = 0       # the height at the last hide()
        self.record = suite.vortex_sensor_record("landing pad")
        self.record.attach(conn)
        suite.set_message_rate_hz("LOCAL_POSITION_NED", self.RATE_HZ)
        suite.install_message_hook_context(self.hook)
        self.run(1)
        self.set_start()

    def hook(self, mav, m):
        kind = m.get_type()
        if m.get_srcSystem() != self.suite.sysid_thismav() or m.get_srcComponent() != 1:
            return
        if kind == "STATUSTEXT":
            self.texts.append((len(self.track) - 1, m.text))
        elif kind == "SIMSTATE":
            here = (m.lat * 1e-7, m.lng * 1e-7)
            if self.true_zero is None:
                self.true_zero = here
            m_per_deg = 111319.5
            self.true_track.append(((here[0] - self.true_zero[0]) * m_per_deg,
                                    (here[1] - self.true_zero[1]) * m_per_deg * math.cos(math.radians(here[0]))))
        elif kind == "LOCAL_POSITION_NED":
            now = m.time_boot_ms * 0.001
            (north, east, height) = (m.x - self.zero[0], m.y - self.zero[1], self.zero[2] - m.z)
            self.track.append((now, north, east, height, math.hypot(m.vx, m.vy)))
            if self.place is not None:
                (pad_north, pad_east) = self.place(now - self.shown_s, north, east)
                self.send(now, pad_north - north, pad_east - east, max(height, 0.05))
            else:
                self.record.stopped()

    def send(self, now, north, east, down):
        '''the position of the pad from the vehicle. LOCAL_FRD is north and east, turned by the yaw'''
        attitude = self.suite.mav.messages.get("ATTITUDE")
        if attitude is None:
            self.record.stopped()
            return
        (c, s) = (math.cos(attitude.yaw), math.sin(attitude.yaw))
        conns = [self.conn]
        if self.values_bad:
            north = NAN
            # the same data from the station: it has no message gate, but the backend has the same rule
            conns.append(self.suite.mav)
        distance = math.sqrt(north * north + east * east + down * down)
        if self.values_bad:
            distance = down
        for conn in conns:
            conn.mav.landing_target_send(
                int((now - self.age_s) * 1e6), 0, mavutil.mavlink.MAV_FRAME_LOCAL_FRD, 0, 0,
                distance, 0, 0,
                c * north + s * east, -s * north + c * east, down,
                [1, 0, 0, 0], mavutil.mavlink.LANDING_TARGET_TYPE_VISION_OTHER, 1)
        self.sent += 1
        if self.values_bad or self.age_s != 0:
            # the test wants a refusal
            self.record.stopped()
        else:
            self.record.sent(self.conn, now * 1000, now * 1000)
        # nothing else reads this link. A full link of the vehicle drops messages
        while self.conn.recv_msg() is not None:
            pass

    def set_start(self, on_ground=True):
        '''the start place is the present place of the vehicle. In flight the height keeps its zero'''
        (_, north, east, height, _) = self.track[-1]
        if not on_ground:
            height = 0
        self.zero = (self.zero[0] + north, self.zero[1] + east, self.zero[2] - height)
        self.true_zero = None

    def show(self, place):
        '''the companion sees a pad: (north, east), or a function (refer to self.place)'''
        self.shown_s = self.track[-1][0]
        self.place = place if callable(place) else lambda t, north, east: place

    def hide(self):
        '''the companion sees no pad'''
        self.place = None
        self.hidden_m = self.height()

    def now(self):
        return self.track[-1]

    def height(self):
        return self.now()[3]

    def distance(self, north=0, east=0):
        return math.hypot(self.now()[1] - north, self.now()[2] - east)

    def run(self, seconds):
        '''the vehicle time goes on'''
        self.suite.delay_sim_time(seconds)

    def wait(self, what, timeout, until):
        tstart = self.suite.get_sim_time()
        while not until():
            if self.suite.get_sim_time() - tstart > timeout:
                raise NotAchievedException("%s: not in %u s. The time is %.1f s, the place is %.2f m north, %.2f m east, "
                                           "%.2f m high, the speed is %.2f m/s" % ((what, timeout) + self.now()))

    def mark(self):
        '''the start of the part that the next checks use'''
        self.true_track = []
        self.texts = []
        self.descent_index = len(self.track) - 1
        return self.descent_index

    def farthest(self, mark, north=0, east=0):
        '''the largest distance from a place since the mark'''
        return max(math.hypot(p[1] - north, p[2] - east) for p in self.track[mark:])

    def fastest(self, mark):
        return max(p[4] for p in self.track[mark:])

    def climb_rate(self):
        '''the mean climb rate in the last second, in m/s'''
        (end, _, _, height, _) = self.now()
        start = self.track[-1]
        for p in reversed(self.track):
            start = p
            if end - p[0] >= 1:
                break
        return (height - start[3]) / max(end - start[0], 0.05)

    def climb(self, mark):
        '''the largest climb since the mark'''
        lowest = self.track[mark][3]
        largest = 0
        for p in self.track[mark:]:
            lowest = min(lowest, p[3])
            largest = max(largest, p[3] - lowest)
        return largest

    def text_index(self, text):
        '''the index in track at a text since the mark, None if the text did not come'''
        for (index, got) in self.texts:
            if text in got:
                return max(index, 0)
        return None

    def at_text(self, text):
        '''the place of the vehicle at a text, None if the text did not come'''
        index = self.text_index(text)
        return None if index is None else self.track[index]

    def descent_farthest(self, planned):
        '''the largest distance from the planned point of a payload place since the mark'''
        return self.farthest(self.descent_index, planned, 0)


class VortexPrecLandTests:
    '''mixin for the Copter test suite'''

    # the tests need the DDS parameters: the cut-off belongs to the companion control
    VORTEX_PRECLAND_DISABLED = {
        "VortexPrecLandCutOff": "runs in test dds (needs --enable-DDS)",
    }

    vortex_pad = None       # the pad of the present test

    # The flights start at 8 m: PLND_ALT_MAX is 8 m, and the descent takes 16 s at LAND_SPD_MS 0.5
    VX_PAD_ALT = 8
    # A vehicle that does not use the pad holds its place: less than 0.1 m in SITL with no wind. A vehicle that flies to
    # the pad with 1 m/s needs 0.75 m to stop: 0.45 m for the target (WP_ACC 2.5 m/s^2, a jerk of 5 m/s^3), and the
    # vehicle is 0.3 s behind it
    VX_PAD_HOLD = 1.0
    # A landing on the pad: PLND_LIM_ALT stops the correction 0.5 m above the ground, with an error of 0.15 m or less
    # from the slow descent. The vehicle keeps the small speed of that moment for less than 1 s
    VX_PAD_AT = 0.8
    # The start point of the class is the vehicle position at the start of the landing. It is some dm from the start place
    # of the test, and the position controller goes over its target by less than 0.3 m
    VX_PAD_MARGIN = 0.7

    def vortex_pad_open(self, parameters=None):
        '''a vehicle with a companion that can send the data of a pad. The caller has a context'''
        wanted = {
            "PLND_ENABLED": 1,
            "PLND_TYPE": 1,         # LANDING_TARGET
            # the setup of a model that never climbs or holds after a lost pad. VortexPrecLandRetry has the defaults
            "PLND_STRICT": 0,
            "PLND_RET_MAX": 0,
            "RTL_ALT_M": self.VX_PAD_ALT,
            "AUTO_OPTIONS": 3,
        }
        wanted.update(self.analog_rangefinder_parameters())
        if parameters is not None:
            wanted.update(parameters)
        self.set_rc_from_map({1: 1500, 2: 1500, 3: 1000, 4: 1500})
        self.context_collect("STATUSTEXT")
        companion = self.vortex_access_open(wanted)
        self.wait_ready_to_arm()
        self.vortex_pad = LandingPad(self, companion)
        return (companion, self.vortex_pad)

    def vortex_pad_close(self, companion, mission=False):
        '''the end of a test, for a finally block. The hook of the pad stays until the end of the context, and it must not
        use the closed link'''
        if self.vortex_pad is not None:
            self.vortex_pad.hide()
            self.vortex_pad = None
        self.vortex_access_close(companion, mission=mission)

    def vortex_pad_takeoff(self, pad, mode="GUIDED"):
        '''hover above the start place'''
        self.set_rc(3, 1000)
        self.wait_ready_to_arm()
        pad.set_start()
        self.takeoff(self.VX_PAD_ALT, mode=mode)
        self.hover()
        if mode == "GUIDED":
            self.vortex_pad_fly_to(pad, 0, 0)

    def vortex_pad_fly_to(self, pad, north, east):
        '''in GUIDED to this place, and a full stop'''
        self.change_mode("GUIDED")
        self.fly_guided_move_local(pad.zero[0] + north, pad.zero[1] + east, self.VX_PAD_ALT - pad.zero[2])
        pad.wait("the stop at the place", 30, lambda: pad.distance(north, east) < 0.3 and pad.now()[4] < 0.2 and
                 abs(pad.height() - self.VX_PAD_ALT) < 0.5)

    def vortex_pad_landed(self, pad):
        self.wait_disarmed(timeout=90)
        self.set_rc(3, 1000)

    def vortex_pad_check(self, what, value, limit):
        self.progress("%s: %.2f m, the limit is %.2f m" % (what, value, limit))
        if value > limit:
            raise NotAchievedException("%s: %.2f m, the limit is %.2f m" % (what, value, limit))

    def vortex_pad_check_on_pad(self, pad, what, north, east):
        self.vortex_pad_check("%s: the landing place from the pad" % what, pad.distance(north, east), self.VX_PAD_AT)
        self.vortex_fault_assert_no_text("straight down")

    # ---- the pad is used ----

    def VortexPrecLandUsed(self):
        """O4: a landing uses the pad in LAND, RTL, SMART_RTL and in a mission. The pad is 3 m from the place where a
        landing with no pad ends. The speed to the pad is 1 m/s. In LOITER, in GUIDED and in the cruise of RTL a pad has
        no effect: the data never starts a landing"""
        PAD = (2.4, -1.8)
        self.context_push()
        companion = None
        try:
            (companion, pad) = self.vortex_pad_open()

            self.start_subtest("LOITER and GUIDED: no effect")
            self.vortex_pad_takeoff(pad)
            pad.show(PAD)
            for mode in ("GUIDED", "LOITER"):
                self.change_mode(mode)
                mark = pad.mark()
                pad.run(8)
                self.vortex_pad_check("%s: the movement with a pad in view" % mode, pad.farthest(mark), self.VX_PAD_HOLD)

            self.start_subtest("LAND")
            self.vortex_fault_mark()
            mark = pad.mark()
            self.change_mode("LAND")
            self.vortex_pad_landed(pad)
            self.vortex_pad_check_on_pad(pad, "LAND", *PAD)
            # PLND_LIM_SPD is 1 m/s. With only the limit of WP_SPD the speed for 3 m is more than 2 m/s
            self.vortex_pad_check("LAND: the speed in m/s", pad.fastest(mark), 1.4)

            for mode in ("RTL", "SMART_RTL"):
                self.start_subtest(mode)
                pad.hide()
                self.vortex_pad_takeoff(pad)
                self.vortex_pad_fly_to(pad, 40, 0)
                # in the cruise the pad is always 3 m to the east of the vehicle
                pad.show(lambda t, north, east: (north, east + 3))
                pad.run(3)
                self.vortex_fault_mark()
                mark = pad.mark()
                self.change_mode(mode)
                pad.wait("%s: the first half of the way home" % mode, 60, lambda: pad.now()[1] < 20)
                # the estimator then has more than 3 s for the new pad before the landing starts
                pad.show(PAD)
                pad.wait("%s: the way home" % mode, 60, lambda: pad.now()[1] < 2)
                self.vortex_pad_check("%s: the largest distance from the straight way home" % mode,
                                      max(abs(p[2]) for p in pad.track[mark:]), self.VX_PAD_HOLD)
                self.vortex_pad_landed(pad)
                self.vortex_pad_check_on_pad(pad, mode, *PAD)

            self.start_subtest("a landing in a mission")
            self.wait_ready_to_arm()
            pad.set_start()
            pad.show(PAD)
            self.vortex_fault_mark()
            self.start_flying_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, self.VX_PAD_ALT),
                (mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0),
            ])
            pad.wait("the takeoff of the mission", 60, lambda: pad.height() > self.VX_PAD_ALT - 1)
            self.vortex_pad_landed(pad)
            self.vortex_pad_check_on_pad(pad, "mission", *PAD)
        finally:
            self.vortex_pad_close(companion, mission=True)

    # ---- the pad is refused ----

    def VortexPrecLandRefused(self):
        """O3, D4: a pad that is too far, a pad out of the fence, a pad that jumps, values that are not finite, and data
        that is old. The vehicle lands straight down where it is, and a pad is not moved to the limit. Then the pad is lost
        at 5 m and at 1 m: no climb and no hold"""
        self.context_push()
        companion = None
        try:
            (companion, pad) = self.vortex_pad_open({
                "FENCE_RADIUS": 30,
                "FENCE_TYPE": 2,
                "FENCE_ACTION": 0,
            })
            # A square of 56 m, and an exclusion zone from 6 m to 12 m east. The type 2 is only the circle around home, so they
            # have no effect before the type 4
            home = self.home_position_as_mav_location()
            self.upload_fences_from_locations([
                (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                 [self.offset_location_ne(home, n, e) for (n, e) in ((-28, -28), (28, -28), (28, 28), (-28, 28))]),
                (mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
                 {"radius": 3, "loc": self.offset_location_ne(home, 20, 9)}),
            ])
            self.vortex_pad_takeoff(pad)

            def land(what, place, text, north=0, east=0, hold=self.VX_PAD_HOLD, height=5):
                '''LAND goes down to the height with a pad in view, and it stays near a place'''
                self.start_subtest(what)
                self.vortex_pad_fly_to(pad, north, east)
                pad.show(place)
                pad.run(3)
                sent = pad.sent
                self.vortex_fault_mark()
                mark = pad.mark()
                self.change_mode("LAND")
                pad.wait("%s: the descent" % what, 40, lambda: pad.height() < height)
                if pad.sent - sent < 20:
                    raise NotAchievedException("test error: the companion sent only %u messages" % (pad.sent - sent))
                self.vortex_pad_check("%s: the movement" % what, pad.farthest(mark, north, east), hold)
                if text is None:
                    self.vortex_fault_assert_no_text("straight down")
                else:
                    self.vortex_fault_wait_text("PrecLand: %s, straight down" % text, 5)
                return mark

            # the positive control of this flight: the same companion, and a pad that the vehicle uses
            mark = land("a good pad", (2, 0), None, hold=2 + self.VX_PAD_MARGIN)
            if pad.farthest(mark) < 1.5:
                raise NotAchievedException("the vehicle did not use the good pad")

            land("a pad at 6.5 m", (6.5, 0), "pad too far")

            # the start is 3 m from the fence. The pad is 4 m from the start: only the fence refuses it
            self.set_parameter("FENCE_ENABLE", 1)
            land("a pad out of the fence", (31, 0), "pad not in fence", north=27)
            mark = land("a pad in the fence", (25, 0), None, north=27, hold=2 + self.VX_PAD_MARGIN)
            if pad.farthest(mark, 27, 0) < 1.5:
                raise NotAchievedException("the vehicle did not use the pad in the fence")
            # 1.1 m from the fence: FENCE_MARGIN is 2 m
            land("a pad in the margin of the fence", (28.9, 0), "pad not in fence", north=27)

            # now the polygon and the zone. The first pad is 1.1 m from the edge of the polygon, the second pad is 1.4 m from
            # the zone, and the third pad is 4 m from it. The start is 6 m from the zone
            self.set_parameter("FENCE_TYPE", 4)
            land("a pad in the margin of a polygon", (26.9, 0), "pad not in fence", north=25)
            land("a pad in the margin of an exclusion zone", (20, 4.6), "pad not in fence", north=20)
            mark = land("a pad in the polygon and out of the zone", (20, 2), None, north=20, hold=2 + self.VX_PAD_MARGIN)
            if pad.farthest(mark, 20, 0) < 1.5:
                raise NotAchievedException("the vehicle did not use the pad in the polygon")
            self.set_parameter("FENCE_ENABLE", 0)

            pad.values_bad = True
            land("values that are not finite", (2, 0), None)
            pad.values_bad = False

            # AP_DDS_Stamp_Check permits 0.5 s
            pad.age_s = 1.5
            land("data that is 1.5 s old", (2, 0), None)
            pad.age_s = 0

            self.start_subtest("a jump of 3 m")
            self.vortex_pad_fly_to(pad, 0, 0)
            pad.show((2, 0))
            pad.run(3)
            self.vortex_fault_mark()
            mark = pad.mark()
            self.change_mode("LAND")
            pad.wait("the movement to the first place", 20, lambda: pad.now()[1] > 1)
            # (2, 3) is 3.6 m from the start: the distance limit does not refuse it
            pad.show((2, 3))
            self.vortex_fault_wait_text("PrecLand: pad jumped, straight down", 10)
            pad.wait("the descent after the jump", 40, lambda: pad.height() < 5)
            # PLND_LIM_JUMP is 1 m, and the vehicle follows the estimate of the pad later
            self.vortex_pad_check("the movement to the second place", max(p[2] for p in pad.track[mark:]), 1.0)

            self.start_subtest("the pad is lost at 5 m")
            self.vortex_pad_fly_to(pad, 0, 0)
            pad.show((2, 0))
            pad.run(3)
            self.vortex_fault_mark()
            self.change_mode("LAND")
            pad.wait("the height of 5 m", 40, lambda: pad.height() < 5)
            mark = pad.mark()
            pad.hide()
            # the data is too old after 2 s
            self.vortex_fault_wait_text("PrecLand: pad lost, straight down", 6)
            pad.wait("the descent after the loss", 20, lambda: pad.height() < 2)
            # the noise of the barometer in SITL is some cm
            self.vortex_pad_check("the climb after the loss", pad.climb(mark), 0.3)
            self.vortex_pad_check("the movement after the loss", pad.farthest(mark, 2, 0), self.VX_PAD_HOLD)

            self.start_subtest("the pad is lost at 1 m")
            self.vortex_pad_fly_to(pad, 0, 0)
            pad.show((2, 0))
            pad.run(3)
            self.change_mode("LAND")
            pad.wait("the height of 1 m", 60, lambda: pad.height() < 1)
            mark = pad.mark()
            pad.hide()
            self.vortex_pad_landed(pad)
            self.vortex_pad_check("the climb after the loss at 1 m", pad.climb(mark), 0.3)
            self.vortex_pad_check("the landing place from the pad", pad.distance(2, 0), self.VX_PAD_HOLD)
        finally:
            self.vortex_pad_close(companion)
            self.clear_fence()

    # ---- the time limit ----

    def VortexPrecLandTime(self):
        """O3, D3: the pad can stop the descent for 20 s in total. Then the vehicle lands straight down. The limit also ends
        the hold of PLND_STRICT 2, which has no limit in ArduPilot"""
        self.context_push()
        companion = None
        try:
            # The pad flies on a circle of 4.5 m with 0.4 m/s. The aircraft has 0.3 m/s, so it cannot get nearer than
            # 0.3 m, and it waits. The jump rule permits 0.5 m/s
            (companion, pad) = self.vortex_pad_open({
                "PLND_LIM_SPD": 0.3,
                "PLND_XY_DIST_MAX": 0.3,
            })
            self.vortex_pad_takeoff(pad)

            self.start_subtest("a pad that the vehicle does not reach in 20 s")
            pad.show(lambda t, north, east: (4.5 * math.cos(0.4 / 4.5 * t), 4.5 * math.sin(0.4 / 4.5 * t)))
            pad.run(3)
            self.vortex_fault_mark()
            mark = pad.mark()
            self.change_mode("LAND")
            self.vortex_fault_wait_text("PrecLand: pad time limit, straight down", 40)
            wait_start = pad.track[mark][0]
            height = pad.height()
            if height < self.VX_PAD_ALT - 1:
                raise NotAchievedException("the vehicle did not wait for the pad: the height is %.1f m" % height)
            stop = pad.now()
            if pad.distance() < 2:
                raise NotAchievedException("the vehicle did not use the pad: it moved only %.1f m" % pad.distance())
            mark = pad.mark()
            pad.wait("the descent after the limit", 30, lambda: pad.height() < 3)
            self.vortex_pad_check("the movement after the limit", pad.farthest(mark, stop[1], stop[2]), self.VX_PAD_HOLD)

            self.start_subtest("PLND_STRICT 2: the hold after a lost pad")
            self.set_parameters({
                "PLND_STRICT": 2,
                "PLND_RET_MAX": 0,
            })
            self.vortex_pad_fly_to(pad, 0, 0)
            pad.show((0, 0))
            pad.run(3)
            self.vortex_fault_mark()
            self.change_mode("LAND")
            pad.wait("the height of 6 m", 40, lambda: pad.height() < 6)
            pad.hide()
            self.vortex_fault_wait_text("PrecLand: Failsafe Measures", 15)
            pad.run(5)
            mark = pad.mark()
            height = pad.height()
            pad.run(8)
            self.vortex_pad_check("the descent in the hold", height - pad.height(), 0.5)
            self.vortex_fault_wait_text("PrecLand: pad time limit, straight down", 15)
            self.vortex_pad_landed(pad)
            self.vortex_pad_check("the climb", pad.climb(mark), 0.5)

            # The time of the text in the log does not depend on the computer. The first hold is the 20 s of PLND_LIM_TIME. The
            # mode change comes less than 1 s after the mark, and the speed goes from the descent to 0 in less than 1 s. 1 s
            # more is for a wait that stops for some loops: only the loops with a wait count
            after = self.vortex_log_text_time("PrecLand: pad time limit, straight down", wait_start) - wait_start
            self.progress("the limit came after %.1f s" % after)
            if not 19 <= after <= 23:
                raise NotAchievedException("the limit came after %.1f s, want 20 s" % after)
        finally:
            self.vortex_pad_close(companion)

    # ---- a retry ----

    def VortexPrecLandRetry(self):
        """O3: with the ArduPilot defaults (PLND_STRICT 1, PLND_RET_MAX 4) a lost pad gives a climb and a hold. The limits
        apply there too. The time limit ends a retry, and the retry has the speed limit. A different pad after a retry is
        a jump. The retry flies to the pad here (PLND_RET_BEHAVE 1), and in one case to the place of the loss (0)"""
        self.context_push()
        companion = None
        try:
            (companion, pad) = self.vortex_pad_open({
                "PLND_STRICT": 1,
                "PLND_RET_MAX": 4,
                # a retry flies to the pad. With 0 (the default) it flies back to the place of the vehicle at the loss
                "PLND_RET_BEHAVE": 1,
                # the way to the pad must use no time of PLND_LIM_TIME: the descent does not wait for it
                "PLND_XY_DIST_MAX": 5,
            })
            self.vortex_pad_takeoff(pad)

            def lose(what, place, lost):
                '''LAND, and the pad is lost when lost() is true. Return the mark at the start of the retry'''
                self.start_subtest(what)
                self.vortex_pad_fly_to(pad, 0, 0)
                pad.show(place)
                pad.run(3)
                self.vortex_fault_mark()
                pad.mark()
                self.change_mode("LAND")
                pad.wait("%s: the loss" % what, 40, lost)
                pad.hide()
                self.vortex_fault_wait_text("PrecLand: Retrying", 10)
                return pad.text_index("PrecLand: Retrying")

            # The loss is 2.2 m before the pad, at 5 m. The estimate stays for 2 s, and the retry starts 4 s later, at 2 m.
            # This is above PLND_LIM_ALT (0.5 m): below it no retry starts. The retry must fly 1.6 m to the pad: with
            # WP_SPD (10 m/s) it gets more than 1 m/s, and with 0.3 m/s it needs 5 s
            self.set_parameters({
                "PLND_LIM_SPD": 0.3,
                "PLND_LIM_TIME": 5,
            })
            mark = lose("the time limit ends a retry", (4, 0), lambda: pad.now()[1] > 1.8)
            self.vortex_fault_wait_text("PrecLand: pad time limit, straight down", 10)
            end = pad.text_index("pad time limit")
            after = pad.track[end][0] - pad.track[mark][0]
            self.progress("the limit came %.1f s after the start of the retry" % after)
            if not 4 <= after <= 7:
                raise NotAchievedException("the limit came %.1f s after the start of the retry, want 5 s" % after)
            stop = pad.track[end]
            if stop[1] - pad.track[mark][1] < 0.5:
                raise NotAchievedException("test error: the retry did not fly to the pad")
            pad.wait("the descent after the limit", 40, lambda: pad.height() < 2.5)
            # the speed of the vehicle can go over its target by some 0.1 m/s
            self.vortex_pad_check("the speed of the retry in m/s", pad.fastest(mark), 0.6)
            # the vehicle can climb for less than 1 s after the limit
            self.vortex_pad_check("the climb after the limit", pad.climb(end), 1.0)
            self.vortex_pad_check("the movement after the limit", pad.farthest(end, stop[1], stop[2]), self.VX_PAD_HOLD)

            # The default of PLND_RET_BEHAVE. The vehicle continues with 0.3 m/s for 2 s after the loss (0.6 m), and the retry
            # must fly back to the place of the loss. The time limit must end it too
            self.set_parameter("PLND_RET_BEHAVE", 0)
            mark = lose("a retry to the place of the vehicle at the loss", (4, 0), lambda: pad.now()[1] > 1.8)
            self.vortex_fault_wait_text("PrecLand: pad time limit, straight down", 10)
            end = pad.text_index("pad time limit")
            after = pad.track[end][0] - pad.track[mark][0]
            back = pad.track[mark][1] - pad.track[end][1]
            self.progress("the limit came %.1f s after the start of the retry, %.1f m back" % (after, back))
            if not 4 <= after <= 7:
                raise NotAchievedException("the limit came %.1f s after the start of the retry, want 5 s" % after)
            if back < 0.2:
                raise NotAchievedException("test error: the retry did not fly back")
            self.vortex_pad_check("the speed of the retry in m/s", pad.fastest(mark), 0.6)
            pad.wait("the descent after the limit", 40, lambda: pad.height() < 2.5)

            self.set_parameters({
                "PLND_RET_BEHAVE": 1,
                "PLND_LIM_SPD": 1,
                "PLND_LIM_TIME": 20,
            })
            mark = lose("a different pad after a retry", (2, 0), lambda: pad.height() < 5.5)
            self.vortex_fault_wait_text("PrecLand: Retry Completed", 15)
            # 3 m from the first pad, and 3.6 m from the start: only the jump rule refuses it. The vehicle holds for 7 s now
            pad.show((2, 3))
            self.vortex_fault_wait_text("PrecLand: pad jumped, straight down", 6)
            self.vortex_pad_landed(pad)
            self.vortex_pad_check("the landing place from the first pad", pad.distance(2, 0), self.VX_PAD_HOLD)
            # A retry flies to 1.5 m above the height of the last measurement (RETRY_OFFSET_ALT_M). The full climb is
            # longer: the prediction takes 2 s and PLND_TIMEOUT 4 s, so the vehicle goes down 3 m more after the loss. The
            # climb ends 0.75 m below its height, and the speed is 1.22 m/s there (WP_ACC_Z 1 m/s^2). The worst case:
            # 0.75 m + 0.75 m (the stop) + 0.12 m (the jerk of 5 m/s^3) + 0.37 m (0.3 s behind the commands) + 0.1 m (two
            # measurements that were lost, with 0.5 m/s) = 2.1 m
            self.vortex_pad_check("the height of the retry above the loss",
                                  max(p[3] for p in pad.track[mark:]) - pad.hidden_m, 2.3)
        finally:
            self.vortex_pad_close(companion)

    # ---- a pad that moves ----

    def VortexPrecLandMoving(self):
        """PLND_OPTIONS bit 0: with PLND_MOV_SPD 0 (the default) and with no fence the vehicle does not follow a pad that
        moves. With both it follows a pad with 1.5 m/s and with 4 m/s to 0.25 m above the ground. The ground of SITL does not
        move with the pad, so the test ends there: it does not show a touchdown"""
        self.context_push()
        companion = None
        try:
            (companion, pad) = self.vortex_pad_open({
                "PLND_OPTIONS": 1,
                "PLND_LIM_DIST": 10,
                # a pad that is refused or lost gives a landing straight down. VortexPrecLandMovingLost has the other actions
                "PLND_MOV_LOST": 4,
                # 4 m/s for the descent of 16 s and for the wait
                "PLND_MOV_DIST": 150,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 250,
                "FENCE_ACTION": 1,
            })
            self.vortex_pad_takeoff(pad)

            def land(what, speed):
                '''LAND while the pad comes from the south. The estimator needs 2 s. The mode change takes 1 s or 2 s, and the
                track must be stable for 1 s. LAND comes 3 s before the pad is at the vehicle: the vehicle needs 2 s for
                4 m/s, and it must stay in the 10 m of PLND_LIM_DIST'''
                self.start_subtest(what)
                # 2 s with no data: the estimator starts again for the next pad
                pad.hide()
                pad.run(3)
                self.vortex_pad_fly_to(pad, 0, 0)
                pad.show(lambda t, north, east: (speed * (t - 6.5), 0))
                pad.run(3.5)
                self.vortex_fault_mark()
                mark = pad.mark()
                self.change_mode("LAND")
                return mark

            mark = land("PLND_MOV_SPD 0", 1.5)
            self.vortex_fault_wait_text("PrecLand: moving pad not set up, straight down", 5)
            pad.run(3)
            self.vortex_pad_check("the movement with PLND_MOV_SPD 0", pad.farthest(mark), self.VX_PAD_HOLD)

            self.set_parameter("PLND_MOV_SPD", 6)
            mark = land("no fence", 1.5)
            self.vortex_fault_wait_text("PrecLand: no fence for moving pad, straight down", 5)
            pad.run(3)
            self.vortex_pad_check("the movement with no fence", pad.farthest(mark), self.VX_PAD_HOLD)

            self.set_parameter("FENCE_ENABLE", 1)
            for pad_speed in (1.5, 4):
                what = "a pad with %.1f m/s" % pad_speed
                mark = land(what, pad_speed)
                # 7.75 m with 0.5 m/s are 16 s, and the wait at PLND_LIM_ALT is 20 s at most
                pad.wait("%s: the descent" % what, 45, lambda: pad.height() < 0.25)
                (now, north, east, _, speed) = pad.now()
                self.vortex_fault_assert_no_text("straight down")
                error = math.hypot(north - pad_speed * (now - pad.shown_s - 6.5), east)
                # the last part starts with an error of 0.5 m or less (PLND_LIM_ERR) and with 0.3 m/s or less from the pad
                # (PLND_MOV_RSPD), and 0.25 m at 0.5 m/s take 0.5 s
                self.vortex_pad_check("%s: the place from the pad at 0.25 m" % what, error, 0.8)
                self.vortex_pad_check("%s: the speed from the pad speed in m/s" % what, abs(speed - pad_speed), 0.5)
                if north < 10 * pad_speed:
                    raise NotAchievedException("test error: the vehicle followed the pad for only %.1f m" % north)
                # the vehicle closes with 1 m/s (PLND_LIM_SPD), and its speed can go over the target by some 0.1 m/s
                self.vortex_pad_check("%s: the largest speed in m/s" % what, pad.fastest(mark), pad_speed + 1.5)
                self.disarm_vehicle(force=True)
                pad.hide()
                if pad_speed < 4:
                    self.vortex_pad_takeoff(pad)
        finally:
            self.vortex_pad_close(companion)

    def VortexPrecLandMovingLost(self):
        """PLND_MOV_LOST: a lost radio starts the RTL to a pad that moves, and the pad is lost for 5 s: the vehicle climbs,
        holds, and tries again. With no pad the RTL waits at PLND_ALT_MAX and holds, and then it lands. Far from home a
        lost pad starts one RTL, and VX_MODE has the class "other" for it: not the companion. LAND of the station in the hold
        is a landing straight down"""
        self.context_push()
        companion = None
        links = None
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update({
                "PLND_OPTIONS": 1,
                "PLND_LIM_DIST": 10,
                "PLND_MOV_SPD": 2,
                "PLND_MOV_DIST": 100,
                "PLND_MOV_LOST": 1,
                "PLND_MOV_HOLD": 20,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 250,
                "FENCE_ACTION": 1,
            })
            (companion, pad) = self.vortex_pad_open(parameters)
            self.set_parameter("FENCE_ENABLE", 1)
            speed = 0.2

            def lose():
                '''the pad is lost at 5 m. The estimator predicts for 2 s'''
                pad.wait("the descent to 5 m", 40, lambda: pad.height() < 5)
                self.vortex_fault_assert_no_text("straight down", "climb", "return")
                place = pad.place
                mark = pad.mark()
                pad.hide()
                return (mark, place)

            def land_far():
                '''LAND at a pad that is 30 m from home'''
                pad.hide()
                self.vortex_pad_fly_to(pad, 30, 0)
                pad.show(lambda t, north, east: (30 + speed * (t - 5), 0))
                pad.run(3.5)
                self.vortex_fault_mark()
                self.change_mode("LAND")
                return lose()

            self.start_subtest("a lost radio, and the pad is lost for 5 s")
            self.vortex_pad_takeoff(pad)
            self.vortex_pad_fly_to(pad, 40, 0)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=10)
            pad.wait("the way home", 60, lambda: pad.now()[1] < 3)
            self.vortex_fault_mark()
            pad.show(lambda t, north, east: (speed * (t - 10), 0))
            (mark, place) = lose()
            self.vortex_fault_wait_text("PrecLand: pad lost, climb", 5)
            pad.run(3)
            pad.place = place
            # the estimator needs 2 s, and the track 1 s
            self.vortex_fault_wait_text("PrecLand: pad is back, new try", 10)
            # 5 m from the pad to the start of the climb: 2 s of the prediction use 1 m
            climbed = pad.climb(mark)
            self.progress("the climb is %.1f m" % climbed)
            if climbed < 1.5:
                raise NotAchievedException("the vehicle climbed only %.1f m after the loss" % climbed)
            pad.wait("the descent of the new try", 60, lambda: pad.height() < 0.25)
            self.wait_mode("RTL", timeout=1)
            (now, north, east, _, _) = pad.now()
            # as in VortexPrecLandMoving
            self.vortex_pad_check("the place from the pad at 0.25 m",
                                  math.hypot(north - speed * (now - pad.shown_s - 10), east), 0.8)
            self.vortex_fault_assert_no_text("straight down")
            self.set_parameter("SIM_RC_FAIL", 0)
            self.disarm_vehicle(force=True)
            pad.hide()

            self.start_subtest("no pad at the end of an RTL")
            self.set_parameters({
                "PLND_LIM_TIME": 5,
                "PLND_MOV_HOLD": 6,
            })
            self.vortex_pad_takeoff(pad)
            self.vortex_pad_fly_to(pad, 20, 0)
            self.vortex_fault_mark()
            mark = pad.mark()
            self.change_mode("RTL")
            self.vortex_fault_wait_text("PrecLand: pad not seen, climb", 60)
            self.vortex_fault_wait_text("PrecLand: pad not back, straight down", 30)
            lowest = min(p[3] for p in pad.track[mark:pad.text_index("pad not back")])
            self.progress("the lowest height before the landing is %.1f m" % lowest)
            # PLND_ALT_MAX is 8 m, and the vehicle stops from 0.5 m/s in less than 0.5 m
            if lowest < 7:
                raise NotAchievedException("the vehicle went down to %.1f m with no pad" % lowest)
            self.vortex_pad_landed(pad)

            self.start_subtest("a lost pad 30 m from home starts the return")
            self.set_parameters({
                "PLND_LIM_TIME": 20,
                "PLND_MOV_LOST": 5,
                "PLND_MOV_HOLD": 30,
            })
            self.vortex_pad_takeoff(pad)
            land_far()
            links = self.vortex_pad_status(pad, companion)
            self.vortex_fault_wait_text("PrecLand: pad lost, return", 5)
            self.wait_mode("RTL", timeout=2)
            # The autopilot selected this return. Without its own rule the reason gives the class 10, the companion
            links.expect_mode(OTHER, "LAND", "RTL", RAW_FAILSAFE)

            self.start_subtest("LAND of the station in the hold")
            self.set_parameter("PLND_MOV_LOST", 2)
            land_far()
            self.vortex_fault_wait_text("PrecLand: pad lost, climb", 5)
            pad.run(5)
            self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                         p1=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                         p2=self.get_mode_from_mode_mapping("LAND"))
            self.vortex_fault_wait_text("PrecLand: LAND selected, straight down", 5)
            stop = pad.now()
            mark = pad.mark()
            self.vortex_pad_landed(pad)
            self.vortex_pad_check("the movement after LAND", pad.farthest(mark, stop[1], stop[2]), self.VX_PAD_HOLD)
        finally:
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_pad_status_close(links)
            self.vortex_pad_close(companion)

    def vortex_pad_status(self, pad, companion):
        '''VX_MODE on the link of the companion. Only one of the two can read the link: the pad then only sends'''
        pad.conn = types.SimpleNamespace(mav=companion.mav, recv_msg=lambda: None)
        return StatusLinks(self, companion=companion)

    def vortex_pad_status_close(self, links):
        '''no more reads. vortex_pad_close() closes the link'''
        if links is not None:
            links.conns = {}

    def vortex_pad_land_at(self, pad, north, speed=0.0):
        '''LAND at north m, with a pad 2 m to the east of the vehicle. The pad moves to the north with speed'''
        pad.hide()
        self.vortex_pad_fly_to(pad, north, 0)
        pad.show(lambda t, n, e: (north + speed * t, 2))
        # the estimator needs 2 s, and the track must be stable for 1 s
        pad.run(3.5)
        self.vortex_fault_mark()
        pad.mark()
        self.change_mode("LAND")

    def vortex_pad_assert_used(self, pad):
        '''the vehicle flew the 2 m to the pad of vortex_pad_land_at()'''
        (now, north, east, _, _) = pad.now()
        (pad_north, pad_east) = pad.place(now - pad.shown_s, north, east)
        error = math.hypot(north - pad_north, east - pad_east)
        if error > 0.8:
            raise NotAchievedException("test error: the vehicle is %.1f m from the pad, so it does not use the pad" % error)

    def VortexPrecLandMovingFence(self):
        """A breach of the fence in a landing on a pad that moves starts the action of the fence (FENCE_ACTION 1, RTL),
        also with FS_OPTIONS bit 3 (a landing continues in a failsafe): in the approach, and in the hold after a lost pad.
        VX_MODE proves that the fence selected the return, and not the end of the hold.

        Positive control, in the same flight: with PLND_OPTIONS 0 the same breach at the same height does not stop the
        landing. Without AC_PrecLand_Lost::obeys_fence() the breach in the approach has the same result: the mode stays LAND.
        In the hold keeps_flying() has the same rule, so that part fails only if a change removes both.

        The approach goes from 8 m to 5 m, and FENCE_ALT_MAX 3 is then a breach of 2 m. In the hold FENCE_RADIUS 25 is a
        breach of 5 m, 30 m from home. Time: about 130 s"""
        NORTH = 30
        self.context_push()
        companion = None
        links = None
        try:
            (companion, pad) = self.vortex_pad_open({
                "FS_OPTIONS": 8,
                "PLND_OPTIONS": 0,
                "PLND_LIM_DIST": 10,
                "PLND_MOV_SPD": 2,
                "PLND_MOV_DIST": 100,
                "PLND_MOV_LOST": 2,         # climb and hold
                "PLND_MOV_HOLD": 120,       # the end of the hold comes after the test
                "FENCE_TYPE": 3,
                "FENCE_ALT_MAX": 100,
                "FENCE_RADIUS": 250,
                "FENCE_ACTION": 1,
            })
            self.set_parameter("FENCE_ENABLE", 1)
            links = self.vortex_pad_status(pad, companion)

            def approach(speed):
                self.vortex_pad_land_at(pad, NORTH, speed)
                pad.wait("the descent to 5 m", 40, lambda: pad.height() < 5)
                self.vortex_pad_assert_used(pad)
                self.vortex_fault_assert_no_text("PrecLand: pad", "straight down", "Fence")

            def breach(parameter, value):
                self.vortex_fault_mark()
                links.mark()
                self.set_parameter(parameter, value)

            def no_breach(parameter, value):
                # with a breach the vehicle does not accept a mode
                self.set_parameter(parameter, value)
                self.vortex_fault_wait_text("Fence breach cleared", 5)

            def fence_returns():
                links.expect_mode(FENCE, "LAND", "RTL", RAW_FENCE_BREACHED)
                self.vortex_fault_assert_no_text("Continuing Landing", "PrecLand: pad")

            self.vortex_pad_takeoff(pad)

            self.start_subtest("control: a pad that does not move")
            approach(0)
            breach("FENCE_ALT_MAX", 3)
            self.vortex_fault_wait_text("Fence Failsafe - Continuing Landing", 5)
            pad.run(1)
            self.assert_mode_is("LAND")
            no_breach("FENCE_ALT_MAX", 100)

            self.set_parameter("PLND_OPTIONS", 1)
            self.start_subtest("a breach in the approach")
            approach(0.2)
            breach("FENCE_ALT_MAX", 3)
            fence_returns()
            no_breach("FENCE_ALT_MAX", 100)

            self.start_subtest("a breach in the hold")
            approach(0.2)
            pad.hide()
            self.vortex_fault_wait_text("PrecLand: pad lost, climb", 5)
            pad.wait("the climb to the start height", 20, lambda: pad.height() > self.VX_PAD_ALT - 0.5)
            pad.run(3)
            self.assert_mode_is("LAND")
            breach("FENCE_RADIUS", NORTH - 5)
            fence_returns()
        finally:
            self.vortex_pad_status_close(links)
            self.vortex_pad_close(companion)

    def VortexPrecLandMovingLastPart(self):
        """Nothing stops the last part of a landing on a pad that moves: a lost radio, a lost station, a low and a critical
        battery and a breach of the fence come one after the other, and the mode stays LAND to the ground. FS_OPTIONS is 0, so
        no option keeps the landing. Then the only exception: a battery action "terminate" stops the motors in the last part.

        Positive control, in the same flight: a lost radio in the approach starts RTL. Without the rule
        (Copter::precland_holds_failsafe() and AC_PrecLand_Lost::in_last_part()) each of the first three events and the fence
        start RTL in the last part too. If the rule holds "terminate", the vehicle flies for 10 s more.

        PLND_LIM_ALT 6 and LAND_SPD_MS 0.3 give a last part of 20 s. The events need 1 s, 3 s, 2 s and 2 s of time limits. In
        the last part the pad is not in view, and PLND_MOV_LOST 5 is a return: no text of a lost pad proves the last part.
        Time: about 150 s"""
        NORTH = 30
        HOLDS = "PrecLand: failsafe does not change the landing"
        mav = mavutil.mavlink
        self.context_push()
        companion = None
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(self.vortex_fault_battery_params())
            parameters.update({
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
                "BATT_LOW_TIMER": 2,
                "FS_OPTIONS": 0,
                "FS_GCS_TIMEOUT": 3,
                # only the station of this test counts for the station failsafe
                "MAV_GCS_SYSID": self.mav.source_system,
                "LAND_SPD_MS": 0.3,
                "PLND_OPTIONS": 1,
                "PLND_LIM_DIST": 10,
                "PLND_LIM_ALT": 6,
                "PLND_MOV_SPD": 2,
                "PLND_MOV_DIST": 100,
                "PLND_MOV_LOST": 5,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 250,
                "FENCE_ACTION": 1,
            })
            (companion, pad) = self.vortex_pad_open(parameters)
            self.set_parameter("FENCE_ENABLE", 1)

            def last_part():
                self.vortex_pad_land_at(pad, NORTH)
                # with an error of more than 0.5 m the vehicle waits at 6 m
                pad.wait("the start of the last part", 40, lambda: pad.height() < 5.7)
                self.vortex_pad_assert_used(pad)
                self.vortex_fault_assert_no_text("PrecLand: pad", "straight down")
                pad.hide()

            self.vortex_pad_takeoff(pad)

            self.start_subtest("control: a lost radio in the approach")
            self.vortex_pad_land_at(pad, NORTH)
            self.set_parameter("SIM_RC_FAIL", 1)
            self.wait_mode("RTL", timeout=8)
            if pad.height() < 6.1:
                raise NotAchievedException("test error: the radio failsafe came at %.1f m, in the last part" % pad.height())
            self.vortex_fault_assert_no_text(HOLDS)
            self.set_parameter("SIM_RC_FAIL", 0)
            self.vortex_fault_wait_text("Radio Failsafe Cleared", 10)

            self.start_subtest("the events in the last part")
            last_part()
            self.set_parameter("SIM_RC_FAIL", 1)
            self.vortex_fault_wait_text("Radio Failsafe", 5)
            self.set_heartbeat_rate(0)
            self.set_parameters({
                "FS_GCS_ENABLE": 1,
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_LOW_V,
            })
            self.vortex_fault_wait_text("GCS Failsafe", 8)
            self.vortex_fault_wait_text("Battery 1 is low", 8)
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery 1 is critical", 8)
            self.set_parameter("FENCE_RADIUS", NORTH - 5)
            self.vortex_fault_wait_text("Fence Failsafe - Continuing Landing", 3)
            held = len([text for text in self.vortex_fault_texts() if HOLDS in text])
            self.progress("%u events did not change the landing, the last one at %.1f m" % (held, pad.height()))
            if pad.height() < 0.5:
                raise NotAchievedException("test error: the last event came at %.1f m" % pad.height())
            if held != 4:
                raise NotAchievedException("%u of 4 failsafes have the text of the last part" % held)
            self.assert_mode_is("LAND")
            # the simulated receiver has no output, so the autotest cannot set the throttle stick here
            self.wait_disarmed(timeout=90)
            self.assert_mode_is("LAND")
            self.vortex_fault_assert_no_text("PrecLand: pad", "straight down")
            # the last part starts with an error of 0.5 m or less, and with a speed of 0.3 m/s or less. The vehicle stops from
            # it in less than 0.1 m
            self.vortex_pad_check("the landing place from the pad", pad.distance(NORTH, 2), self.VX_PAD_AT)
            self.set_heartbeat_rate(1)
            self.set_parameters({
                "SIM_RC_FAIL": 0,
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
                "FENCE_RADIUS": 250,
                "BATT_FS_CRT_ACT": 5,
            })
            self.vortex_fault_wait_text("Radio Failsafe Cleared", 10)
            # with FS_GCS_ENABLE 0 the vehicle does not examine the station, and this failsafe stays
            self.vortex_fault_wait_text("GCS Failsafe Cleared", 20)
            self.set_parameter("FS_GCS_ENABLE", 0)
            self.set_rc(3, 1000)
            pad.run(3)
            self.run_cmd(mav.MAV_CMD_BATTERY_RESET, p1=1, p2=100)

            self.start_subtest("terminate in the last part")
            self.vortex_pad_takeoff(pad)
            last_part()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery Failsafe", 8)
            self.wait_disarmed(timeout=4)
            stop = pad.at_text("Battery Failsafe")
            self.progress("the motors stopped at %.1f m" % stop[3])
            # from 2 m the landing needs 6 s more, so the 4 s above prove that this is no landing
            if stop[3] < 2:
                raise NotAchievedException("test error: the event came at %.1f m" % stop[3])
            self.vortex_fault_assert_no_text(HOLDS)
        finally:
            self.set_heartbeat_rate(1)
            self.set_parameters({
                "FS_GCS_ENABLE": 0,
                "SIM_RC_FAIL": 0,
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
            })
            self.vortex_pad_close(companion)

    def vortex_pad_updraft(self, pad, what, seconds, assert_flies_for=None, lift_s=0, climb=0.3):
        '''An updraft that puts the motors at the lower limit for some seconds. Returns (what, start, end) in s.
        assert_flies_for(seconds, what) examines the vehicle. The default is for a vehicle that lands. lift_s: a longer lift,
        in s. climb: the climb rate after the lift, in m/s

        The vehicle can hold its height in such an updraft with 1 % throttle, and the motors are then not at the limit. So the
        updraft first lifts it 4 m away from the height that it holds. Then the climb rate stays near climb: this is less
        than the 1 m/s of the land detector, and the vehicle does not come back to its height. The vertical speed at zero
        throttle follows the updraft in less than 1 s, so half of the error in each step is stable'''
        if assert_flies_for is None:
            assert_flies_for = self.vortex_pad_assert_flies_for
        start_m = pad.height()
        # 18 m/s gave 2.6 m/s at zero throttle (vortex_find_motor_limit_updraft)
        wind_ms = 18.0
        self.set_parameter("SIM_WIND_SPD", wind_ms)
        try:
            pad.wait("%s: the lift" % what, 20, lambda: pad.height() > start_m + 4)
            if lift_s > 0:
                assert_flies_for(lift_s, what)
            start_s = self.get_sim_time()
            while self.get_sim_time() < start_s + seconds:
                climb_ms = pad.climb_rate()
                wind_ms = min(max(wind_ms + 0.5 * (climb - climb_ms), 14), 18)
                self.set_parameter("SIM_WIND_SPD", round(wind_ms, 2))
                assert_flies_for(2, what)
            end_s = self.get_sim_time()
        finally:
            self.set_parameter("SIM_WIND_SPD", 0)
        self.progress("%s: the updraft was %.2f m/s, and the vehicle came from %.1f m to %.1f m" %
                      (what, wind_ms, start_m, pad.height()))
        return (what, start_s, end_s)

    def vortex_pad_second_updraft(self, pad, what, seconds):
        '''vortex_second_updraft() for a vehicle that carries the load of the simulated gripper'''
        # 18 m/s lifts the vehicle with no load with 2.6 m/s (vortex_find_motor_limit_updraft). The load (1 kg) makes it
        # heavier: 4 kg and not 3 kg. The drag increases with the square of the speed, so it needs 1.17 times the updraft
        return self.vortex_second_updraft(what, seconds, pad.height, pad.climb_rate, (21, 10, 18.3), (17, 21))

    def vortex_pad_assert_flies_for(self, seconds, what):
        '''the vehicle is in its landing, it did not land, and the motors do not stop'''
        mav = mavutil.mavlink
        tend = self.get_sim_time() + seconds
        while self.get_sim_time() < tend:
            m = self.assert_receive_message("EXTENDED_SYS_STATE", timeout=5)
            if m.landed_state != mav.MAV_LANDED_STATE_LANDING:
                raise NotAchievedException("%s: landed_state %s" % (what, self.landed_state_name(m.landed_state)))
            if not self.armed():
                raise NotAchievedException("%s: the motors stopped in flight" % what)

    def vortex_pad_signs_in_log(self, windows):
        '''Read the current onboard log. windows is a list of (name, start, end) in s of vehicle time. Returns for each name
        the longest period in s in which each single sign of a landing was there (LDET), a list of the records in which
        the land detector accepted signs or a landing, and a text with the total time of each single sign. A landing that holds
        its height must have the first and not the second'''
        self.assert_log_has_no_dropped_blocks(self.current_onboard_log_filepath())
        dfreader = self.dfreader_for_current_onboard_log()
        LAND_COMPLETE = 18      # LogEvent::LAND_COMPLETE
        MIX_AT_MIN = 1 << 10
        LARGE_ANGLE = 1 << 8
        SIGNS = self.VORTEX_LDET_CONTACT_SIGNS | MIX_AT_MIN
        NAMES = {4: "weight on wheels", 5: "no rangefinder height of 2 m or more", 6: "vertical speed", 7: "acceleration",
                 9: "motors at the lower limit", 10: "minimum mix", 8: "large angle (not a sign)"}
        ACCEPTED = self.VORTEX_LDET_LANDED | self.VORTEX_LDET_LANDED_MAYBE | self.VORTEX_LDET_GROUND_CONTACT_MAYBE
        longest = {name: 0.0 for (name, _, _) in windows}
        accepted = {name: [] for (name, _, _) in windows}
        times = {name: {bit: 0.0 for bit in NAMES} for (name, _, _) in windows}
        signs_s = None      # the start of the period with all signs
        flags = 0
        last_s = 0.0
        while True:
            m = dfreader.recv_match(type=["CTUN", "LDET", "EV"])
            if m is None:
                texts = {name: ", ".join("%s %.1f s" % (NAMES[bit], times[name][bit]) for bit in NAMES)
                         for name in times}
                return (longest, accepted, texts)
            now_s = m.TimeUS * 1.0e-6
            for (name, start_s, end_s) in windows:
                if signs_s is not None:
                    # the last LDET record stays valid until the next one
                    longest[name] = max(longest[name], min(now_s, end_s) - max(signs_s, start_s))
                for bit in NAMES:
                    if flags & (1 << bit):
                        times[name][bit] += max(min(now_s, end_s) - max(last_s, start_s), 0.0)
                if not start_s <= now_s <= end_s:
                    continue
                if (m.get_type() == "LDET" and m.Flags & ACCEPTED) or (m.get_type() == "EV" and m.Id == LAND_COMPLETE):
                    accepted[name].append(str(m))
            last_s = now_s
            if m.get_type() == "LDET":
                flags = m.Flags
                if m.Flags & (SIGNS | LARGE_ANGLE) != SIGNS:
                    signs_s = None
                elif signs_s is None:
                    signs_s = now_s

    def VortexPrecLandMovingUpdraft(self):
        """An updraft puts the motors at the lower limit while the vehicle has no pad: in the search at the end of an RTL, and
        in the hold after it. The vehicle does not land in the air, its motors do not stop, and it flies on after the updraft.

        The log is the positive control: each single sign of a landing must be there for 2 s or more in each part. The land
        detector needs 0.2 s of them for LANDED_MAYBE and 1 s for a landing. Without AC_PrecLand_Lost::stays_up() in
        update_land_detector() the same signs set LANDED_MAYBE in these parts, and the test then fails.

        The minimum throttle mix is the sign that can stay away. The vehicle demands no descent, so the mix comes to its
        minimum only if the ratio of the vertical controller goes to 0 (AC_PosControl::get_vel_D_control_ratio()). The ratio
        changes with 0.1 * (0.5 - error of the vertical speed / WP_SPD_DN) in each second, from 2 at most. With WP_SPD_DN 1 a
        lift with 2.6 m/s needs 10 s for this, and it has 12 s. A climb with 0.7 m/s then keeps the ratio at 0: this needs
        0.5 m/s, and the land detector permits 1 m/s. A climb with 0.3 m/s had the sign in one CI run and not in a different
        one.

        Each part has 30 s after the lift. The search has 60 s (PLND_LIM_TIME). The land detector does not accept a landing
        while a healthy rangefinder shows 2 m or more, so the vehicle is above the range of the sensor. Time: about 200 s"""
        self.vortex_fly_updraft("the search and the hold", self.vortex_pad_moving_updraft)

    def vortex_pad_moving_updraft(self):
        '''one flight of VortexPrecLandMovingUpdraft'''
        RANGE = 10
        ALT = RANGE + 5
        UPDRAFT = {"seconds": 30, "lift_s": 12, "climb": 0.7}
        self.context_push()
        companion = None
        try:
            (companion, pad) = self.vortex_pad_open({
                "WP_SPD_DN": 1,
                "PLND_OPTIONS": 1,
                "PLND_ALT_MAX": 100,        # the source can see a pad from the start height of the search
                "PLND_LIM_TIME": 60,
                "PLND_MOV_SPD": 2,
                "PLND_MOV_LOST": 2,         # climb and hold
                "PLND_MOV_HOLD": 200,
                "RNGFND1_MAX": RANGE,
                "RTL_LOIT_TIME": 1000,
                "SIM_WIND_T": 1,            # the same wind at every altitude
                "SIM_WIND_SPD": 0,
                "SIM_WIND_DIR_Z": 90,       # straight up
            })
            self.set_message_rate_hz("EXTENDED_SYS_STATE", 10)
            self.set_rc(3, 1000)
            pad.set_start()
            self.takeoff(ALT, mode="GUIDED")
            self.hover()
            self.vortex_fault_mark()
            self.change_mode("RTL")
            pad.wait("the start of the landing", 30, lambda: self.vortex_pad_lands())
            start_m = pad.height()
            windows = []

            self.start_subtest("the search")
            windows.append(self.vortex_pad_updraft(pad, "the search", **UPDRAFT))
            # this text is the end of the search
            self.vortex_fault_assert_no_text("PrecLand: pad", "straight down")

            self.start_subtest("the hold")
            self.vortex_fault_wait_text("PrecLand: pad not seen, climb", 40)
            # The updraft also moved the height that the vehicle holds: the vertical controller limits its error
            pad.wait("the end of the movement", 30, lambda: abs(pad.climb_rate()) < 0.2)
            windows.append(self.vortex_pad_updraft(pad, "the hold", **UPDRAFT))
            mark = pad.mark()
            self.vortex_pad_assert_flies_for(20, "the hold, after the updraft")
            lowest = min(p[3] for p in pad.track[mark:])
            self.progress("the lowest height after the updraft is %.1f m, the start height is %.1f m" % (lowest, start_m))
            # the vehicle comes back from above, and it goes over its height by less than 1 m from 1 m/s with 2.5 m/s^2. It
            # held the start height or a larger one
            if lowest < start_m - 3:
                raise NotAchievedException("the vehicle went down to %.1f m" % lowest)
            self.assert_mode_is("RTL")
            self.vortex_fault_assert_no_text("PrecLand: pad not back", "straight down", "SIM Hit ground")
            self.disarm_vehicle(force=True)

            (longest, accepted, texts) = self.vortex_pad_signs_in_log(windows)
            for (name, start_s, end_s) in windows:
                self.progress("%s: all signs of a landing were there for %.1f s, and the land detector accepted %u records. "
                              "In %.1f s: %s" % (name, longest[name], len(accepted[name]), end_s - start_s, texts[name]))
            for (name, _, _) in windows:
                if accepted[name]:
                    raise NotAchievedException("%s: the land detector accepted signs: %s" % (name, accepted[name][:3]))
            # the last check, after each check of the vehicle
            for (name, _, _) in windows:
                if longest[name] < 2:
                    raise UpdraftMissed("test error: %s: the signs of a landing were there for %.1f s of 2 s: %s" %
                                        (name, longest[name], texts[name]))
        finally:
            self.vortex_pad_close(companion)

    def vortex_pad_lands(self):
        m = self.assert_receive_message("EXTENDED_SYS_STATE", timeout=5)
        return m.landed_state == mavutil.mavlink.MAV_LANDED_STATE_LANDING

    def VortexPrecLandMovingBattery(self):
        """PLND_MOV_BATT 1: the battery is critical, and it selects LAND 30 m or more from home. After a lost pad the vehicle
        returns (the control). With no pad it lands. If the battery stopped an RTL or an AUTO_RTL, a lost pad starts no other
        return"""
        mav = mavutil.mavlink
        self.context_push()
        companion = None
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(self.vortex_fault_battery_params())
            parameters.update({
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
                "BATT_LOW_TIMER": 2,
                "PLND_OPTIONS": 1,
                "PLND_LIM_DIST": 10,
                # above this height a landing with no pad goes down, also with a critical battery. The estimator and the
                # track need 3 s, and the way from 8 m to 5 m takes 6 s
                "PLND_ALT_MAX": 5,
                "PLND_MOV_SPD": 1,
                "PLND_MOV_DIST": 50,
                "PLND_MOV_LOST": 4,
                "PLND_MOV_BATT": 1,
                # 20 s for 60 m: the battery needs 2 s in the return
                "WP_SPD": 3,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 400,
                "FENCE_ACTION": 1,
            })
            (companion, pad) = self.vortex_pad_open(parameters)
            self.set_parameter("FENCE_ENABLE", 1)

            def far(north):
                self.vortex_pad_takeoff(pad)
                self.vortex_pad_fly_to(pad, north, 0)

            def rtl():
                far(60)
                self.change_mode("RTL")
                pad.wait("the start of the way home", 20, lambda: pad.now()[4] > 2)

            def auto_rtl():
                self.set_rc(3, 1000)
                self.wait_ready_to_arm()
                pad.set_start()
                self.start_flying_simple_relhome_mission([
                    (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, self.VX_PAD_ALT),
                    (mav.MAV_CMD_NAV_WAYPOINT, 300, 0, self.VX_PAD_ALT),
                    (mav.MAV_CMD_DO_LAND_START, 0, 0, self.VX_PAD_ALT),
                    (mav.MAV_CMD_NAV_WAYPOINT, 200, 0, self.VX_PAD_ALT),
                    (mav.MAV_CMD_NAV_LAND, 200, 0, 0),
                ])
                pad.wait("the way to the waypoint", 60, lambda: pad.now()[1] > 30)
                self.run_cmd(mav.MAV_CMD_DO_LAND_START)
                self.wait_mode("AUTO_RTL", timeout=5)

            def land(what, start, in_view, text):
                self.start_subtest(what)
                pad.hide()
                start()
                self.vortex_fault_mark()
                self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
                self.vortex_fault_wait_text("Battery 1 is critical", 20)
                self.wait_mode("LAND", timeout=5)
                # LAND of a failsafe waits 4 s before the descent
                pad.wait("the stop", 10, lambda: pad.now()[4] < 0.3)
                if in_view:
                    (_, north, east, _, _) = pad.now()
                    pad.show(lambda t, n, e: (north + 0.2 * t, east))
                    pad.wait("the descent to 4.5 m", 40, lambda: pad.height() < 4.5)
                    self.vortex_fault_assert_no_text("straight down", "PrecLand: pad")
                    pad.hide()
                self.vortex_fault_wait_text(text, 40)

            def end():
                '''on the ground, with a full battery and no failsafe'''
                self.vortex_pad_landed(pad)
                self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_FULL_V)
                pad.run(3)
                self.run_cmd(mav.MAV_CMD_BATTERY_RESET, p1=1, p2=100)

            land("a lost pad: PLND_MOV_BATT selects the return", lambda: far(30), True, "PrecLand: pad lost, return")
            self.wait_mode("RTL", timeout=2)
            end()

            for (what, start, in_view, text) in (
                    ("no pad: the vehicle lands", lambda: far(30), False, "PrecLand: pad not seen, straight down"),
                    ("the battery stopped an RTL", rtl, True, "PrecLand: pad lost, straight down"),
                    ("the battery stopped an AUTO_RTL", auto_rtl, True, "PrecLand: pad lost, straight down")):
                land(what, start, in_view, text)
                end()
                self.vortex_fault_assert_no_text("PrecLand: pad lost, return")
                self.assert_mode_is("LAND")
        finally:
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_FULL_V)
            self.vortex_pad_close(companion, mission=True)

    def VortexPrecLandDeck(self):
        """PLND_OPTIONS bit 0: a touchdown on the simulated ship with 5 m/s. The vehicle does not lean against the movement
        after the contact, the motors stop, and the vehicle then moves with the ship. The deck of SITL is flat and does not
        go up and down. It has the height of the ground"""
        SPEED = 5
        self.context_push()
        companion = None
        lean = []       # (vehicle time in s, the demanded lean against the movement in degrees)
        try:
            (companion, pad) = self.vortex_pad_open({
                "PLND_TYPE": 4,             # the simulator gives the data of the pad
                "PLND_OPTIONS": 1,
                "PLND_LIM_DIST": 10,
                "PLND_MOV_SPD": 6,
                "PLND_MOV_DIST": 250,
                "PLND_MOV_ACC": 1,
                "PLND_MOV_LOST": 4,
                "SIM_PLD_ENABLE": 1,
                "SIM_PLD_SHIP": 1,
                "SIM_PLD_OPTIONS": 1,       # with the distance
                "SIM_PLD_ALT_LMT": 50,
                "SIM_PLD_DIST_LMT": 100,
                "SIM_PLD_RATE": 50,
                "SIM_SHIP_ENABLE": 1,
                "SIM_SHIP_SPEED": 0,
                "SIM_SHIP_PSIZE": 10000,    # nearly a straight line to the north
                "SIM_SHIP_DSIZE": 2,        # the vehicle is on the deck if it is 2 m or less from the pad
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 400,
                "FENCE_ACTION": 1,
            })
            self.set_parameter("FENCE_ENABLE", 1)
            self.vortex_pad_takeoff(pad)

            def hook(_, m):
                if m.get_type() == "NAV_CONTROLLER_OUTPUT" and m.get_srcSystem() == self.sysid_thismav():
                    yaw = self.mav.messages["ATTITUDE"].yaw
                    lean.append((pad.now()[0], m.nav_pitch * math.cos(yaw) + m.nav_roll * math.sin(yaw)))
            self.set_message_rate_hz("NAV_CONTROLLER_OUTPUT", 20)
            self.set_message_rate_hz("ATTITUDE", 20)
            self.install_message_hook_context(hook)
            pad.run(3)

            self.vortex_fault_mark()
            mark = pad.mark()
            self.change_mode("LAND")
            # The ship gets faster with 0.6 m/s^2, so it needs 9 s. The vehicle needs 12 s to 2 m. The simulator changes the
            # speed with 3 m/s^2: the estimator of the pad cannot follow this for 5 m/s, and the pad then counts as a jump. A
            # ship does not do this (section 3.7 of the developer guide)
            speed = 0
            start = pad.now()[0]
            while speed < SPEED:
                speed = min(SPEED, round(0.6 * (pad.now()[0] - start), 2))
                self.set_parameter("SIM_SHIP_SPEED", speed)
            if pad.height() < 2:
                raise NotAchievedException("test error: the vehicle is %.1f m high, and the ship has its speed only now" %
                                           pad.height())
            self.vortex_pad_landed(pad)
            stopped = pad.now()[0]
            self.vortex_fault_assert_no_text("PrecLand: pad", "no touchdown", "no deck")

            contact = pad.at_text("SIM Hit ground")
            if contact is None:
                raise NotAchievedException("test error: no text of the touchdown")
            if contact[1] - pad.track[mark][1] < 20:
                raise NotAchievedException("test error: the vehicle followed the ship for only %.1f m" %
                                           (contact[1] - pad.track[mark][1]))
            self.vortex_pad_check("the speed at the touchdown from the ship speed in m/s", abs(contact[4] - SPEED), 0.7)
            # The signs of a contact need 0.2 s, and the relax of the lean 1.5 s. The landing needs 1 s of its signs, and the
            # motors 1 s to stop
            self.vortex_pad_check("the time from the touchdown to the stop of the motors in s", stopped - contact[0], 6)
            # The mean lean from 0.5 s to 1.5 s after the contact. The landing comes later than this (1.6 s, section 3.10 of
            # the developer guide). The relax starts 0.2 s after the contact, with a time constant of 0.5 s. So in this time
            # the damping has 76 % of its value, and the demand of the controller from before the contact has 24 %.
            # - A relax against the earth: the damping is 1.7 m/s^2, or 9.8 degrees, and the mean is 7.5 degrees.
            # - A relax against the deck: on the deck the vehicle has the speed of the ship. The estimated speed of the ship
            #   can have an error of 0.3 m/s (PLND_MOV_RSPD): 2 * 0.3 = 0.6 m/s^2, or 3.5 degrees. The demand from before has
            #   0.3 m/s more: 1.2 m/s^2, or 7 degrees. The mean is 0.76 * 3.5 + 0.24 * 7 = 4.4 degrees at most.
            # The limit is between the two. One value of a correct landing can be 7 degrees: the largest value is no proof
            leans = [d for (t, d) in lean if contact[0] + 0.5 < t < contact[0] + 1.5]
            if len(leans) < 10:
                raise NotAchievedException("test error: only %u values of the lean after the touchdown" % len(leans))
            self.progress("the largest lean against the movement is %.1f degrees" % max(leans))
            self.vortex_pad_check("the mean lean against the movement after the touchdown in degrees",
                                  sum(leans) / len(leans), 6)

            # a vehicle beside the deck has the speed 0
            pad.run(5)
            self.vortex_pad_check("the speed on the deck from the ship speed in m/s", abs(pad.now()[4] - SPEED), 0.5)
        finally:
            self.vortex_pad_close(companion)

    # the rows of the table "A deck that moves" of section 3.10 of the developer guide: the amplitude in m, the period in s,
    # the number of landings, and the comparison:
    # - "compare": the touchdown and the landing agree with the model
    # - "edge": the signs of a landing stay for 1.00 s at most, and the land detector needs 1 s. Only the touchdown counts
    # - "never": the signs stay for 0.2 s at most. There must be no landing, and the pilot gets one text
    VX_DECK_ROWS = ((0, 10, 3, "compare"), (0.5, 10, 3, "compare"), (0.5, 6, 3, "compare"), (1, 7, 3, "compare"),
                    (1, 6, 2, "edge"), (1, 5, 2, "never"))

    def vortex_deck_landings_in_log(self, windows):
        '''Read the current onboard log (SDCK is the true state of the deck). windows is a list of (start, end) in s of vehicle
        time. Returns a list with a dict for each window: the state 0.5 m above the deck, and the times after it. The demanded
        descent speed is the desired velocity of the vertical controller (PSCD.DVD): the input of its position and velocity
        loops, and thus of the model. It must be constant from there to the contact'''
        START_M = 0.5
        LAND_COMPLETE = 18      # LogEvent::LAND_COMPLETE
        self.assert_log_has_no_dropped_blocks(self.current_onboard_log_filepath())
        dfreader = self.dfreader_for_current_onboard_log()
        decks = [[] for _ in windows]
        demands = [[] for _ in windows]
        landings = [None for _ in windows]
        while True:
            m = dfreader.recv_match(type=["SDCK", "PSCD", "EV"])
            if m is None:
                break
            now = m.TimeUS * 1.0e-6
            for (i, (start, end)) in enumerate(windows):
                if not start <= now <= end:
                    continue
                if m.get_type() == "SDCK":
                    decks[i].append((now, m.H, m.V, m.Alt, m.C))
                elif m.get_type() == "PSCD":
                    demands[i].append((now, m.DVD))
                elif m.Id == LAND_COMPLETE and landings[i] is None:
                    landings[i] = now
        found = []
        for (deck, demand, landing) in zip(decks, demands, landings):
            first = next((i for (i, d) in enumerate(deck) if d[3] <= START_M), None)
            if first is None or first == 0:
                raise NotAchievedException("test error: no descent through %.1f m above the deck in the log" % START_M)
            (zero, height, speed, above, _) = deck[first]
            before = next(d for d in deck if d[0] >= zero - 0.5)
            contacts = [d for d in deck[first:] if d[4]]
            if not contacts:
                raise NotAchievedException("the vehicle did not touch the deck")
            contact = contacts[0][0]
            start = max((t for (t, _) in demand if t <= zero), default=None)
            speeds = [v for (t, v) in demand if start is not None and start <= t <= contact]
            # the value stays constant to the bit if nothing changes it
            if len(speeds) < 2 or max(speeds) - min(speeds) > 0.01:
                raise NotAchievedException("test error: the demanded descent speed is not constant from %.1f m above the deck "
                                           "to the contact: %s" % (START_M, ["%.2f" % v for v in speeds]))
            after = [d for d in deck if d[0] >= contact and (landing is None or d[0] <= landing)]
            found.append({
                "height": height,
                "speed": speed,
                "above": above,
                "demand": speeds[0],
                "descent": ((before[1] + before[3]) - (height + above)) / max(zero - before[0], 0.02),
                "contact": contact - zero,
                "landing": None if landing is None else landing - contact,
                "end": deck[-1][0] - zero,
                "on_deck": bool(after[-1][4]),
                # the end of the last time in the air after the first contact
                "stays": max([d[0] for d in after if not d[4]], default=contact) - contact,
                "lift_offs": sum(1 for (a, b) in zip(after, after[1:]) if a[4] and not b[4]),
            })
        return found

    def VortexPrecLandDeckHeave(self):
        """Touchdowns on a deck that goes up and down (SIM_SHIP_HEAVE), 2 m above the ground. They compare the simulator with
        deck_model(), the calculation behind the table of section 3.10 of the developer guide: the time of the touchdown, the
        time to the landing, and the row with no landing. There the vehicle stays on the deck, and the pilot gets one text.
        VX_DECK_ROWS has the rows.

        The log gives the true state 0.5 m above the deck and the demanded descent speed there, and the model starts with them.
        The test prints each landing. It fails if the simulator does not agree with the model: then examine the two, and do not
        adjust the model to the result.

        A landing with a pad slows down from 2 m to PLND_LIM_ALT, so the demand changes there. PLND_LIM_ALT 2.5 starts the last
        part before this, and the demand is constant. Each descent starts at the same height above the middle of the deck. The
        landings of a row start at different phases: half of a period for two landings. The phases 0.5 m above the deck are
        then different too, and the row "never" examines this.

        The tolerances: the model also runs with 0.05 m and 0.05 m/s more and less, because the vertical controller has an
        error. The result must be in this range, with 0.2 s more for the touchdown (0.1 m at 0.5 m/s). The landing can come
        1.2 s later, because one interruption of the signs starts the 1 s of the land detector again. If only some of the runs
        have a landing, the model does not decide. Time: about 750 s"""
        HEIGHT = 2
        START = 5       # above the middle of the deck: the highest place is 1 m
        self.context_push()
        companion = None
        windows = []
        rows = []
        try:
            (companion, pad) = self.vortex_pad_open({
                "PLND_TYPE": 4,             # the simulator gives the data of the pad
                "PLND_OPTIONS": 1,
                "PLND_LIM_DIST": 10,
                "PLND_LIM_ALT": 2.5,
                "PLND_MOV_SPD": 2,
                "PLND_MOV_DIST": 100,
                "PLND_MOV_LOST": 4,
                "SIM_PLD_ENABLE": 1,
                "SIM_PLD_SHIP": 1,
                "SIM_PLD_OPTIONS": 1,       # with the distance
                "SIM_PLD_ALT_LMT": 50,
                "SIM_PLD_DIST_LMT": 100,
                "SIM_PLD_RATE": 50,
                "SIM_SHIP_ENABLE": 1,
                "SIM_SHIP_SPEED": 0,
                "SIM_SHIP_DSIZE": 5,
                "SIM_SHIP_DHGT": HEIGHT,
                "FENCE_TYPE": 2,
                "FENCE_RADIUS": 250,
                "FENCE_ACTION": 1,
            })
            self.set_parameter("FENCE_ENABLE", 1)

            for (amplitude, period, landings, kind) in self.VX_DECK_ROWS:
                self.start_subtest("amplitude %.1f m, period %u s" % (amplitude, period))
                self.set_parameters({
                    "SIM_SHIP_HEAVE": amplitude,
                    "SIM_SHIP_HVPER": period,
                })
                pad.run(11)     # the simulator changes the movement in 10 s
                first = 0.0     # the start of the first landing of the row
                for number in range(landings):
                    self.set_rc(3, 1000)
                    self.wait_ready_to_arm()
                    self.takeoff(4, mode="GUIDED")
                    self.hover()
                    # the height of pad has its zero on the middle of the deck: the deck did not go up and down at the start
                    self.fly_guided_move_local(pad.zero[0], pad.zero[1], START - pad.zero[2])
                    pad.wait("the start height", 30, lambda: abs(pad.height() - START) < 0.2 and abs(pad.climb_rate()) < 0.1)
                    # the estimator needs 2 s, and the track must be stable for 1 s
                    pad.run(4)
                    # the part of a period since the start of the first landing of the row gives the phase of this one
                    if number > 0:
                        wanted = first + number * period / landings
                        pad.run((wanted - pad.now()[0]) % period)
                    self.vortex_fault_mark()
                    pad.mark()
                    start = self.get_sim_time()
                    if number == 0:
                        first = pad.now()[0]
                    self.change_mode("LAND")
                    # The descent needs 12 s at most, and the text comes 20 s after the start of the last part
                    pad.wait("the end of the landing", 60,
                             lambda: not self.armed() or pad.text_index("no touchdown") is not None)
                    told = pad.text_index("no touchdown, take control") is not None
                    if told:
                        # two periods more, or longer
                        pad.run(12)
                    windows.append((start, self.get_sim_time()))
                    rows.append((amplitude, period, kind, told))
                    self.vortex_fault_assert_no_text("PrecLand: pad", "no deck", "straight down")
                    if self.armed():
                        self.assert_mode_is("LAND")
                        self.disarm_vehicle(force=True)
            problems = self.vortex_deck_compare(rows, self.vortex_deck_landings_in_log(windows), HEIGHT)
            if problems:
                raise NotAchievedException("the simulator and the model do not agree: %s" % "; ".join(problems))
        finally:
            self.vortex_pad_close(companion)

    def vortex_deck_compare(self, rows, landings, deck_height):
        '''print each landing, and return a list of the differences between the simulator and deck_model()'''
        problems = []
        never_phases = []
        for ((amplitude, period, kind, told), found) in zip(rows, landings):
            w = 2 * math.pi / period
            phase = 0.0
            if amplitude > 0:
                phase = math.atan2((found["height"] - deck_height) / amplitude, found["speed"] / (amplitude * w))
            runs = [deck_model(amplitude, period, phase, found["demand"] + descent, found["above"] + above, 30)
                    for descent in (0, -0.05, 0.05) for above in (0, -0.05, 0.05)]
            contacts = [contact for (contact, _, _) in runs]
            delays = [landing - contact for (contact, landing, _) in runs if landing is not None]
            text = "never"
            if delays:
                text = "%.1f s to %.1f s%s" % (min(delays), max(delays), "" if len(delays) == len(runs) else ", or never")
            what = "A %.1f m, T %u s, phase %.0f deg" % (amplitude, period, math.degrees(phase))
            result = "never in %.0f s" % (found["end"] - found["contact"])
            if found["landing"] is not None:
                result = "%.1f s later" % found["landing"]
            self.progress("%s (%s), descent %.2f m/s, demand %.2f m/s: touchdown %.1f s (model %.1f s to %.1f s), "
                          "landing %s (model %s), %u lift-offs, %s" %
                          (what, kind, found["descent"], found["demand"], found["contact"], min(contacts), max(contacts),
                           result, text, found["lift_offs"], "text for the pilot" if told else "no text"))
            if not min(contacts) - 0.2 <= found["contact"] <= max(contacts) + 0.2:
                problems.append("%s: the touchdown" % what)
            if found["landing"] is not None and not found["on_deck"]:
                problems.append("%s: a landing in the air" % what)
            if kind == "edge":
                continue
            if kind == "never":
                never_phases.append(math.degrees(phase))
                if delays:
                    problems.append("%s: test error: the model has a landing" % what)
                if found["landing"] is not None:
                    problems.append("%s: a landing" % what)
                # At the contact the motors still carry the vehicle, and the deck can go down below it. Then the vehicle is
                # in the air until the deck comes back. A small change of the phase starts or prevents this, so the limit is
                # the longest time of the model for all phases of the row, with 0.2 s more as for the touchdown
                starts = [deck_model(amplitude, period, math.radians(degrees), found["demand"], found["above"], 2 * period)
                          for degrees in range(0, 360, 10)]
                longest = max(air_end - contact for (contact, _, air_end) in starts if contact is not None)
                self.progress("%s: in the air until %.1f s after the touchdown (model %.1f s at most)" %
                              (what, found["stays"], longest))
                if found["stays"] > longest + 0.2:
                    problems.append("%s: the vehicle was in the air %.1f s after the touchdown" % (what, found["stays"]))
                if not told:
                    problems.append("%s: no text for the pilot" % what)
                continue
            if found["landing"] is None:
                if len(delays) == len(runs):
                    problems.append("%s: no landing" % what)
                continue
            if not delays:
                problems.append("%s: a landing" % what)
            elif not min(delays) - 0.5 <= found["landing"] <= max(delays) + 1.2:
                problems.append("%s: the time to the landing" % what)
        between = abs(never_phases[0] - never_phases[1]) % 360
        if min(between, 360 - between) < 20:
            problems.append("test error: the phases %.0f deg and %.0f deg of the row \"never\" are not different" %
                            (never_phases[0], never_phases[1]))
        return problems

    # ---- the critical battery ----

    def VortexPrecLandBattery(self):
        """D5: with a critical battery the pad does not stop the descent. The first landing is the control: with a good
        battery the same pad stops it"""
        self.context_push()
        companion = None
        try:
            parameters = self.vortex_fault_airframe_params()
            parameters.update(self.vortex_fault_battery_params())
            parameters.update({
                "SIM_BATT_VOLTAGE": self.VX_FAULT_BATT_FULL_V,
                "BATT_LOW_TIMER": 2,
                # the way from 4.5 m to 0.5 m takes 13 s. A good battery thus stops the descent for longer than the test
                "PLND_LIM_SPD": 0.3,
                "PLND_XY_DIST_MAX": 0.5,
            })
            (companion, pad) = self.vortex_pad_open(parameters)
            self.vortex_pad_takeoff(pad)
            pad.show((4.5, 0))
            pad.run(3)

            self.start_subtest("a good battery: the descent waits")
            self.change_mode("LAND")
            pad.run(5)
            self.vortex_pad_check("the descent in 5 s", self.VX_PAD_ALT - pad.height(), 1.0)

            self.start_subtest("a critical battery: the descent does not wait")
            self.vortex_pad_fly_to(pad, 0, 0)
            self.vortex_fault_mark()
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_CRIT_V)
            self.vortex_fault_wait_text("Battery 1 is critical", 20)
            self.wait_mode("LAND", timeout=5)
            mark = pad.mark()
            # a battery failsafe that selects LAND waits 4 s before the descent (LAND_WITH_DELAY_MS), also with no pad
            pad.run(5)
            height = pad.height()
            # LAND_SPD_MS is 0.5: 2.5 m in 5 s
            pad.run(5)
            fell = height - pad.height()
            self.progress("the vehicle went down %.1f m in 5 s, %.1f m from the pad" % (fell, pad.distance(4.5, 0)))
            if fell < 2:
                raise NotAchievedException("the pad stopped the landing of a critical battery: %.1f m in 5 s" % fell)
            if pad.farthest(mark) < 0.7:
                raise NotAchievedException("the landing did not use the pad at all")
            self.vortex_pad_landed(pad)
            self.vortex_pad_check("the climb", pad.climb(mark), 0.3)
        finally:
            self.set_parameter("SIM_BATT_VOLTAGE", self.VX_FAULT_BATT_FULL_V)
            self.vortex_pad_close(companion)

    # ---- the payload place ----

    # the position of the mission item of a place, in m north of the takeoff
    VX_DROP = 10
    # The simulated gripper has a load of 1 kg on a line of 2 m. The model has a mass of 3 kg, so the thrust falls to 75% when
    # the load comes to the ground. The place sees this below 90%, and it releases 0.5 s later: the aircraft is then nearly
    # 2 m high, and the load is on the ground
    VX_LINE = 2.0
    VX_DROP_PARAMETERS = {
        "PLDP_SPEED_DN": 0.5,
        # for a load that hangs below the aircraft, add its length: 0.5 m plus 2 m
        "PLND_LIM_ALT": 0.5 + VX_LINE,
    }

    def vortex_pad_place_start(self, pad, what, position, at_item=True, alt=None):
        '''fly a mission with a payload place to the start of its descent. The companion then sees a pad. position is from
        the planned point (north, east), or a function of the time, or None. at_item: the item has a position, and the
        start of the descent is the planned point if not. alt: the height of the start of the descent. Return the planned
        point'''
        if alt is None:
            alt = self.VX_PAD_ALT
        mav = mavutil.mavlink
        self.start_subtest(what)
        self.run_cmd(mav.MAV_CMD_DO_GRIPPER, p1=1, p2=mav.GRIPPER_ACTION_GRAB)
        self.wait_ready_to_arm()
        pad.hide()
        pad.set_start()
        planned = self.VX_DROP if at_item else 0
        # the mission is relative to the home of the last start of the motors. The vehicle can be some m from it: it
        # landed at a pad or at a drop point. The planned point is relative to the present place
        (north, east) = (0, 0)
        if at_item:
            here = self.mav.location()
            home = self.home_position_as_mav_location()
            m_per_deg = 111319.5
            north = planned + (here.lat - home.lat) * m_per_deg
            east = (here.lng - home.lng) * m_per_deg * math.cos(math.radians(here.lat))
            self.progress("%s: the item is %.2f m north, %.2f m east of home" % (what, north, east))
        self.vortex_fault_mark()
        pad.mark()
        self.start_flying_simple_relhome_mission([
            (mav.MAV_CMD_NAV_TAKEOFF, 0, 0, alt),
            (mav.MAV_CMD_NAV_PAYLOAD_PLACE, north, east, alt if at_item else 0),
            (mav.MAV_CMD_NAV_LAND, 0, 0, 0),
        ])
        pad.wait("%s: the start of the place" % what, 60, lambda: pad.at_text("PayloadPlace") is not None)
        # the takeoff can go some dm over its height, so the vehicle must also be at the point
        pad.wait("%s: the start of the descent" % what, 60, lambda: pad.distance(planned, 0) < 0.5 and
                 pad.height() < alt - 0.3)
        pad.mark()
        if position is not None:
            pad.show(lambda t, north, east: tuple(a + b for (a, b) in zip(
                position(t) if callable(position) else position, (planned, 0))))
        return planned

    def vortex_pad_place_end(self, pad, what, planned, text):
        '''wait for the release, and examine the hold, the climb and the landing. Return the place of the release, from the
        planned point'''
        pad.wait("%s: the release" % what, 90, lambda: pad.at_text("Releasing the gripper") is not None)
        release = pad.at_text("Releasing the gripper")
        self.progress("%s: the release is at %.2f m north, %.2f m east of the planned point, %.2f m height" %
                      (what, release[1] - planned, release[2], release[3]))
        # The load must be on the ground: its height is the height of the aircraft less the line. The height estimate has an
        # error of less than 0.1 m at the start (the zero of the height) and at the release. One position message is 0.05 s
        # old: with 0.5 m/s this is 0.03 m. So 0.23 m is possible with a load on the ground
        self.vortex_pad_check("%s: the height of the load at the release" % what, release[3] - self.VX_LINE, 0.25)
        # the place must see the load, and not the landing of the aircraft on its load. The load is on the ground at 2 m, and
        # the aircraft needs 0.5 s to be sure (0.3 m). 0.5 m more are for the filter of the thrust and the barometer
        if release[3] < 1.2:
            raise NotAchievedException("%s: the release came only at a height of %.2f m" % (what, release[3]))
        after = len(pad.track) - 1
        # a new pad on the other side: it must have no effect in the hold, the release and the climb
        pad.show((release[1] - 3, release[2]))
        pad.wait("%s: the climb after the release" % what, 60, lambda: pad.height() > self.VX_PAD_ALT - 2)
        pad.hide()
        self.vortex_pad_check("%s: the movement after the start of the release" % what,
                              pad.farthest(after, release[1], release[2]), self.VX_PAD_HOLD)
        self.vortex_pad_place_check(pad, what, planned, text)
        self.vortex_pad_landed(pad)
        return (release[1] - planned, release[2])

    def vortex_pad_place_check(self, pad, what, planned, text):
        '''the descent stayed in the 5 m. With "planned point" the vehicle climbed first, and it did not go down on its way
        back'''
        # O3: 5 m from the start of the descent
        start = pad.descent_index
        self.vortex_pad_check("%s: the largest distance from the start" % what,
                              pad.farthest(start, planned, 0), 5 + self.VX_PAD_MARGIN)
        # the true position of the simulator. Its difference to the estimate is less than 0.5 m with no GPS error
        self.vortex_pad_check("%s: the largest true distance from the start" % what,
                              max(math.hypot(p[0] - planned, p[1]) for p in pad.true_track), 5 + self.VX_PAD_MARGIN + 0.5)
        if text is None:
            self.vortex_fault_assert_no_text("straight down", "planned point")
            return
        self.vortex_fault_wait_text("PrecLand: %s" % text, 1)
        if "planned point" not in text:
            return
        self.vortex_fault_assert_no_text("straight down")
        self.vortex_pad_place_check_climb(pad, what, planned)

    def vortex_pad_place_check_climb(self, pad, what, planned):
        '''a load can hang on a line: after the refusal the aircraft climbs straight up to the height where the descent
        started, and then it flies back'''
        away = []
        for p in pad.track[pad.text_index("planned point"):]:
            if math.hypot(p[1] - planned, p[2]) < 0.7:
                break
            away.append(p)
        if not away:
            return
        (_, north, east, height, _) = away[0]
        # the descent stops from 0.5 m/s, and SITL has some cm of barometer noise
        self.vortex_pad_check("%s: the descent away from the planned point" % what, height - min(p[3] for p in away), 0.6)
        # The way back starts 0.5 m below the start height (PLND_LIM_ERR), and the start height can be 0.3 m below 8 m. The
        # aircraft needs less than 1 m to stop its movement to the pad
        way = [p[3] for p in away if math.hypot(p[1] - north, p[2] - east) > self.VX_PAD_HOLD]
        if way:
            self.vortex_pad_check("%s: the way back below the start height" % what, self.VX_PAD_ALT - min(way), 0.8)

    def VortexPrecLandPlace(self):
        """O4: a payload place with a good pad, with false pads and with no pad. Persons are below a payload place. The
        aircraft never goes out of the 5 m. After a refusal it flies back to the planned point, and releases there. After
        the start of the release the pad moves the aircraft no more"""
        self.context_push()
        companion = None
        try:
            self.set_servo_gripper_parameters()
            (companion, pad) = self.vortex_pad_open(self.VX_DROP_PARAMETERS)

            what = "a good pad"
            planned = self.vortex_pad_place_start(pad, what, (2.4, -1.8))
            release = self.vortex_pad_place_end(pad, what, planned, None)
            self.vortex_pad_check("the release from the pad", math.hypot(release[0] - 2.4, release[1] + 1.8), self.VX_PAD_AT)

            for (what, position, at_item, text, follows) in (
                    ("no pad", None, True, None, 0),
                    ("a false pad at 7 m", (7, 0), True, "pad too far, planned point", 0),
                    # 0.35 m/s is slower than the jump rule: only the 5 m stop it, after 9 s at a height of 3 m
                    ("a false pad that goes away slowly", lambda t: (2 + 0.35 * t, 0), True,
                     "pad too far, planned point", 3),
                    # the item has no position: the planned point is the start of the descent
                    ("a false pad that jumps", lambda t: (2, 0) if t < 5 else (2, 3), False,
                     "pad jumped, planned point", 1)):
                planned = self.vortex_pad_place_start(pad, what, position, at_item)
                release = self.vortex_pad_place_end(pad, what, planned, text)
                self.vortex_pad_check("%s: the release from the planned point" % what, math.hypot(*release), self.VX_PAD_HOLD)
                if follows and pad.descent_farthest(planned) < follows:
                    raise NotAchievedException("test error: the aircraft did not follow the false pad")
        finally:
            self.vortex_pad_close(companion, mission=True)

    def VortexPrecLandPlaceReturn(self):
        """O4: the pad is lost, or the aircraft does not reach it: the release is at the planned point. If the aircraft does
        not get back to the planned point in 20 s, it does not release: it climbs, and the mission stops"""
        self.context_push()
        companion = None
        try:
            self.set_servo_gripper_parameters()
            (companion, pad) = self.vortex_pad_open(self.VX_DROP_PARAMETERS)

            what = "a lost pad"
            planned = self.vortex_pad_place_start(pad, what, (3, 0))
            pad.wait("the movement to the pad", 20, lambda: pad.distance(planned, 0) > 1.5)
            pad.hide()
            release = self.vortex_pad_place_end(pad, what, planned, "pad lost, planned point")
            self.vortex_pad_check("%s: the release from the planned point" % what, math.hypot(*release), self.VX_PAD_HOLD)

            # the descent from 7.7 m to 2.5 m takes 10 s. At 0.3 m/s the aircraft moves 3 m, and the pad is at 4.5 m
            what = "a pad that is not reached"
            speed = self.get_parameter("PLND_LIM_SPD")
            self.set_parameter("PLND_LIM_SPD", 0.3)
            planned = self.vortex_pad_place_start(pad, what, (4.5, 0))
            release = self.vortex_pad_place_end(pad, what, planned, "pad not reached, planned point")
            self.vortex_pad_check("%s: the release from the planned point" % what, math.hypot(*release), self.VX_PAD_HOLD)
            if pad.descent_farthest(planned) < 1.5:
                raise NotAchievedException("test error: the aircraft did not fly to the pad")
            self.set_parameter("PLND_LIM_SPD", speed)

            # The class has 20 s for this way: 4.5 m at 1 m/s. After the climb the aircraft gets a speed of 0.02 m/s: 0.4 m in
            # 20 s. It needs less than 2 s of vehicle time to get the parameter, and 0.75 m to stop. The way back starts at
            # 7.5 m
            what = "no way back in 20 s"
            speed = self.get_parameter("WP_SPD")
            planned = self.vortex_pad_place_start(pad, what, (4.5, 0))
            pad.wait("the movement to the pad", 20, lambda: pad.distance(planned, 0) > 4)
            pad.hide()
            self.vortex_fault_wait_text("PrecLand: pad lost, planned point", 6)
            pad.wait("the climb before the way back", 15, lambda: pad.height() > self.VX_PAD_ALT - 0.3)
            self.vortex_pad_place_check_climb(pad, what, planned)
            tstart = pad.now()[0]
            self.set_parameter("WP_SPD", 0.02)
            height = pad.height()
            self.vortex_fault_wait_text("release failed, point not reached", 30)
            self.vortex_pad_check("the descent in the 20 s", height - pad.height(), 0.6)
            if pad.distance(planned, 0) < 0.6:
                raise NotAchievedException("test error: the aircraft was at the planned point")
            pad.wait("the climb with the load", 60, lambda: pad.height() > self.VX_PAD_ALT - 1)
            self.vortex_fault_wait_text("mission stopped, holding", 20)
            self.vortex_fault_assert_no_text("Releasing the gripper", "load released")
            self.set_parameter("WP_SPD", speed)
            self.change_mode("LAND")
            self.vortex_pad_landed(pad)
            self.vortex_pad_check_way_time(tstart, 20)
        finally:
            self.vortex_pad_close(companion, mission=True)

    def vortex_pad_check_way_time(self, start, want_s):
        '''the way back of a payload place stopped after want_s. start: the vehicle time at which the test saw the end of the
        climb. The end is the time of the text in the log, so it does not depend on the computer. The class starts its time
        0.5 m below the start height (PLND_LIM_ERR), and the test sees 0.3 m below it: the climb slows there with 1 m/s/s, so
        this is less than 1 s. One more s is for the period of the position messages and a height error of 0.1 m. After
        want_s the class sends its text in the same loop: 3 s later is a different rule'''
        after = self.vortex_log_text_time("release failed, point not reached", start) - start
        self.progress("the way back stopped after %.1f s" % after)
        if not want_s - 2 <= after <= want_s + 3:
            raise NotAchievedException("the way back stopped after %.1f s, want %u s" % (after, want_s))

    def VortexPrecLandPlaceReturnUpdraft(self):
        """Vortex: the way back of a payload place to its planned point holds the start height. An updraft lifts the aircraft,
        and the controller demands a descent back to this height. Then a second updraft stops the descent, with the motors at
        the lower limit. All signs of a landing are there, also the demanded descent. The aircraft stays in flight, because the
        way back does not go down to land (Copter::descends_to_land()). The log must show this state for 2 s or more: the land
        detector needs 1 s for a landing"""
        self.vortex_fly_updraft("the way back", self.vortex_pad_place_return_updraft)

    def vortex_pad_place_return_updraft(self):
        '''one flight of VortexPrecLandPlaceReturnUpdraft'''
        what = "an updraft on the way back"
        # The land detector does not accept a landing while a healthy rangefinder shows 2 m or more. The start height is thus
        # above the range of the sensor. The descent goes into the range, where the aircraft uses the pad
        RANGE = 10
        ALT = RANGE + 5
        # AC_PrecLand_Drop::RETURN_MAX_MS
        WAY_S = 60
        # 60 s less 15 s for the first updraft and the descent, 5 s after the updraft, and 15 s for the parameter messages
        UPDRAFT_S = 25
        self.context_push()
        companion = None
        try:
            self.set_servo_gripper_parameters()
            parameters = {
                "RNGFND1_MAX": RANGE,
                "SIM_WIND_T": 1,        # the same wind at every altitude
                "SIM_WIND_SPD": 0,
                "SIM_WIND_DIR_Z": 90,   # straight up
                # the default of the tests is 10 Hz, and a change of the LDET flags can then be lost
                "LOG_FILE_RATEMAX": 0,
            }
            parameters.update(self.VX_DROP_PARAMETERS)
            (companion, pad) = self.vortex_pad_open(parameters)
            self.set_message_rate_hz("EXTENDED_SYS_STATE", 10)

            planned = self.vortex_pad_place_start(pad, what, (4.5, 0), alt=ALT)
            pad.wait("the movement to the pad", 40, lambda: pad.distance(planned, 0) > 4)
            pad.hide()
            self.vortex_fault_wait_text("PrecLand: pad lost, planned point", 6)
            # The class calculates the time at the end of the climb, from the distance and the speed. With this speed the
            # largest time applies, and the aircraft moves 1.2 m of the 4 m in it
            speed = self.get_parameter("WP_SPD")
            self.set_parameter("WP_SPD", 0.02)
            if pad.height() > ALT - 1:
                raise NotAchievedException("test error: the climb ended before the aircraft had its new speed")
            pad.wait("the climb before the way back", 20, lambda: pad.height() > ALT - 0.3)
            way_start = pad.now()[0]

            window = self.vortex_pad_second_updraft(pad, what, UPDRAFT_S)
            self.vortex_assert_in_air_for(5, "%s, after the updraft" % what)
            # the aircraft was on its way back in the full updraft: this text is the end of the way
            if pad.at_text("release failed") is not None:
                raise NotAchievedException("test error: the way back ended in the updraft")
            self.vortex_fault_wait_text("release failed, point not reached", 20)
            self.vortex_fault_wait_text("mission stopped, holding", 20)
            pad.wait("the start height after the updraft", 60, lambda: abs(pad.height() - ALT) < 1)
            self.vortex_assert_in_air_for(5, "%s, at the start height" % what)
            if pad.at_text("SIM Hit ground") is not None:
                raise NotAchievedException("%s: the aircraft hit the ground" % what)
            self.vortex_fault_assert_no_text("Releasing the gripper", "load released")
            self.set_parameter("WP_SPD", speed)
            self.change_mode("LAND")
            self.vortex_pad_landed(pad)

            self.vortex_pad_check_way_time(way_start, WAY_S)
            (condition_s, landings) = self.vortex_landing_conditions(window)
            if landings:
                raise NotAchievedException("FALSE LANDING above 2 m: %s" % landings[:5])
            # the land detector needs 1 s for a landing
            if condition_s < 2:
                raise UpdraftMissed("test error: all signs and the demanded descent were there for %.1f s, "
                                    "want 2 s" % condition_s)
        finally:
            self.vortex_pad_close(companion, mission=True)

    # ---- the rangefinder ----

    def VortexPrecLandRangefinder(self):
        """O3: the height in the data of a pad can be false, so the pad needs a downward rangefinder. Above the range of the
        sensor the pad moves nothing, and this is no refusal. With no rangefinder the vehicle lands straight down, and the
        arm gives one text. A sensor that stops in the landing ends the use after 1 s"""
        ARM_TEXT = "PrecLand: no downward rangefinder, pad not used"
        for (what, parameters, used) in (
                ("the start is above the range of the sensor", {"RNGFND1_MAX": 5}, True),
                ("no rangefinder", {"RNGFND1_TYPE": 0}, False)):
            self.start_subtest(what)
            self.context_push()
            companion = None
            try:
                (companion, pad) = self.vortex_pad_open(parameters)
                self.vortex_fault_mark()
                self.vortex_pad_takeoff(pad)
                count = len([text for text in self.vortex_fault_texts() if ARM_TEXT in text])
                if count != (0 if used else 1):
                    raise NotAchievedException("%s: the text at the arm came %u times" % (what, count))
                pad.show((3, 0))
                pad.run(3)
                self.vortex_fault_mark()
                mark = pad.mark()
                self.change_mode("LAND")
                self.vortex_pad_landed(pad)
                if used:
                    # the sensor sees 5 m. 0.3 m are for its height on the model and the barometer
                    high = [math.hypot(p[1], p[2]) for p in pad.track[mark:] if p[3] > 5.3]
                    self.vortex_pad_check("%s: the movement above the range" % what, max(high), self.VX_PAD_HOLD)
                    self.vortex_pad_check_on_pad(pad, what, 3, 0)
                else:
                    self.vortex_fault_assert_no_text("PrecLand")
                    self.vortex_pad_check("%s: the movement" % what, pad.farthest(mark), self.VX_PAD_HOLD)
            finally:
                self.vortex_pad_close(companion)

        # the switch of the pilot stops the sensor
        what = "the rangefinder stops in the landing"
        self.start_subtest(what)
        self.context_push()
        companion = None
        try:
            (companion, pad) = self.vortex_pad_open({"RC10_OPTION": 10})
            self.set_rc(10, 2000)
            pad.run(2)
            self.vortex_pad_takeoff(pad)
            pad.show((4.5, 0))
            pad.run(3)
            self.vortex_fault_mark()
            pad.mark()
            self.change_mode("LAND")
            pad.wait("the correction", 20, lambda: pad.now()[1] > 1)
            off = pad.now()[0]
            self.set_rc(10, 1000)
            self.vortex_fault_wait_text("PrecLand: no rangefinder, straight down", 5)
            index = pad.text_index("no rangefinder")
            after = pad.track[index][0] - off
            self.progress("the refusal came %.1f s after the switch" % after)
            # the limit is 1 s. The switch needs 0.2 s, and the text less than 1 s
            if not 0.9 <= after <= 3:
                raise NotAchievedException("the refusal came %.1f s after the switch, want 1 s" % after)
            stop = pad.track[index]
            self.vortex_pad_landed(pad)
            self.vortex_pad_check("%s: the movement after the refusal" % what,
                                  pad.farthest(index, stop[1], stop[2]), self.VX_PAD_HOLD)
        finally:
            self.set_rc(10, 1000)
            self.vortex_pad_close(companion)

    # ---- the function is off ----

    def VortexPrecLandOff(self):
        """D8: with PLND_ENABLED 0 (the default) the data of a pad has no effect, and it gives no text"""
        self.context_push()
        companion = None
        try:
            (companion, pad) = self.vortex_pad_open({"PLND_ENABLED": 0})
            self.vortex_pad_takeoff(pad)
            pad.show((3, 0))
            pad.run(3)
            self.vortex_fault_mark()
            mark = pad.mark()
            self.change_mode("LAND")
            self.vortex_pad_landed(pad)
            self.vortex_pad_check("the movement", pad.farthest(mark), self.VX_PAD_HOLD)
            self.vortex_fault_assert_no_text("PrecLand", "refused")
        finally:
            self.vortex_pad_close(companion)

    # ---- the cut-off ----

    def VortexPrecLandCutOff(self):
        """O4: the cut-off switch of the pilot stops the correction at once. The vehicle lands straight down. The end of the
        cut-off does not start the correction again in the same landing. In a payload place the vehicle goes straight down
        at the present place and releases there"""
        self.vortex_access_need_dds()
        self.context_push()
        companion = None
        try:
            self.set_servo_gripper_parameters()
            (companion, pad) = self.vortex_pad_open(self.VX_DROP_PARAMETERS)

            def cut_off():
                '''the cut-off for 3 s. Return the place where it came'''
                self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1900)
                self.vortex_fault_wait_text("PrecLand: pad cut off, straight down", 3)
                stop = pad.at_text("pad cut off")
                pad.run(3)
                self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1100)
                return stop

            self.start_subtest("a landing")
            # not GUIDED: the companion control must have no effect on the flight
            self.vortex_pad_takeoff(pad, mode="LOITER")
            pad.run(3)
            pad.set_start(on_ground=False)
            pad.show((4.5, 0))
            pad.run(3)
            self.vortex_fault_mark()
            mark = pad.mark()
            self.change_mode("LAND")
            pad.wait("the correction", 20, lambda: pad.now()[1] > 1)
            stop = cut_off()
            self.vortex_pad_landed(pad)
            self.vortex_pad_check("the movement after the cut-off",
                                  pad.farthest(max(mark, pad.text_index("pad cut off")), stop[1], stop[2]), self.VX_PAD_HOLD)

            what = "a payload place"
            planned = self.vortex_pad_place_start(pad, what, (4.5, 0))
            pad.wait("the movement to the pad", 20, lambda: pad.distance(planned, 0) > 1.5)
            stop = cut_off()
            release = self.vortex_pad_place_end(pad, what, planned, "pad cut off, straight down")
            self.vortex_pad_check("%s: the release from the place of the cut-off" % what,
                                  math.hypot(release[0] + planned - stop[1], release[1] - stop[2]), self.VX_PAD_HOLD)
        finally:
            self.set_rc(self.VORTEX_CUTOFF_CHANNEL, 1100)
            self.vortex_pad_close(companion, mission=True)

    # ---- the list for arducopter.py ----

    def vortex_precland_tests_copter(self):
        '''the first half, for tests1g. The data of the pad must be less than 0.5 s of vehicle time old: refer to
        SENSOR_SPEEDUP'''
        return [
            Test(self.VortexPrecLandUsed, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandRefused, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandTime, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandRetry, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandMoving, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandMovingLost, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandMovingFence, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandMovingLastPart, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandMovingUpdraft, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandMovingBattery, speedup=SENSOR_SPEEDUP),
        ]

    def vortex_precland_tests_copter_2(self):
        '''the second half, for tests1j'''
        return [
            Test(self.VortexPrecLandDeck, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandDeckHeave, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandBattery, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandPlace, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandPlaceReturn, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandPlaceReturnUpdraft, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandRangefinder, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandOff, speedup=SENSOR_SPEEDUP),
            Test(self.VortexPrecLandCutOff, speedup=SENSOR_SPEEDUP),
        ]
