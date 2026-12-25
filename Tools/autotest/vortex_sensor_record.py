'''
A record of the messages that a simulated sensor of the companion sends to the vehicle.

The vehicle uses the obstacle data (AP_Proximity_MAV) and the data of a landing pad for 0.5 s of its own time after a message
arrives. It refuses a message with a time that is more than 0.5 s old or more than 0.5 s ahead. SITL has its own process: at
speedup 5 this time is 0.1 s of the computer. The time of the computer does not tell how long the vehicle had no data. The
vehicle tells it: after each message of the sensor the record sends a TIMESYNC on the same link, and the answer has the time
of the vehicle at which the request arrived.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import time

# The speedup of each test with a simulated sensor. In 160 repeats on the runners of CI, half of them with two busy processes
# for each processor, the longest pause of the test was 0.126 s (2026-12-25). At speedup 5 this gave gaps of 516 ms for the
# vehicle. At speedup 2 the same pause is 0.25 s and one period of the sensor: the limit of the vehicle is 0.5 s
SENSOR_SPEEDUP = 2


class SensorRecord:
    '''the messages of one sensor. The suite prints the report at the end of the test (vortex_sensor_report())'''

    LIMIT_MS = 500      # PROXIMITY_MAV_TIMEOUT_MS, and the largest age and time ahead of AP_DDS_Stamp_Check
    NEAR_MS = 300       # a gap that is near the limit

    IDENT_FACTOR = 100  # two records can use one link: each finds its own answers

    def __init__(self, suite, name, ident):
        self.suite = suite
        self.name = name
        self.ident = ident      # 1 to 99
        self.conn = None
        self.start = True       # the next message is the first one after a stop that the test wants
        # for each message: start, the time of the computer in s, the clock of the sensor in ms, the time in the message in
        # ms, and the time of the vehicle at which it arrived in ms, None for no answer
        self.messages = []

    def attach(self, conn):
        '''use this link, for example a new one after a reboot'''
        if self.conn is not conn:
            conn.message_hooks.append(self.hook)
        self.conn = conn
        self.start = True

    def detach(self):
        '''the link closes: read the last answers'''
        conn = self.conn
        if conn is None:
            return
        try:
            while conn.recv_msg() is not None:
                pass
        except Exception as e:
            self.suite.progress("SENSOR RECORD %s: the link is closed (%s)" % (self.name, type(e).__name__))
        self.conn = None
        self.start = True

    def stopped(self):
        '''the test itself stops the data: the time to the next message is no gap'''
        self.start = True

    def sent(self, conn, clock_ms, stamp_ms):
        '''call it directly after a message of the sensor on the link conn'''
        if conn is not self.conn:
            # a test that sends from a different link
            self.start = True
            return
        self.messages.append([self.start, time.time(), clock_ms, stamp_ms, None])
        self.start = False
        conn.mav.timesync_send(0, len(self.messages) * self.IDENT_FACTOR + self.ident)

    def hook(self, conn, m):
        if m.get_type() != "TIMESYNC" or m.tc1 == 0 or m.ts1 % self.IDENT_FACTOR != self.ident:
            return
        number = m.ts1 // self.IDENT_FACTOR
        if 0 < number <= len(self.messages):
            self.messages[number - 1][4] = m.tc1 * 1e-6

    def gaps(self):
        '''between two messages that the vehicle accepts: (ms of the vehicle, ms of the computer, ms of the clock of the
        sensor, time of the computer at the end, time of the vehicle at the end). A gap with a small step of the clock is a
        late message: the test read its link late, or SITL was faster than the test. A gap with a large step of the clock is
        a sensor that got no position from the vehicle'''
        gaps = []
        before = None
        for (start, sent_s, clock_ms, stamp_ms, arrived_ms) in self.messages:
            if start:
                before = None
            if arrived_ms is None or abs(arrived_ms - stamp_ms) > self.LIMIT_MS:
                continue
            if before is not None:
                gaps.append((arrived_ms - before[1], (sent_s - before[0]) * 1000, clock_ms - before[2], sent_s, arrived_ms))
            before = (sent_s, arrived_ms, clock_ms)
        return gaps

    def report(self):
        '''one line with the largest values, and one line for each of the largest gaps near the limit'''
        answered = [m for m in self.messages if m[4] is not None]
        gaps = sorted(self.gaps(), reverse=True)
        if len(gaps) == 0:
            self.suite.progress("SENSOR RECORD %s: %u messages, %u answers, no gaps to compare" %
                                (self.name, len(self.messages), len(answered)))
            return
        ages = [arrived_ms - stamp_ms for (_, _, _, stamp_ms, arrived_ms) in answered]
        clocks = [arrived_ms - clock_ms for (_, _, clock_ms, _, arrived_ms) in answered]
        self.suite.progress(
            "SENSOR RECORD %s: %u messages, %u answers. Largest gap: %.0f ms of the vehicle, %.0f ms of the computer. "
            "%u gaps above %u ms, %u above %u ms. Age: %.0f ms to %.0f ms, %u refused. Largest age of the clock: %.0f ms" %
            (self.name, len(self.messages), len(answered), gaps[0][0], max(gap[1] for gap in gaps),
             len([gap for gap in gaps if gap[0] > self.NEAR_MS]), self.NEAR_MS,
             len([gap for gap in gaps if gap[0] > self.LIMIT_MS]), self.LIMIT_MS,
             min(ages), max(ages), len([age for age in ages if abs(age) > self.LIMIT_MS]), max(clocks)))
        for (vehicle_ms, computer_ms, clock_ms, _, _) in gaps:
            if vehicle_ms <= self.LIMIT_MS:
                break
            if clock_ms * 2 <= vehicle_ms:
                self.suite.progress(
                    "TEST ERROR: the test sent the %s too late. The vehicle had a gap of %.0f ms, the limit is %u ms. The "
                    "computer had %.0f ms, the clock of the sensor had %.0f ms. A text or a stop at this time is no fault of "
                    "the vehicle" % (self.name, vehicle_ms, self.LIMIT_MS, computer_ms, clock_ms))
            else:
                self.suite.progress(
                    "SENSOR RECORD %s: the test got no position from the vehicle for %.0f ms, so it sent no data. Examine the "
                    "vehicle and the link" % (self.name, clock_ms))
        for (vehicle_ms, computer_ms, clock_ms, sent_s, arrived_ms) in gaps[:5]:
            if vehicle_ms <= self.NEAR_MS:
                break
            self.suite.progress(
                "SENSOR RECORD %s: a gap of %.0f ms of the vehicle, %.0f ms of the computer, %.0f ms of the clock of the "
                "sensor, ends at AT-%06.1f, %.2f s of the vehicle" %
                (self.name, vehicle_ms, computer_ms, clock_ms, sent_s - self.suite.start_time, arrived_ms * 0.001))


class VortexSensorRecords:
    '''a base of the mixin VortexAccessTests: its vortex_access_close() prints the reports'''

    vortex_sensor_records = ()

    def vortex_sensor_record(self, name):
        '''a new record. Its report comes at the end of the test'''
        record = SensorRecord(self, name, len(self.vortex_sensor_records) + 1)
        self.vortex_sensor_records = tuple(self.vortex_sensor_records) + (record,)
        return record

    def vortex_sensor_report(self):
        '''print the records of this test. Call it before the links close. It must not hide the result of the test'''
        records = self.vortex_sensor_records
        self.vortex_sensor_records = ()
        for record in records:
            record.detach()
            record.report()
