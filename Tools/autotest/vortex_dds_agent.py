'''
A small DDS agent for the autotests, with one companion program that sends its heartbeat, reads the position topics and
the control status, and can send a position target. It can also send an external position on /ap/tf.

The vehicle talks DDS-XRCE over UDP to an agent. The autotests have no ROS 2 and no real agent, so a test could not give the
vehicle a heartbeat. This agent has only the parts that the client of the vehicle (AP_DDS_Client) needs: the ping, the
session, the answer to each new entity, the acknowledges of the reliable stream, and the messages of three readers. It keeps
the messages of the topics in SAMPLED and the last control status, and it drops the other topics. It answers no service.
The flights of Tools/ros2/companion_control_tests have the real agent.

The numbers are those of the DDS-XRCE standard. Each one is little-endian.

AP_FLAKE8_CLEAN
'''

from __future__ import annotations

import collections
import socket
import struct
import threading
import time

# submessages
CREATE_CLIENT = 0
CREATE = 1
GET_INFO = 2
STATUS_AGENT = 4
STATUS = 5
INFO = 6
WRITE_DATA = 7
READ_DATA = 8
DATA = 9
ACKNACK = 10
HEARTBEAT = 11      # of the stream, not of the companion

LITTLE_ENDIAN = 1   # the flag of a submessage
RELIABLE = 0x80     # the first reliable stream. The streams from this number on are reliable
WINDOW = 8          # the messages that can wait for an acknowledge (DDS_STREAM_HISTORY)

# the types of an entity, and of the agent
TOPIC = 2
WRITER = 5
READER = 6
AGENT = 13


# the fields of ardupilot_msgs/ControlStatus after its header, with their CDR types. No type has more than 4 bytes
CONTROL_STATUS = (
    ("in_control", "?"), ("rc_cutoff", "?"), ("mode", "B"), ("segment", "?"), ("reason", "B"), ("setpoint_type", "B"),
    ("last_result", "B"), ("heartbeat_seen", "?"), ("setpoint_age_ms", "I"), ("heartbeat_age_ms", "I"),
    ("accepted_count", "I"), ("rejected_count", "I"), ("change_count", "H"), ("setpoint_timeout_ms", "H"),
    ("heartbeat_timeout_ms", "H"), ("loss_action", "B"), ("target_owner", "B"), ("segment_limit_ms", "I"), ("boot_id", "I"),
)
ControlStatus = collections.namedtuple("ControlStatus", [name for (name, _) in CONTROL_STATUS])


def control_status(data):
    '''the control status in the CDR data of its topic. Each field starts at a multiple of its size'''
    # the stamp has 8 bytes. The frame has its length, with the zero at its end, and its characters
    pos = 12 + struct.unpack_from("<I", data, 8)[0]
    values = []
    for (_, kind) in CONTROL_STATUS:
        size = struct.calcsize(kind)
        pos = (pos + size - 1) // size * size
        values.append(struct.unpack_from("<" + kind, data, pos)[0])
        pos += size
    if pos != len(data):
        raise ValueError("the control status has %u bytes, this test knows %u" % (len(data), pos))
    return ControlStatus(*values)


# one message of the vehicle: its stamp in s, and its numbers in the sequence of the message definition
Sample = collections.namedtuple("Sample", "stamp values")


def before(a, b):
    '''true if the sequence number a is before b. The numbers have 16 bits and wrap'''
    return 0 < ((b - a) & 0xFFFF) < 0x8000


def decode(data, count):
    '''a message with a header and then count numbers of 64 bits. Each number starts at a multiple of 8'''
    (sec, nanosec, length) = struct.unpack_from("<III", data)
    return Sample(sec + nanosec * 1e-9, struct.unpack_from("<%ud" % count, data, (12 + length + 7) & ~7))


def submessage(number, payload):
    return struct.pack("<BBH", number, LITTLE_ENDIAN, len(payload)) + payload


class DDSAgent:
    '''The agent runs in its own thread from start() to stop(). The test sets beating'''

    PORT = 2019                 # DDS_UDP_PORT
    BEAT_PERIOD_S = 0.05        # of the computer: at speedup 2 it is 0.1 s of the vehicle
    HEARTBEAT_TOPIC = b"rt/ap/companion_heartbeat"
    TRAJECTORY_TOPIC = b"rt/ap/cmd_traj"
    TRANSFORM_TOPIC = b"rt/ap/tf"
    FRAME_LOCAL_NED = 1         # TrajectorySetpoint
    # the topics that the agent keeps, and the quantity of the numbers after the header
    SAMPLED = {
        "pose": (b"rt/ap/pose/filtered", 7),                    # east, north, up from home, and the attitude x, y, z, w
        "twist": (b"rt/ap/twist/filtered", 6),                  # east, north, up, and the rates
        "geopose": (b"rt/ap/geopose/filtered", 7),              # latitude, longitude, altitude, and the attitude
        "origin": (b"rt/ap/gps_global_origin/filtered", 3),     # latitude, longitude, altitude
    }
    TIME_TOPIC = b"rt/ap/time"
    STATUS_TOPIC = b"rt/ap/control_status"

    def __init__(self, beating=True):
        self.beating = beating      # the companion sends its heartbeat
        self.counter = 0            # the counter of the companion heartbeat
        self.error = None
        self.sessions = 0           # since the start
        self.samples = {name: [] for name in self.SAMPLED}      # of all sessions
        self.time_count = 0         # the messages of /ap/time
        self.targets = collections.deque()      # the messages of /ap/cmd_traj that wait
        # The external position, or None: north, west, up in m, and the attitude x, y, z, w. The agent sends it on /ap/tf at
        # each message of /ap/time (DDS_TIME_MS), with this time as the stamp
        self.transform = None
        self.transform_age_s = 0    # whole seconds: the stamp is older by this time
        self.transform_count = 0    # the messages of /ap/tf since the start
        self.new_session(None, None)
        self.sock = None
        self.thread = None
        self.stopping = False

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", self.PORT))
        self.sock.settimeout(0.01)
        self.thread = threading.Thread(target=self.run, name="DDSAgent", daemon=True)
        self.thread.start()

    def new_session(self, session, vehicle):
        self.session = session
        self.vehicle = vehicle      # the address
        self.expected = 0           # the next message of the vehicle
        self.next_seq = 0           # of this agent
        self.waiting = {}           # number: packet with no acknowledge
        self.names = {}             # the number of a topic: the CREATE message, which has its name
        self.readers = {}           # the number of a topic: the request of its reader (request id and object id)
        self.published = False      # the vehicle sent a topic
        self.status = None          # the last control status in this session
        self.beats = 0              # in this session

    def stop(self):
        '''also before start(), and more than one time'''
        self.stopping = True
        if self.thread is not None:
            self.thread.join()
            self.sock.close()

    def connected(self):
        '''true if the vehicle reads the companion heartbeat and sends its topics: the session is complete'''
        self.check()
        return self.reader(self.HEARTBEAT_TOPIC) is not None and self.published

    def heard(self):
        '''true if the vehicle acknowledged a companion heartbeat in this session'''
        self.check()
        return self.beats > WINDOW

    def counts(self):
        '''the quantity of the messages of each topic in SAMPLED'''
        self.check()
        return {name: len(samples) for (name, samples) in self.samples.items()}

    def send_position_target(self, north, east, down):
        '''one message on /ap/cmd_traj: a position from the EKF origin, with no stamp. The other values are "not
        commanded"'''
        nan = float("nan")
        # the header with an empty frame_id, the frame, the position, the velocity, the acceleration, the yaw and its rate
        self.targets.append(struct.pack("<iII1sBxx9d2f", 0, 0, 1, b"\0", self.FRAME_LOCAL_NED, north, east, down, *[nan] * 8))

    def send_transform(self, sec, nanosec):
        '''one message on /ap/tf with one transform, from the frame odom to base_link. The agent thread calls it'''
        transform = self.transform
        reader = self.reader(self.TRANSFORM_TOPIC)
        if transform is None or reader is None or len(self.waiting) >= WINDOW:
            return
        # the count, the stamp, the two names with their lengths, and 7 numbers of 64 bits that start at a multiple of 8
        self.send_reliable(submessage(DATA, reader + struct.pack(
            "<IiII5s3xI10s2x7d", 1, sec - self.transform_age_s, nanosec, 5, b"odom\0", 10, b"base_link\0", *transform)))
        self.transform_count += 1

    def check(self):
        if self.error is not None:
            raise self.error

    def run(self):
        next_beat = 0.0
        try:
            while not self.stopping:
                try:
                    (packet, vehicle) = self.sock.recvfrom(2048)
                    self.receive(packet, vehicle)
                except (socket.timeout, ConnectionError):
                    pass
                now = time.monotonic()
                if self.beating and self.reader(self.HEARTBEAT_TOPIC) is not None and now >= next_beat:
                    next_beat = now + self.BEAT_PERIOD_S
                    self.beat()
                reader = self.reader(self.TRAJECTORY_TOPIC)
                if self.targets and reader is not None and len(self.waiting) < WINDOW:
                    self.send_reliable(submessage(DATA, reader + self.targets.popleft()))
        except Exception as e:
            self.error = e

    # ---- to the vehicle ----

    def send(self, session, stream, seq, content, vehicle=None):
        packet = struct.pack("<BBH", session, stream, seq) + content
        self.sock.sendto(packet, vehicle or self.vehicle)
        return packet

    def send_reliable(self, content):
        self.waiting[self.next_seq] = self.send(self.session, RELIABLE, self.next_seq, content)
        self.next_seq = (self.next_seq + 1) & 0xFFFF

    def send_waiting(self):
        for packet in list(self.waiting.values()):
            self.sock.sendto(packet, self.vehicle)

    def send_acknack(self, missing):
        '''each message before self.expected is here. missing: the vehicle must send again from there on'''
        self.send(self.session, 0, 0, submessage(ACKNACK, struct.pack("<HBBB", self.expected, 0, int(missing), RELIABLE)))

    def beat(self):
        if len(self.waiting) >= WINDOW:
            self.send_waiting()
            return
        self.counter += 1
        self.beats += 1
        self.send_reliable(submessage(DATA, self.reader(self.HEARTBEAT_TOPIC) + struct.pack("<I", self.counter)))

    # ---- from the vehicle ----

    def receive(self, packet, vehicle):
        (session, stream, seq) = struct.unpack_from("<BBH", packet)
        pos = 4 if session >= 0x80 else 8       # a session below 0x80 has a key of 4 bytes
        if stream < RELIABLE:
            self.receive_submessages(packet, pos, session, vehicle)
            return
        if session != self.session:
            return
        if seq == self.expected:
            self.receive_submessages(packet, pos, session, vehicle)
            self.expected = (self.expected + 1) & 0xFFFF
        self.send_acknack(before(self.expected, seq))

    def receive_submessages(self, packet, pos, session, vehicle):
        while pos + 4 <= len(packet):
            (number, _, length) = struct.unpack_from("<BBH", packet, pos)
            self.receive_submessage(number, packet[pos + 4:pos + 4 + length], session, vehicle)
            # each submessage starts at a multiple of 4
            pos = (pos + 4 + length + 3) & ~3

    def receive_submessage(self, number, payload, session, vehicle):
        if number == GET_INFO:
            # the ping. The answer has the ids of the request, and says if the agent knows this session
            known = int(session == self.session)
            self.send(session, 0, 0, submessage(INFO, payload[:4] + struct.pack("<BBBBBxh", 0, known, 0, 1, AGENT, 1)),
                      vehicle)
            return
        if number == CREATE_CLIENT:
            # cookie, version, vendor, key, session
            self.new_session(payload[12], vehicle)
            self.sessions += 1
            self.send(self.session, 0, 0, submessage(STATUS_AGENT, struct.pack("<BB4sBBBBB", 0, 0, b"XRCE", 1, 0, 1, 15, 0)))
            return
        if session != self.session:
            return
        if number == CREATE:
            if self.is_entity(payload, TOPIC):
                self.names[self.entity_number(payload)] = payload
            self.send_reliable(submessage(STATUS, payload[:4] + b"\0\0"))
        elif number == READ_DATA:
            # the reader of a topic has the number of the topic (AP_DDS_Topic_Table.h)
            if self.is_entity(payload, READER):
                self.readers[self.entity_number(payload)] = payload[:4]
        elif number == WRITE_DATA:
            self.published = True
            if self.is_entity(payload, WRITER):
                self.receive_topic(self.names.get(self.entity_number(payload), b""), payload[4:])
        elif number == ACKNACK:
            (first, high, low) = struct.unpack_from("<HBB", payload)
            for seq in [s for s in self.waiting if before(s, first)]:
                del self.waiting[seq]
            if high or low:
                self.send_waiting()
        elif number == HEARTBEAT:
            (_, last) = struct.unpack_from("<HH", payload)
            self.send_acknack(last == self.expected or before(self.expected, last))

    def receive_topic(self, created, data):
        '''a message of the vehicle. created has the name of its topic. The writer has the number of the topic'''
        if self.TIME_TOPIC in created:
            self.time_count += 1
            self.send_transform(*struct.unpack_from("<iI", data))
        if self.STATUS_TOPIC in created:
            self.status = control_status(data)
        for (name, (topic, count)) in self.SAMPLED.items():
            if topic in created:
                self.samples[name].append(decode(data, count))

    def reader(self, topic):
        '''the request of the reader of a topic, or None'''
        for (number, created) in list(self.names.items()):
            # the name of a topic can be the start of a different name: rt/ap/tf and rt/ap/tf_static
            if topic in created and number in self.readers:
                return self.readers[number]
        return None

    # a payload starts with the request id (2 bytes) and the object id: 12 bits of number, 4 bits of type

    @staticmethod
    def is_entity(payload, entity_type):
        return payload[3] & 0x0F == entity_type

    @staticmethod
    def entity_number(payload):
        return payload[2] << 4 | payload[3] >> 4
