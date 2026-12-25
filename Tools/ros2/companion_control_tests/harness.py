#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""End to end test harness for the DDS companion control interface.

Each flight starts four things and wires them together the way a real
vehicle is wired:

  SITL          the ArduPilot firmware flying a simulated vehicle
  Agent         the Micro XRCE-DDS agent the firmware talks to
  Pilot         a simulated RC transmitter (raw receiver input, not an override)
  GroundStation a MAVLink ground station on the telemetry port
  Companion     a ROS 2 node playing the companion computer over DDS

The companion commands the vehicle over DDS only.  The ground station is
used to watch what the vehicle really does, so the checks do not depend on
the interface being tested.

Vortex F-19 (owner rulings S-122 to S-129, R1, R2): the flight mode is the
authority. The companion is in control while the vehicle is armed, in
GUIDED (or in a companion segment of a mission), the RC cut-off is off and
the companion was not lost. The ground station arms the vehicle and
selects GUIDED: that gives the control to the companion. A mode change of
the pilot or the station takes the control back.
"""

import collections
import csv
import importlib
import math
import os
import select
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import traceback

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from ardupilot_msgs.msg import AttitudeSetpoint, CompanionHeartbeat, ControlStatus, TrajectorySetpoint
from ardupilot_msgs.srv import ArmMotors, ControlAuthority, ModeSwitch, Takeoff, VehicleCommand
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TwistStamped
from pymavlink import mavutil
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import Joy

import ekf_values

NAN = float("nan")

# ControlStatus constants, by name, for readable failures (owner ruling S-122)
REASON = {
    0: "NONE",
    1: "PILOT_MODE_CHANGE",
    2: "CUT_OFF",
    3: "LINK_LOST",
    4: "HEARTBEAT_LOST",
    5: "SETPOINT_TIMEOUT",
    6: "DISARMED",
    7: "FAILSAFE",
    8: "COMPANION_MODE_CHANGE",
    9: "SEGMENT_END",
    10: "OTHER_MODE_CHANGE",
    11: "FENCE_OFF",
    12: "OTHER_TARGET",
}
RESULT = {0: "ACCEPTED", 1: "CUT_OFF", 2: "NOT_READY", 3: "INVALID", 4: "UNSUPPORTED", 5: "DENIED"}
# the results of the control request (ControlAuthority.srv, owner ruling S-126)
REQUEST = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED"}
# the text that a control request sends to the stations, at most one time in 10 s (S-126)
REQUEST_TEXT = "Companion requests control"
# the text to the stations when the companion has no control because no fence limits the distance
FENCE_TEXT = "Companion: switch the fence on"
# the text to the stations when the vehicle skips a companion segment of a mission because of the fence
SKIP_TEXT = "Guided segment: fence off, skipped"
# the warning to the stations about a companion that is silent while no loss action guards it
SILENT_TEXT = "ExtCtrl: no heartbeat from the companion"


# Vortex F-23: the name of the result that each flight gets from its stall
# watch (Flight.stall_result)
STALL_CHECK = "harness_never_stalled"


class CheckFailed(AssertionError):
    """A scenario check did not hold."""


def check(condition, message):
    if not condition:
        raise CheckFailed(message)


def wait_until(predicate, timeout, description, period=0.05):
    """Wait for predicate() to be true, return how long it took."""
    start = time.monotonic()
    while time.monotonic() - start < timeout:
        if predicate():
            return time.monotonic() - start
        time.sleep(period)
    raise CheckFailed(f"timed out after {timeout:.1f}s waiting for: {description}")


def stays_true(predicate, duration, description, period=0.05):
    """Check predicate() is true for the whole duration."""
    start = time.monotonic()
    while time.monotonic() - start < duration:
        check(predicate(), f"did not stay true for {duration:.1f}s: {description}")
        time.sleep(period)


# ---------------------------------------------------------------------------
# processes
# ---------------------------------------------------------------------------


class Process:
    """A child process whose output goes to a log file."""

    def __init__(self, name, cmd, log_dir, cwd=None, env=None):
        self.name = name
        self.cmd = cmd
        self.log_path = os.path.join(log_dir, f"{name}.log")
        self.cwd = cwd
        self.env = env
        self.proc = None
        self.log = None

    def start(self):
        self.log = open(self.log_path, "ab")
        self.proc = subprocess.Popen(
            self.cmd, stdout=self.log, stderr=subprocess.STDOUT, cwd=self.cwd, env=self.env, preexec_fn=os.setsid
        )

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self, sig=signal.SIGTERM):
        if self.proc is None:
            return
        if self.proc.poll() is None:
            try:
                os.killpg(os.getpgid(self.proc.pid), sig)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                self.proc.wait(timeout=5)
        self.proc = None
        if self.log is not None:
            self.log.close()
            self.log = None


class Agent(Process):
    """The Micro XRCE-DDS agent, listening on UDP or on a serial device."""

    def __init__(self, log_dir, port=2019, serial_device=None, baud=115200):
        if serial_device is None:
            transport = ["udp4", "-p", str(port)]
        else:
            transport = ["serial", "-b", str(baud), "-D", serial_device]
        super().__init__("agent", ["ros2", "run", "micro_ros_agent", "micro_ros_agent"] + transport, log_dir)


class VirtualSerial(Process):
    """Two connected pseudo terminals standing in for a serial cable."""

    def __init__(self, log_dir):
        self.autopilot_end = os.path.join(log_dir, "tty_autopilot")
        self.companion_end = os.path.join(log_dir, "tty_companion")
        cmd = [
            "socat",
            f"pty,raw,echo=0,link={self.autopilot_end}",
            f"pty,raw,echo=0,link={self.companion_end}",
        ]
        super().__init__("socat", cmd, log_dir)

    def start(self):
        super().start()
        wait_until(
            lambda: os.path.exists(self.autopilot_end) and os.path.exists(self.companion_end),
            10,
            "the virtual serial cable",
        )


class SerialCable(threading.Thread):
    """The serial cable between pppd and the autopilot, which can be unplugged.

    pppd connects here instead of straight to the simulator's serial port.
    While the cable is unplugged the bytes going each way are thrown away,
    which is what a pulled connector does: neither end is told anything.
    """

    def __init__(self, listen_port, autopilot_port):
        super().__init__(daemon=True)
        self.autopilot_port = autopilot_port
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("127.0.0.1", listen_port))
        self.server.listen(1)
        self.plugged = True
        self.running = True
        self.companion_end = None
        self.autopilot_end = None
        # bytes carried each way while plugged in, for the link budget
        self.bytes_to_companion = 0
        self.bytes_to_autopilot = 0

    def unplug(self):
        self.plugged = False

    def plug(self):
        self.plugged = True

    def _disconnect(self):
        for end in (self.companion_end, self.autopilot_end):
            if end is not None:
                try:
                    end.close()
                except OSError:
                    pass
        self.companion_end = None
        self.autopilot_end = None

    def _connect(self):
        """pppd has opened its end; open the autopilot's."""
        self._disconnect()
        companion_end, _ = self.server.accept()
        try:
            autopilot_end = socket.create_connection(("127.0.0.1", self.autopilot_port), timeout=2)
        except OSError:
            # the autopilot is not listening yet; pppd will try again
            companion_end.close()
            return
        autopilot_end.settimeout(None)
        self.companion_end, self.autopilot_end = companion_end, autopilot_end

    def run(self):
        while self.running:
            ends = [end for end in (self.companion_end, self.autopilot_end) if end is not None]
            try:
                readable, _, _ = select.select([self.server] + ends, [], [], 0.2)
            except (OSError, ValueError):
                self._disconnect()
                continue
            for end in readable:
                if end is self.server:
                    self._connect()
                    break
                other = self.autopilot_end if end is self.companion_end else self.companion_end
                try:
                    data = end.recv(65536)
                    if not data:
                        raise OSError("closed")
                    if self.plugged and other is not None:
                        other.sendall(data)
                        if end is self.autopilot_end:
                            self.bytes_to_companion += len(data)
                        else:
                            self.bytes_to_autopilot += len(data)
                except OSError:
                    self._disconnect()
                    break

    def stop(self):
        self.running = False
        if self.is_alive():
            self.join(timeout=2)
        self._disconnect()
        self.server.close()


class PppLink(Process):
    """pppd on the companion end of a PPP link to a serial port of the autopilot.

    The simulator offers its serial ports as TCP servers, so pppd is pointed
    at a socket instead of a tty.  Everything else is as on a real
    companion: pppd runs with the options setup_companion.sh installs, the
    kernel brings up a ppp interface, and the DDS agent and MAVLink use it
    like any other network.
    """

    OPTIONS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "companion_setup", "ppp-options")

    def __init__(self, log_dir, tcp_port, companion_ip, autopilot_ip):
        self.companion_ip = companion_ip
        self.autopilot_ip = autopilot_ip
        cmd = [
            "pppd",
            "socket",
            f"127.0.0.1:{tcp_port}",
            f"{companion_ip}:{autopilot_ip}",
            "debug",
            "file",
            os.path.normpath(self.OPTIONS),
        ]
        super().__init__("pppd", cmd, log_dir)

    def up(self):
        """True while the companion's address is on a ppp interface."""
        return self._address_assigned()

    def wait_up(self, timeout):
        """Wait for pppd to bring the link up by itself; returns how long it took."""
        return wait_until(self._address_assigned, timeout, "pppd to bring the PPP link up", period=0.1)

    def _address_assigned(self):
        # the companion's address can only be bound while the ppp interface is up
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.bind((self.companion_ip, 0))
            return True
        except OSError:
            return False
        finally:
            probe.close()

    def start(self, timeout=60):
        """Bring the link up; returns how long the negotiation took."""
        began = time.monotonic()
        while time.monotonic() - began < timeout:
            super().start()
            while self.running() and time.monotonic() - began < timeout:
                if self._address_assigned():
                    return time.monotonic() - began
                time.sleep(0.1)
            # pppd gave up, usually because the autopilot was not listening yet
            super().stop()
            time.sleep(1)
        raise CheckFailed(f"PPP link did not come up within {timeout}s, see {self.log_path}")

    def kill(self):
        """pppd dies without saying goodbye to the autopilot."""
        self.stop(signal.SIGKILL)
        wait_until(lambda: not self._address_assigned(), 10, "the ppp interface to go away")


class Sitl(Process):
    """The firmware flying a simulated vehicle."""

    def __init__(
        self,
        ardupilot_dir,
        vehicle,
        model,
        defaults,
        extra_params,
        log_dir,
        home="-35.363261,149.165230,584,0",
        build_dir=None,
        extra_args=(),
    ):
        run_dir = os.path.join(log_dir, "sitl")
        os.makedirs(run_dir, exist_ok=True)
        param_file = os.path.join(run_dir, "e2e.parm")
        with open(param_file, "w") as fh:
            for name, value in extra_params.items():
                fh.write(f"{name} {value}\n")
        if build_dir is None:
            build_dir = os.path.join(ardupilot_dir, "build")
        binary = os.path.join(build_dir, "sitl", "bin", vehicle)
        defaults_path = os.path.join(ardupilot_dir, "Tools", "autotest", "default_params", defaults)
        cmd = [
            binary,
            "--wipe",
            "--model",
            model,
            "--speedup",
            "1",
            "--home",
            home,
            "--defaults",
            f"{defaults_path},{param_file}",
            "-I0",
        ]
        cmd.extend(extra_args)
        super().__init__("sitl", cmd, log_dir, cwd=run_dir)
        self.run_dir = run_dir


class StallWatch(threading.Thread):
    """Records every time this process stops running Python code.

    The F-2 run showed the whole harness freezing for seconds at a time (its
    MAVLink reader and its heartbeat timer at once, on an idle host). This
    thread sleeps for `period`; if it wakes more than `limit` seconds late,
    Python was not running it, and it writes the stall's length, on the
    clock of the t column of flight.csv, and the stack of every thread as it
    found them on waking. (Not faulthandler's watchdog: reading other threads'
    stacks without the GIL crashed the harness.)
    """

    def __init__(self, log_dir, limit=1.5, period=0.25):
        super().__init__(daemon=True)
        self.path = os.path.join(log_dir, "stalls.log")
        self.limit = limit
        self.period = period
        self.running = True

    def run(self):
        # Vortex F-23: "w", not "a". An old stalls.log of an earlier run in
        # the same directory must not stay: Flight.stall_result() reads the
        # size of this file.
        with open(self.path, "w") as fh:
            while self.running:
                began = time.monotonic()
                time.sleep(self.period)
                took = time.monotonic() - began
                if took > self.limit:
                    fh.write(f"{time.monotonic():.3f} python stalled for {took:.2f}s\n")
                    names = {thread.ident: thread.name for thread in threading.enumerate()}
                    for ident, frame in sys._current_frames().items():
                        if ident != threading.get_ident():
                            fh.write(f"  thread {names.get(ident, ident)}:\n")
                            fh.writelines("    " + line for line in traceback.format_stack(frame, limit=8))
                    fh.flush()

    def stop(self):
        self.running = False
        self.join(timeout=2)


class Pilot(threading.Thread):
    """A simulated RC transmitter feeding the receiver input of SITL."""

    def __init__(self, port=5501):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addr = ("127.0.0.1", port)
        self.pwm = [1500] * 16
        self.pwm[2] = 1000  # throttle low
        self.lock = threading.Lock()
        self.running = True

    def set(self, channel, pwm):
        """Set an RC channel, numbered from 1."""
        with self.lock:
            self.pwm[channel - 1] = pwm

    def run(self):
        while self.running:
            with self.lock:
                packet = struct.pack("<16H", *self.pwm)
            try:
                self.sock.sendto(packet, self.addr)
            except OSError:
                pass
            time.sleep(0.04)

    def stop(self):
        self.running = False


class GroundStation(threading.Thread):
    """A MAVLink ground station.  Used to observe the vehicle and to act as the operator."""

    def __init__(self, url="tcp:127.0.0.1:5760", record_path=None):
        super().__init__(daemon=True)
        self.url = url
        self.mav = None
        self.latest = {}
        self.texts = []
        self.lock = threading.Lock()
        self.running = True
        self.paused = False
        self.record_path = record_path
        self.record_rows = []
        self.annotation = ""

    def connect(self, timeout=60):
        self._open(timeout)
        self.start()

    def disconnect(self):
        """Close the link before the autopilot stops. The thread reads nothing until reconnect()."""
        self.paused = True
        # the thread reads the link for 0.5 s at most
        time.sleep(1)
        self.mav.close()
        with self.lock:
            self.latest.clear()

    def reconnect(self, timeout=60):
        """Open the link again after a restart of the autopilot."""
        self._open(timeout)
        self.paused = False

    def _open(self, timeout):
        start = time.monotonic()
        last_error = None
        while time.monotonic() - start < timeout:
            try:
                self.mav = mavutil.mavlink_connection(self.url, source_system=255, source_component=190)
                check(self.mav.wait_heartbeat(timeout=20) is not None, "no heartbeat from the vehicle")
                break
            except Exception as error:  # the simulator is still starting
                last_error = error
                self.mav = None
                time.sleep(1)
        check(self.mav is not None, f"ground station could not connect: {last_error}")
        self.mav.mav.request_data_stream_send(
            self.mav.target_system, self.mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
        )

    def run(self):
        last_request = time.monotonic()
        while self.running:
            if self.paused:
                time.sleep(0.05)
                continue
            try:
                msg = self.mav.recv_match(blocking=True, timeout=0.5)
            except Exception:
                continue
            now = time.monotonic()
            if now - last_request > 5:
                last_request = now
                try:
                    self.mav.mav.request_data_stream_send(
                        self.mav.target_system, self.mav.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1
                    )
                except Exception:
                    pass
            if msg is None:
                continue
            kind = msg.get_type()
            with self.lock:
                self.latest[kind] = (now, msg)
                if kind == "STATUSTEXT":
                    self.texts.append((now, msg.text))
                if kind == "LOCAL_POSITION_NED" and self.record_path is not None:
                    hb = self.latest.get("HEARTBEAT")
                    att = self.latest.get("ATTITUDE")
                    self.record_rows.append(
                        [
                            f"{now:.3f}",
                            msg.time_boot_ms,
                            f"{msg.x:.3f}",
                            f"{msg.y:.3f}",
                            f"{msg.z:.3f}",
                            f"{msg.vx:.3f}",
                            f"{msg.vy:.3f}",
                            f"{msg.vz:.3f}",
                            f"{att[1].roll:.4f}" if att else "",
                            f"{att[1].pitch:.4f}" if att else "",
                            f"{att[1].yaw:.4f}" if att else "",
                            hb[1].custom_mode if hb else "",
                            int(bool(hb[1].base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)) if hb else "",
                            self.annotation,
                        ]
                    )

    def stop(self):
        self.running = False
        if self.is_alive():
            self.join(timeout=3)
        if self.record_path is not None:
            # everything the vehicle told the operator, for the record
            with open(os.path.join(os.path.dirname(self.record_path), "statustext.log"), "w") as fh:
                for t, text in self.texts:
                    print(f"{t:.3f} {text}", file=fh)
            with open(self.record_path, "w", newline="") as fh:
                writer = csv.writer(fh)
                writer.writerow(
                    [
                        "t",
                        "boot_ms",
                        "north",
                        "east",
                        "down",
                        "vn",
                        "ve",
                        "vd",
                        "roll",
                        "pitch",
                        "yaw",
                        "mode",
                        "armed",
                        "scenario",
                    ]
                )
                writer.writerows(self.record_rows)

    def get(self, kind, max_age=2.0):
        with self.lock:
            entry = self.latest.get(kind)
        if entry is None or time.monotonic() - entry[0] > max_age:
            return None
        return entry[1]

    def mode(self):
        hb = self.get("HEARTBEAT", max_age=5.0)
        return None if hb is None else hb.custom_mode

    def armed(self):
        """True if the vehicle is armed. Fails the scenario if the vehicle has sent no HEARTBEAT for 5 s: with no
        data the state is not known, and "not armed" would let a check pass that proved nothing."""
        hb = self.get("HEARTBEAT", max_age=5.0)
        if hb is None:
            raise CheckFailed("no HEARTBEAT from the vehicle for 5 s: the armed state is not known")
        return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def local(self):
        """Latest local position and velocity (north, east, down).

        Fails the scenario, saying so, if the vehicle has sent none for 2 s:
        the MAVLink stream has stalled, and the scenario cannot tell where the
        vehicle is."""
        pos = self.get("LOCAL_POSITION_NED")
        if pos is None:
            with self.lock:
                entry = self.latest.get("LOCAL_POSITION_NED")
            age = "never received" if entry is None else f"last one {time.monotonic() - entry[0]:.1f}s ago"
            raise CheckFailed(f"no LOCAL_POSITION_NED from the vehicle ({age}): the MAVLink stream stalled")
        return pos

    def speed(self):
        """Speed in m/s. Fails the scenario if the vehicle has sent no position for 2 s, as local() does."""
        pos = self.local()
        return math.sqrt(pos.vx ** 2 + pos.vy ** 2 + pos.vz ** 2)

    def ground_speed(self):
        """Horizontal speed in m/s. Fails the scenario if the vehicle has sent no position for 2 s."""
        pos = self.local()
        return math.hypot(pos.vx, pos.vy)

    def yaw(self):
        """Latest heading; fails the scenario if the vehicle has sent none for 2 s."""
        att = self.get("ATTITUDE")
        if att is None:
            raise CheckFailed("no ATTITUDE from the vehicle for 2 s: the MAVLink stream stalled")
        return att.yaw

    def saw_text(self, fragment, since, at_start=False):
        """True if a text since a moment contains the fragment, or starts with it if at_start is true."""
        with self.lock:
            texts = [text for t, text in self.texts if t >= since]
        return any(text.startswith(fragment) if at_start else fragment in text for text in texts)

    def wait_text(self, fragment, since, description, timeout=3.0, at_start=False):
        """Wait for a message to the operator that contains a fragment (that starts with it if at_start is true).

        The autopilot puts a STATUSTEXT in a queue (GCS_SEND_TEXT), and each
        channel sends it at its next update. A reply (an ACK or a
        PARAM_VALUE) goes out at once, also on another link. So the text can
        arrive after the reply, and a single check after the reply is a race.
        A text that does not come in the time still fails, with the texts
        seen since the start of the check as evidence."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if self.saw_text(fragment, since, at_start=at_start):
                return time.monotonic() - start
            time.sleep(0.05)
        with self.lock:
            seen = [text for t, text in self.texts if t >= since]
        raise CheckFailed(f"{description}: no text with '{fragment}' in {timeout:.1f}s; texts seen: {seen}")

    def count_text(self, fragment, since):
        """How many messages to the operator since a moment contain a fragment."""
        with self.lock:
            return sum(1 for t, text in self.texts if t >= since and fragment in text)

    def param_set(self, name, value, timeout=10):
        """Set a parameter and wait for the vehicle to confirm it."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            self.mav.mav.param_set_send(
                self.mav.target_system,
                self.mav.target_component,
                name.encode(),
                float(value),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
            time.sleep(0.3)
            msg = self.get("PARAM_VALUE", max_age=1.0)
            if msg is not None and msg.param_id == name and abs(msg.param_value - float(value)) < 1e-4:
                return
        raise CheckFailed(f"parameter {name} was not set to {value}")

    def param_get(self, name, timeout=10):
        """Read a parameter from the vehicle (Vortex F-19: a refused write is proved by the value read back)."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            asked = time.monotonic()
            self.mav.mav.param_request_read_send(self.mav.target_system, self.mav.target_component, name.encode(), -1)
            time.sleep(0.3)
            with self.lock:
                entry = self.latest.get("PARAM_VALUE")
            # only an answer that came after this request counts
            if entry is not None and entry[0] >= asked and entry[1].param_id == name:
                return entry[1].param_value
        raise CheckFailed(f"parameter {name} could not be read")

    def mission_upload(self, items, timeout=30, mission=mavutil.mavlink.MAV_MISSION_TYPE_MISSION):
        """Operator uploads a mission, or a fence with mission MAV_MISSION_TYPE_FENCE; returns the type of the
        MISSION_ACK.

        items: one (frame, command, p1, p2, p3, p4, x, y, z) for each item.
        Item 0 is the home item. The vehicle asks for each item, and this
        function answers each request, also a request that comes again. A
        fence has no home item."""
        start = time.monotonic()
        handled = start
        last_count = 0.0
        while time.monotonic() - start < timeout:
            now = time.monotonic()
            with self.lock:
                ack = self.latest.get("MISSION_ACK")
                requests = (self.latest.get("MISSION_REQUEST"), self.latest.get("MISSION_REQUEST_INT"))
            if ack is not None and ack[0] > start and ack[1].mission_type == mission:
                return ack[1].type
            request = None
            for entry in requests:
                if entry is None or entry[0] <= handled or entry[1].mission_type != mission:
                    continue
                if request is None or entry[0] > request[0]:
                    request = entry
            if request is not None:
                handled = request[0]
                seq = request[1].seq
                if seq < len(items):
                    frame, command, p1, p2, p3, p4, x, y, z = items[seq]
                    self.mav.mav.mission_item_int_send(
                        self.mav.target_system,
                        self.mav.target_component,
                        seq,
                        frame,
                        command,
                        0,
                        1,
                        p1,
                        p2,
                        p3,
                        p4,
                        x,
                        y,
                        z,
                        mission,
                    )
            elif handled == start and now - last_count > 1.0:
                # no request came: send the count, and send it again each second
                last_count = now
                self.mav.mav.mission_count_send(self.mav.target_system, self.mav.target_component, len(items), mission)
            time.sleep(0.02)
        raise CheckFailed(f"the mission upload of {len(items)} items got no MISSION_ACK in {timeout} s")

    def fence_clear(self, timeout=10):
        """Operator removes each zone of the polygon fence; returns the type of the MISSION_ACK."""
        fence = mavutil.mavlink.MAV_MISSION_TYPE_FENCE
        start = time.monotonic()
        self.mav.mav.mission_clear_all_send(self.mav.target_system, self.mav.target_component, fence)
        while time.monotonic() - start < timeout:
            with self.lock:
                ack = self.latest.get("MISSION_ACK")
            if ack is not None and ack[0] > start and ack[1].mission_type == fence:
                return ack[1].type
            time.sleep(0.02)
        raise CheckFailed(f"the fence clear got no MISSION_ACK in {timeout} s")

    def mission_current(self):
        """The index of the current mission item, None if unknown."""
        message = self.get("MISSION_CURRENT")
        return None if message is None else message.seq

    def arm_disarm(self, arm):
        """Operator arms or disarms from the ground station (not a forced arm or disarm)."""
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1 if arm else 0,
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def arm(self, timeout, description="the arm from the station"):
        """Vortex F-19 (owner ruling S-125): only the pilot or the station arms. The station sends the arm
        command each 2 s until the vehicle is armed (the first arm waits for the estimator and the GPS).
        Returns how long it took."""

        def station_arms():
            if not self.armed():
                self.arm_disarm(True)
            return self.armed()

        return wait_until(station_arms, timeout, description, period=2.0)

    def force_disarm(self):
        """The operator stops the motors at once (an emergency stop): a forced disarm, also in flight."""
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            0,
            21196,
            0,
            0,
            0,
            0,
            0,
        )

    def send_guided_velocity(self, vn, ve, vd):
        """Operator sends a guided velocity target, as a ground station would."""
        type_mask = 0b0000_1101_1100_0111  # velocity only
        self.mav.mav.set_position_target_local_ned_send(
            0,
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,
            0,
            0,
            0,
            vn,
            ve,
            vd,
            0,
            0,
            0,
            0,
            0,
        )

    def send_fly_to_here(self, north_m=0):
        """Operator uses "fly to here" north_m metres north of the vehicle, sent as a guided mission item."""
        position = self.get("GLOBAL_POSITION_INT")
        check(position is not None, "no global position from the vehicle")
        self.mav.mav.mission_item_int_send(
            self.mav.target_system,
            self.mav.target_component,
            0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2,  # current = 2 marks a guided mode target
            1,
            0,
            0,
            0,
            0,
            position.lat + round(north_m * 1e7 / 111319.5),
            position.lon,
            position.relative_alt / 1000.0,
        )

    def send_reposition(self, north_m):
        """Operator uses "go to" (DO_REPOSITION) north_m metres north of the vehicle, at its present altitude."""
        position = self.get("GLOBAL_POSITION_INT")
        check(position is not None, "no global position from the vehicle")
        self.mav.mav.command_int_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            0,
            0,
            -1,  # the default speed
            0,  # no mode change
            0,
            0,
            position.lat + round(north_m * 1e7 / 111319.5),
            position.lon,
            position.relative_alt / 1000.0,
        )

    def send_takeoff(self, alt):
        """Operator commands a take-off in guided mode."""
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            alt,
        )

    def send_pause(self):
        """Operator pauses the flight in guided mode (DO_PAUSE_CONTINUE)."""
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_DO_PAUSE_CONTINUE,
            0,
            0,  # pause
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def send_change_heading(self, heading_deg):
        """Operator gives an aircraft a course over ground in guided mode (GUIDED_CHANGE_HEADING)."""
        self.mav.mav.command_int_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING,
            0,
            0,
            mavutil.mavlink.HEADING_TYPE_COURSE_OVER_GROUND,
            heading_deg,
            10,  # the largest acceleration in the turn, m/s/s
            0,
            0,
            0,
            0,
        )

    def send_condition_yaw(self, heading_deg):
        """Operator turns the vehicle to a heading in guided mode."""
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            0,
            heading_deg,
            0,
            1,
            0,
            0,
            0,
            0,
        )

    def set_home_below(self, down_m):
        """Operator sets the home position down_m metres below the vehicle (DO_SET_HOME). The home stays there: an arm
        does not move it."""
        position = self.get("GLOBAL_POSITION_INT")
        check(position is not None, "no global position from the vehicle")
        self.mav.mav.command_int_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_DO_SET_HOME,
            0,
            0,
            0,  # not the present position
            0,
            0,
            0,
            position.lat,
            position.lon,
            position.alt / 1000.0 - down_m,
        )

    def fence_enable(self, enable):
        """Operator switches the fences on or off."""
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_DO_FENCE_ENABLE,
            0,
            1 if enable else 0,
            0,
            0,
            0,
            0,
            0,
            0,
        )

    def fence_enabled(self):
        """True if the vehicle reports its fences as enabled, None if unknown."""
        message = self.get("SYS_STATUS")
        if message is None:
            return None
        return bool(message.onboard_control_sensors_enabled & mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE)

    def rc(self, channel):
        """Receiver input the vehicle is using for a channel, overrides included; None if unknown."""
        message = self.get("RC_CHANNELS")
        return None if message is None else getattr(message, f"chan{channel}_raw")

    def set_mode(self, mode):
        self.mav.set_mode(mode)


# ---------------------------------------------------------------------------
# the companion computer
# ---------------------------------------------------------------------------


class Companion(Node):
    """A companion computer talking to the autopilot over DDS."""

    def __init__(self):
        super().__init__("companion_e2e")
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.status = None
        self.status_time = 0.0
        self.status_count = 0
        self.create_subscription(ControlStatus, "/ap/control_status", self._on_status, latched)

        # the vehicle time (/ap/time), for vehicle_stamp()
        self.clock_samples = collections.deque(maxlen=1000)
        clock_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(Time, "/ap/time", self._on_time, clock_qos)

        self.pub_heartbeat = self.create_publisher(CompanionHeartbeat, "/ap/companion_heartbeat", 10)
        self.pub_traj = self.create_publisher(TrajectorySetpoint, "/ap/cmd_traj", 10)
        self.pub_attitude = self.create_publisher(AttitudeSetpoint, "/ap/cmd_attitude", 10)
        self.pub_cmd_vel = self.create_publisher(TwistStamped, "/ap/cmd_vel", 10)
        self.pub_joy = self.create_publisher(Joy, "/ap/joy", 10)

        self.cli_authority = self.create_client(ControlAuthority, "/ap/control_authority")
        self.cli_command = self.create_client(VehicleCommand, "/ap/vehicle_command")
        self.cli_arm = self.create_client(ArmMotors, "/ap/arm_motors")
        self.cli_mode = self.create_client(ModeSwitch, "/ap/mode_switch")
        self.cli_takeoff = self.create_client(Takeoff, "/ap/experimental/takeoff")
        self.cli_params = self.create_client(SetParameters, "/ap/set_parameters")

        self.heartbeat_enabled = False
        self.heartbeat_counter = 0
        # for a scenario that sends the same counter again and again
        # (owner ruling S-122: such a heartbeat does not count)
        self.heartbeat_counter_stuck = False
        self.create_timer(0.1, self._heartbeat_tick)

        self.stream_message = None
        self.stream_publisher = None
        self.stream_lock = threading.Lock()
        self.create_timer(0.05, self._stream_tick)

    # -- subscriptions and timers -------------------------------------------

    def _on_status(self, msg):
        self.status = msg
        self.status_time = time.monotonic()
        self.status_count += 1

    def _on_time(self, msg):
        now = time.monotonic_ns()
        self.clock_samples.append((now, msg.sec * 10**9 + msg.nanosec - now))

    def vehicle_stamp(self):
        """The vehicle time now, for the stamp of a setpoint (CR-0023).

        A sample of /ap/time can only be late, so the largest difference to
        the clock of this computer is the best one. The time of 5 s is more
        than a loss of the link that keeps the session.

        The vehicle does not check a stamp of 0, and all setpoints of this
        harness have 0 if a scenario does not set the stamp."""
        now = time.monotonic_ns()
        offsets = [offset for sampled, offset in list(self.clock_samples) if now - sampled < 5 * 10**9]
        check(offsets, "no /ap/time from the vehicle in 5 s")
        stamp = now + max(offsets)
        return Time(sec=stamp // 10**9, nanosec=stamp % 10**9)

    def _heartbeat_tick(self):
        if self.heartbeat_enabled:
            if not self.heartbeat_counter_stuck:
                self.heartbeat_counter += 1
            self.pub_heartbeat.publish(CompanionHeartbeat(counter=self.heartbeat_counter))

    def _stream_tick(self):
        with self.stream_lock:
            if self.stream_message is not None:
                self.stream_publisher.publish(self.stream_message)

    # -- topic meter ---------------------------------------------------------

    # every topic the autopilot publishes, with its message type
    PUBLISHED_TOPICS = {
        "/ap/imu/experimental/data": ("sensor_msgs.msg", "Imu"),
        "/ap/time": ("builtin_interfaces.msg", "Time"),
        "/ap/clock": ("rosgraph_msgs.msg", "Clock"),
        "/ap/pose/filtered": ("geometry_msgs.msg", "PoseStamped"),
        "/ap/twist/filtered": ("geometry_msgs.msg", "TwistStamped"),
        "/ap/geopose/filtered": ("geographic_msgs.msg", "GeoPoseStamped"),
        "/ap/navsat": ("sensor_msgs.msg", "NavSatFix"),
        "/ap/battery": ("sensor_msgs.msg", "BatteryState"),
        "/ap/rc": ("ardupilot_msgs.msg", "Rc"),
        "/ap/status": ("ardupilot_msgs.msg", "Status"),
        "/ap/control_status": ("ardupilot_msgs.msg", "ControlStatus"),
        "/ap/gps_global_origin/filtered": ("geographic_msgs.msg", "GeoPointStamped"),
        "/ap/goal_lla": ("geographic_msgs.msg", "GeoPointStamped"),
        "/ap/airspeed": ("ardupilot_msgs.msg", "Airspeed"),
        "/ap/tf_static": ("tf2_msgs.msg", "TFMessage"),
    }

    def start_topic_meter(self):
        """Count the messages and serialized bytes arriving on every published topic.

        The subscriptions are best effort, which matches reliable and best
        effort publishers alike, and take the messages serialized, so the
        meter costs no deserialization. Returns the meter for stop_topic_meter.
        A topic whose message type is not installed is reported as such."""
        meter = {"counts": {}, "bytes": {}, "subs": [], "missing": [], "start": None}
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        for topic, (module, name) in self.PUBLISHED_TOPICS.items():
            try:
                msg_type = getattr(importlib.import_module(module), name)
            except (ImportError, AttributeError):
                meter["missing"].append(topic)
                continue
            meter["counts"][topic] = 0
            meter["bytes"][topic] = 0

            def on_message(data, topic=topic):
                meter["counts"][topic] += 1
                meter["bytes"][topic] += len(data)

            meter["subs"].append(self.create_subscription(msg_type, topic, on_message, qos, raw=True))
        return meter

    def begin_topic_meter(self, meter):
        """Start the measured window, once the subscriptions have matched."""
        meter["start"] = (time.monotonic(), dict(meter["counts"]), dict(meter["bytes"]))

    def stop_topic_meter(self, meter):
        """Rates (Hz) and serialized bytes per second on each topic over the measured window."""
        began, counts, sizes = meter["start"]
        seconds = time.monotonic() - began
        result = {
            topic: (
                (meter["counts"][topic] - counts[topic]) / seconds,
                (meter["bytes"][topic] - sizes[topic]) / seconds,
            )
            for topic in meter["counts"]
        }
        for sub in meter["subs"]:
            self.destroy_subscription(sub)
        return result, seconds

    # -- status helpers ------------------------------------------------------

    def fresh_status(self, max_age=1.5):
        if self.status is None or time.monotonic() - self.status_time > max_age:
            return None
        return self.status

    def in_control(self):
        """in_control of the latest control status, None if there is no fresh status."""
        status = self.fresh_status()
        return None if status is None else status.in_control

    def describe(self):
        status = self.fresh_status(max_age=60)
        if status is None:
            return "no control status received"
        return (
            f"in_control={status.in_control} rc_cutoff={status.rc_cutoff} mode={status.mode} "
            f"segment={status.segment} reason={REASON.get(status.reason, status.reason)} "
            f"last_result={RESULT.get(status.last_result, status.last_result)} accepted={status.accepted_count} "
            f"rejected={status.rejected_count} change_count={status.change_count} target_owner={status.target_owner} "
            f"heartbeat_seen={status.heartbeat_seen} "
            f"heartbeat_age_ms={status.heartbeat_age_ms} setpoint_age_ms={status.setpoint_age_ms}"
        )

    def wait_control(self, in_control, timeout, reason=None):
        """Wait for the control state in the control status, and for a reason if one is given.

        Owner ruling S-122: the reason is why the companion last lost the
        control. It does not change at the start of the control. Returns how
        long it took."""

        def matches():
            status = self.fresh_status()
            return (
                status is not None
                and status.in_control == in_control
                and (reason is None or status.reason == reason)
            )

        what = "in control" if in_control else "not in control"
        if reason is not None:
            what += f" with the reason {REASON.get(reason, reason)}"
        try:
            return wait_until(matches, timeout, f"the companion {what}")
        except CheckFailed as error:
            raise CheckFailed(f"{error}; {self.describe()}") from None

    # -- services ------------------------------------------------------------

    def _call(self, client, request, timeout=5.0):
        check(client.wait_for_service(timeout_sec=timeout), f"service {client.srv_name} is not available")
        future = client.call_async(request)
        start = time.monotonic()
        while not future.done():
            check(time.monotonic() - start < timeout, f"service {client.srv_name} did not answer")
            time.sleep(0.01)
        return future.result()

    def request_control(self, acquire=True):
        """Ask the station for control (owner ruling S-126). The call changes no state.

        With acquire true the vehicle sends the text REQUEST_TEXT to the
        stations, at most one time in 10 s: result ACCEPTED (0) when it sent
        the text, TEMPORARILY_REJECTED (1) inside the 10 s. With acquire false
        the call has no effect (result ACCEPTED). The response also gives
        in_control. The station gives the control with a choice of GUIDED."""
        return self._call(self.cli_authority, ControlAuthority.Request(acquire=acquire))

    def send_heartbeat(self):
        """One heartbeat now (and not on the timer)."""
        self.heartbeat_counter += 1
        self.pub_heartbeat.publish(CompanionHeartbeat(counter=self.heartbeat_counter))

    def command(self, command, param1=0.0, param2=0.0, latitude=0.0, longitude=0.0, altitude=0.0):
        request = VehicleCommand.Request(
            command=command,
            param1=float(param1),
            param2=float(param2),
            latitude=latitude,
            longitude=longitude,
            altitude=altitude,
        )
        return self._call(self.cli_command, request)

    def arm(self, arm=True):
        return self._call(self.cli_arm, ArmMotors.Request(arm=arm)).result

    def set_mode(self, mode):
        return self._call(self.cli_mode, ModeSwitch.Request(mode=mode)).status

    def takeoff(self, alt):
        return self._call(self.cli_takeoff, Takeoff.Request(alt=float(alt))).status

    def set_param(self, name, value):
        param = Parameter(
            name=name, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
        )
        response = self._call(self.cli_params, SetParameters.Request(parameters=[param]))
        return response.results[0]

    # -- setpoints -----------------------------------------------------------

    def stream(self, publisher, message):
        """Publish a setpoint continuously at 20 Hz until stop_stream()."""
        with self.stream_lock:
            self.stream_publisher = publisher
            self.stream_message = message

    def stop_stream(self):
        with self.stream_lock:
            self.stream_message = None

    @staticmethod
    def trajectory(frame, position=None, velocity=None, acceleration=None, yaw=NAN, yaw_rate=NAN):
        msg = TrajectorySetpoint()
        msg.frame = frame
        for field, value in (("position", position), ("velocity", velocity), ("acceleration", acceleration)):
            vector = getattr(msg, field)
            vector.x, vector.y, vector.z = (NAN, NAN, NAN) if value is None else [float(v) for v in value]
        msg.yaw = float(yaw)
        msg.yaw_rate = float(yaw_rate)
        return msg

    @staticmethod
    def attitude(
        frame,
        quaternion_wxyz=(1.0, 0.0, 0.0, 0.0),
        body_rates=(0.0, 0.0, 0.0),
        use_body_rates=False,
        use_thrust=False,
        thrust=0.0,
        climb_rate=0.0,
    ):
        msg = AttitudeSetpoint()
        msg.frame = frame
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = [float(v) for v in quaternion_wxyz]
        msg.body_rates.x, msg.body_rates.y, msg.body_rates.z = [float(v) for v in body_rates]
        msg.use_body_rates = use_body_rates
        msg.use_thrust = use_thrust
        msg.thrust = float(thrust)
        msg.climb_rate = float(climb_rate)
        return msg

    @staticmethod
    def joy(axes):
        """RC override: one value from -1 to 1 per RC channel, NaN to leave a channel alone."""
        msg = Joy()
        msg.axes = [float(value) for value in axes]
        return msg

    @staticmethod
    def twist(frame_id, linear, angular_z=0.0):
        msg = TwistStamped()
        msg.header.frame_id = frame_id
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = [float(v) for v in linear]
        msg.twist.angular.z = float(angular_z)
        return msg


def quaternion_from_euler(roll, pitch, yaw):
    """Quaternion (w, x, y, z) for a ZYX rotation."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


# ---------------------------------------------------------------------------
# a flight
# ---------------------------------------------------------------------------


class Flight:
    """One simulated vehicle with everything connected to it."""

    # addresses on the PPP link, as set up by setup_companion.sh; the autopilot takes the one pppd gives it
    PPP_COMPANION_IP = "192.168.144.15"
    PPP_AUTOPILOT_IP = "192.168.144.14"
    # MAVLink is sent to this UDP port of the companion over the PPP link
    PPP_MAVLINK_PORT = 14550
    # serial port of the autopilot the PPP link runs on, and its TCP port in the simulator
    PPP_SERIAL = 2
    PPP_SERIAL_TCP_PORT = 5763
    # where pppd connects: the companion's end of the cable
    PPP_CABLE_TCP_PORT = 5773

    def __init__(self, name, ardupilot_dir, vehicle, model, defaults, params, out_dir, link="udp", build_dir=None):
        """link is how DDS reaches the companion: "udp", "serial" or "ppp"."""
        self.name = name
        self.link = link
        self.log_dir = os.path.join(out_dir, name)
        os.makedirs(self.log_dir, exist_ok=True)
        base_params = {
            "DDS_ENABLE": 1,
            "DDS_UDP_PORT": 2019,
            "SIM_SPEEDUP": 1,
            # the vehicle joins the ROS 2 domain this harness is in
            "DDS_DOMAIN_ID": int(os.environ.get("ROS_DOMAIN_ID", "0")),
            # The companion has control only while a fence limits the distance (owner ruling 2026-12-24). Each
            # flight starts with this circle around home, and a breach gives RTL. No scenario flies more than 1 km
            # from home, and each target that the fence must refuse is 3 km or more away
            "FENCE_ENABLE": 1,
            "FENCE_TYPE": 2,
            "FENCE_ACTION": 1,
            "FENCE_RADIUS": 2000,
            # The rates of a model with a serial link to the companion: 10 Hz. The setup file of the model has these
            # values. The defaults of the image are the rates of ArduPilot
            "DDS_IMU_MS": 100,
            "DDS_TIME_MS": 100,
            "DDS_CLK_MS": 100,
        }
        sitl_args = []
        self.cable = None
        self.ppp = None
        self.ppp_cable = None
        if link == "udp":
            self.agent = Agent(self.log_dir)
        elif link == "serial":
            self.cable = VirtualSerial(self.log_dir)
            base_params.update({"SERIAL1_PROTOCOL": 45, "SERIAL1_BAUD": 921})
            sitl_args = ["--serial1", f"uart:{self.cable.autopilot_end}:921600"]
            self.agent = Agent(self.log_dir, serial_device=self.cable.companion_end, baud=921600)
        elif link == "ppp":
            self.ppp_cable = SerialCable(self.PPP_CABLE_TCP_PORT, self.PPP_SERIAL_TCP_PORT)
            self.ppp = PppLink(self.log_dir, self.PPP_CABLE_TCP_PORT, self.PPP_COMPANION_IP, self.PPP_AUTOPILOT_IP)
            base_params.update(
                {
                    "NET_ENABLE": 1,
                    f"SERIAL{self.PPP_SERIAL}_PROTOCOL": 48,
                    f"SERIAL{self.PPP_SERIAL}_BAUD": 921,
                    # MAVLink shares the link: the autopilot sends it to the companion over UDP
                    "NET_P1_TYPE": 1,
                    "NET_P1_PROTOCOL": 2,
                    "NET_P1_PORT": self.PPP_MAVLINK_PORT,
                }
            )
            for index, octet in enumerate(self.PPP_COMPANION_IP.split(".")):
                base_params[f"DDS_IP{index}"] = octet
                base_params[f"NET_P1_IP{index}"] = octet
            self.agent = Agent(self.log_dir)
        else:
            raise ValueError(f"unknown link {link}")
        base_params.update(params)
        self.sitl = Sitl(
            ardupilot_dir,
            vehicle,
            model,
            defaults,
            base_params,
            self.log_dir,
            build_dir=build_dir,
            extra_args=sitl_args,
        )
        self.pilot = Pilot()
        self.gcs = GroundStation(record_path=os.path.join(self.log_dir, "flight.csv"))
        self.companion = None
        self.executor = None
        self.spin_thread = None
        self.stall_watch = StallWatch(self.log_dir)
        self.results = []

    def start(self):
        self.stall_watch.start()
        if self.cable is not None:
            self.cable.start()
        self.agent.start()
        self.sitl.start()
        self.pilot.start()
        self.gcs.connect()
        if self.ppp is not None:
            self.ppp_cable.start()
            took = self.ppp.start()
            print(f"  PPP link up after {took:.1f}s", flush=True)
        self.companion = Companion()
        # One thread is enough for these short callbacks. A
        # MultiThreadedExecutor keeps waking for callbacks of the node's
        # mutually exclusive group that a worker is already running, spins in
        # _wait_for_ready_callbacks holding the GIL, and froze the harness
        # (companion heartbeats included) for seconds at a time on AWS.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.companion)
        self.spin_thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.spin_thread.start()
        # the vehicle is ready for the companion once it publishes its control status
        wait_until(lambda: self.companion.fresh_status() is not None, 90, "control status from the vehicle over DDS")
        # Let the vehicle read the pilot's switches for the first time.  The
        # first read of the mode switch is a pilot mode change like any other,
        # and would rightly end the control of a companion that got in first.
        wait_until(lambda: getattr(self.gcs.get("RC_CHANNELS"), "chancount", 0) >= 8, 60, "RC input on the vehicle")
        time.sleep(3)
        self.check_ekf()

    def restart_autopilot(self):
        """The autopilot restarts, and the vehicle is at its start place again. It keeps its parameters. The companion
        and its DDS agent continue: a stream of setpoints does not stop. Returns the time to the first control status."""
        check(self.link == "udp", "a restart of the autopilot is possible only with DDS over UDP")
        self.gcs.disconnect()
        self.sitl.stop()
        # the first start cleared the storage. This one must not
        self.sitl.cmd = [word for word in self.sitl.cmd if word != "--wipe"]
        count = self.companion.status_count
        since = time.monotonic()
        self.sitl.start()
        self.gcs.reconnect()
        wait_until(lambda: self.companion.status_count > count + 3, 90, "control status after the restart")
        took = time.monotonic() - since
        # as in start(): the vehicle reads the switches of the pilot for the first time
        wait_until(lambda: getattr(self.gcs.get("RC_CHANNELS"), "chancount", 0) >= 8, 60, "RC input after the restart")
        time.sleep(3)
        return took

    def check_ekf(self):
        """The record shows the EKF of the run. A wrong value stops the flight: run.py then gives an ERROR result."""
        values = {name: self.gcs.param_get(name) for name in ekf_values.EXPECTED}
        print(f"  {ekf_values.ekf_line(values)}", flush=True)
        problems = ekf_values.ekf_problems(values)
        if problems:
            raise CheckFailed("; ".join(problems))

    def stop(self):
        if self.executor is not None:
            self.executor.shutdown(timeout_sec=2)
        if self.companion is not None:
            self.companion.destroy_node()
        self.gcs.stop()
        self.pilot.stop()
        if self.ppp is not None:
            self.ppp.stop()
            self.ppp_cable.stop()
        self.sitl.stop()
        self.agent.stop()
        if self.cable is not None:
            self.cable.stop()
        self.stall_watch.stop()

    def stall_result(self):
        """The result of the stall watch. Call it after stop().

        Vortex F-23: a stall of the harness voids the timing of the flight.
        Thus each flight has one more result, STALL_CHECK. It is PASS only
        when stalls.log exists and is empty.
        """
        try:
            size = os.path.getsize(self.stall_watch.path)
        except OSError:
            return (STALL_CHECK, "FAIL", "stalls.log does not exist: the stall watch did not run")
        if size > 0:
            note = f"stalls.log has {size} bytes: the harness stalled, and a stall voids the timing of this flight"
            return (STALL_CHECK, "FAIL", note)
        return (STALL_CHECK, "PASS", "")

    def run(self, scenarios, stop_on_failure=True):
        """Run scenario functions in order, recording the outcome of each."""
        skip = False
        for scenario in scenarios:
            label = scenario.__name__
            if skip:
                self.results.append((label, "SKIPPED", "an earlier scenario this one depends on failed"))
                print(f"  [SKIPPED] {label}", flush=True)
                continue
            self.gcs.annotation = label
            start = time.monotonic()
            try:
                note = scenario(self) or ""
                outcome = "PASS"
            except CheckFailed as error:
                outcome, note = "FAIL", str(error)
            except Exception as error:  # a harness problem is still a failed scenario
                outcome, note = "ERROR", f"{type(error).__name__}: {error}"
            finally:
                # a scenario that failed mid-stream must not keep feeding the
                # vehicle setpoints during the next one
                self.companion.stop_stream()
            elapsed = time.monotonic() - start
            self.results.append((label, outcome, note))
            print(f"  [{outcome}] {label} ({elapsed:.1f}s) {note}", flush=True)
            if outcome != "PASS" and stop_on_failure and getattr(scenario, "critical", False):
                skip = True
        # keep recording for a moment so that the record shows how the flight ended
        time.sleep(2.5)
        return self.results


def critical(scenario):
    """Mark a scenario that later scenarios depend on."""
    scenario.critical = True
    return scenario


def missing_results(expected, results):
    """One MISSING result for each expected name that has no result.

    Vortex F-23: a flight is complete only when each scenario that was
    selected gave a result. A MISSING result makes the flight fail, because
    it is not PASS.
    """
    left = [label for label, _, _ in results]
    missing = []
    for name in expected:
        if name in left:
            left.remove(name)
        else:
            missing.append((name, "MISSING", "the flight gave no result for this scenario"))
    return missing


def init_ros():
    if not rclpy.ok():
        rclpy.init()


def shutdown_ros():
    if rclpy.ok():
        rclpy.shutdown()
