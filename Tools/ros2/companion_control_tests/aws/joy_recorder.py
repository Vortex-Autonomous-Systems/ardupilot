#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Record /ap/time and /ap/control_status against the wall clock.

Runs beside one joystick test run and writes JSON lines:
  {"wall": ..., "topic": "time", "sim": ...}       sim clock, for the speed-up
  {"wall": ..., "topic": "control_status", ...}    every ControlStatus field

On stock ArduPilot there is no ControlStatus; only the time is recorded.

    python3 joy_recorder.py out.jsonl
"""

import json
import signal
import sys
import time

import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

try:
    from ardupilot_msgs.msg import ControlStatus
    from rosidl_runtime_py import message_to_ordereddict
except ImportError:
    ControlStatus = None


class Recorder(Node):
    def __init__(self, path):
        super().__init__("vortex_joy_recorder")
        self.out = open(path, "w", buffering=1)
        self.last_time_wall = 0.0
        self.create_subscription(Time, "/ap/time", self.on_time, qos_profile_sensor_data)
        if ControlStatus is not None:
            latched = QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
            )
            self.create_subscription(ControlStatus, "/ap/control_status", self.on_status, latched)

    def write(self, record):
        record["wall"] = time.time()
        self.out.write(json.dumps(record) + "\n")

    def on_time(self, msg):
        now = time.time()
        if now - self.last_time_wall < 0.05:  # 20 Hz is plenty for a speed-up
            return
        self.last_time_wall = now
        self.write({"topic": "time", "sim": msg.sec + msg.nanosec * 1e-9})

    def on_status(self, msg):
        record = {"topic": "control_status"}
        record.update(json.loads(json.dumps(message_to_ordereddict(msg), default=str)))
        self.write(record)


def main():
    rclpy.init()
    node = Recorder(sys.argv[1])

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.out.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
