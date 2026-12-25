# Copyright 2023 ArduPilot.org.
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program. If not, see <https://www.gnu.org/licenses/>.

# flake8: noqa

"""
Bring up ArduPilot SITL and check that the get/set_parameters services are up and running.

Vortex F-19 (owner rulings R1 of 2026-12-23 and "no tuning by the companion" of
2026-12-24): changed by design. The companion writes only the update lease
DDS_UPD_LOCK. The test checks that the get service gives the value, that the
set service writes the lease from an integer and from a double, cuts a part of
a number, limits a value outside the type and refuses a value that is not a
number. It refuses each other parameter (ATC_INPUT_TC, MOT_HOVER_LEARN,
FENCE_ENABLE, DDS_HB_TIMEOUT and LOIT_SPEED_MS) with the value unchanged.

colcon test --packages-select ardupilot_dds_tests \
--event-handlers=console_cohesion+ --pytest-args -k test_parameter_service

"""

import launch_pytest
import pytest
import rclpy
import rclpy.node
import threading
import time

from launch import LaunchDescription

from launch_pytest.tools import process as process_tools
from ros_helpers import ros_node

from rclpy.qos import QoSProfile
from rclpy.qos import QoSReliabilityPolicy
from rclpy.qos import QoSHistoryPolicy

from rcl_interfaces.srv import GetParameters
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter

WAIT_FOR_START_TIMEOUT = 5.0

# Enums for parameter type
PARAMETER_NOT_SET = 0
PARAMETER_INTEGER = 2
PARAMETER_DOUBLE = 3

# Vortex: the one parameter that the companion writes (S-150)
LEASE = "DDS_UPD_LOCK"

# Vortex: the limits for a service and for its reply (s)
SERVICE_WAIT_TIMEOUT = 30.0
RESPONSE_WAIT_TIMEOUT = 30.0


def wait_for_future(node, future, what):
    """Wait for the reply of a service call, with a limit."""
    deadline = time.monotonic() + RESPONSE_WAIT_TIMEOUT
    while not future.done():
        assert time.monotonic() < deadline, f"No {what} service response in {RESPONSE_WAIT_TIMEOUT} s"
        node.get_logger().info(f"Waiting for {what} service response...")
        time.sleep(0.1)


class ParameterClient(rclpy.node.Node):
    """Send GetParameters and SetParameters Requests."""

    def __init__(self):
        """Initialize the node."""
        super().__init__('parameter_client')
        self.get_param_event_object = threading.Event()
        self.set_param_event_object = threading.Event()
        self.set_correct_object = threading.Event()

    def start_client(self):
        """Start the parameter client."""
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Define clients for getting and setting parameter
        # Vortex: each wait has a limit, so a missing service or a lost reply
        # fails the test with a clear message instead of a CI hang
        self.get_cli = self.create_client(GetParameters, 'ap/get_parameters')
        assert self.get_cli.wait_for_service(timeout_sec=SERVICE_WAIT_TIMEOUT),             "GetParameters service not available"

        self.set_cli = self.create_client(SetParameters, 'ap/set_parameters')
        assert self.set_cli.wait_for_service(timeout_sec=SERVICE_WAIT_TIMEOUT),             "SetParameters service not available"

    def send_get_param_req(self, param_name):
        self.get_req = GetParameters.Request()
        self.get_req.names.append(param_name)

        self.get_future = self.get_cli.call_async(self.get_req)
        wait_for_future(self, self.get_future, "GetParameters")

        resp = self.get_future.result()
        value = resp.values[0]

        if value.type != PARAMETER_NOT_SET:
            self.get_param_event_object.set()

    def send_set_param_req(self, param_name, param_value, param_type):
        self.set_req = SetParameters.Request()
        param_update = Parameter()
        param_update.name = param_name
        param_update.value.type = param_type
        if param_type == PARAMETER_INTEGER:
            param_update.value.integer_value = int(param_value)
        else:
            param_update.value.double_value = float(param_value)

        self.set_req.parameters.append(param_update)

        self.desired_value = param_value
        get_response = self.get_future.result()
        initial_value = get_response.values[0]

        if initial_value.type == PARAMETER_INTEGER:
            self.param_value = initial_value.integer_value
        elif initial_value.type == PARAMETER_DOUBLE:
            self.param_value = initial_value.double_value
        else:
            self.param_value = 'nan'

        self.set_future = self.set_cli.call_async(self.set_req)
        wait_for_future(self, self.set_future, "SetParameters")

        self.set_refused = False
        self.set_reason = ""
        if self.set_future.done():
            response = self.set_future.result()
            if response.results[0].successful:
                self.set_param_event_object.set()
            else:
                self.set_refused = True
                self.set_reason = response.results[0].reason

    def check_param_change(self):
        param_name = self.set_req.parameters[0].name

        self.send_get_param_req(param_name)

        get_response = self.get_future.result()
        new_value = get_response.values[0]

        if new_value.type == PARAMETER_INTEGER:
            updated_value = new_value.integer_value
        elif new_value.type == PARAMETER_DOUBLE:
            updated_value = new_value.double_value
        else:
            updated_value = 'nan'

        if updated_value == self.desired_value:
            self.set_correct_object.set()

    def write_lease(self, value, param_type):
        """Write the update lease, and return True if the vehicle accepted it."""
        self.set_param_event_object.clear()
        self.send_get_param_req(LEASE)
        self.send_set_param_req(LEASE, value, param_type)
        return not self.set_refused and self.set_param_event_object.is_set()

    def wait_lease(self, low, high):
        """Read the update lease until it is in the range. The vehicle counts it down each second."""
        deadline = time.monotonic() + RESPONSE_WAIT_TIMEOUT
        while True:
            self.send_get_param_req(LEASE)
            value = self.get_future.result().values[0]
            assert value.type == PARAMETER_INTEGER, f"'{LEASE}' has the type {value.type}"
            if low <= value.integer_value <= high:
                return
            assert time.monotonic() < deadline, f"'{LEASE}' is {value.integer_value}, want {low} to {high}"
            time.sleep(0.1)


@launch_pytest.fixture
def launch_sitl_copter_dds_udp(sitl_copter_dds_udp):
    """Fixture to create the launch description."""
    sitl_ld, sitl_actions = sitl_copter_dds_udp

    ld = LaunchDescription(
        [
            sitl_ld,
            launch_pytest.actions.ReadyToTest(),
        ]
    )
    actions = sitl_actions
    yield ld, actions


@pytest.mark.launch(fixture=launch_sitl_copter_dds_udp)
def test_dds_udp_parameter_services(launch_context, launch_sitl_copter_dds_udp):
    """Test Get/Set parameter services broadcast by AP_DDS."""
    _, actions = launch_sitl_copter_dds_udp
    micro_ros_agent = actions["micro_ros_agent"].action
    mavproxy = actions["mavproxy"].action
    sitl = actions["sitl"].action

    # Wait for process to start.
    process_tools.wait_for_start_sync(launch_context, micro_ros_agent, timeout=WAIT_FOR_START_TIMEOUT)
    process_tools.wait_for_start_sync(launch_context, mavproxy, timeout=WAIT_FOR_START_TIMEOUT)
    process_tools.wait_for_start_sync(launch_context, sitl, timeout=WAIT_FOR_START_TIMEOUT)

    with ros_node(ParameterClient) as node:
        node.start_client()
        parameter_name = "ATC_INPUT_TC"
        # the default of this parameter is 0.15: the test value must be different.
        # A float holds 0.25 exactly
        param_change_value = 0.25
        param_type = PARAMETER_DOUBLE
        node.send_get_param_req(parameter_name)
        get_param_received_flag = node.get_param_event_object.wait(timeout=10.0)
        assert get_param_received_flag, f"Did not get '{parameter_name}' param."
        # Vortex, owner ruling 2026-12-24: a tuning parameter is refused. The
        # reply came before send_set_param_req() returned
        node.send_set_param_req(parameter_name, param_change_value, param_type)
        assert node.param_value != param_change_value, "The test value must be different from the start value"
        assert node.set_refused, f"The companion could set '{parameter_name}' to '{param_change_value}'"
        assert not node.set_param_event_object.is_set()
        assert "operator-only" in node.set_reason, f"The refusal has the reason '{node.set_reason}'"
        node.check_param_change()
        assert not node.set_correct_object.is_set(), f"'{parameter_name}' changed to the refused value"

        # the same for a tuning parameter with an integer type. The default
        # of MOT_HOVER_LEARN is 2
        parameter_name = "MOT_HOVER_LEARN"
        param_change_value = 1
        node.send_get_param_req(parameter_name)
        node.send_set_param_req(parameter_name, param_change_value, PARAMETER_INTEGER)
        assert node.param_value != param_change_value, "The test value must be different from the start value"
        assert node.set_refused, f"The companion could set '{parameter_name}' to '{param_change_value}'"
        assert "operator-only" in node.set_reason, f"The refusal has the reason '{node.set_reason}'"
        node.check_param_change()
        assert not node.set_correct_object.is_set(), f"'{parameter_name}' changed to the refused value"

        # Vortex S-150: the update lease is written (positive control). It has
        # 16 bits: a value above the type becomes the limit of the type and
        # not a negative number, and the vehicle then takes its longest lease
        for value, param_type, low, high in (
            (600, PARAMETER_INTEGER, 590, 600),
            (0, PARAMETER_INTEGER, 0, 0),
            (300.9, PARAMETER_DOUBLE, 290, 300),
            (40000, PARAMETER_INTEGER, 1780, 1800),
        ):
            assert node.write_lease(value, param_type), f"The set of '{LEASE}' to {value} was refused: '{node.set_reason}'"
            node.wait_lease(low, high)
        # a value that is not a number, or not finite, changes nothing
        for value in (float("nan"), float("inf"), 1e300):
            assert not node.write_lease(value, PARAMETER_DOUBLE), f"The companion could set '{LEASE}' to {value}"
            node.wait_lease(1700, 1800)
        assert node.write_lease(0, PARAMETER_DOUBLE), f"The set of '{LEASE}' to 0 was refused: '{node.set_reason}'"
        node.wait_lease(0, 0)

        # Vortex S-150: the value 30000 has no count. The companion does not
        # replace it by a time, and it writes the same value again and 0
        for param_type in (PARAMETER_INTEGER, PARAMETER_DOUBLE):
            assert node.write_lease(30000, param_type), f"The set of '{LEASE}' to 30000 was refused: '{node.set_reason}'"
            time.sleep(2.0)
            node.wait_lease(30000, 30000)
            for value in (600, 1800, 29999, 40000):
                assert not node.write_lease(value, param_type), f"The companion replaced 30000 of '{LEASE}' by {value}"
                assert "operator-only" in node.set_reason, f"The refusal has the reason '{node.set_reason}'"
                node.wait_lease(30000, 30000)
            assert node.write_lease(30000, param_type), f"The set of '{LEASE}' to 30000 was refused: '{node.set_reason}'"
            assert node.write_lease(0, param_type), f"The set of '{LEASE}' to 0 was refused: '{node.set_reason}'"
            node.wait_lease(0, 0)

        # Vortex F-19 (R1): a parameter that is not on the list is refused,
        # with a reason, and the value does not change
        protected_name = "FENCE_ENABLE"
        protected_value = 1
        node.set_param_event_object.clear()
        node.set_correct_object.clear()
        node.send_get_param_req(protected_name)
        node.send_set_param_req(protected_name, protected_value, PARAMETER_INTEGER)
        assert node.param_value != protected_value, "The test value must be different from the start value"
        assert node.set_refused, f"The companion could set '{protected_name}' to '{protected_value}'"
        assert not node.set_param_event_object.is_set()
        assert "operator-only" in node.set_reason, f"The refusal has the reason '{node.set_reason}'"
        node.check_param_change()
        assert not node.set_correct_object.is_set(), f"'{protected_name}' changed to the refused value"

        # Vortex F-19 (U-19): a DDS control is not on the list. The
        # default of DDS_HB_TIMEOUT is 5000
        protected_name = "DDS_HB_TIMEOUT"
        protected_value = 6000
        node.set_param_event_object.clear()
        node.set_correct_object.clear()
        node.send_get_param_req(protected_name)
        node.send_set_param_req(protected_name, protected_value, PARAMETER_INTEGER)
        assert node.param_value != protected_value, "The test value must be different from the start value"
        assert node.set_refused, f"The companion could set '{protected_name}' to '{protected_value}'"
        assert not node.set_param_event_object.is_set()
        assert "operator-only" in node.set_reason, f"The refusal has the reason '{node.set_reason}'"
        node.check_param_change()
        assert not node.set_correct_object.is_set(), f"'{protected_name}' changed to the refused value"

        # Vortex F-19 (R1): a speed limit is not on the list. The default of
        # LOIT_SPEED_MS is 12.5
        protected_name = "LOIT_SPEED_MS"
        protected_value = 11.25
        node.set_param_event_object.clear()
        node.set_correct_object.clear()
        node.send_get_param_req(protected_name)
        node.send_set_param_req(protected_name, protected_value, PARAMETER_DOUBLE)
        assert node.param_value != protected_value, "The test value must be different from the start value"
        assert node.set_refused, f"The companion could set '{protected_name}' to '{protected_value}'"
        assert not node.set_param_event_object.is_set()
        assert "operator-only" in node.set_reason, f"The refusal has the reason '{node.set_reason}'"
        node.check_param_change()
        assert not node.set_correct_object.is_set(), f"'{protected_name}' changed to the refused value"
    yield
