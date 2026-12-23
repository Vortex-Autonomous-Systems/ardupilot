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

Vortex F-19 (owner ruling R1 of 2026-12-23): changed by design. The companion
writes only the parameters of the permitted list. The test checks that the get
service gives the value, that the set service writes a tuning parameter, and
that it refuses each other parameter (FENCE_ENABLE, DDS_HB_TIMEOUT and
LOIT_SPEED_MS) with the value unchanged.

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
        # Vortex F-19 (R1): a tuning parameter is written. The reply came
        # before send_set_param_req() returned
        node.send_set_param_req(parameter_name, param_change_value, param_type)
        assert node.param_value != param_change_value, "The test value must be different from the start value"
        assert not node.set_refused, f"The set of '{parameter_name}' was refused: '{node.set_reason}'"
        assert node.set_param_event_object.is_set()
        node.check_param_change()
        assert node.set_correct_object.is_set(), f"'{parameter_name}' did not change to '{param_change_value}'"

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
