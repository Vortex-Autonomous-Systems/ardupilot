# 3.8 ROS 2 packages

[Back to chapter 3](03-architecture.md)

The ROS 2 packages are under `Tools/ros2`. Some are upstream packages with
Vortex changes. Two are Vortex additions.

| Package or folder | Origin | Vortex content |
|---|---|---|
| `Tools/ros2/ardupilot_msgs` | Upstream, extended | The companion control messages and services |
| `Tools/ros2/ardupilot_dds_tests` | Upstream, changed | Tests that work with control authority, clean rclpy shutdown, bounded waits |
| `Tools/ros2/ardupilot_sitl` | Upstream, changed | `DDS_OPTIONS` 3 in the DDS default parameter files |
| `Tools/ros2/companion_control_tests` | Vortex | The end-to-end companion flights and the AWS fw-e2e job |
| `Tools/ros2/companion_setup` | Vortex | Setup of a Raspberry Pi 5 or Jetson companion, the PPP link, the radio signing bench checklist |
| `Tools/ros2/ros2.repos` | Upstream | The ROS 2 sources for the colcon CI job. Not pinned today (F-15 proposes a pin) |

## `ardupilot_msgs`

| File | Type | Purpose |
|---|---|---|
| `msg/CompanionHeartbeat.msg` | Message | Proof of life. One field: `counter` |
| `msg/ControlStatus.msg` | Message | Authority state, reason, setpoint type, last result, ages and counts ([section 3.1](03-1-companion-control.md)) |
| `msg/TrajectorySetpoint.msg` | Message | Position, velocity, acceleration, yaw or yaw rate, with a frame |
| `msg/AttitudeSetpoint.msg` | Message | Attitude or body rates, thrust or climb rate |
| `srv/ControlAuthority.srv` | Service | Request (`acquire: true`) or give up authority |
| `srv/VehicleCommand.srv` | Service | Hold, land, return, set home, enable fences, set a servo |

Each message has a twin IDL file in `libraries/AP_DDS/Idl/ardupilot_msgs`.
The firmware uses the IDL files. The companion uses the ROS 2 files. Change
both in the same commit.

## `ardupilot_dds_tests`

These are the upstream DDS tests that the `colcon build/test` workflow runs.
The Vortex changes:

- `ros_helpers.py` gives a `ros_node()` context manager. It spins the node
  in a single-threaded executor and joins the spin thread with a time limit
  of 10 s (`f5cfb87f75`).
- `test_parameter_service.py` has a 30 s limit on each wait (`0b6c1f1bee`).
  Before, a lost reply held the job until the 60-minute CI limit.
- `test_joy_msg_received.py` is skipped. The Vortex build has no `/ap/joy`
  (S-64). The skip reason in the code states this.
- The other tests use the control authority handshake through
  `DDS_OPTIONS` 3 in `Tools/ros2/ardupilot_sitl/config/default_params`.

The colcon workflow also has Vortex changes: a 300 s limit for each test
(pytest-timeout), a 20-minute limit for the test step, and output at once
(`console_direct+`), so a hung test shows its stack in the log
(`5764d1ccce`).

## `companion_control_tests`

| File | Purpose |
|---|---|
| `run.py` | Starts the flights. Each vehicle flies in its own process and ROS 2 domain |
| `harness.py` | SITL, the Micro XRCE-DDS agent, a simulated RC transmitter, the companion node, the MAVLink ground station, the stall watch |
| `helpers.py` | Common helpers |
| `scenarios_copter.py`, `scenarios_copter_implicit.py`, `scenarios_copter_ppp.py`, `scenarios_rover.py`, `scenarios_quadplane.py`, `scenarios_quadplane_fw.py` | The scenarios for each flight |
| `aws/fw_e2e_job.sh` | The fw-e2e job for vortex-sim on AWS ([chapter 4](04-tests.md)) |
| `aws/fw_e2e_verdict.py` | F-23: writes `manifest.json` and `verdict.json` of one fw-e2e job. It uses the standard library only and starts no flight |
| `aws/vdca_flight.py` | The Copter scenarios with the cloud arming lock script installed and `VDCA_ENABLE` 0 |
| `check_all_flights.m`, `check_flight.m`, `plot_flight.m` | MATLAB checks and plots of the recorded flights |

The README
[Tools/ros2/companion_control_tests/README.md](../../../Tools/ros2/companion_control_tests/README.md)
lists the flights, the output files and the commands.

Harness lessons that are now in the code:

- The harness uses a single-threaded executor (`d633617189`). The earlier
  stall cascades came from an rclpy MultiThreadedExecutor hot loop that held
  the Python GIL. No firmware fault was found.
- Each flight uses its own ROS 2 domain, and the vehicle gets the same
  `DDS_DOMAIN_ID` (`d633617189`). Two runs on one network see each other's
  DDS traffic.
- `stalls.log` records each stop of the harness for more than 1.5 s, with
  the stack of each thread. It must be empty for a gate run.
- Since F-23 (`83bd18ccdb`), a `stalls.log` that is not empty fails the
  flight: each flight has the result `harness_never_stalled`. A scenario
  with no result gets the result MISSING, and the flight fails. The option
  `--list` of `run.py` prints the expected result names
  ([chapter 4](04-tests.md)).

## `companion_setup`

| File | Purpose |
|---|---|
| `setup_companion.sh` | Prepares a Raspberry Pi 5 or Jetson: the serial port, `pppd` as a service, the DDS agent as a service |
| `check_companion_link.sh` | Checks the link after the setup |
| `cube_orange_plus_ppp.parm` | The autopilot side of the PPP link |
| `ppp-options` | The `pppd` options. The PPP flights use the same options |
| `radio_signing_bench.md` | The bench checklist for signed MAVLink through a telemetry radio |

The wiring table in the companion setup README follows the published
pinouts. It is not checked on hardware yet.
