# 3.8 ROS 2 packages

[Back to chapter 3](03-architecture.md)

The ROS 2 packages are under `Tools/ros2`. Some are upstream packages with
Vortex changes. Two are Vortex additions.

| Package or folder | Origin | Vortex content |
|---|---|---|
| `Tools/ros2/ardupilot_msgs` | Upstream, extended | The companion control messages and services |
| `Tools/ros2/ardupilot_dds_tests` | Upstream, changed | Clean rclpy shutdown, bounded waits, the parameter service test |
| `Tools/ros2/ardupilot_sitl` | Upstream, changed | `DDS_OPTIONS` 5 in the DDS default parameter files. Bit 2: no RC receiver by design. Bit 0 has no effect since S-122 |
| `Tools/ros2/companion_control_tests` | Vortex | The end-to-end companion flights and the AWS fw-e2e job |
| `Tools/ros2/companion_setup` | Vortex | Setup of a Raspberry Pi 5 or Jetson companion, the PPP link, the radio signing bench checklist |
| `Tools/ros2/ros2.repos` | Upstream | The ROS 2 sources of upstream. No fork workflow reads this file. The colcon CI job takes the agent at a pinned commit (F-15) |

## `ardupilot_msgs`

| File | Type | Purpose |
|---|---|---|
| `msg/CompanionHeartbeat.msg` | Message | Proof of life. One field: `counter`. The session field was removed (S-122) |
| `msg/ControlStatus.msg` | Message | `in_control`, the RC cut-off, the mode, the segment, the reason, the setpoint type, the last result, the ages and the counts. DDS control 0.2.x renumbered it (S-122, [section 3.1](03-1-companion-control.md)) |
| `msg/TrajectorySetpoint.msg` | Message | Position, velocity, acceleration, yaw or yaw rate, with a frame |
| `msg/AttitudeSetpoint.msg` | Message | Attitude or body rates, thrust or climb rate |
| `srv/ControlAuthority.srv` | Service | The control request (S-126): `acquire: true` sends "Companion requests control" to the station, at most one time in 10 s. It changes no state |
| `srv/VehicleCommand.srv` | Service | Hold, land, return, set home, enable fences, set a servo, end a companion segment (`CMD_END_SEGMENT` 7, F-19) |

Each message has a twin IDL file in `libraries/AP_DDS/Idl/ardupilot_msgs`.
The firmware uses the IDL files. The companion uses the ROS 2 files. Change
the two, and the harness of the companion flights, in the same commit. The
exact definitions are in
[COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md).

A companion with the old definitions cannot read a changed message: the
two sides must change together. Raise `DDS_IF_VER` with each contract
change. This tree has DDS control 0.6.x (`DDS_IF_VER` 6).

## `ardupilot_dds_tests`

These are the upstream DDS tests that the `colcon build/test` workflow runs.
The Vortex changes:

- `ros_helpers.py` gives a `ros_node()` context manager. It spins the node
  in a single-threaded executor and joins the spin thread with a time limit
  of 10 s (`f5cfb87f75`).
- `test_parameter_service.py` has a 30 s limit on each wait (`0b6c1f1bee`).
  Before, a lost reply held the job until the 60-minute CI limit. F-19
  inverted this test for the parameter write ban (S-89). S-121 and then R1
  replaced that ban, and the test must change again
  ([chapter 8](08-open-work.md)).
- `test_joy_msg_received.py` is skipped. The Vortex build has no `/ap/joy`
  (S-64). The skip reason in the code states this.
- The other tests operate through `DDS_OPTIONS` 5 in
  `Tools/ros2/ardupilot_sitl/config/default_params`: bit 2 tells the
  arming check that this simulation has no RC cut-off switch. Bit 0 has
  no effect since S-122.

The colcon workflow also has Vortex changes: a 300 s limit for each test
(pytest-timeout), a 20-minute limit for the test step, and output at once
(`console_direct+`), so a hung test shows its stack in the log
(`5764d1ccce`). Its container, actions, DDS agent and generator are pinned
([section 8.8](08-open-work.md#88-f-15-the-pinned-inputs-of-the-colcon-job)).

## `companion_control_tests`

| File | Purpose |
|---|---|
| `run.py` | Starts the flights. Each vehicle flies in its own process and ROS 2 domain |
| `harness.py` | SITL, the Micro XRCE-DDS agent, a simulated RC transmitter, the companion node, the MAVLink ground station, the stall watch |
| `ekf_values.py` | The EKF parameters that each flight must have. `ci/flight_report.py --self-test` tests it |
| `helpers.py` | Common checks, and the scenarios that more than one vehicle has |
| The `scenarios_*.py` files | The scenarios for each flight ([chapter 4](04-tests.md)) |
| `scripts/e2e_nav_script_time.lua` | The Lua script of the NAV_SCRIPT_TIME item of the flight `copter` |
| `aws/fw_e2e_job.sh` | The fw-e2e job for vortex-sim on AWS ([chapter 4](04-tests.md)) |
| `aws/fw_e2e_verdict.py` | F-23: writes `manifest.json` and `verdict.json` of one fw-e2e job. It uses the standard library only and starts no flight |
| `ci/run_flights.sh` | One flight job of the workflow `vortex companion flights` ([chapter 4](04-tests.md#vortex-companion-flights)) |
| `ci/flight_report.py` | Writes each result that is not PASS to the log of a GitHub job, and compares the clock of the vehicle with the clock of the runner. `--self-test` tests it |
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

Rules for a scenario:

- The scenarios follow the model of S-122 to S-126 and the rules R1 to R3
  ([section 3.1](03-1-companion-control.md)): the station or the pilot
  arms and selects GUIDED in flight, and the companion flies in GUIDED or
  in its segment.
- Each parameter set has `DDS_RC_CUT_CH`, and the pilot of the flight has
  that channel low. Without the channel the vehicle does not arm.
- The companion node increases the heartbeat counter in each message.
- `GroundStation.param_get()` reads a parameter. A refused write is proved
  by the value that the station reads back, not by a text.
- `GroundStation.mission_upload()` uploads a mission for the scenario of
  the companion segment.

## `companion_setup`

| File | Purpose |
|---|---|
| `setup_companion.sh` | Prepares a Raspberry Pi 5 or Jetson: the serial port, `pppd` as a service, the DDS agent as a service |
| `check_companion_link.sh` | Checks the link after the setup |
| `cube_orange_plus_ppp.parm` | The autopilot side of the PPP link. It has `DDS_RC_CUT_CH` 0: the operator sets the channel of the cut-off switch, or the vehicle does not arm |
| `ppp-options` | The `pppd` options. The PPP flights use the same options |
| `radio_signing_bench.md` | The bench checklist for signed MAVLink through a telemetry radio |

The wiring table in the companion setup README follows the published
pinouts. It is not checked on hardware yet.
