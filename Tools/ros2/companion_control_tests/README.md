# Companion control end to end tests

Simulated flights that drive the vehicle over DDS exactly as a companion
computer does, and check what the vehicle really did through a separate
MAVLink ground station connection.

Each flight starts the firmware in SITL, the Micro XRCE-DDS agent, a simulated
RC transmitter (raw receiver input, so the pilot's switches are real) and a
ROS 2 node playing the companion. The interface is described in
[`libraries/AP_DDS/COMPANION_CONTROL.md`](../../../libraries/AP_DDS/COMPANION_CONTROL.md).

## What is flown

| Flight | Scenarios |
|---|---|
| `copter` | Handshake, take-off, every setpoint type in both axis conventions, malformed setpoints, vehicle commands, servo limits, protected parameters, pilot takeover, every kind of ground station takeover, RC cut-off, a position target stopped when control is lost, the companion is never RC input, RC-loss failsafe while the companion flies, both watchdog stages with each loss action, loss and recovery of the DDS link, landing |
| `copter_implicit` | The same vehicle with `DDS_OPTIONS` bit 0 set, for clients without the handshake or a heartbeat |
| `rover` | Handshake, velocity with heading and turn rate, position target, refused setpoints, pilot takeover, both watchdog stages |
| `quadplane` | With `Q_GUIDED_MODE` 1: handshake, vertical take-off, position target, refused setpoints, hold command, pilot takeover, return and land as a VTOL on heartbeat loss |
| `quadplane_fw` | With the default `Q_GUIDED_MODE` 0: a hold and a lost companion leave a hovering aircraft hovering, a position target takes it into forward flight, hold and heartbeat loss in forward flight, vertical landing from forward flight |

The same flights over the other links:

| Flight | Link |
|---|---|
| `copter_serial`, `rover_serial` | DDS on a serial port (`SERIALn_PROTOCOL 45`) |
| `copter_ppp`, `rover_ppp`, `quadplane_ppp` | DDS and MAVLink sharing one serial port over PPP, with `pppd` on the companion |

`copter_ppp` adds the link itself: MAVLink in both directions beside DDS, the
connector pulled in flight and put back with nothing restarted, and `pppd`
killed and restarted. `pppd` runs with the options that
`../companion_setup/setup_companion.sh` installs on a real companion.

## Running

The tests need a SITL build with DDS, and a ROS 2 workspace containing
`ardupilot_msgs` and `micro_ros_agent`. They run on ROS 2 Humble and on
ROS 2 Jazzy, with `rmw_fastrtps_cpp`.

```bash
# in the ardupilot source directory
./waf configure --board sitl --enable-DDS
./waf copter plane rover

# in the ROS 2 workspace that contains src/ardupilot
source /opt/ros/humble/setup.bash
colcon build --packages-up-to micro_ros_agent ardupilot_msgs
source install/setup.bash

cd src/ardupilot/Tools/ros2/companion_control_tests
python3 run.py --ardupilot ../../.. --out /tmp/e2e copter copter_implicit rover quadplane quadplane_fw copter_serial
```

The PPP flights need a second build with PPP, kept in its own directory, and
have to run as root on Linux with `pppd` installed, because they bring up a
real ppp network interface:

```bash
./waf configure --board sitl --enable-DDS --enable-PPP --out /tmp/build_ppp
./waf copter plane rover
./waf configure --board sitl --enable-DDS      # back to the normal build

sudo -E python3 run.py --ardupilot ../../.. --out /tmp/e2e --ppp-build /tmp/build_ppp copter_ppp rover_ppp
```

Run a single scenario, together with the ones it depends on:

```bash
python3 run.py --ardupilot ../../.. --out /tmp/e2e copter --only rc_cutoff_switch_locks_the_companion_out
```

`--only` with a name that matches no scenario of the flights stops `run.py`
with a message (Vortex F-23).

Print the expected result names of each flight as JSON. This starts no
flight. It needs rclpy, `ardupilot_msgs` and pymavlink, and no SITL build:

```bash
python3 run.py --list
python3 run.py --list copter rover
```

The flights run in real time. The Copter flight takes about five minutes.
Two runs on one network see each other's DDS traffic: run one at a time, or
in separate containers on separate networks.

## Output

For each flight, in `<out>/<flight>/`:

| File | Contents |
|---|---|
| `flight.csv` | Position, velocity, attitude, mode and armed state at 10 Hz, with the scenario running at the time. `t` is the harness's wall clock and `boot_ms` the vehicle's, so a stall shows whether the simulator or the harness stopped |
| `statustext.log` | Every message the vehicle sent to the operator |
| `link_budget.json` | PPP flights: each published topic's rate and serialized bytes, the bytes on the serial cable each way and the autopilot's load, at the D-50 topic periods and for 5 s at upstream's. The load is SITL's SYS_STATUS figure, which does not reflect processor use, so it says nothing about the flight controller's CPU headroom |
| `sitl.log`, `agent.log`, `pppd.log` | Output of the firmware, the DDS agent and `pppd` |
| `sitl/logs/` | The onboard dataflash log |
| `stalls.log` | Every time the harness itself stopped running for more than 1.5 s, with each thread's stack as found when it ran again (empty when it never stalled) |

`<out>/results.json` holds the outcome of every scenario. `run.py` exits with
a non-zero status if any scenario did not pass.

Since Vortex F-23 a flight is complete only when these are true:

- Each flight has one more result, `harness_never_stalled`. It is PASS only
  when `stalls.log` exists and is empty. A stall of the harness voids the
  timing of the flight.
- Each scenario that was selected gave a result. A scenario with no result
  gets the result MISSING, and the flight fails.
- The flight process gave a result file. A flight with no result file
  fails, also when its process exits with status 0.

`run.py` removes the `results.json` of an earlier run at the start.

Each of the 11 flights of the fw-e2e job has one more result. Thus the
total of the full suite is 235, not 224: companion 129, ppp 68 and vdca 38.
No scenario and no time limit changed. A run of a head without F-23 has
the total 224.

## The fw-e2e job

`aws/fw_e2e_job.sh` runs the flights on AWS for vortex-sim, in the phases
companion, ppp and vdca (`PHASES`). Since Vortex F-23 the job gives its own
verdict:

- It refuses an unknown phase name, and a `PHASES` value with no name, at
  the start, with exit status 2.
- At the start it removes the old `*.exit_code`, `verdict.json` and
  `manifest.json` files in `$RESULTS`.
- At the end, `aws/fw_e2e_verdict.py` writes `$RESULTS/manifest.json` (the
  facts of the job) and `$RESULTS/verdict.json` ("pass" and the reasons).
- "pass" is true only when each asked phase has the exit code 0, each
  flight has passed equal to total with total more than 0, and each
  `stalls.log` exists and is empty.
- A dirty fork tree is a failure of the verdict: the job must build the
  commit as it is.
- The exit status is 0 only when "pass" is true. If a phase failed, the
  exit status is the largest phase exit status. Before F-23 the job ended
  with status 0 also when a phase failed.

`manifest.json` has the form that the gate record tool
`Tools/scripts/vortex_fleet_gate.py` reads for one AWS run.

Each vehicle flies in its own process and ROS 2 domain (`ROS_DOMAIN_ID` + 1,
+ 2, ...; the vehicle is given the same `DDS_DOMAIN_ID`), so a flight never
inherits DDS discovery, sockets or threads from the one before it. `--same-process` flies them all in one process, as before.

## MATLAB

Base MATLAB is enough. `check_all_flights` plots every recorded flight and
checks each one against its flight envelope, independently of the scenario
checks made while it flew: the telemetry never stopped, tilt, speed and
vertical speed stayed inside limits, an aircraft never came back to the ground
in mid flight, and it ended on the ground and disarmed.

```matlab
addpath('C:\path\to\ardupilot\Tools\ros2\companion_control_tests')
ok = check_all_flights('C:\path\to\results', 'C:\path\to\output_folder')
```

It writes a ground track and a time history per flight, a summary per
scenario, and `matlab_checks.csv`. `plot_flight` and `check_flight` do the
same for one `flight.csv`.
