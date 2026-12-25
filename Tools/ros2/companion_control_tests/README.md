# Companion control end to end tests

Simulated flights that drive the vehicle over DDS exactly as a companion
computer does, and check what the vehicle really did through a separate
MAVLink ground station connection.

Each flight starts the firmware in SITL, the Micro XRCE-DDS agent, a simulated
RC transmitter (raw receiver input, so the pilot's switches are real) and a
ROS 2 node playing the companion. The interface is described in
[`libraries/AP_DDS/COMPANION_CONTROL.md`](../../../libraries/AP_DDS/COMPANION_CONTROL.md).

The scenarios follow owner rulings S-122 to S-129 (2026-12-21) and R1 to R3
(2026-12-23): the flight mode is the authority. The companion is in control while the vehicle is
armed, in GUIDED (or in a companion segment of a mission), the RC cut-off
is off and the companion was not lost. Only the pilot or the station arms.
The station gives the control with a choice of GUIDED, and a mode change of
the pilot or the station takes it back. There is no grant, no session
number, no latch and no waiting request. In flight the companion selects a
safety mode only while it is in control, or from a safety mode that it
selected itself. On the ground it selects a safety mode or GUIDED, and the
sticks of the pilot do not arm in that GUIDED. The companion writes no tuning
parameter (owner ruling 2026-12-24). It writes only the update lease
`DDS_UPD_LOCK`, while the vehicle is disarmed (the value 0 also in flight).
The value 30000 has no end by time, and no time replaces it.
`DDS_IF_VER` is 6.
The setpoints have the stamp 0 (no check of the age), with the exception of
the scenario for a late target.

## What is flown

| Flight | Scenarios |
|---|---|
| `copter` | The state on the ground (no control, the arm of the companion refused), the control request and its text (one in 10 s), the parameters that are not on the permitted list (the tuning parameters also) and the update lease that the companion writes, the arming check for the cut-off channel with the arm of the station, a repeated heartbeat counter, the mode rule on the ground, the sticks that do not arm in the GUIDED of the companion, take-off, every setpoint type in both axis conventions, malformed setpoints, the limits of the vehicle for each setpoint, the altitude floor, the arm and the disarm refused in flight, the mode rule in flight (only a safety mode; GUIDED and AUTO refused; a safety mode in FLTMODE_GCSBLOCK refused; no safety mode in a mode of the pilot, the station, a failsafe or the loss action), a safety mode of the companion that ends its control, vehicle commands, servo limits, a burst of control requests, the mode switch of the pilot that takes and gives the control, the mode change of the station, the refusals with no control, the choice of GUIDED by the station, a target, a take-off and a pause of the station that end the control (the vehicle flies the target, the companion gets no setpoint and no mode, and only GUIDED of the station gives the control back), no loss action after a target of the station, RC cut-off (RESULT_CUT_OFF, the control back at the end of the cut-off), a position target stopped when control ends, the companion is never RC input, RC-loss failsafe (reason FAILSAFE) while the companion flies, both watchdog stages with each loss action, no loss action on a target of the station when there is no companion, the next heartbeat or the choice of GUIDED by the station after each loss, loss and recovery of the DDS link, return and landing. Then five missions of the station (F-19, `scenarios_copter_mission.py`): a segment in which a target of the station keeps the companion out until its end, two companion segments one after the other, with control and no request, a new start of control in the second segment and the reason SEGMENT_END at the end, a segment in which the fence goes off and on again, a segment that the vehicle skips because the fence is off, and a NAV_SCRIPT_TIME item of a Lua script, in which the companion is not in control and gets NOT_READY |
| `copter_implicit` | A simple client that never calls the request service and sends only its heartbeat and its setpoints (`DDS_OPTIONS` bit 0 stays set and has no effect). The station selects GUIDED and arms, and the client flies. The setpoint watchdog, the mode changes of the pilot and the station, the parameter writes in flight (only the end of the update lease), a heartbeat watchdog that the operator turns on in flight, and a take-off with a rangefinder below the ceiling of a fence |
| `copter_latch` | The failsafe and crash cases (there is no latch now), and the fence that control needs: no control on the ground with no fence that limits the distance, the end of control when the fence goes off in flight, and an inclusion polygon against an exclusion zone. A take-off of the station that ends the control. Then invalid setpoints do not end the control, the fence action of the operator ends it with the reason FAILSAFE and the station gives it back, an emergency stop of the station (reason DISARMED) after which the companion cannot arm and the station arms the next flight, and a parachute release. The parachute release is the last scenario |
| `copter_failsafe` | A failsafe takes the vehicle from the companion while it streams setpoints in GUIDED (F-24). Each scenario has the fleet failsafe values (`FS_OPTIONS` 24, `FS_EKF_ACTION` 2, `FS_DR_ENABLE` 4, `BATT_FS_LOW_ACT` 2, `BATT_FS_CRT_ACT` 1, battery limits with the scale 0.5). The causes: RC loss, GPS loss, EKF failsafe (a low `FS_EKF_THRESH`), a breach of the circle fence, a low battery, and a critical battery. In each scenario the failsafe mode wins, the control status gives the reason FAILSAFE, each setpoint gets NOT_READY, the companion cannot select GUIDED (DENIED), and the control does not come back when the cause is gone. The station then selects GUIDED, and the companion flies again. Three scenarios have two faults: the DDS link stops in the take-off climb (the vehicle holds), and the companion and the RC link stop in each sequence. The critical battery is the last scenario: the vehicle lands and disarms. The dead-reckoning action is not in this flight: neither airframe sets the drag parameters that start dead reckoning |
| `rover` | The state with no control, the arm of the station in GUIDED, the arming check for the cut-off channel, velocity with heading and turn rate, position target, refused setpoints, the fence check of a position target, the end of control when the fence goes off, the skip and the loss action of a companion segment with no fence, the mode rule while armed (a mode in FLTMODE_GCSBLOCK refused also), pilot takeover, a target of the station that ends the control, both watchdog stages. After a heartbeat loss the next heartbeat gives the control back; in the return of the loss action each mode of the companion is refused, the station selects GUIDED, the companion selects HOLD, and it disarms the rover |
| `quadplane` | With `Q_GUIDED_MODE` 1: the state with no control, the arming check for the cut-off channel, vertical take-off after the arm of the station, position target, the altitude floor and the fence check of a position target, the end of control when the fence goes off, refused setpoints, the mode rule in flight (a mode in FLTMODE_GCSBLOCK refused also), hold command, pilot takeover, a target of the station that ends the control, return as a VTOL on heartbeat loss with the control back from the station, landing as a VTOL on heartbeat loss, and the early end of two companion segments one after the other (`CMD_END_SEGMENT`), and two segments with no fence: the time limit ends the first one, and the vehicle skips the second one. In a segment the companion is in control with no request; the end of the last segment gives the reason SEGMENT_END |
| `quadplane_fw` | With the default `Q_GUIDED_MODE` 0: a hold and a lost companion leave a hovering aircraft hovering, the next heartbeat gives the control back, a position target takes it into forward flight, hold in forward flight (a mode in FLTMODE_GCSBLOCK refused also), heartbeat loss in forward flight, the return of the fence (`FENCE_ACTION` GUIDED) that the companion cannot stop, the return that the companion cannot end and the station can, a heading of the station that ends with the next target, vertical landing from forward flight |

The same flights over the other links:

| Flight | Link |
|---|---|
| `copter_serial`, `rover_serial` | DDS on a serial port (`SERIALn_PROTOCOL 45`) |
| `copter_ppp`, `rover_ppp`, `quadplane_ppp` | DDS and MAVLink sharing one serial port over PPP, with `pppd` on the companion |

`copter_ppp` adds the link itself: MAVLink in both directions beside DDS, the
companion's MAVLink link, which has the permitted list (R1: it writes the
update lease and uploads a mission; it cannot change the signing key, a
different parameter, home or the fence, upload a servo item, arm, or select
GUIDED or AUTO in flight), the gripper command with the RC
cut-off (S-101), a short loss of the link with old setpoints and with a late
position target (CR-0023), the connector pulled in flight and put back with nothing
restarted, and `pppd` killed and restarted. After each loss of the link the
next heartbeat gives the control back in GUIDED (S-122). `pppd` runs with
the options that `../companion_setup/setup_companion.sh` installs on a real
companion.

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
python3 run.py --ardupilot ../../.. --out /tmp/e2e copter copter_implicit copter_latch copter_failsafe rover quadplane quadplane_fw copter_serial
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

The flights run in real time. Before F-19 the Copter flight took about five
minutes. Since S-122 there is no latch, so no scenario needs a landing and
a new take-off to end a lock-out: the station selects GUIDED again in
flight. Only an emergency stop, a parachute release and a landing of the
loss action put the vehicle on the ground. The time is not measured yet.

There is no bad-data latch now (S-122): no count of refusals changes the
control, so a scenario sends the things that the vehicle must refuse with
no pace.

Only the station arms (S-125): `GroundStation.arm()` sends the arm command
until the vehicle is armed. The helper `ensure_control()` gives the control
to the companion in flight: the companion asks with the control request
(the text "Companion requests control" goes to the stations), and the
station selects GUIDED, as the operator does (S-123). A stale stream makes
the vehicle hold, and the companion stays in control: `helpers.wait_hold()`
waits for the text "setpoint timeout, holding".

The flight `copter` has `SCR_ENABLE` 1 and `AUTO_OPTIONS` 3. `run.py` puts
the Lua scripts of a flight (`SCRIPTS` of its scenario module, here
`scripts/e2e_nav_script_time.lua`) in the scripts directory of the SITL
before the start. The flights `copter_serial` and `copter_ppp` do not fly
the five missions.

Each flight starts with a circle fence of 2000 m around home and the action
RTL, because the companion has control only with a fence. These values are for
the tests only: they are in `Flight.__init__` of `harness.py`, and the
firmware has no such preset.

Each flight gives one result for each scenario and one for the stall check
(`harness_never_stalled`). The counts are: `copter` 67, `copter_implicit` 11, `copter_latch` 10,
`copter_failsafe` 12, `rover` 21, `quadplane` 18, `quadplane_fw` 14,
`copter_serial` 62, `rover_serial` 21, `copter_ppp` 77, `rover_ppp` 21 and
`quadplane_ppp` 18. The suite has 352: companion 236 and ppp 116. Before the
scenario for the throttle stick in LOITER (3 more), the restart scenario and the fence wait scenario it had 347. Before the
scenarios for the target of the station (14 more) it had 333. Before the
fence rule (27 more) and the three landing pad scenarios it had 303. Before
2026-12-24 it had 360, with the flight of the cloud arming lock.
`python3 run.py --list` gives the names.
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

Each of the 12 flights of the fw-e2e job has one more result, the stall
result (F-23). Each phase total is the sum of the flight counts above:
companion is `copter`, `copter_implicit`, `copter_latch`, `copter_failsafe`,
`rover`, `quadplane`, `quadplane_fw`, `copter_serial` and `rover_serial`; ppp
is `copter_ppp`, `rover_ppp` and `quadplane_ppp`.

## The fw-e2e job

`aws/fw_e2e_job.sh` runs the flights on AWS for vortex-sim, in the phases
companion and ppp (`PHASES`). Since Vortex F-23 the job gives its own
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

## In GitHub CI

The workflow `.github/workflows/vortex_companion_flights.yml` flies the same
12 flights on each push to a `vortex/**` branch, in 7 jobs. It uses ROS 2
Humble. The fw-e2e job uses ROS 2 Jazzy and stays the gate.

- `ci/run_flights.sh <phase> <flight> ...` flies the flights of one job. A
  missing result, a crash, a stall or a time-out fails the job. The verdict
  comes from `aws/fw_e2e_verdict.py`.
- `ci/flight_report.py` writes each result that is not PASS to the job log,
  with its name and text. It also compares the clock of the vehicle with the
  clock of the runner, because a slow runner can fail a time limit.
- The last job needs a result for each flight of the fw-e2e job. A new
  flight must go into the matrix of the workflow, or this job fails.

[Chapter 4 of the developer guide](../../../docs/vortex/developer-guide/04-tests.md#vortex-companion-flights)
gives the jobs and the time limits that a slow runner puts at risk.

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
