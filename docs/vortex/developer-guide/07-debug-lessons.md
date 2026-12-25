# 7. Debug lessons

[Back to the contents](README.md)

Each lesson below cost the team time. Each has a commit with the evidence.
Read the commit message for the full analysis.

## 7.1 pymavlink DFReader: a type filter stays after the first call

**Symptom.** The Plane test Volz failed on every run with "No CSRV for the
failed aileron" (CI run 48194927554, head `7425cc053e`). The log did
contain CSRV messages.

**Cause.** In pymavlink, `DFReader_binary.skip_to_type()` keeps the type
set of the first filtered `recv_match()` call (in `type_nums`) until a
rewind. Volz first called `recv_match(type=['MSG'])`. The later call
`recv_match(type=['MSG', 'ATT', 'PIDR', 'CSRV'])` thus skipped to the next
MSG and never returned ATT, PIDR or CSRV. The limits of the test were
checked earlier with another log reader, so the trap did not show before CI.

**Fix.** Commit `13262a2d2f`: read every message without a filter, and keep
the types that you need by `get_type()`:

```python
wanted_types = frozenset(['MSG', 'ATT', 'PIDR', 'CSRV'])
while True:
    m = dfreader.recv_match()
    if m is None:
        break
    if m.get_type() not in wanted_types:
        continue
    ...
```

**Rule.** With a DFReader object, use one typed filter at most, or read
without a filter. To change the filter, rewind the reader first. See the
Volz test in `Tools/autotest/arduplane.py`.

The pymavlink source is not in this repository, so this lesson is from the
commit message and the test code.

## 7.2 SITL battery voltage scales the thrust (S-77)

**Symptom.** In a companion SITL run with the SENTINEL parameters
(sitl-20261208T163527Z-102f8e5b), the vehicle had a roll and pitch rate
limit cycle with a saturated mixer, before the descent started.

**Cause.** The generic SITL quad model is 3S: `maxVoltage = 4.2*3` in
`libraries/SITL/SIM_Frame.h`. `SIM_Motor.cpp` calculates
`voltage_scale = voltage / voltage_max`, and `Motor::calc_thrust()`
multiplies the outflow velocity by it. Thrust goes with the square of that
velocity. So `SIM_BATT_VOLTAGE` 25.2 (a 6S pack) on the 3S model gives a
scale of 2.0 and about 4 times the thrust for each command. That is about
4 times the loop gain.

**Fix.** Owner ruling S-77: no SITL run sets `SIM_BATT_VOLTAGE` above the
maximum of the model.

- `VortexAirframeParameters` sets `SIM_BATT_VOLTAGE` 12.6. After it checks
  the real values of the airframe file, it scales `BATT_ARM_VOLT`,
  `BATT_LOW_VOLT`, `BATT_CRT_VOLT`, the BATT2 equivalents, `MOT_BAT_VOLT_MAX`
  and `MOT_BAT_VOLT_MIN` by 12.6/25.2 in SITL only (`b95fe8c52e`). It
  prints each value as "S-77 SITL battery scale 0.500: <name> real <v> V,
  SITL <v> V".
- The script batt_soc.lua counts cells with its parameter BSOC_NCELL
  (default 6). The test sets it to 3 after the reboot that loads the script
  (`35efa3c41e`).

The constants are `VORTEX_SITL_HARDWARE`, `VORTEX_SITL_BATT_SCALE` and
`VORTEX_SITL_BATT_VOLT_PARAMS` in `Tools/autotest/arducopter.py`.

**Rules.**

- A SITL run with real airframe parameters on a frame model that does not
  match the airframe is not evidence of flight behaviour. It is still
  evidence for protocol and message results.
- Until SENTINEL and Ranger have frame models from measured data, SITL
  flight-behaviour results are generic-quad evidence only.
- Check the SITL frame model for each airframe file.

## 7.3 The block logger buffer was limited to 64 kB

**Symptom.** Copter DataFlashErase failed with "Log
(logs/dataflash-log-erase.BIN) has 157 dropped block(s) (DSF.Dp)" (CI run
48194927436, head `7425cc053e`).

**Cause.** At the arm, the start-up writer put about 60 kB (PARM, FMT,
FMTU) into the 64 kB buffer of the block backend in 12.5 ms. Below the
reserve of 1024 bytes, the backend drops messages that are not critical.
The first DSF had `Dp` 157. The block backend limited its buffer to 64 kB,
also when `LOG_FILE_BUFSIZE` asked for more.

**Fix.** Upstream a602d9a75c, taken as `c281920d78` with `git cherry-pick -x`.
In SITL the buffer is now the `LOG_FILE_BUFSIZE` default of 200 kB, so the
start-up burst fits.

**Effect on the aircraft.** None. The Cube Orange+ has no dataflash chip.
It logs to the microSD card through the file backend.

**Rule.** When an autotest reports DSF.Dp above 0, read the first DSF
message and the time of the first drop. A drop at the start of a log points
to the start-up burst, not to the flight.

## 7.4 A test that passes for the wrong reason

**Symptom.** After the SITL HAL fix `17353ecedd`, DataFlashErase failed with
"Expected 3 logs got 1" (8 of 8 attempts).

**Cause.** The old test wrote about 17 MB to the 4 MB simulated chip. It
passed on fleet only because the SITL HAL dropped most log blocks at
speedup 100. With the fix, no block is dropped, the chip fills, and it
holds only the newest log. The block backend is correct (`a54652689b`, port
of upstream d853f1bc27).

**Rules.**

- A fix of the simulation can expose a test that was wrong. Before you
  change flight code, prove where the fault is.
- Run a test at the conditions that showed the fault. Commit `adfe861eb5`
  runs the logging tests at the default speedup 100 again. At speedup 10
  they pass without the HAL fix, so they prove nothing about it.

## 7.5 Use simulation time, not wall-clock time

Many CI races came from waits in wall-clock time. The simulation runs at a
speed that changes with the load of the runner. A wait in wall-clock time
thus has a different length in simulation time on each run.

| Test | Commit | Race and fix |
|---|---|---|
| FRSkyMAVlite | `5c95e378b4` | The helper polled again only after 5 wall seconds. Two such polls used the whole 300 s timeout on a slow runner. Now it polls in sim time (`get_time=self.get_sim_time_cached`) |
| DataFlashErase | `7425cc053e` | `DISARM_DELAY` 1 armed the vehicle for 0.98 s, less than the 1 Hz HEARTBEAT, so the test could see no armed HEARTBEAT. Now: arm, wait 1 s of sim time, disarm with a command |
| WatchdogHome | `ec817c406a` | SITL saves the persistent data every 100 ms of sim time. The test now waits 0.5 s of sim time (five save periods) before the reset |
| ATTITUDE_FAST and others | `17353ecedd` | The SITL logger thread woke at most 1000 times each wall second. At a high speedup it could not drain the log. Upstream ec488ac50e wakes it more often |
| ardupilot_dds_tests | `0b6c1f1bee` | Waits with no limit held the job to the 60-minute limit. Each wait now has a 30 s limit |
| VortexLandDetectorAllPositionModes, VortexGuidedLandHold | step 3 | `DISARM_DELAY` 2 is not longer than ARMING_DELAY_SEC (2 s). In that time the interlock is off, so `AP_MotorsMulticopter` keeps the spool state SHUT_DOWN and the disarm timer runs. A GUIDED takeoff with the stick at zero then disarmed on the ground. The tests now use 5 s |
| VortexModeButtonPreArm | step 3 | The test asked for the pre-arm checks directly after `SIM_RC_FAIL` 1. The RC values stay valid for RC_FS_TIMEOUT (1 s). The test now waits until SYS_STATUS shows the RC receiver as not healthy |
| ParametersMIS_TOTAL | `bd3e44f0a6` | A race against the EKF home set (upstream fix) |

**Rules.**

- In an autotest, measure time with the simulation clock
  (`get_sim_time()` or `get_sim_time_cached()`).
- Give each wait a limit and a clear failure text.
- When a wait depends on a periodic event, wait for more than one period,
  and state the period in the commit message.
- The vehicle forwards the HEARTBEAT of a payload board or a companion to the
  other links, with the system id of the vehicle. So `armed(cached=True)` and
  `mode_is(cached=True)` can read the wrong HEARTBEAT. In a test with a
  second component, keep only the HEARTBEAT with the component id 1
  (`VortexPayloadPlaceRelease`).

**Measure the condition that a test needs.** `VortexLandDetectorUpdraftHold`
passed in the first CI run and failed in the next three. The test needs an
updraft that puts the motors at the lower limit. It calculated the updraft
from one measurement at 18 m/s and did not measure the result. The result was
at the edge: 15.94 m/s gave the signs for 6 s, and 15.88 m/s for 0.3 s. Two
explanations were wrong before that: a hold that is too short, and log
records that the logger dropped. The output "time without each contact sign"
showed the cause. The test now measures the updraft that it uses.

**Keep a margin from an edge, also when you measure.** The same test failed
again with a measured updraft. Its first try was a climb of 0.5 m/s, which is
the edge. The climb at 15.95 m/s was 0.57 m/s, and the test accepted it. In
the next three holds the motors came to the lower limit two times, and in the
LAND part they did not. The test now aims at 0.7 m/s and accepts 0.6 m/s to
0.8 m/s.

A log can also lose a record: the logger drops a record when its buffer is
full, and the vehicle writes LDET only on a change. The two tests that read
LDET run at speedup 8, and they fail when `DSF.Dp` shows a dropped record. Do
the same in each test that uses the absence of a record as evidence.

## 7.6 A real race in the SITL CAN driver

**Symptom.** CANGPSCopterMission failed sometimes with "Arm: GPS 2: not
healthy".

**Cause.** `CANIface::_pollRead()` in `libraries/AP_HAL_SITL/CANSocketIface.cpp`
read a frame before it took the semaphore. Two threads could queue the
frames of one multi-frame transfer out of order. libcanard then dropped
the whole transfer, and every layer below reported itself healthy. The GPS
gaps failed `AP_GPS::is_healthy()`, and the arm check refused correctly.

**Fix.** Upstream b0069a2ae0, taken as `6203daa328`. The commit message
gives the measured counts before and after.

**Rule.** When a check refuses correctly, look for the cause below it. The
refusal was right. The data that it saw was wrong.

## 7.7 A wrong expectation in a test

DynamicNotches compared a double notch with a single notch at the motor
frequency. The double notch has no centre sub-notch
(`libraries/Filter/HarmonicNotchFilter.cpp`), so at the centre it is
shallower than a single notch by design. The calculated gain is -33.1 dB
against -50.0 dB. The check was wrong, not the filter (`6fa2cb7e06`). The
new check compared the transfer gain within 5 Hz of the motor line.

That new check was also wrong. Refer to section 7.17.

**Rule.** Before you call a result a fault, calculate what the code must do.

## 7.8 A background thread in SITL can change timing tests

With the build identity, DynamicNotches failed on every branch that had it.
The SITL image is tens of MB, and its hash took CPU time from the
simulation. The fix is nice 19 on the hash thread (`4d3d415d71`). When you
add a thread that runs in SITL, give it a low priority and watch the timing
tests.

## 7.9 CI compilers are stricter than you expect

The CI builds use `-Werror` ("Enabling -Werror : yes" in the configure step), so a warning stops the build. Recent cases:

| Error | Commit |
|---|---|
| `-Werror=address-of-packed-member` (a pointer into a packed struct) | `c530d1e6bf` |
| clang `-Wunused-const-variable` (a constant used on one board only) | `25b8fd928b` |
| `-Werror=shadow` (F-9b, a name that hides another) | `4f11aaa267` (CI run 48063138646) |

**Rules.**

- Scope a board-specific constant inside the board's `#if`.
- Copy a value out of a packed struct. Do not take its address.
- Do not give a local name that hides a member or an outer name.

A head that does not compile counts as a red first attempt. Read the code
again before you push.

## 7.10 A parameter that does not exist

ArduPilot 4.7 replaced ARMING_CHECK with `ARMING_SKIPCHK`. The F-7 tests
tried to set ARMING_CHECK from the companion. The vehicle answered
PARAM_ERROR (does not exist), with no refusal text, and the fw-e2e scenario
failed with "no answer" (`dd0911d57d`). The firmware was right.

**Rule.** Make sure each parameter name in a test exists in this version.
The docs check does the same for the documents ([chapter 6](06-docs-check.md)).

## 7.11 The fw-e2e job exited 0 when a phase failed

Before F-23, `fw_e2e_job.sh` ended with a `grep` of the exit code files,
so its own exit status was 0 also when a phase failed. For a run of a head
without F-23, read each `<phase>.exit_code` file.

F-23 (`20b8324f80`, in step 1) corrects this. The job now
writes `verdict.json` and `manifest.json`, and its exit status is the
largest phase exit status or the status of the verdict
([chapter 4](04-tests.md)).

**Rule.** The result of a gate run must not depend on a person who reads
files. Make the job give its own verdict and exit status.

## 7.12 A test harness can stall by itself

The early companion flight runs had stall cascades. The cause was in the
harness: an rclpy MultiThreadedExecutor hot loop held the Python GIL. No
firmware fault was found. The harness now uses a single-threaded executor
(`d633617189`) and records each stall in `stalls.log` with the stack of each
thread. A gate run needs an empty `stalls.log`.

Before F-23, the harness wrote `stalls.log` and no program examined it.
Since F-23 (`83bd18ccdb`), each flight has the result
`harness_never_stalled`. It is PASS only when `stalls.log` exists and is
empty ([chapter 4](04-tests.md)).

## 7.13 The vehicle refuses a message rate above 0.8 times the loop rate

**Symptom.** CI run 50296108255 (head `ebdfa1478a`) failed the eight Plane
takeoff tests (TakeoffAuto1-4 and TakeoffTakeoff1-4) with "Expected
MAV_RESULT_ACCEPTED got MAV_RESULT_DENIED". The test asked for
GLOBAL_POSITION_INT at 50 Hz.

**Cause.** `GCS_MAVLINK::set_message_interval()` in
`libraries/GCS_MAVLink/GCS_Common.cpp` refuses an interval when
`GCS_MAVLINK::cap_message_interval()` makes it longer. The interval must be
at least the loop period / 0.8. The default Plane loop is 50 Hz
(SCHEDULER_DEFAULT_LOOP_RATE in `libraries/AP_Scheduler/AP_Scheduler.cpp`),
which is 20000 us. Thus the shortest interval is 25 ms (40 Hz), and 50 Hz
gets DENIED. The vehicle also sends the text "Requested rate for message ID
<n> too fast. Increase SCHED_LOOP_RATE". The comment "50 Hz (Plane's loop
rate)" in `8dcffef76e` was wrong.

**Fix.** `6b0818080d`: the stream is 25 Hz (40 ms). 40 x 800 = 32000 us,
which is not less than 20000 us. The bands do not change.

**Rules.**

- Before you set a message rate in a test, calculate the shortest interval
  of that vehicle: loop period / 0.8. Copter has a 400 Hz default loop.
- Read the result of `set_message_rate_hz()`. A DENIED result is a test
  fault, not a vehicle fault.

## 7.14 The logger rate limit acts on each message type

**Symptom.** CI runs 50284304054 (F-9b `9b4af2b9a4`) and 50284363839 (F-16
`4c3d37c1b1`) failed the Plane test ScriptStats with "Did not see
simple_loop.lua script". The boot log had SCR rows for strings.lua only.

**Cause.** The autotest `default_parameter_list()` in
`Tools/autotest/vehicle_test_suite.py` sets `LOG_DARM_RATEMAX` 5 and
`LOG_FILE_RATEMAX` 10 for every autotest. SCR is a streaming message.
`AP_Logger_RateLimiter` (`libraries/AP_Logger/AP_Logger_Backend.h`) keeps
one last-send time for each message type, not for each source. While
disarmed, one SCR row passes in 200 ms. Two scripts ran every 1000 ms, a few
ms apart, so only the first script in each second got its row. The load
order sets which script is first, so the test failed on some runners only
(`ebdfa1478a`).

**Fix.** ScriptStats sets `LOG_DARM_RATEMAX` 0 and `LOG_FILE_RATEMAX` 0 (no
limit) in its context, before its reboot. Then `context_pop()` sets the
default values again.

**Rule.** A test can count the log rows of one streaming message type from
more than one source. Then it must set the logger rate limit to 0 (no limit),
or count only one source.

## 7.15 Copter does not stream EXTENDED_SYS_STATE by default

**Symptom.** The first CI run of the F-16 branch (50284363942, head
`4c3d37c1b1`) failed both F-16 tests with "Did not get EXTENDED_SYS_STATE
after ... seconds".

**Cause.** ArduCopter has no MSG_EXTENDED_SYS_STATE entry in any default
stream. So the message comes only after a request for its rate. The
upstream test MAVLandedStateTakeoff in `Tools/autotest/arducopter.py` sets
the rate first. The message of `1aa050a69a` calls that test
"ExtendedSysState". The F-16 tests did not set the rate. The land detector
code was correct: the first subtests disarmed by
themselves before the check that failed (`1aa050a69a`).

**Fix.** `1aa050a69a`: each F-16 test sets EXTENDED_SYS_STATE to 10 Hz on
the ground, before its first flight. The reboot at the end of each test
sets the default rate again.

**Rule.** Before a test waits for a message, make sure that the vehicle
streams it. If no default stream has it, set its rate in the test.

## 7.16 A polled value has a sim-time gap that depends on the host

**Symptom.** A docs-books CI run (50284383585) failed TakeoffTakeoff3 with
"Failed to attain Altitude want 41.0, reached 100.041". The aircraft
climbed correctly. The test did not see it.

**Cause.** `get_altitude()` read each sample with `poll_message()`: a
request, its COMMAND_ACK and the reply. At a high speedup, the sim time
between two samples thus depends on the speed of the host. In that run it
was about 1 s. At a climb of about 10 m/s, the samples were 35.47, 46.51
and 55.81 m, so no sample was in the band 40-42 m (`8dcffef76e`).

**Fix.** `8dcffef76e` and `6b0818080d`: `get_altitude()` and
`wait_altitude()` take `poll=False`, which reads the next
GLOBAL_POSITION_INT of the stream. Each test sets the stream rate on the
ground, before the arm, because `set_message_rate_hz()` drops the messages
before its COMMAND_ACK. At 25 Hz the samples are 0.04 s apart, 0.4 m at
10 m/s.

**Rule.** To catch a narrow band, read a stream at a known rate. Do not
poll. Set the rate before the event.

## 7.17 A calculation for one filter does not apply to a cascade

**Symptom.** A CI run (50295020385) failed DynamicNotches with
"Triple-notch worst gain near the motor line was higher than the single
notch's -48.893680dB > -52.632583dB".

**Cause.** The check of `6fa2cb7e06` compared the notch types with a
table for one notch. The test runs notch-per-motor on a quad, so four
notches at almost the same frequency are in cascade. Every type is then
deeper than the PSD floor near the motor line. In five CI runs, all types
were between -48.9 and -54.9 dB, and their order changed from run to run.

**Fix.** `4826bb488b`: the test does not compare the types. Each type must
have a worst gain of -24.9 dB or less. This is the calculated gain of the
shallowest chain: one single notch and the 100 Hz gyro low-pass filter, at
the 1000 Hz SITL gyro rate. The notch centre can be anywhere in the
tracking range that the logs show, from 187 Hz to the top of the window.
A notch that is off leaves the low-pass filter only, about -13 dB, so the
check finds it.

**Rule.** Before you compare two measured values, make sure that the
measurement can show their difference. Look at the values of several runs.
Calculate a limit for the whole chain that the data goes through, at the
real sample rate.

## 7.18 A vehicle event can change a value between two reads

**Symptom.** MISSION_OPTION_CLEAR_MISSION_AT_BOOT failed with "Mission did
not clear after reboot with option set".

**Cause.** The option cleared the mission at boot. Then the EKF set home,
and `AP_Mission::write_home_to_storage()` wrote the home item 0. On a slow
host the download came after the home set and got 1 item (`4c06bb23e7`).
ParametersMIS_TOTAL had the same cause (`bd3e44f0a6`).

**Rule.** When a test reads a value after a boot, find the events that
can change it. The home set changes the mission count.

## 7.19 A wait must match what the vehicle does

**Symptom.** VortexLandDetectorNoFalseGroundContact failed with "Failed to
attain Altitude want 30.0, reached 4.62", and the vehicle hit the ground.

**Cause.** After a descent, the test put the stick at the centre and
waited for 15-45 m. In LOITER the stick at the centre holds the altitude,
so the vehicle stayed at 4.6 m. The test cleanup then did a forced disarm
at 4.6 m, and the vehicle fell. The F-16 relax did not act: LDET bit 11
was not set (`4ae4de9682`).

**Rule.** Before a wait, make sure that a command moves the vehicle to
the value. Read the ARM record to find who disarmed.

## 7.20 A check of one axis must not contain the error of a different axis

**Symptom.** The upstream Blimp test FlyManual failed on its first attempt
on fleet `9e8e22ea3a` (CI run 50326409268): "Failed to attain Distance want
0.0, reached 0.6378594317912241", in the last wait of the right leg. Other
runs of the same code were green.

**Cause.** The simulated blimp (`libraries/SITL/SIM_Blimp.cpp`) has only
quadratic drag: the force is 0.05 x speed squared, on a mass of 0.07 kg.
Thus a coast never ends. The right leg started while the coast of the
forward leg still moved the blimp north. The checks of the right leg used
the 2D distance to fixed points, with a limit of 0.5 m. Thus they contained
the north error: 0.43 m in a green run and 0.64 m in the red run. The yaw
of the blimp in the coast was different in each run.

**First fix, which failed.** `ae87d866ed` (F-17): after the forward leg
the test selects RTL and waits at the start point for a ground speed of
0.03 m/s or less. Then it selects MANUAL again and makes the two points of
the right leg from the heading at that time. Its bound assumed a heading
change of about 2 degrees in the leg. On AWS, 1 of 20 flights failed at the
4 m point: "reached 0.554". The simulator truth of the other 19 flights
showed a yaw change of -29 to +32 degrees in the leg.

**Second cause.** The right stick moves only the left fin of the model
(`Blimp/Fins.cpp`), and that fin also gives a yaw moment
(`SIM_Blimp.cpp`). MANUAL holds no heading. The stick acts in the body
frame, so the track to a fixed point 4 m away is not a straight line.

**Fix.** `9c6f2106b5` (F-17): the 2 m point stays a fixed point to the
right of the start heading, with the upstream limit of 0.5 m. After the
stick release there is no thrust, and the drag acts along the earth-frame
velocity, so the coast is a straight line. The 4 m point goes on the course
of the coast, measured 1 s to 2 s after the release. The time limit of the
4 m point is 15 s, as upstream. No limit is wider. Proof on AWS: 20 of 20
flights passed (job fwe2e-f17v2-20runs-20261221T103330Z). The cross error
was -0.248 to +0.065 m at the 2 m point and -0.073 to -0.029 m at the 4 m
point. The 4 m pass came 5.2 to 6.8 s after the start of its wait.

**Rule.** Start each leg of a test from rest, or make its check from the
state at the start of the leg. Find the drag model and the control model
of the simulated vehicle before you write a bound. Ask for simulator truth
numbers before a bound goes into a test. A green run with a margin of
0.07 m is a warning, not a pass with margin.

## 7.21 Read the runs of a commit, not the runs of a branch

**Symptom.** The gate record of 2026-12-18 called the gate of fleet
`9e8e22ea3a` met. After fleet moved, the coordinator found a red first
attempt on that commit: `test blimp` run 50326409268.

**Cause.** The record read only the runs of the rc branch push and of one
other head. The push of the same commit to `vortex/fleet-4.7` started all
the workflows again, on the same commit. One of these runs was red. A list
of runs by branch does not show the runs of other branches and events.

**Fix.** The gate rule of 2026-12-18 and the gate record tool of F-23
([chapter 5](05-change-workflow.md)): every run on the gated commit
counts, on all branches and for all events. The tool selects the runs by
commit.

**Rule.** List the runs by commit, never by branch. Make the record again
after each push of the same commit. Let a tool make the record.

## 7.22 The control status is a state, not an answer

**Symptom.** The AWS run of `60a6669790` failed 32 companion results on
Copter and Rover. Examples: "GUIDED from the companion in a failsafe gave the
result 2, expected 5" and "the hold gave the reason 7, expected
SETPOINT_TIMEOUT".

**Cause.** The vehicle sends the control status each 200 ms, and at once only
when the control state changes. A refusal does not change that state. The
scenarios read the status directly after an answer or a text on a different
link, and got the status from before the event. In each failure of a hold,
`setpoint_age_ms` was between 307 and 517 ms, with a time limit of 500 ms. In
the failsafe flight the stream of the companion also continued, and its
result NOT_READY replaced the DENIED of the mode service.

**One real fault was in the same run.** The scenario
`cable_unplugged_in_flight_and_plugged_back` gave the reason
SETPOINT_TIMEOUT after the link came back. The companion stopped its stream
before the repair of the link. So the vehicle accepted a setpoint from before
the loss. `AP_DDS_Entity_Gate` corrects it.

**Rule.** Before you call a wrong value a race, find the time of the value.
If the age of the status does not explain it, the vehicle can be wrong.

## 7.23 A ping does not prove that a stream operates

**Symptom.** In the first GitHub run of the companion flights,
`short_link_loss_bounds_an_old_setpoint` had no control status in the 8 s
after a link loss of 0.9 s. The services gave no answer for the rest of the
flight. No text showed a loss of the link.

**Cause.** The reliable output stream of the vehicle has a window of 8
messages. At 165 topic messages in 1 s the window is full in
approximately 0.1 s, and the loss took all of them. The agent answers only a message or a
heartbeat of the stream, so it said nothing. The client library must send
the heartbeat, but `uxr_update_output_stream_heartbeat_timestamp()` moves
its time 200 ms ahead in each call. The DDS thread calls it each 2 to 3 ms, so
the heartbeat never went out. The pings do not use the stream, and they held the
session open. The library of eProsima has the correction. The pinned ArduPilot
fork of the library (`9717530442`) does not.

**Fix.** `AP_DDS_Stream_Watch` in the DDS client. After 200 ms with no
progress it makes the library send the heartbeat. After 10 requests with no
answer the link is lost, as with the pings.

**Rule.** Prove a link with the data that it must carry. A loss longer than
the time limit of a session hides this fault, because a new session starts.
So test a loss below each time limit also.

## 7.24 A test before changed the simulated rangefinder

**Symptom.** `VortexLandDetectorEndOfDemand` failed in the full list with "LDET
flags 0x0003 at the landing: want a ground reading".

**Two causes in the test.** The first one stopped the ground reading. The
second one hid the signs of the landing.

1. The simulated rangefinder uses the terrain data if the vehicle has it. A test
   before (`MaxAltFence`) loaded it. The terrain data has steps of 1 m, and at
   home its height is 583.54 m. The vehicle stands at 584.1 m, so the
   rangefinder shows 0.56 m on the ground. This is more than
   `RNGFND1_GNDCLR` plus 0.25 m, and the vehicle correctly refuses the ground
   reading. With no terrain data the reading is 0 m to 0.1 m. The two numbers
   come from a calculation with the elevation file, and not from a log.
2. The vehicle writes LDET one time in 20 ms at most. The loop of the landing
   can have no record. The next loop has only LANDED and LANDED_MAYBE, because
   the signs are not calculated after the landing.

**Fix.** The test sets `SIM_TERRAIN` to 0, and it examines the reading before the
takeoff. It uses the last LDET record before the event LAND_COMPLETE.

**Rule.** Prove first that the sensor of a test shows the correct value. A test
that is green alone can be red after a different test.

## 7.25 The motor vibration of SITL is a constant error on the ground

**Symptom.** A touchdown with `SIM_VIB_MOT_MAX` 350, `SIM_ACC1_RND` 3 and
`SIM_GYR1_RND` 10 had no landing in 20 s. The texts were "EKF3 lane switch 1", "GPS
Glitch or Compass error", "EKF variance" and "Vibration compensation ON". The
vehicle left the ground again, and it hit the ground a second time.

**Cause.** The simulator adds one sine for each motor to the IMU, with the
frequency of the motor. With the motors at the lower limit this frequency is 0, so
each sine stops at its present value. The noise stays on, because the output of the
motors (0.15) is more than `SIM_INS_THR_MIN` (0.1). So the IMU has a constant error.
In a calculation it is 4 m/s/s (RMS) and 12 m/s/s at most on each axis, and 2 deg/s for
the gyros. No real vibration does this.

**Fix.** Use `SIM_VIB_FREQ_X`, `_Y` and `_Z` for a vibration on the ground. Their
frequency does not depend on the motors.

**Rule.** Read the texts of the EKF before you examine the land detector.
