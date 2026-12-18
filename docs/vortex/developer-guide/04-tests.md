# 4. Tests

[Back to the contents](README.md)

> **CAUTION:** Only GitHub CI and the vortex-sim AWS account give test
> evidence for the merge gate. A local result is not evidence. Do not build or
> test on the owner's PC (decision M-50). The commands in this chapter show
> what CI and the AWS job run.

## 4.1 The test layers

| Layer | What | Where it runs | Gate weight |
|---|---|---|---|
| Unit tests (GTest) | `AP_ExternalControl`, `AP_DDS` frames, SHA-256 | GitHub CI, `test unit tests and sitl building` | Merge gate (CI) |
| SITL autotests | Upstream tests and the Vortex autotests | GitHub CI, `test copter`, `test plane`, others | Merge gate (CI) |
| ROS 2 DDS tests | `ardupilot_dds_tests` | GitHub CI, `colcon build/test` | Merge gate (CI) |
| Image checks | Cube image fits, no failure creation, byte-identical after SITL-only changes | GitHub CI, `test dds` (`cube`), `vortex sim-only check` | Merge gate (CI) |
| Docs check | Each book page against the code | GitHub CI, `vortex docs check` | Merge gate (CI) |
| Companion flights (fw-e2e) | The end-to-end flights over UDP, serial and PPP | vortex-sim AWS account | Merge gate for flight code |
| Item tests | The tests that the item gate names | GitHub CI or AWS | Merge gate for the item |
| Bench and flight | Props-off bench, flight card | Hardware | Release, not merge |

## 4.2 The Vortex autotests

These are all the tests with a name that starts with "Vortex" in
`Tools/autotest`. The docs check requires that each name in this list is a
real test.

| Test | Defined in | Runs for | What it proves |
|---|---|---|---|
| `VortexAirframeParameters` | `arducopter.py` | Copter | F-8: an airframe parameter file loads with no unknown or refused parameter, pins the identity and the script checksum, passes pre-arm with signing, and arms and disarms with the sticks under the cloud lock |
| `VortexCloudArmAuthRestartInFlight` | `arducopter.py` | Copter | A restart of the arm-auth script in flight clears `VDCA_ENABLE` and does not affect the flight |
| `VortexCompanionFenceMask` | `arducopter.py` | Copter | F-13: VX_FENCE reaches only the companion's link, at 1 Hz in each state and within 1 s of a change, with sends at least 100 ms apart |
| `VortexCompanionCrashEvent` | `arducopter.py` | Copter | F-13: a crash-check disarm gives one VX_CRASH event (cause 1, count 1) three times at 1 Hz, then every 10 s, only on the companion's link. No event with the crash check off. It proves the emission only, not the crash detection |
| `VortexCompanionParachuteEvent` | `arducopter.py` | Copter | F-13: a parachute release gives cause 2, count 1. A later crash-check disarm in the same boot gives cause 1, count 2 |
| `VortexLandDetectorGroundWindup` | `arducopter.py` | Copter | F-16: after a fast touchdown while the vehicle moves, the land detector detects the landing in LOITER, POSHOLD and LAND, and the vehicle disarms by itself. The stick disarm and the forced disarm also stop it |
| `VortexLandDetectorNoFalseGroundContact` | `arducopter.py` | Copter | F-16: the ground-contact relax does not act in the air in four cases with the motors near the lower limit. No GROUND_CONTACT_MAYBE above 2 m |
| `VortexBaroLateCalibration` | `arduplane.py` | Plane | F-14: a baro with no data at boot is calibrated later, only while disarmed. A baro that is never healthy still blocks arming |
| `VortexPlaneNavGuided` | `arduplane.py` | Plane | F-10: companion segments in AUTO |
| `VortexQuadPlaneNavGuided` | `quadplane.py` | QuadPlane | F-10: segments in hover, no transition in a segment |
| `VortexSimJSONRpmAndMag` | `vehicle_test_suite.py` | Copter | F-6: JSON motor rpm and the external magnetic field |
| `VortexSimImuSaturation` | `vehicle_test_suite.py` | Copter | F-6: IMU saturation per instance, and the clip count |
| `VortexSimGpsFixType` | `vehicle_test_suite.py` | Copter | F-6: the simulated GPS fix type |
| `VortexSigningExemption` | `vehicle_test_suite.py` | Copter | F-5: only the declared ports may accept unsigned MAVLink. A wrong exemption fails pre-arm, forced arming too |
| `VortexCompanionLinkRestricted` | `vehicle_test_suite.py` | Copter | F-7: the companion boundary over MAVLink |
| `VortexSignedOverRadioBridge` | `vehicle_test_suite.py` | Copter (speedup 1) | F-7: signed MAVLink through a transparent radio at 57600 baud, with lost chunks |
| `VortexCloudArmAuth` | `vehicle_test_suite.py` | Copter, Plane, QuadPlane | A cloud launch arms only after a valid 3001 from a signed link |
| `VortexCompanionIsNeverRCInput` | `vehicle_test_suite.py` | Copter | S-64: RC_CHANNELS_OVERRIDE and MANUAL_CONTROL from the companion are refused |
| `VortexPayloadPort` | `vehicle_test_suite.py` | Copter | F-9: the source check and the rules for forwarded frames of the payload port |
| `VortexPayloadPortSigning` | `vehicle_test_suite.py` | Copter | F-9 with signing, and the S-59 emergency functions |
| `VortexPayloadGripper` | `vehicle_test_suite.py` | Copter | F-9: one DO_GRIPPER for each command, never by itself |
| `VortexPayloadGripperLua` | `vehicle_test_suite.py` | Copter | F-9: a script release reaches the board one time |
| `VortexPayloadSignedForward` | `vehicle_test_suite.py` | Copter | F-9: the board's forwarded frames are signed again for a signed station |
| `VortexPayloadGripperAcks` | `vehicle_test_suite.py` | Copter | F-9: the long-running DO_GRIPPER and its COMMAND_ACK results |
| `VortexPayloadGripperResults` | `vehicle_test_suite.py` | Copter | F-9: the no-link, link-busy and replaced results. F-9b: the pairing of each board answer with its command, in the answer orders (a) to (e) |
| `VortexCloudArmAuthPilotOnly` | `vehicle_test_suite.py` | Copter, Plane | Only the physical receiver outranks the cloud lock |
| `VortexCloudArmAuthChecksum` | `vehicle_test_suite.py` | Copter, Plane | An extra SD script fails pre-arm when the checksums are pinned |
| `VortexCloudArmAuthFailOpen` | `vehicle_test_suite.py` | Copter, Plane | A script that cannot start does not affect arming |
| `VortexCloudArmAuthPilotScope` | `vehicle_test_suite.py` | Copter, Plane | The sticks skip only the cloud lock |

The test groups: the Copter tests are in `tests2b` of `arducopter.py` (CI
job `sitltest-copter-tests2b`). The Plane tests are in `tests1b` of
`arduplane.py` (CI job `sitltest-plane-tests1b`). The QuadPlane tests are
in `quadplane.py` (CI job `sitltest-quadplane`).

Other tests that the Vortex work added or changed, without the "Vortex" name:

| Test | File | Purpose |
|---|---|---|
| BuildIdentity | `arducopter.py` | F-3: `@SYS/build.json` against the binary |
| TestLogDownloadOldestRemoved | `vehicle_test_suite.py` (QuadPlane) | F-14: the log list after the oldest logs are removed, and after an erase |
| QAUTOTUNEYawRepoint | `quadplane.py` | F-14: the upstream AutoTune fixes |
| VectorNavEAHRSInvalidData | `arduplane.py` | F-14: the VectorNav driver rejects invalid frames |
| AeronEAHRSInvalidData | `arduplane.py` (group `tests1b`) | F-12: the Aeron driver drops frames with a correct checksum and an invalid value. It fails with a floating point exception without the fix |
| ScriptStats | `arduplane.py` | Upstream test. The test fix `ebdfa1478a` sets `LOG_DARM_RATEMAX` 0 and `LOG_FILE_RATEMAX` 0 ([chapter 7](07-debug-lessons.md)) |
| TakeoffAuto1 to TakeoffAuto4, TakeoffTakeoff1 to TakeoffTakeoff4 | `arduplane.py` | Upstream tests. The test fixes `8dcffef76e` and `6b0818080d` read the altitude bands from a 25 Hz GLOBAL_POSITION_INT stream ([chapter 7](07-debug-lessons.md)) |

### `VortexAirframeParameters` needs inputs

In GitHub CI this test only prints that `VORTEX_AIRFRAME_PARM` is not set,
and passes. The airframe files are not in this repository. The fw-e2e
airframe job on AWS sets these environment variables:

| Variable | Description |
|---|---|
| `VORTEX_AIRFRAME_PARM` | The airframe parameter file |
| `VORTEX_AIRFRAME_SCRIPTS` | The SD card scripts, separated by commas (may be empty) |
| `VORTEX_ADMITTED_SYSID` | The `MAV_SYSID` of the airframe's admission record |
| `VORTEX_RC_ESTOP` | The RC emergency-stop policy (S-59): "switch" (default) or "none" |
| `VORTEX_GRIPPER_RC_RULING` | The owner ruling that permits an RC gripper switch, if one exists |

The test checks `MAV_GCS_SYSID` 255, the admitted `MAV_SYSID`,
`SCR_LD_CHECKSUM` against the script set, `SCR_RUN_CHECKSUM` -1, the S-59
policy, `ARMING_RUDDER`, and the gripper rules ([section 3.5](03-5-payload-and-gripper.md)).
It then flies the vehicle in SITL with the SITL hardware replacements and
the S-77 battery scale ([chapter 7](07-debug-lessons.md)).

### How CI runs an autotest

```bash
Tools/autotest/autotest.py build.Copter test.Copter.VortexCompanionLinkRestricted
Tools/autotest/autotest.py build.Plane test.Plane.VortexPlaneNavGuided
Tools/autotest/autotest.py build.Plane test.QuadPlane.VortexQuadPlaneNavGuided
```

To run one test on CI, trigger the workflow on your topic branch. To run one
test on AWS, ask the vortex-sim session for an autotest job on your head.

## 4.3 Unit tests

| Test file | Workflow |
|---|---|
| `libraries/AP_ExternalControl/tests/test_authority.cpp` | `test unit tests and sitl building` |
| `libraries/AP_DDS/tests/test_ap_dds_frames.cpp` | `test unit tests and sitl building` (on every board, DDS or not) |
| `libraries/AP_BuildIdentity/tests/test_sha256.cpp` | `test unit tests and sitl building` |
| `libraries/AP_BuildIdentity/tests/test_sha256_differential.cpp` | `test unit tests and sitl building` |

## 4.4 ROS 2 tests

The `colcon build/test` workflow builds the ROS 2 workspace from
`Tools/ros2/ros2.repos` and runs `ardupilot_dds_tests`. Each test has 300 s.
The test step has 20 minutes. See [section 3.8](03-8-ros2-packages.md).

## 4.5 The fw-e2e job on AWS

The vortex-sim session runs
`Tools/ros2/companion_control_tests/aws/fw_e2e_job.sh` on the vortex-sim AWS
account. It is the end-to-end gate for flight code.

| Phase | Flights |
|---|---|
| companion | `copter`, `copter_implicit`, `rover`, `quadplane`, `quadplane_fw`, `copter_serial`, `rover_serial` |
| ppp | `copter_ppp`, `rover_ppp`, `quadplane_ppp` (DDS and MAVLink on one PPP link; needs root and a separate PPP build) |
| vdca | The Copter scenarios with `vortex_cloud_arm_auth.lua` installed and `VDCA_ENABLE` 0 (`aws/vdca_flight.py`) |

Inputs, as environment variables: `RESULTS` (default `/results`), `WS`
(default `/ws`), `AP`, PPP_BUILD (default `/opt/build_ppp`) and `PHASES`
(default "companion ppp vdca"). The job sources ROS 2 Jazzy.

Outputs, in `$RESULTS`:

| File | Contents |
|---|---|
| `environment.txt` | Date, fork commit with `git describe --dirty`, host, CPU count, phases |
| `<phase>.exit_code` | The exit status of each phase |
| `job.err` | The last command at any exit of the job |
| `<phase>/<flight>/` | `flight.csv`, `statustext.log`, `sitl.log`, `agent.log`, `pppd.log`, the dataflash log, `stalls.log`, `link_budget.json` (PPP) |
| `<phase>/results.json` | The result of every scenario |

> **CAUTION:** The exit status of `fw_e2e_job.sh` does not show a phase
> failure. Its last command is a `grep` of the exit code files. Read each
> `<phase>.exit_code` file. The vortex-sim job makers read them (vortex-sim
> fix 1431a5f).

A gate run is green only when all these are true:

- the image is built from the head as it is, with no overlay;
- every scenario of every phase passes;
- every `stalls.log` is empty;
- the head of the run is the merge head (for a merge gate).

The coordination log gives each run an id, for example
fwe2e-cand-item-20261208T043130Z (suite 224/224). Write that id in the
merge commit message.

The vortex-sim session also runs item jobs on AWS: the airframe job
(`VortexAirframeParameters` with the inputs above), item autotests, and
STM32 host checks for the payload board. Their scripts are in vortex-sim,
not here.

## 4.6 The GitHub workflows

| Workflow (name) | File | Why it matters to Vortex |
|---|---|---|
| test copter | `test_sitl_copter.yml` | Most Vortex autotests (`sitltest-copter-tests2b`) |
| test plane | `test_sitl_plane.yml` | Plane and QuadPlane Vortex tests, F-14 tests |
| test rover, test sub, test blimp, test tracker | `test_sitl_rover.yml`, `test_sitl_sub.yml`, `test_sitl_blimp.yml`, `test_sitl_tracker.yml` | Upstream tests on the shared code |
| test ap_periph | `test_sitl_periph.yml` | DroneCAN and AP_Periph. CANGPSCopterMission found the SITL CAN race |
| test unit tests and sitl building | `test_unit_tests.yml` | Unit tests, SITL builds |
| test dds | `test_dds.yml` | DDS builds. The Vortex `cube` job builds and keeps the flown image |
| colcon build/test | `colcon.yml` | ROS 2 DDS tests, with Vortex time limits |
| test chibios | `test_chibios.yml` | Flight controller builds |
| test scripting | `test_scripting.yml` | Lua checks |
| test scripts | `test_scripts.yml` | Python checks of `Tools` |
| test size | `test_size.yml` | Image size |
| vortex docs check | `vortex_docs.yml` | The docs check ([chapter 6](06-docs-check.md)). Each push to `vortex/**` and each pull request |
| vortex sim-only check | `vortex_sim_only.yml` | The flown image is byte-identical after SITL-only changes, and a one-byte flight code change is caught |

The workflow files are in [.github/workflows](../../../.github/workflows).
Many workflows have path filters. A push that changes only some paths
starts only some workflows.

### `vortex sim-only check`

`Tools/scripts/vortex_check_sim_only.sh` builds Cube Orange+ Copter twice
from the same commit with `--consistent-builds`: once as it is, and once
with the SITL-only paths put back to the merge base with
`origin/vortex/fleet-4.7`. The two images must be identical. Exit status 0:
identical. 1: different. 2: the check could not run.

The workflow then makes a one-byte change in `AP_Arming.cpp`, gives it to
the script as if it were SITL-only (the variable EXTRA_SIM_ONLY), and requires exit
status 1. This proves that the check catches a change.

The workflow starts on changes to `libraries/SITL`,
`AP_InertialSensor_SITL.*`, the script and the workflow itself.

## 4.7 How to read a CI failure

1. Open the failed job and read its log. Find the first failure, not the
   last. For an autotest, search for the text "FAILED:". That line gives
   the test name, the failure text and the path of the test log.
2. Record the run id, the job name, the head commit and the attempt number.
   Only the first attempt on a head counts ([chapter 5](05-change-workflow.md)).
3. Download the artifacts. A failed SITL job keeps `fail-<config>` for
   14 days. Each SITL job keeps `BIN-<config>` (the `.BIN` logs) for 7 days.

```bash
gh run view <run id> -R Vortex-Autonomous-Systems/ardupilot --log-failed
gh run download <run id> -R Vortex-Autonomous-Systems/ardupilot -n fail-sitltest-copter-tests2b
```

| In `fail-<config>` | Contents |
|---|---|
| `buildlogs` | The autotest logs: the test log and the telemetry log (tlog) of each test |
| `logs` | The onboard `.BIN` dataflash logs |
| `ap-*.core`, `core.*`, `dumpstack.sh_*`, `dumpcore.sh_*` | Core files and stack dumps after a crash |

4. Read the `.BIN` log. Look at these messages first:

| Message | Fields | Use |
|---|---|---|
| MSG | `Message` | The text messages, in time order |
| DSF | `Dp` (dropped), `Blk`, `Bytes`, `FMn`, `FMx`, `FAv` | Logger health. `Dp` above 0 means that the logger dropped messages |
| VBLD | `Src`, `Dirty`, `HSt`, `Img` | Which build wrote the log |
| EV, ERR | | Events and subsystem errors |

The autotest fails a log with dropped blocks with a text like "Log (...) has
157 dropped block(s) (DSF.Dp)".

Use pymavlink to read the log. Read without a type filter and select by
`get_type()` ([chapter 7](07-debug-lessons.md)):

```python
from pymavlink import DFReader
log = DFReader.DFReader_binary("00000001.BIN")
while True:
    m = log.recv_match()
    if m is None:
        break
    if m.get_type() == "DSF" and m.Dp > 0:
        print(m.TimeUS, "dropped", m.Dp)
    elif m.get_type() == "MSG":
        print(m.TimeUS, m.Message)
```

5. Decide if the cause is in the vehicle code, the test, the simulation or
   the runner. Write the evidence in the commit message: the run id, the
   failure text, what the log shows and why.

### Known upstream runner failures

The owner accepted a list of upstream failures on 2026-12-08 (in
`COORDINATION.md` of vortex-sim). A first-attempt failure in that list,
with the same error text, does not block a merge. Any other failure blocks
it. Each row needs evidence that the test fails in the same way on a head
without the Vortex change.

For a runner disk or file fault ("file truncated", an I/O error), the owner
rule is: it is accepted only when the change does not touch the damaged file
and a clean AWS build of the same head runs the unit tests green.

F-14 must fix the root cause of each failure that occurs again and again. Each row of the list
is then marked "fixed by <sha>".
