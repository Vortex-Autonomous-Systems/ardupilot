# 4. Tests

[Back to the contents](README.md)

> **CAUTION:** Only GitHub CI and the vortex-sim AWS account give test
> evidence for the merge gate. A local result is not evidence. Do not build or
> test on the owner's PC (decision M-50). The commands in this chapter show
> what CI and the AWS job run.

> **CAUTION:** The rules of 2026-12-23 (R1 to R7) are in the fleet since
> `0ecdbdd169` (gate GREEN, 2026-12-24). A green gate is a proof in
> simulation. No aircraft flew this firmware. This page does not give a gate
> result: the gate record of a commit gives it. The rule for each change is in [section 4.9](#49-a-test-for-each-rule-r7).

## 4.1 The test layers

| Layer | What | Where it runs | Gate weight |
|---|---|---|---|
| Unit tests (GTest) | The access model, the companion rules, mission upload, scripts, storage copy, gripper, baro, land detector, SHA-256 | GitHub CI, `test unit tests and sitl building` and `vortex gtest sanitizers` | Merge gate (CI) |
| Static analysis | gcc warnings, clang-tidy and cppcheck on the Vortex code | GitHub CI, `vortex static analysis` | Merge gate (CI) |
| Mutation check | One wrong rule at a time must make a GTest fail | GitHub CI, `vortex mutation check` | Merge gate (CI) |
| SITL autotests | Upstream tests and the Vortex autotests | GitHub CI, `test copter`, `test plane`, others. The Vortex autotests that need DDS: `test dds` (the five `sitltest-*` jobs) | Merge gate (CI) |
| ROS 2 DDS tests | `ardupilot_dds_tests` | GitHub CI, `colcon build/test` | Merge gate (CI) |
| Image checks | Cube image fits, no failure creation, byte-identical after SITL-only changes | GitHub CI, `test dds` (`cube`), `vortex sim-only check` | Merge gate (CI) |
| Release image | Two builds of the Cube Orange+ image in a pinned container, with a byte compare (F-23, S-83) | GitHub CI, `vortex release image` | Merge gate (CI) |
| Docs check | Each book page against the code | GitHub CI, `vortex docs check` | Merge gate (CI) |
| Companion flights in CI | The same 12 end-to-end flights as fw-e2e, on each push | GitHub CI, `vortex companion flights` | Merge gate (CI) |
| Companion flights (fw-e2e) | The end-to-end flights over UDP, serial and PPP | vortex-sim AWS account | Merge gate for flight code |
| Item tests | The tests that the item gate names | GitHub CI or AWS | Merge gate for the item |
| Gate record | The verdict from every run on the gated commit and from the AWS record (F-23) | `Tools/scripts/vortex_fleet_gate.py` ([chapter 5](05-change-workflow.md)) | The merge gate |
| SIL fault tests, HIL, bench and flight | The end-to-end SIL test with faults, HIL, the props-off bench, the flight card | Simulation and hardware | Release, not merge. These gates do not exist yet |

A green merge gate is not a release. The SITL flight results are evidence
for a generic quad only (S-77).

## 4.2 The Vortex autotests

The tests of the access model and of two faults are in
[their own table](#tests-of-the-access-model-and-of-two-faults). The gate
record of a commit gives their result. The rules are in the fleet since
`0ecdbdd169` (gate GREEN, 2026-12-24).

These are all the tests with a name that starts with "Vortex" in
`Tools/autotest`. The docs check requires that each name in this list is a
real test.

| Test | Defined in | Runs for | What it proves |
|---|---|---|---|
| `VortexAirframeParameters` | `arducopter.py` | Copter | F-8: an airframe parameter file loads with no unknown or refused parameter, pins the identity and the script checksum, passes pre-arm with signing, and arms and disarms with the sticks under signing. F-26: it reads the parameters that a script makes after the scripts loaded |
| `VortexCompanionFenceMask` | `arducopter.py` | Copter | F-13: VX_FENCE reaches only the companion's link, at 1 Hz in each state and within 1 s of a change, with sends at least 100 ms apart. F-18 (S-114): each change of the companion's port or bit 14 has a reboot after it |
| `VortexCompanionCrashEvent` | `arducopter.py` | Copter | F-13: a crash-check disarm gives one VX_CRASH event (cause 1, count 1) three times at 1 Hz, then every 10 s, only on the companion's link. No event with the crash check off. It proves the emission only, not the crash detection |
| `VortexCompanionParachuteEvent` | `arducopter.py` | Copter | F-13: a parachute release gives cause 2, count 1. A later crash-check disarm in the same boot gives cause 1, count 2 |
| `VortexCompanionParachuteTwoReleases` | `arducopter.py` | Copter | F-26 D (EV-1): two release calls at once give one VX_CRASH event; a release after the first one ended gives cause 2, count 2 |
| `VortexPlaneCrashEvent` | `arduplane.py` | Plane | F-26 E (EV-2): with `CRASH_DETECT` 0 no event; with `CRASH_DETECT` 1 one event with cause 1 after "Crash detected". The trigger is a glide to the ground with `THR_MAX` 0. It does not cover QuadPlane |
| `VortexModeButtonPreArm` | `arducopter.py` | Copter | F-26 A (S-93): a mode button that is high fails pre-arm with the channel name and refuses the arm. The middle and low positions arm. With no RC input only the failsafe text comes. It does not reach the RC-valid guard alone, because the radio failsafe check fails first |
| `VortexLandDetectorGroundWindup` | `arducopter.py` | Copter | F-16: after a fast touchdown while the vehicle moves, the land detector detects the landing in LOITER, POSHOLD and LAND, and the vehicle disarms by itself. The stick disarm and the forced disarm also stop it |
| `VortexLandDetectorNoFalseGroundContact` | `arducopter.py` | Copter | F-16: the ground-contact relax does not act in the air in four cases with the motors near the lower limit. No GROUND_CONTACT_MAYBE above 2 m |
| `VortexLandDetectorAllPositionModes` | `arducopter.py` | Copter | F-20: after a touchdown while the horizontal target moves away, the land detector detects the landing and the vehicle disarms, in GUIDED (velocity target, position target below the ground), CIRCLE, RTL and AUTO (a waypoint below the ground) |
| `VortexLandDetectorUpdraftHold` | `arducopter.py` | Copter | F-20: a vehicle that holds its altitude in an updraft that puts the motors at the lower limit gives no GROUND_CONTACT_MAYBE above 2 m, in LOITER, GUIDED and LAND. The log proves that the other signs were true |
| `VortexLandDetectorUpdraftLong` | `arducopter.py` | Copter, T1d | Holds of 60 s in an updraft that puts the motors at the lower limit, in GUIDED, LOITER, BRAKE, AUTO and RTL: no landing above 2 m, and no ground hit after the updraft. The vehicle demands no descent in these holds |
| `VortexLandDetectorSecondUpdraft` | `arducopter.py` | Copter, T1d | GUIDED after the takeoff, two types of a GUIDED position target, RTL at its final height, and FOLLOW. An updraft lifts the vehicle, and a second updraft stops its descent to the held height for 25 s, with the motors at the lower limit: no landing. The log must show all signs of a landing and the demanded descent together for 2 s or more |
| `VortexLandDetectorUsualLanding` | `arducopter.py` | Copter, T1d | LAND, RTL, AUTO, GUIDED, LOITER and ALT_HOLD go down to land: each landing comes less than 5 s after the touchdown, with a demand |
| `VortexGuidedTakeoffState` | `arducopter.py` | Copter, T1d | A change from GUIDED to FOLLOW in the climb of a takeoff gives IN_AIR in 3 s, and so does the change back: GUIDED then holds the height, and the takeoff does not continue. GUIDED_NOGPS climbs with an attitude target after a takeoff command, and it gives IN_AIR |
| `VortexLandDetectorEndOfDemand` | `arducopter.py` | Copter, T1d | Touchdowns at which the descent demand ends, without and with a rangefinder. A touchdown with no demand gives a slow landing |
| `VortexLandDetectorConstantRangefinder` | `arducopter.py` | Copter, T1d | A rangefinder with a constant low reading gives no landing in an updraft. A hold that starts at 1.5 m with a correct rangefinder gives no ground reading |
| `VortexLandDetectorGroundHeight` | `arducopter.py` | Copter, T1d | Landings in GUIDED on ground that is higher and lower than home. The vehicle holds a target above the lower ground, with no updraft |
| `VortexGuidedLandHold` | `arducopter.py` | Copter | F-20 (S-82): the armed time of `GUID_LAND_HOLD` after a touchdown in GUIDED, a new takeoff in this time, the disarm at its end, a mode change and a disarm command in this time, and the default 0 |
| `VortexBaroLateCalibration` | `arduplane.py` | Plane | F-14: a baro with no data at boot is calibrated later, only while disarmed. A baro that is never healthy still blocks arming |
| `VortexBaroLateCalibrationSpread` | `arduplane.py` | Plane | F-26 B (BARO-1): noise of 50 m (`SIM_BAR2_RND`) keeps the late calibration away for 15 s. After the noise goes, the calibration comes at least 2 s later, one time. It does not prove the minimum of 8 samples, or the restart on a sample that is not healthy |
| `VortexPlaneNavGuided` | `arduplane.py` | Plane | F-10: companion segments in AUTO |
| `VortexQuadPlaneNavGuided` | `quadplane.py` | QuadPlane | F-10: segments in hover, no transition in a segment |
| `VortexSimJSONRpmAndMag` | `vehicle_test_suite.py` | Copter | F-6: JSON motor rpm and the external magnetic field |
| `VortexSimImuSaturation` | `vehicle_test_suite.py` | Copter | F-6: IMU saturation per instance, and the clip count |
| `VortexSimGpsFixType` | `vehicle_test_suite.py` | Copter | F-6: the simulated GPS fix type |
| `VortexSigningExemption` | `vehicle_test_suite.py` | Copter | F-5: only the declared ports may accept unsigned MAVLink. A wrong exemption fails pre-arm, forced arming too. F-18 (S-114): each change of bit 0 or `MAV_ADSB_PORT` has a reboot after it |
| `VortexCompanionLinkRestricted` | `vehicle_test_suite.py` | Copter | F-18 (S-125, S-127, R1, R3, R5): the companion's link and each onboard-computer component id have the permitted list. The companion uploads and clears the mission and the rally points (also armed), reads files, writes a file in the scripts folder and restarts the vehicle. The stored parameters stay after the restart. It cannot write a tuning parameter or a parameter that is not on the list, change the fence or the signing key, arm, or send a fence, home, reset, switch or motor command. The signed station can (F-11) |
| `VortexCompanionProtectedParameters` | `vehicle_test_suite.py` | Copter, Plane | F-18, F-19 (R1): the companion cannot write a dangerous parameter (failsafes, fence, arming checks, ports, outputs, RC switches, motors, scripts). The value, the outputs and the armed state stay. It cannot write a tuning parameter, disarmed and armed (owner ruling of 2026-12-24). The station writes the same value (positive control). A build with DDS also writes and ends the update lease |
| `VortexOperatorOnlyList` | `vehicle_test_suite.py` | Copter | CR-0003 (R1): the parameters that the companion can write are exactly the permitted list. It writes each parameter of the vehicle with its present value. The vehicle accepts only `DDS_UPD_LOCK` (a build with DDS), and nothing with no DDS |
| `VortexParamErrorLink` | `vehicle_test_suite.py` | Copter | F-18: the PARAM_ERROR for a parameter that does not exist goes only to the link that asked. The test asks on two links |
| `VortexUpdateLock` | `vehicle_test_suite.py` | Copter, in `test dds` only | S-150: while `DDS_UPD_LOCK` is above 0, no source arms, the RC included. The companion writes the lease. A write of 0 ends it, it ends by time, and it stays after a reboot. U-19: the companion cannot write a DDS control |
| `VortexCompanionPortWithoutBit14` | `vehicle_test_suite.py` | Copter | F-18 (S-79, R1): the link on `MAV_CC_PORT` is the companion's link with no bit 14. No RC input, no tuning parameter, and no station failsafe credit. It sends a command that an unsigned link cannot send |
| `VortexRestrictedMessages` | `vehicle_test_suite.py` | Copter | F-18 (S-104, R1, R2): the refused messages (RC input, setpoints, a guided target, a fence point, the signing key, a SET_MODE that the mode rule refuses) have no effect and get no answer. One refusal text each 5 s at most. A permitted message is processed |
| `VortexRestrictedFlightRefused` | `vehicle_test_suite.py` | Copter | F-18 (S-104, S-123, S-125, R2): no flight command and no setpoint on the companion's MAVLink link. No arm, forced disarm or take-off. On the ground only a safety mode or GUIDED. In flight a safety mode in GUIDED, and a second one from its own safety mode |
| `VortexUnsignedLinkRestricted` | `vehicle_test_suite.py` | Copter | F-18 (S-79): a link with bit 0 that is not a declared port has the short allow list of an unsigned link, also for a station's ids. It stays restricted after the bit is cleared, until the next boot |
| `VortexLinkClassAtBoot` | `vehicle_test_suite.py` | Copter | F-18 (S-114): the class of a link comes from its settings at boot. A write on the live station link keeps the class and gives the pre-arm text until the reboot. After the reboot bit 0 gives an unsigned link and bit 14 the companion's link (R1) |
| `VortexAdsbPortRestricted` | `vehicle_test_suite.py` | Copter | F-18: the list for the link of the ADS-B receiver |
| `VortexRouteTableLimit` | `vehicle_test_suite.py` | Copter | F-18: the limit of routes that a restricted link can make |
| `VortexCompanionForward` | `vehicle_test_suite.py` | Copter | F-18: the forward rules for frames of the companion |
| `VortexCompanionGripper` | `vehicle_test_suite.py` | Copter | F-18: the gripper command of the companion (S-101; the refusal with the cut-off is a companion scenario). The ids 1/191 on an unsigned link get DENIED and the gripper does not move |
| `VortexSignedOverRadioBridge` | `vehicle_test_suite.py` | Copter (speedup 1) | F-7: signed MAVLink through a transparent radio at 57600 baud, with lost chunks. In this tree, gate pending: two parts with 60 regular reads and lost pieces. 45 answers or more, and 3.25 s with no answer at most. The bytes are constant, so the date of the run has no effect |
| `VortexNormalArm` | `vehicle_test_suite.py` | Copter, Plane, QuadPlane | Owner ruling 2026-12-24: the station arms on its signed link directly after a boot, and only the arming checks refuse it. The sticks and an RC switch arm. An unsigned source and the companion cannot. No parameter of the old cloud lock exists |
| `VortexCompanionIsNeverRCInput` | `vehicle_test_suite.py` | Copter | S-64: RC_CHANNELS_OVERRIDE and MANUAL_CONTROL from the companion are refused. F-18 (S-114): the vehicle reboots after bit 14 is set |
| `VortexPayloadPort` | `vehicle_test_suite.py` | Copter | F-9, F-18: the port accepts only this system id and a component id from 25 to 99, the vehicle acts on no command of the board, and the forward lists apply |
| `VortexPayloadPortSigning` | `vehicle_test_suite.py` | Copter | F-9 with signing, and the S-59 emergency functions |
| `VortexPayloadGripper` | `vehicle_test_suite.py` | Copter | F-9: one DO_GRIPPER for each command, never by itself |
| `VortexPayloadGripperLua` | `vehicle_test_suite.py` | Copter | F-9: a script release reaches the board one time |
| `VortexPayloadSignedForward` | `vehicle_test_suite.py` | Copter | F-9: the board's forwarded frames are signed again for a signed station |
| `VortexPayloadGripperAcks` | `vehicle_test_suite.py` | Copter | F-9: the long-running DO_GRIPPER and its COMMAND_ACK results. F-21: a request in the asked state goes to the board |
| `VortexPayloadGripperResults` | `vehicle_test_suite.py` | Copter | F-9: the no-link, link-busy and replaced results. F-9b: the pairing of each board answer with its command, in the answer orders (a) to (e) |
| `VortexPayloadGripperLostAnswers` | `vehicle_test_suite.py` | Copter | F-21 (GR-3, GR-4): a lost board answer and a retry of the same action, a lost answer and then the other action (no false state), a retry after 5 s, five commands in 4 s |
| `VortexPayloadPlaceRelease` | `vortex_fault_tests.py` | Copter | F-21 (R6): see the table of the access model and of two faults |
| `VortexFaultRCLoss` | `arducopter.py` | Copter | F-24: an RC loss with the fleet FS_OPTIONS 24 gives RTL in GUIDED and in AUTO, keeps RTL in RTL, and continues a landing in LAND. A returned RC link does not change the mode |
| `VortexFaultBattery` | `arducopter.py` | Copter | F-24: a low battery gives RTL and a critical battery gives LAND, in LOITER and in GUIDED. In a landing, both stages leave the landing in progress |
| `VortexFaultGPSLoss` | `arducopter.py` | Copter | F-24: a GPS loss in LOITER and in GUIDED gives the EKF failsafe and ALT_HOLD (FS_EKF_ACTION 2). When the position is good again, BRAKE and a wait come. A GPS glitch gives its two texts and a small position change |
| `VortexFaultDeadReckoning` | `arducopter.py` | Copter | F-24: with the EKF drag model, a GPS loss gives the dead-reckoning action (SMART_RTL), the timeout after FS_DR_TIMEOUT, and then the EKF failsafe (ALT_HOLD) |
| `VortexFaultSensors` | `arducopter.py` | Copter | F-24: one failed compass, barometer or IMU gives no failsafe and no mode change in LOITER. The altitude and the position hold |
| `VortexFaultVibration` | `arducopter.py` | Copter | F-24: an accelerometer bias starts the vibration compensation. The vehicle does not fall to the ground and does not fly away |
| `VortexFaultWind` | `arducopter.py` | Copter | F-24: a wind with gusts holds LOITER within 3 m (horizontal) and 1.5 m (vertical). The limits come from the SITL model |
| `VortexFaultMotor` | `arducopter.py` | Copter | F-24: a motor at 50% thrust gives "Potential Thrust Loss". A motor with no thrust gives no failsafe, one crash-check disarm and one VX_CRASH event |
| `VortexFaultFence` | `arducopter.py` | Copter | F-24: a GUIDED target outside the fence is refused. A velocity setpoint breaches the fence and the vehicle changes to RTL |

### Tests of the access model and of two faults

The files are in `Tools/autotest`. `vortex_access_tests.py`,
`vortex_fault_tests.py`, `vortex_fence_wait_tests.py`,
`vortex_landing_tests.py`, `vortex_mission_tests.py`, `vortex_obstacle_tests.py`,
`vortex_pause_tests.py`, `vortex_precland_tests.py`, `vortex_remoteid_tests.py`,
`vortex_return_tests.py`, `vortex_companion_rule_tests.py`, `vortex_gripper_rally_tests.py`,
`vortex_safety_tests.py`, `vortex_segment_tests.py`, `vortex_status_tests.py`,
`vortex_vehicle_safety_tests.py` and `vortex_vision_tests.py` are mixins of the vehicle
suites. The tests of `vortex_companion_rule_tests.py` ("companion rule" in the table) are in this
tree, gate pending. `vortex_sensor_record.py` keeps a record of the simulated
sensors. `vortex_dds_agent.py` is a small DDS-XRCE agent: it gives the vehicle a
companion heartbeat, a position target and an external position over DDS. It reads
the position topics and the control status, with no ROS 2. The CI jobs are these:

| Short name | Job |
|---|---|
| T3a | `test copter`, job `sitltest-copter-tests3a` |
| T1d | `test copter`, job `sitltest-copter-tests1d` |
| T1b | `test copter`, job `sitltest-copter-tests1b` |
| T1c | `test copter`, job `sitltest-copter-tests1c` |
| T1f | `test copter`, job `sitltest-copter-tests1f` (the tests of candidate 5) |
| T1g | `test copter`, job `sitltest-copter-tests1g` (the landing pad, the first half) |
| T1h | `test copter`, job `sitltest-copter-tests1h` (the stop at obstacles) |
| T1i | `test copter`, job `sitltest-copter-tests1i` (the Return around obstacles, the second part) |
| T1j | `test copter`, job `sitltest-copter-tests1j` (the landing pad, the second half) |
| T1k | `test copter`, job `sitltest-copter-tests1k` (the Return around obstacles, the third part. The fourth part is in T1m) |
| T1l | `test copter`, job `sitltest-copter-tests1l` (the landing, a payload place on the ground, and the pad with wind) |
| T1m | `test copter`, job `sitltest-copter-tests1m` (rules that had no test or a weak test, an external position, and the Return around obstacles, the fourth part) |
| T1n | `test copter`, job `sitltest-copter-tests1n` (a pause of the mission) |
| T1o | `test copter`, job `sitltest-copter-tests1o` (a lost position, the gripper values, the rally points and WIND) |
| P1b | `test plane`, job `sitltest-plane-tests1b` (most tests of ArduPilot) |
| P1m | `test plane`, job `sitltest-plane-tests1m` (the other Vortex tests on Plane) |
| QP | `test plane`, job `sitltest-quadplane` |
| R | `test rover`, job `sitltest-rover-tests1m` |
| DDS | `test dds`, a build with DDS. The jobs are `sitltest-copter` (part CopterDDS), `sitltest-copter-loss` (CopterLossDDS), `sitltest-copter-rules` (CopterRulesDDS), `sitltest-plane` (PlaneDDS and QuadPlaneDDS) and `sitltest-rover` (RoverDDS). The next table gives the part of each test |
| Romfs | `test dds`, job `sitltest-rover`, part CopterRomfsScript (an applet of ArduPilot in ROMFS) |

The lists of `vortex_access_tests.py` are copies of the tables in
`libraries/GCS_MAVLink/GCS_Companion_Tables.h`. A change of a table thus
fails a test until the copy changes. No test of these tables proves a result
on hardware: the vehicle is a generic quad in SITL (S-77).

| Test | File | Vehicle, job | Rule | What it proves | What it does not prove |
|---|---|---|---|---|---|
| `VortexAccessCommands` | access | Copter, T3a | R1 | Each command off the list gets DENIED, as COMMAND_LONG and COMMAND_INT, disarmed and in flight. Dangerous values have no effect. A permitted command with a value that is no number gets DENIED in each field that it uses. The station moves an output and home | DDS commands |
| `VortexAccessReboot` | access | Copter, T3a and CopterDDS | R1 | Each reboot with a second meaning, and each reboot while armed, gets DENIED. The plain reboot is accepted. In CopterDDS: the bootloader only with the update lease | The bootloader of a real flight controller |
| `VortexAccessArmedCommands` | access | Copter, T3a | 2026-12-24 | While armed, the station gets FAILED and a text for the write of the bootloader, the reset of the parameters, the DFU mode, the compass calibration from a yaw and the bind of the RC receiver. A saved parameter stays. Disarmed, SITL answers the bootloader command with UNSUPPORTED (control) | The write of the flash of a board |
| `VortexAccessArmedSerialControl` | access | Copter, T3a | 2026-12-24 | While armed, a SERIAL_CONTROL message with a time or with the blocking flag has no effect and gives a text. A message with no wait locks a port. Disarmed, a message with a time also locks it (control) | The ESC test (`SERVO_BLH_TEST`): SITL does not have that code |
| `VortexAccessMessageList` | access | Copter, T3a | R1 | Each message id of the dialect off the list gives a refusal. The listed ones give none | The effect of each message |
| `VortexAccessMessageEffects` | access | Copter, T3a | R1 | The serial lock, a device write, a GPS position, the time and the log erase have no effect from the companion | Real CAN or device buses |
| `VortexAccessMissionItems` | access | Copter, T3a | R3 | The writable mission items are exactly the list. A refused item leaves the old mission | The flight of each permitted item |
| `VortexAccessMissionFlight` | access | Copter, T3a | R3 | The companion replaces a mission and selects an item in flight. A refused item changes nothing | A change at each moment of a leg |
| `VortexAccessMissionRestart` | access | Copter, T3a | R2 | A mission restart of the companion or the station in an RTL does not change the flight. In AUTO it starts the mission again | Plane and Rover |
| `VortexAccessUploadStation` | access | Copter, T3a | R3, R4 | The station takes over an upload that the companion did not complete. The companion cannot stop an upload of the station | A rally or fence upload at the same time |
| `VortexAccessMissionFailsafe` | access | Copter, T3a | R2, R3 | While an RC loss flies the landing part of the mission, the companion changes no mission, item or mode | The other failsafes in a mission, and a restored mode |
| `VortexAccessModesGround` | access | Copter, T3a | R2 | On the ground only safety modes and GUIDED. In its GUIDED the sticks, an RC switch and an aux function do not arm, and the station does | Toy mode, a button, the automatic arm of a Rover |
| `VortexAccessThrottleStick` | access | Copter, T3a, and QuadPlane, QP | Owner ruling 2026-12-25 | In LOITER (QLOITER) of the companion a low and a high throttle stick change the height by 1 m or less in 10 s, and the text comes. After the middle the low stick goes down 5 m. The same mode of the station gives the stick at once. A stick in the middle at the entry acts. With no RC input the vehicle holds its height | An entry of the avoidance, of a script and of the EKF failsafe: only the unit test has them |
| `VortexAccessModesFlight` | access | Copter, T3a | R2 | In flight a safety mode from GUIDED or from its own safety mode only. A mode from before the arm is not its own | DDS mode requests |
| `VortexAccessModesFailsafe` | access | Copter, T3a | R2 | The companion does not stop an RC loss, a low or critical battery or a fence action | The EKF and station failsafes |
| `VortexAccessFiles` | access | Copter, T3a | R1, R5 | The readable and writable paths, the refused path forms, the NAK "file protected". USB reads the storage | The FAT rules of the microSD: SITL uses the file system of the computer |
| `VortexAccessStoredParameters` | access | Copter, T3a | U8, U9 | A Lua script sets a saved and a not saved parameter in RAM. The usual file has these values. The file with `stored=1` has the saved value and the default, for the companion and the station. It has the saved name of a function that is off. The option with 2 is an error, and a write is refused | The FRAM of a flight controller, and the time of the read there. A function with no object in the RAM |
| `VortexAccessStorageFull` | access | Copter, T3a | U5 | The test fills the storage file of SITL. A PARAM_SET of a new name gives one PARAM_ERROR, no PARAM_VALUE and one text. After a restart it has its default. A saved name operates as usual (control). An upload with a new name gives ENOSPC | The answer over DDS, and the companion's link |
| `VortexAccessSigningKey` | access | Copter, T3a | F-18 | The key is not in `@SYS/storage.bin` or in the log. SETUP_SIGNING does not go to the companion | The boot backup and the crash dump of a flight controller |
| `VortexAccessScriptPin` | access | Copter, T3a | R5 | A changed SD script does not run and stops the arm. With one more script on the card, no script of the card runs. The companion cannot write a SCR_ parameter. A new pin from the station runs the script | A file with a selected CRC32 |
| `VortexAccessScriptPinRomfs` | access | Copter, Romfs | R5 | With a wrong pin a script in ROMFS runs, a script of the card does not, and the vehicle does not arm | The Cube Orange+ image: it has no script in ROMFS |
| `VortexAccessUpdateLockSources` | access | Copter, DDS | S-150 | With the lease no source starts a motor, also the motor test, the turtle mode, the motor compass calibration and the ESC calibration | Plane and Rover |
| `VortexAccessUpdateLockHold` | access | Copter, Plane, QuadPlane and Rover, DDS | S-150 | The lock 30000 stops the arm, the forced arm and the motor test. On Copter it stays for more than 1800 s. It stays after a power loss and a reboot. The companion cannot replace it by a time. The companion and the station end it. 29999, 30001 and 32767 are 1800 s | A power loss on a real flight controller |
| `VortexAccessLeaseInFlight` | access | Copter, DDS | S-150, R1 | In flight the companion, the station, a script and a parameter file cannot set the update lock, and the storage has 0. The vehicle arms after the landing | Plane and Rover |
| `VortexAccessLeaseWatchdog` | access | Copter, DDS | S-150 | After a watchdog reset in flight there is no update lock, and the forced arm of the station starts the motors. After a reset on the ground the lock 30000 stays | A saved lock in flight (only a GTest), and an arm of an aircraft that falls: SITL starts again on the ground |
| `VortexFaultSegmentFailsafe` | fault | Copter, DDS | R2, F-24 | A failsafe that flies the mission ends the companion segment, and the mission continues to the landing | Plane and Rover |
| `VortexAccessFenceRule` | access | Copter, DDS | Owner ruling 2026-12-24 | With the fence off the station flies in GUIDED with no text, and a mission with a companion segment goes to its end with no person. When the fence goes off in the segment, the loss action comes. With the action "hold" the vehicle holds, and with the fence on again the watchdog operates | A real companion: the flight `copter_latch` has it |
| `VortexAccessCutOff` | access | Copter, DDS | R2, R3, S-101 | With the cut-off on, no gripper, mode, mission write, item selection, turn or disarm of the companion | The DDS refusals |
| `VortexAccessTimeLimits` | access | Copter, DDS | 2026-12-25 | With `DDS_SP_TIMEOUT` at 0, -1 or 1001, or `DDS_HB_TIMEOUT` at 0, -1 or 10001, the normal and the forced arm are refused with the name of the parameter. The default and the largest value permit the arm. A `DDS_RC_CUT_CH` of 17, 100 or -1 is refused also. With `DDS_ENABLE` 0 the same values refuse nothing | Plane and Rover: the check is the same code. The time limits in flight: `VortexFaultCompanionSilent` and `copter_implicit` have the heartbeat, a GTest has the two |
| `VortexAccessSetupValues` | access | Copter, also DDS | 2026-12-25 | The defaults of the model values are "not set" or the values of ArduPilot. With `FENCE_ACTION` 4, `GRIP_TYPE` 3, `AVOID_OBS_STOP` 1 or `RTL_OBS_ENABLE` 1 and a value that is not set, the normal and the forced arm are refused with the name of the parameter. A good value, or the function off, permits the arm | The tune of the buzzer. The wait of 300 s and the delay of 5 s for a value that is not set in flight (GTests) |
| `VortexGroundStayCopter` | companion rule | Copter, T1b | R3, 2026-12-23 | Armed, on the ground and in AUTO, the companion selects no item, starts no mission again and writes no mission: after a payload release that failed, and in a delay between a landing and a take-off. The motors stay at ground idle for 20 s. The station starts the take-off, and in the air the companion changes the mission | The time between the touchdown and the land detector |
| `VortexGroundStayPlane` | companion rule | Plane, P1m | R3, 2026-12-23 | The same for a Plane that waits for its launch in AUTO. After the take-off the companion changes the mission | The end of a fixed-wing landing |
| `VortexGroundStayQuadPlane` | companion rule | QuadPlane, QP | R3, 2026-12-23 | The same after the touchdown of a payload place, when the lift motors stopped | `CMD_END_SEGMENT` on the ground (the unit test has it) |
| `VortexDisarmMovingRover` | companion rule | Rover, R | S-125 | The companion cannot disarm a Rover at 2 m/s, in MANUAL and in the RTL of an RC loss. It disarms a Rover that stands. The station disarms a Rover that moves. The companion changes the mission of a Rover that stands in AUTO | A boat, and a Rover with no speed estimate |
| `VortexMissionUploadRover` | companion rule | Rover, R | R4 | The companion uploads a new path to a Rover in motion: the Rover drives on the new line, 3 m from it at most. With a shorter mission it stops at its present waypoint | The change in the one loop after a waypoint |
| `VortexRallyUploadStops` | companion rule | Copter, T1b, and Plane, P1m | R4 | A rally upload that stops, that has a wrong point or that the station interrupts keeps the 3 old points. An upload of 2 points and of 0 points operates | The rally file over FTP (the unit test has it) |
| `VortexCompanionMissionText` | companion rule | Copter, T1b | R3 | Each link of the station gets one text for each mission change of the companion. The station reads the mission while the companion starts an upload before each request | A radio link with losses |
| `VortexFenceUploadInFlight` | companion rule | Copter, T1b | Fence upload | In 6 fence uploads in flight, the fence is present, enabled and healthy in each SYS_STATUS, and the number of the items is correct at once. A new fence acts | A flight controller: SITL has the same code, but not the same times |
| `VortexScriptPinNeeded` | companion rule | Copter, T1b | R5 | With a companion link, with scripting on and with `SCR_LD_CHECKSUM` -1, the vehicle does not arm, also with a forced arm. It arms with the pin 0, with no companion link and with scripting off | Plane and Rover: the check is in the common code |
| `VortexCutOffMAVLink` | companion rule | Copter, Plane, QuadPlane and Rover, DDS | R2, R3, S-101 | With the cut-off on, the companion selects no mode, changes no mission and does not disarm, over MAVLink, with `DDS_ENABLE` 1 and 0. The gripper is refused only with `DDS_ENABLE` 1 | The refusals in flight on Plane and Rover |
| `VortexAccessRover` | access | Rover, R | R1, R2, O3 | The mode rule and the command list on a Rover. A correct LANDING_TARGET of the companion is refused | Rover failsafes other than RC loss |
| `VortexAccessPlane` | access | Plane, P1m | R1, R2, O3 | The mode rule and the command list on a Plane. A correct LANDING_TARGET of the companion is refused | RTL_AUTOLAND |
| `VortexAccessQuadPlane` | access | QuadPlane, QP | R2 | The VTOL safety modes, and no replacement of a mode of the station | Forward flight |
| `VortexPayloadPlaceRelease` | fault | Copter, T3a | F-21, R6 | A confirmed release goes on. After a touchdown with no release the aircraft stays on the ground. In the air it climbs and holds | A real board, and uneven ground |
| `VortexFaultPlaceLink` | fault | Copter, T3a | R6 | With no board link, or a link lost after the release, the aircraft stays on the ground | A link that returns |
| `VortexFaultPlaceHold` | fault | Copter, T3a | R6, F-24 | In the hold, an RC loss or a low battery gives RTL, a landing and a disarm. No gripper command | Other second faults in the hold |
| `VortexFaultPlaceDelay` | fault | Copter, T3a | F-21 | With a release that ends late, the aircraft waits on the ground, then climbs and continues the mission | A real board |
| `VortexFaultPlaceManualRelease` | fault | Copter, T3a | R6 | A manual release before the touchdown detection, then a refused release: the aircraft stays on the ground | A release by an RC switch |
| `VortexFaultSegmentResume` | fault | Copter, T3a | F-22 | A segment keeps its time and distance limits after LOITER and AUTO | Rover and Plane, and the height limits: `VortexSegmentLimits` has them |
| `VortexSegmentLimits` | segment | Copter, T3a. Rover, R. Plane, P1m | F-10, F-22 | The limits belong to the segment. Each start of a segment item, also after a jump, gives the limits of its own item. A segment with no limits item gives its text. A pause does not give more time. An upload with a new limit, in a pause and in the segment, makes a new segment. The distance limit, and the highest height on Copter and Plane | The lowest height (`VortexPlaneNavGuided` has it on Plane), a DO_JUMP and a damaged item (the GTests have them), the flight of a companion |
| `VortexFaultGPSLossAndBattery` | fault | Copter, T3a | F-24 | GPS loss and low battery in each sequence. It shows the limit: ALT_HOLD until the critical stage, the pilot or the end of `FS_EKF_HOLD_S` | The battery of the aircraft |
| `VortexFaultFenceRecovery` | fault | Copter, T3a | F-19 (M-16) | A mode change of the companion in a fence breach does not start the manual recovery. A mode change of the station starts it | Plane and Rover, which have the same condition |
| `VortexFaultFenceInSegment` | fault | Copter, T3a | F-24, F-19 | A fence breach in a companion segment gives RTL, and the companion cannot stop it | DDS setpoints: the station sends the velocity |
| `VortexFaultFenceType` | fault | Copter, T3a | F-24 | A ceiling that the station adds in flight is active: the breach comes, and the aircraft returns. After a command, the RC switch or the disarm (`FENCE_AUTOENABLE` 3) switched the fence off, a new type does not start it, also through type 0. A write of `FENCE_AUTOENABLE` in flight does not start it too. `FENCE_ENABLE` 2 and `FENCE_AUTOENABLE` -1 are one change each | The disable at an automatic landing, the floor, Rover and Sub |
| `VortexFaultFenceMarginText` | fault | Copter, T3a | F-24 | The station removes a fence type in its margin, with the margin texts on: one text, with the correct fence name, and the flight goes on | Two margins at the same time |
| `VortexFaultLandingFence` | fault | Copter, T3a | F-24 | With `FS_OPTIONS` bit 3, a circle breach in LAND, in the LAND of a critical battery and in the landing item of a mission does not stop the landing, with `FENCE_ACTION` 1, 3 and 4. Without bit 3 it gives RTL | A breach by a movement (`VortexFaultLandingZone` has it), a breach of more than 100 m, `FENCE_OPTIONS` bit 0 |
| `VortexFaultLandingZone` | fault | Copter, T3a | F-24 | With `FS_OPTIONS` bit 3 and a good battery, the pilot moves a landing into an exclusion zone with the stick. The breach comes, LAND continues with `FENCE_ACTION` 4 and 1, and the vehicle disarms in the zone. Without bit 3, or in LOITER, `FENCE_ACTION` 4 gives BRAKE | A movement by the wind, an inclusion polygon, `FENCE_OPTIONS` bit 0, a landing of a failsafe in the zone |
| `VortexFaultLandingDeadReckoning` | fault | Copter, T3a | F-24 | Dead reckoning in the landing part of RTL gives LAND with bit 3, and the descent continues after `FS_DR_TIMEOUT`. Without bit 3 it gives SMART_RTL | The touchdown with no position, and a real EKF set-up |
| `VortexFaultLandingTerrain` | fault | Copter, T3a | F-24 | Missing terrain data in the landing item of a mission gives LAND with bit 3. Without bit 3, or not in the landing, it gives RTL | The landing part of RTL |
| `VortexFaultLandingFailsafes` | fault | Copter, T3a | F-24 | RC loss, station loss and a low battery in one landing: the landing continues with `FS_OPTIONS` 10. Each gives RTL with 2 | Two failures at the same time |
| `VortexFaultPlaneFenceType` | fault | Plane, P1m | F-24 | From the default type 4, the added ceiling is active: the climb gives a breach and RTL, and the plane flies below the ceiling again | A type that the station removes in the fence return |
| `VortexFaultPlaneHeadingEnds` | fault | Plane, P1m | 2026-12-25 | A heading command of the station, then a breach of the circle fence with `FENCE_ACTION` 6: the aircraft is 200 m or less from home in 90 s. A heading command to the east, then a "go to" to the west: the aircraft arrives | A target of the companion and the loss of the companion: the flight `quadplane_fw` has them |
| `VortexFaultCutOffInReturn` | fault | Copter, DDS | F-19, F-24 | The cut-off on and off in a battery RTL does not stop the return | Other failsafes |
| `VortexFaultCompanionAndRCLoss` | fault | Copter, DDS | F-19, F-24 | The companion and the RC link are lost in each sequence, in a segment | A real companion: no heartbeat comes over DDS here |
| `VortexFaultCompanionLossWait` | fault | Copter, DDS | Owner ruling 2026-12-24 | In a segment: the hold, the texts and SMART_RTL at the end of `DDS_LOSS_WAIT`. A low battery returns at once. A station loss, a fence stop, the yaw stick, LOITER and the value 0 in the wait. The fence off gives the same wait | The wait in GUIDED and a real companion: the companion flights have them. The wait of 300 s: the wait is 30 s |
| `VortexFaultCompanionSilent` | fault | Copter, DDS | 2026-12-25 | In LOITER the heartbeat stops: one warning, and the mode, the height and the position stay. The text back. The next warning comes 30 s after the last one. No text on the ground, and the warning at the arm. With `DDS_HB_TIMEOUT` 0 or 30000 in flight the warning comes after the default of 5 s. With the control only the loss action and its text | Plane and Rover, and a real agent |
| `VortexFaultDDSLinkLog` | fault | Copter, DDS | 2026-12-25 | `DDSL` comes at 1 Hz, also with no agent. The loops and the numbers increase, and the age of the heartbeat increases in a silence. No record with `DDS_ENABLE` 0 | A DDS thread that stops: no command does this. The failed messages and writes: the GTest has the counters |
| `VortexFaultCompanionOwnHold` | fault | Copter, DDS | Owner ruling 2026-12-24 | With `DDS_LOSS_WAIT` 20 s: BRAKE of the companion and a silence give the hold at the place and SMART_RTL at the end of the wait, also in LOITER with a low throttle stick. A companion that operates stays in BRAKE and selects RTL itself. The roll stick ends the wait, and before the silence it stops the wait. A battery failsafe with no action returns at once | The pitch, yaw and throttle sticks |
| `VortexFaultCompanionPositionBack` | fault | Copter, DDS | 2026-12-25 | With `DDS_LOSS_WAIT` 20 s: the position is lost two times in the wait, the first time with wind. BRAKE and a new wait come, also when the companion is back, and then the return. The position is lost on the return: it starts again. A stick, or LOITER of the station: no return. A battery failsafe with no action: the straight return | A wait in a segment (the GTest has it) |
| `VortexCompanionWait` | segment | Copter, Rover and Plane, DDS | Owner ruling 2026-12-24 | The wait with LOITER (Rover: HOLD) of the companion, with its heartbeat back, and with the same mode of the station. The fence off in GUIDED, with and without a target of the station. A jump of the lost companion to its segment keeps the time of the wait. A jump of the station ends it. After a target of the station in the segment the companion cannot change the mission | QLOITER, a real companion, the wait of 300 s |
| `VortexFaultSilentCompanionMode` | fault | Copter, DDS | F-19, R2 | A silent companion that selected LOITER itself selects RTL over MAVLink, with the class 10 in VX_MODE. After a person selected LOITER, its RTL is refused | The other safety modes: `VortexAccessModesFlight` has them |
| `VortexFaultControlStatus` | fault | Copter, DDS | 2026-12-25 | The operator wins, and the control status of interface version 6. After the take-off and after a target of the station the reason is 12, the count increases by one, and the owner of the target is the station. The heartbeat gives no control. GUIDED again gives it. A reboot gives a different `boot_id`, not 0 | Plane and Rover, and a setpoint of the companion: the companion flights have them |
| `VortexFaultPositionTopics` | fault | Copter, DDS | 2026-12-25 | With no GPS since the boot no position topic has a message. They start only when the EKF uses the GPS, 5 s or more after the 3D fix. The latitude and the longitude agree with GLOBAL_POSITION_INT to 1e-7 degrees. The GPS stops in GUIDED: the pose, the velocity and the geographic pose stop after 5.5 s to 10 s, and they stay silent. The origin and the time continue. The GPS comes back: they start at the true place, with no old message | The EKF failsafe with a good flag, dead reckoning, optical flow and DCM (the GTest has them). Plane and Rover, and a real agent |
| `VortexFaultHomeAndOrigin` | fault | Copter, DDS | 2026-12-25 | The station moves home 50 m from the EKF origin. The pose is relative to home. A position target on `/ap/cmd_traj` is relative to the origin | The height: home keeps the height of the origin |
| `VortexVisionGpsLoss` | vision | Copter, T1m | 2026-12-25 | The GPS stops and the pilot selects the external position after 2 s. LOITER for 30 s, a GUIDED target at 40 m and the landing of RTL are in 3 m of the true place. No EKF failsafe | A change of the source with no person: the vehicle has none. The error of a real camera |
| `VortexVisionLost` | vision | Copter, T1m | 2026-12-25 | The GPS and then the external position stop: the EKF failsafe comes after 5 s to 12 s, and ALT_HOLD keeps the true height in 3 m for 30 s. The GPS returns, and RTL lands at home | A low throttle stick |
| `VortexVisionBadDataGoodGps` | vision | Copter, T1m | 2026-12-25 | With a good GPS, LOITER stays in 2 m while the external position jumps 5 m and 50 m, drifts, turns by 90 degrees and stops | The same data while the vehicle uses it |
| `VortexVisionGpsReturn` | vision | Copter, T1m | 2026-12-25 | After a drift of 8 m the pilot selects the GPS again: LOITER stays in 3 m, the estimate is correct in 2 m, and RTL lands at the true home | AUTO and GUIDED, which fly to the correct path |
| `VortexVisionDDS` | vision | Copter, DDS | 2026-12-25 | `/ap/tf` has no effect with `DDS_OPTIONS` bit 3 off. With a good GPS, data that does not change, no numbers and an old stamp do not move the vehicle. After a GPS loss LOITER stays in 3 m for 30 s with `/ap/tf`, and RTL lands at home | A real companion, and its delay |
| `VortexPrecLandUsed` | precland | Copter, T1g | O4 | LAND, RTL, SMART_RTL and a mission land on a pad at 3 m, with 1 m/s. In LOITER, GUIDED and the cruise of RTL the pad has no effect | A real camera, and wind |
| `VortexPrecLandRefused` | precland | Copter, T1g | O3, D4 | A pad at 6.5 m, out of the fence, in the margin of a circle, of a polygon and of an exclusion zone, with a jump, with values that are not finite or with old data: the aircraft lands straight down. After a loss at 5 m and at 1 m there is no climb | The union of areas (`FENCE_OPTIONS` bit 1) |
| `VortexPrecLandTime` | precland | Copter, T1g | O3, D3 | The pad stops the descent for 20 s, then the aircraft lands. The limit also ends the hold of `PLND_STRICT` 2 | The climb of `PLND_RET_MAX` |
| `VortexPrecLandRetry` | precland | Copter, T1g | O3 | With the ArduPilot defaults of `PLND_STRICT` and `PLND_RET_MAX`, with `PLND_RET_BEHAVE` 1 (the retry flies to the pad) and 0 (it flies back to the place of the loss): the time limit ends a retry, the retry has the speed limit, and a different pad after a retry is a jump | More than one retry in a landing (the GTest has it) |
| `VortexPrecLandMoving` | precland | Copter, T1g | O3 | `PLND_OPTIONS` bit 0: with `PLND_MOV_SPD` 0 and with no fence the vehicle does not follow a pad that moves. With both it follows a pad with 1.5 m/s and with 4 m/s down to 0.25 m | A touchdown on a deck: the ground of SITL does not move with the pad |
| `VortexPrecLandMovingLost` | precland | Copter, T1g | O3 | `PLND_MOV_LOST`: a lost radio starts the RTL to a pad that moves. After a loss of 5 s the aircraft climbs, holds and tries again. With no pad it waits at `PLND_ALT_MAX`, holds, and lands. Far from home a lost pad starts one RTL. `VX_MODE` gives this return the class 14 (other). LAND of the station in the hold is a landing straight down | The cut-off in the hold (the GTests have the rule) |
| `VortexPrecLandMovingFence` | precland | Copter, T1g | O3 | A breach in the approach to a pad that moves, and in the hold after a lost pad, gives RTL, also with `FS_OPTIONS` bit 3. Control: with `PLND_OPTIONS` 0 the same breach does not stop the landing | The other values of `FENCE_ACTION` |
| `VortexPrecLandMovingLastPart` | precland | Copter, T1g | O3 | A lost radio, a lost station, a low and a critical battery and a breach do not change the last part. "Terminate" stops the motors there. Control: a lost radio in the approach gives RTL | A failsafe of the navigation in the last part |
| `VortexPrecLandMovingUpdraft` | precland | Copter, T1g | O3 | An updraft puts the motors at the lower limit for 30 s of the search and 30 s of the hold: no landing, and the motors do not stop. The log must show each sign of a landing, and no accepted sign | The climb after a lost pad |
| `VortexPrecLandMovingBattery` | precland | Copter, T1g | O3 | `PLND_MOV_BATT` 1, and a critical battery selects LAND far from home. After a lost pad the aircraft returns (the control). With no pad it lands. If the battery stopped an RTL or an AUTO_RTL, a lost pad starts no other return | The stop of the Return at an obstacle (`VortexReturnMovingPad`) |
| `VortexPrecLandDeck` | precland | Copter, T1j | O3 | A touchdown on the simulated ship with 5 m/s: the aircraft does not lean against the movement, the motors stop, and the aircraft stays on the deck | A deck that goes up and down (`VortexPrecLandDeckHeave`), or that has an angle |
| `VortexPrecLandDeckHeave` | precland | Copter, T1j | O3 | 16 landings on a deck that goes up and down, 2 m above the ground. The times of the touchdown and of the landing agree with the calculation of [section 3.10](03-10-land-detector.md#a-deck-that-moves), for the demanded speed in the log. With an amplitude of 1 m and a period of 5 s there is no landing, and the pilot gets one text. With 6 s the test prints the landing and examines only the touchdown | All phases of the deck, a sea with more than one period, an angle of the deck, and a ship that also has a speed |
| `VortexPrecLandBattery` | precland | Copter, T1j | D5 | A pad at 4.5 m stops the descent with a good battery, and not with a critical battery | The battery of the aircraft |
| `VortexPrecLandPlace` | precland | Copter, T1j | O4 | A payload place with a good pad, with no pad and with three false pads: the aircraft stays in the 5 m. After a refusal it climbs to the start height, flies back and releases in 1 m of the planned point. The load on its line of 2 m is on the ground at the release. The pad has no effect after the start of the release | A load below the aircraft |
| `VortexPrecLandPlaceReturn` | precland | Copter, T1j | O4 | A lost pad and a pad that is not reached: the release is in 1 m of the planned point. Each way back starts after the climb to the start height. No way back in 20 s: no release, and the mission stops | A wind that stops the way back: a low `WP_SPD` does it here. A climb that does not end (the GTest has it) |
| `VortexPrecLandPlaceReturnUpdraft` | precland | Copter, T1j | none ([section 3.10](03-10-land-detector.md)) | The aircraft carries its load and holds the start height. An updraft lifts it, and it goes down in a weaker updraft. A second updraft stops it with the motors at the lower limit for 25 s. All signs of a landing and the demanded descent are there for 2 s or more (log), and there is no landing. The way back ends after its 60 s, and the aircraft comes back to the start height | An updraft in the climb to the start height |
| `VortexPrecLandRangefinder` | precland | Copter, T1j | O3 | With no rangefinder the arm gives one text, and the landing goes straight down with no text. Above the range of the sensor the pad moves nothing, and below it the vehicle uses the pad. A sensor that the pilot switches off ends the use after 1 s | A gap of less than 1 s (the GTest has it) |
| `VortexPrecLandOff` | precland | Copter, T1j | D8 | With `PLND_ENABLED` 0 the pad has no effect | |
| `VortexPrecLandWind` | landing | Copter, T1l | O4 | With a steady wind of 8 m/s from the side and from the pad, the aircraft lands in 0.8 m of the pad. A payload place with a load on a line of 2 m releases in 1 m of the planned point, and it does not see the ground in the air (in this tree, gate pending) | Gusts, and a wind that starts in the landing |
| `VortexPrecLandFourEvents` | landing | Copter, T1l | O3, F-24 | In one landing: the pad is lost, the battery gets low, the pilot moves the stick, and the station commands LAND, one each second. One touchdown, no climb of more than 0.5 m, and no breach (in this tree, gate pending) | Other sequences and times of the four events |
| `VortexPayloadPlaceGroundDrift` | landing | Copter, T1l | none ([section 3.10](03-10-land-detector.md#a-payload-place-on-the-ground)) | The position estimate moves 0.5 m while a payload place waits on the ground, with descents of 0.5 m/s and 1 m/s. The climb starts with a lean demand of 5 degrees or less (in this tree, gate pending) | A slope, and a load that is higher than the legs |
| `VortexPayloadPlaceDelay` | landing | Copter, T1l | none ([section 3.5](03-5-payload-and-gripper.md)) | The wait of `PLDP_DELAY` starts at the confirmed release (in this tree, gate pending) | A real board |
| `VortexPayloadPlaceSoftTune` | landing | Copter, T1l | R6 | A failed release on the ground, with a vertical controller that needs more than 3.5 s for the signs of a landing: the aircraft stays on the ground (in this tree, gate pending) | The tune of an aircraft |
| `VortexPayloadPlaceLanded` | landing | Copter, T1l | R6 | A landing in the descent of the place gives the text "landed, not released". The mission stops on the ground, with no gripper command (in this tree, gate pending) | |
| `VortexLandDetectorSecondUpdraftModes` | landing | Copter, T1l | none ([section 3.10](03-10-land-detector.md)) | SMART_RTL at its final height, LOITER_TO_ALT, CIRCLE, and GUIDED after the timeout of an attitude target: no landing in a second updraft of 25 s (in this tree, gate pending) | The other modes with no statement |
| `VortexFaultLandingFirst` | landing | Copter, T1l | Owner ruling 2026-12-25 | After a touchdown in LOITER, in GUIDED and in a payload place, a lost radio, a lost station, a fence breach, a lost position and a low battery finish the landing. No climb and no RTL (in this tree, gate pending) | Dead reckoning and terrain data: the GTest has their rule |
| `VortexFaultLandingFirstInAir` | landing | Copter, T1l | Owner ruling 2026-12-25 | In a hold in an updraft with the signs of the ground, a low battery starts RTL at once (in this tree, gate pending) | The end of a wait in the air: the GTest has it |
| `VortexLandDetectorRangefinderFault` | landing | Copter, T1l | none ([section 3.10](03-10-land-detector.md)) | LAND with a rangefinder that is wrong below 1.5 m: above its range, 1.5 m and 3 m. The first two land in less than 5 s. With 3 m there is no landing, and the forced disarm stops the vehicle (in this tree, gate pending) | A wrong value that changes |
| `VortexSmartRTLFinalHeight` | landing | Copter, T1l | none ([section 3.7](03-7-other-changes.md)) | With home 10 m above the EKF origin, SMART_RTL holds at `RTL_ALT_FINAL_M` above home (in this tree, gate pending) | A home below the origin |
| `VortexPrecLandCutOff` | precland | Copter, DDS | O4 | The cut-off stops the correction at once, and its end does not start it again. In a payload place the release is in 1 m of the place of the cut-off | |
| `VortexFenceWaitSameWay` | wait | Copter, T1c | 2026-12-24 | The default of `FENCE_BRK_WAIT` is -1 (not set). A breach gives BRAKE, the full wait, one reminder and SMART_RTL. The way back leaves the zone where the vehicle went in, does not go into it again and ends at home | The wait of 300 s in flight: the wait is 20 s |
| `VortexFenceWaitLinkLoss` | wait | Copter, T1c | 2026-12-24 | An RTL of an RC loss stops at the zone and waits. RC loss, RC return and station loss in the wait do not change its time. An RC loss on the way back does not change the way | The other values of `FS_THR_ENABLE` and `FS_GCS_ENABLE` (the GTest has them) |
| `VortexFenceWaitLowBattery` | wait | Copter, T1c | 2026-12-24 | A low battery before the zone: RTL across it with no stop. A low battery in the wait: RTL at once, also with `BATT_FS_LOW_ACT` 0. A person in LOITER at the zone: RTL at once | The low level on the way back (`VortexFenceWaitRally` has it), and the critical level (`VortexFenceWaitCriticalBattery` has it) |
| `VortexFenceWaitPerson` | wait | Copter, T1c | 2026-12-24 | LOITER or BRAKE of a person: no return. `FENCE_BRK_WAIT` 0: BRAKE stays. An RC loss with the action Land: LAND | A mode from the RC switch |
| `VortexFenceWaitNoSmartRTL` | wait | Copter, T1c | 2026-12-24 | With `SRTL_POINTS` 0 and `FENCE_OPTIONS` 1 the return is RTL. A refused mode does not end the wait. With a nearer rally point the vehicle lands at home | LAND after a failed RTL (`VortexFenceWaitNoReturn` has it) |
| `VortexFenceWaitRally` | wait | Copter, T1c | CR-0026 | A rally point is nearer than home. A low battery in the wait, and in the SMART_RTL after it: the vehicle lands at home. The RTL of an RC loss with no stop flies to the rally point. The RTL of a person in the wait lands there | A rally point of the companion, an RTL of the companion, a mode of the EKF failsafe between the stop and RTL (`VortexFenceWaitPositionLoss` has it) |
| `VortexFenceWaitCriticalBattery` | wait | Copter, T1c | 2026-12-24 | A critical battery with `BATT_FS_CRT_ACT` 1 gives LAND at once, with no RTL before it. In the wait the vehicle lands and disarms at the place of the stop, with the breach active. In the SMART_RTL after the wait it goes down where it is | A critical level that comes after the low level: RTL starts then, and LAND comes in RTL (`VortexFaultBattery`) |
| `VortexFenceWaitBatteryFirst` | wait | Copter, T1c | 2026-12-24 | `FENCE_BRK_WAIT` 0 and a low battery before the zone: RTL across it with no stop. `BATT_FS_LOW_ACT` 3 in the wait: SMART_RTL, and then a critical battery gives LAND | A low battery at the breach in a different mode with the value 0 (the GTest has it) |
| `VortexFenceWaitBatteryMissing` | wait | Copter, T1c | 2026-12-24 | A battery monitor with no data: RTL at once, in the wait and at the breach. The battery failsafe itself does not change the mode | A CAN or SMBus monitor, and a second battery |
| `VortexFenceWaitNoReturn` | wait | Copter, T1c | 2026-12-24 | The GPS is lost in the wait, with `FS_EKF_ACTION` 0. At the end of the wait SMART_RTL and RTL are refused, and LAND comes | The value 2 of the fleet (`VortexFenceWaitPositionLoss` has it), and the touchdown with no position |
| `VortexFenceWaitPositionLoss` | wait | Copter, T1o | 2026-12-24, CR-0026 | With `FS_EKF_ACTION` 2: a lost position in the wait gives ALT_HOLD. The breach stays the same breach when the position comes back in the zone. 5 s later BRAKE and a new wait come. The breach ends outside, and the next breach gives BRAKE. After a second loss, the RTL of a low battery goes to home, with a rally point nearer | A position that comes back in a different zone. No GTest has the rule of the breach: `AC_Fence` reads the position from the AHRS and the zone from the storage |
| `VortexFenceWaitPositionBack` | wait | Copter, T1o | 2026-12-25 | The position is lost in the wait two times, the first time with wind: a new wait with its full time each time, then the return and the landing at home. A low throttle stick that nobody moves: the same, and the height stays. The position is lost on the return: the return starts again with no new wait. A stick that moves, or ALT_HOLD of the station: no return. A low battery with no action: the straight return when the position is good. With the action RTL and no position: LAND | A pilot who moves only the throttle (the GTest has it), and dead reckoning |
| `VortexNoPositionLands` | wait | Copter, T1o | Owner ruling 2026-12-25 | A GPS loss in AUTO (with a low throttle stick), in GUIDED and in RTL: ALT_HOLD keeps the height, one text comes each 10 s, and LAND comes after 60 s. The GPS comes back in a landing with wind: LAND continues, holds its place and does not climb | A real loss, a height sensor with an error, a landing on a slope |
| `VortexNoPositionInLanding` | wait | Copter, T1o | Owner ruling 2026-12-25 | A GPS loss in the land part of RTL and of a land item in AUTO, also with `FS_EKF_HOLD_S` 0: LAND at once with no pause. The GPS comes back: the landing holds its place in the wind. ALT_HOLD of the station stops the landing. A loss on the way to the land item: ALT_HOLD | SMART_RTL, an RTL item in AUTO, a landing pad, a payload place |
| `VortexNoPositionReturns` | wait | Copter, T1o | Owner ruling 2026-12-25 | The GPS comes back 20 s after the loss in AUTO, GUIDED and RTL: BRAKE, the wait, and the return to home. A second loss on the return: it starts again. LOITER of the station and `FENCE_BRK_WAIT` 0: no return | The wait of 300 s: the wait is 20 s |
| `VortexNoPositionPerson` | wait | Copter, T1o | Owner ruling 2026-12-25 | A stick that moves at 30 s: no landing and no return. A pilot who flies in LOITER: no landing. `FS_EKF_HOLD_S` 0: no landing. No receiver: the landing comes. A lost RC link: LAND at once | A mode with a throttle stick other than LOITER |
| `VortexFenceWaitLateBreach` | wait | Copter, T1o | 2026-12-24 | The position comes back in a zone, with no breach before: the breach has one text, then BRAKE and the wait come, and no LAND. `FENCE_OPTIONS` bit 0 refuses a mode with a good position. With a lost position ALT_HOLD of the EKF failsafe and a mode of the station come | A GPS with a bad first fix, an altitude breach with a lost position, a mode of a person in the 2 s and a low battery (`test_fence_brake_wait.cpp` has the rules) |
| `VortexFenceWaitStation` | wait | Copter, T1c | 2026-12-24 | The station changes `FENCE_ACTION` in the wait: the text comes, BRAKE stays, and no return comes, also when it writes 4 again. A station loss with `FS_GCS_ENABLE` 5: LAND at once | Each other value of `FENCE_ACTION` and `FS_GCS_ENABLE` (the GTest has the actions) |
| `VortexFenceWaitSecondZone` | wait | Copter, T1c | 2026-12-24 | The return meets a second zone and does not stop | A second zone in RTL |
| `VortexFenceWaitCompanion` | wait | Copter, T1c | R1, R2 | The companion cannot end the wait, replace the return or write `FENCE_BRK_WAIT`. A new breach of more than 100 m does not stop the return | DDS mode requests |
| `VortexMissionUploadStopped` | mission | Copter, T3a | R4 | A stopped upload leaves the old mission, and the flight goes on | A power loss |
| `VortexMissionUploadNewPath` | mission | Copter, T3a | R4 | A complete upload changes the path ahead | Each item type |
| `VortexMissionAppendCutJoin` | mission | Copter, T3a | R3, R4 | Append, cut, join and select items in flight | Jumps in each sequence |
| `VortexMissionUploadBadItem` | mission | Copter, T3a | R4 | A wrong item or jump target, too many items or a second source change nothing | No memory for the upload (a GTest has it) |
| `VortexMissionUploadFile` | mission | Copter, T3a | R4 | A mission file over FTP is all or nothing | A file from a real station |
| `VortexMissionUploadLarge` | mission | Copter, T3a | R4 | An upload of 250 items gives no long loop in SITL | The loop time on a Cube (`PM.MaxT`, open) |
| `VortexMissionPausedState` | mission | Copter, T1f | none ([section 3.7](03-7-other-changes.md#the-state-of-a-paused-mission-copter)) | After a pause and then BRAKE or GUIDED, MISSION_CURRENT does not give "paused". A pause in AUTO gives it, and a resume ends it | The pause of GUIDED, which has no state in MISSION_CURRENT |
| `VortexMissionSpeedAfterPause` | pause | Copter, T1n | none ([section 3.7](03-7-other-changes.md#the-speeds-of-a-mission-after-a-pause-copter)) | DO_CHANGE_SPEED 3 m/s is active again after LOITER, BRAKE and RTL. The station sets 5 m/s in the pause, and AUTO flies 5 m/s. After an upload, a jump and a new arm AUTO flies `WP_SPD` | The companion as the source (the code reads the source), and `MIS_RESTART` 1 (a GTest has it) |
| `VortexMissionClimbAfterPause` | pause | Copter, T1n | the same | The climb speed and the descent speed of the mission are active again after a pause. The station can change them. After an upload `WP_SPD_DN` is active | Spline items |
| `VortexMissionLandingAfterPause` | pause | Copter, T1n | none ([section 3.7](03-7-other-changes.md#the-landing-state-after-a-pause)) | BRAKE and then AUTO in a landing sequence and in a return path: AUTO_RTL continues at the same item. After the selection of an item it starts again | A failsafe itself, Plane and Rover (the GTest has the shared code) |
| `VortexMissionRtlItemEnds` | pause | Copter, T1n | none ([section 3.7](03-7-other-changes.md#the-landing-of-an-rtl-item-copter)) | After the landing of an RTL item the vehicle disarms, and a takeoff behind it does not start, as for NAV_LAND. With `MIS_OPTIONS` bit 2 both items continue with the takeoff | `RTL_ALT_FINAL_M` above 0 (`MissionRTLAltFinalContinue` has it) |
| `VortexWindDriftText` | pause | Copter, T1n | none ([section 3.7](03-7-other-changes.md#the-text-about-a-wind-that-is-too-strong-copter)) | A wind of 15 m/s gives one warning in LOITER, BRAKE, GUIDED, AUTO and RTL, and one text at its end. A wind of 10 m/s gives none | The wind limit of an aircraft |
| `VortexWindDriftNoText` | pause | Copter, T1n | the same | Fast turns, full sticks, a brake with a lean limit of 15 degrees, gusts of 3 s and a landing give no text | A real gust |
| `VortexMissionJumpOvershoot` | pause | Copter, T1n | none | A jump to a wait with no place: the vehicle holds the place of the jump. It flies 2.2 to 8.3 m past it at 5 m/s, and 8.8 to 23.3 m at 10 m/s (`WP_ACC` 2.5). In a climb it goes 0.2 to 4 m higher | A strong head wind and a heavy vehicle |
| `VortexMissionWaitContinues` | pause | Copter, T1n | none | An upload in a wait that changes only the fourth navigation item does not start the time again. A change of the next item starts it again | A wait of many minutes |
| `VortexMissionEmptyUpload` | pause | Copter, T1n | R4 | 0 items in a leg, in a wait and at a waypoint: the vehicle goes to its target and holds. 0 items in RTL and in an RTL item: it lands at home and disarms | 0 items in NAV_LAND |
| `VortexMissionLandAtNewPlace` | pause | Copter, T1n | none | NAV_LAND with no place, a pause and a flight of 60 m: AUTO lands at the new place | A NAV_LAND with a place |
| `VortexMissionAltitudeRounding` | pause | Copter, T1n | none | 30.10 m comes back as 30.099998 m, and an upload of that value stores 30.09 m. 30.5 m stays | The rounding of a real station |
| `VortexMissionUploadPlane` | mission | Plane, P1m | R4 | The same on Plane, and an empty mission gives RTL | QuadPlane |
| `VortexRemoteIdOff` | remoteid | Copter, T1f | O6 | With the default there is no message, no text and no change of the arm, also with a station and a module that send. `DID_ENABLE` 1 acts after a reboot and says so. After the reboot the messages come | The DroneCAN code |
| `VortexRemoteIdArm` | remoteid | Copter, T1f | O6 | With `DID_OPTIONS` 0 the vehicle arms and gives texts. With bit 0 each missing part refuses the normal and the forced arm with its own text. Bit 2 has no effect on the ID | A write into the flash of a board (the image check finds that code) |
| `VortexRemoteIdFlight` | remoteid | Copter, T1f | O6 | The rate and the content of the data for the module. A lost module, a module error, a lost station, a zero location, no ID and no GPS give texts only. Two texts have 5 s between them. The mode and the place stay | The radio signal |
| `VortexRemoteIdWatchdog` | remoteid | Copter, T1f | S-150, O6 | After a watchdog reset in flight the forced arm needs no data. After the landing, and after a reset of a disarmed vehicle, it is refused | An arm of an aircraft that falls |
| `VortexRemoteIdSources` | remoteid | Copter, T1f | O6 | The companion, a payload board, the ADS-B receiver and an unsigned link give no data and no module status. The signed station gives the data | A false node on the CAN bus |
| `VortexObstacleLoiterStop` | obstacle | Copter, T1h | 2026-12-24 | With the full stick at a wall, LOITER stops the vehicle 1 m to 4 m before it. The release of the stick gives no movement back. The pilot flies away, and the switch (option 40) ends the stop | A real sensor, wind, and a speed that is too high for the range |
| `VortexObstacleRangeSpeed` | obstacle | Copter, T1h | 2026-12-24 | With a range of 10 m the full stick gives 3.9 to 5.2 m/s in LOITER. A wall that comes into the range at this speed stops the vehicle. With the switch off the speed goes above 8 m/s. When the data stops, the limit stays until the stick was at the middle | Other ranges (the GTest has the numbers), and the feel of the sticks |
| `VortexObstacleShortRange` | obstacle | Copter, T1h | 2026-12-24 | With a range of 2.5 m one text comes at the arm. The full stick gives about 1 m/s in LOITER, and a wall stops the vehicle. With a range of 30 m the stick gives more than 5 m/s | A heavy vehicle, and a real sensor |
| `VortexObstacleWind` | obstacle | Copter, T1h | 2026-12-24 | A wind of 5 m/s with turbulence blows at the wall. With the full stick LOITER holds the margin for 40 s, with 4 swings at most, and the vehicle flies away at once | A slow vehicle (the GTest has it) |
| `VortexObstacleClimb` | obstacle | Copter, T1h | 2026-12-24 | A sensor that looks up sees a ceiling. With the full stick LOITER climbs and stops 1.5 m to 2.7 m below it. A nearer ceiling does not push the vehicle down, and the descent is free. With the switch off the vehicle flies through the place of the ceiling | A rangefinder that looks up: the distance comes in DISTANCE_SENSOR of the station |
| `VortexObstacleNoPush` | obstacle | Copter, T1h | 2026-12-24 | An obstacle that comes to 0.5 m, and obstacles on each side, do not move the vehicle. An obstacle at 0.05 m and at 0 m stops it. With `AVOID_OBS_STOP` 0 the same obstacle pushes it | The push of a fence |
| `VortexObstacleFalseData` | obstacle | Copter, T1h | 2026-12-24 | False data on each side stops LOITER, and no stick moves the vehicle. A climb and the switch operate. A low battery gives RTL and a landing at home, with the false data all the time | A battery failsafe with the action 0 |
| `VortexObstacleCriticalBattery` | obstacle | Copter, T1h | 2026-12-24 | A critical battery in a false stop gives LAND and a disarm at the place | A landing on an obstacle |
| `VortexObstacleDataStops` | obstacle | Copter, T1h | 2026-12-24 | In flight: one text when the data stops, one after 3 s when it is back, no change of the mode, and the stop operates again | A link with gaps (the GTest has it) |
| `VortexObstacleArm` | obstacle | Copter, T1h | 2026-12-24 | With no data the vehicle arms with one text and flies. False data at 0.5 m refuses the arm. The switch and the end of the data permit it. A rangefinder with no data refuses the arm | The other types of sensors |
| `VortexObstacleDefault` | obstacle | Copter, T1h | 2026-12-24 | The default of `AVOID_OBS_STOP` is 0. With 0, no data refuses the arm, a range of 10 m does not limit LOITER, and the end of the data gives no text | An obstacle: the upstream test `AC_Avoidance_Proximity` has it |
| `VortexObstacleGuidedVelocity` | obstacle | Copter, T1h | 2026-12-24 | A velocity target of the station, one each second, stops before the wall. A new target after a pause does not push the vehicle. It flies away from the wall | The setpoints of the companion over DDS, and an acceleration target |
| `VortexGuidedFenceStop` | obstacle | Copter, T1h | 2026-12-24 | A velocity target of GUIDED stops at the margin of a circle fence, at the same place with one target each second and with fast targets. With the fence off it flies on | A polygon fence, the altitude fence, and wind |
| `VortexObstacleFenceWait` | obstacle | Copter, T1h | 2026-12-24 | With false data the wait in BRAKE has the same time, and SMART_RTL lands at home | A return in RTL after a stop |
| `VortexObstacleOtherModes` | obstacle | Copter, T1h | 2026-12-24 | False data has no effect in POSHOLD, on a position target of GUIDED and in AUTO | CIRCLE, FOLLOW and ZIGZAG |
| `VortexObstacleRefused` | obstacle | Copter, T1h | 2026-12-24 | The other messages with distances or positions, and an OBSTACLE_DISTANCE with a wrong value, are refused and give no data. With `PRX1_TYPE` 0 correct distances have no effect | Each wrong value (the GTest has them) |
| `VortexObstacleCutOff` | obstacle | Copter, DDS | 2026-12-24 | The cut-off stops the data: the text, no refusal text, and the vehicle flies on. The vehicle arms with the cut-off on, also after false data refused the arm | The time of 1.75 s |
| `VortexReturnOffSame` | return | Copter, T1f | 2026-12-24 | With `RTL_OBS_ENABLE` 0, RTL has the same track, height and time with an obstacle on its way and with no data. With 1 the same obstacle stops the vehicle | The same with wind |
| `VortexReturnWayAround` | return | Copter, T1f | 2026-12-24 | The wait, the refusal of six wrong ways, no effect of the companion on the switch and the parameters, no effect of a way of the station. A correct way goes around the obstacle and home | A way with five points, and a real planner |
| `VortexReturnMount` | return | Copter, T1f | 2026-12-24 | With a sensor that is turned 90 degrees, and with one that is upside down, RTL and LOITER stop before the same obstacle | Two sensors of the type 2 |
| `VortexReturnAirframe` | return | Copter, T1f | 2026-12-24 | A part of the airframe is in the view. With no ignore zone the Return stops, and with a zone it flies home. `PRX1_MAX` 10 m gives 3.4 to 5.2 m/s, and 0 gives more than 6.5 m/s | A zone at the nose (the GTest has it) |
| `VortexReturnClimb` | return | Copter, T1f | 2026-12-24 | With no way: 5 m back, a climb of 10 m, and the flight home above the obstacle | An obstacle above the vehicle: there is no data |
| `VortexReturnNoWay` | return | Copter, T1f | 2026-12-24 | At the ceiling the vehicle holds. The two texts come after 30 s and 60 s. A low battery changes nothing, and a critical battery lands the vehicle there | A wait of many minutes |
| `VortexReturnNoDataNoClimb` | return | Copter, T1f | 2026-12-25 | An obstacle stops the aircraft, the data stops, and there is no height for a climb. The aircraft holds. "Straight home" of the pilot and a critical battery end it | Data that is not plausible, and a direction with no data (the GTest has them) |
| `VortexReturnCriticalBattery` | return | Copter, T1f | 2026-12-24 | A critical battery on the way back, in a climb and on a way of the companion lands the vehicle there | The state 2 (the GTest has it) |
| `VortexReturnAlongWall` | return | Copter, T1i | 2026-12-25 | The aircraft flies along a long wall, and a sensor with coarse steps gives equal data for more than 10 m. The data stays good. Control: a sensor that stands still in a stop is found on the flight back, before the first climb | A sensor that stands still in a flight along a wall: no rule can find it |
| `VortexReturnCriticalStart` | return | Copter, T1i | 2026-12-25 | A critical battery starts the Return (`BATT_FS_CRT_ACT` 2). With no obstacle the vehicle lands at home. At an obstacle it lands at the place of the stop | A Return that starts with no data (the GTest has it) |
| `VortexReturnLandsItself` | return | Copter, T1i | 2026-12-25 | The Return itself selects LAND on the way back, in a climb, on a way of the companion, and in the climb with no data. The battery failsafe has no action there. The vehicle can arm again: there was no internal error | The look before a leg (the GTest has the rule) |
| `VortexReturnStopFirst` | return | Copter, T1i | 2026-12-25 | The data stops while the aircraft brakes before an obstacle. The way to the stop is not longer than with good data, and the climb comes after the stop | A leg of the companion that starts in the brake (the GTest has it) |
| `VortexReturnBatteryPad` | return | Copter, T1i | D5, 2026-12-24 | The Return holds at an obstacle, a landing pad is in view, and `BATT_FS_CRT_ACT` is RTL. A critical battery gives LAND, and its descent does not wait for the pad. Control: a LAND of the station with a good battery waits | A pad on the side of the obstacle |
| `VortexReturnMovingPad` | return | Copter, T1i | O3 | The Return holds at an obstacle, and a critical battery gives LAND on a pad that moves. After the loss of the pad the aircraft lands there, also with `PLND_MOV_BATT` 1. Control: with no return before the landing, the same loss gives RTL, and the vehicle lands at home | A return that the vehicle refuses |
| `VortexReturnNoData` | return | Copter, T1i | 2026-12-24 | Data that stops in flight gives one text and the straight flight home. In a stop the vehicle climbs first | The cut-off (`VortexObstacleCutOff` has it in LOITER) |
| `VortexReturnStraightHome` | return | Copter, T1i | 2026-12-24 | "Straight home" of the station acts on the present Return only. In LOITER and BRAKE it is DENIED, and the vehicle still stops. After it, LOITER and the next Return stop | A mission item and a script (the GTest has them) |
| `VortexReturnTotalLimit` | return | Copter, T1i | 2026-12-25 | False obstacles again and again, and ways of 25 m with `RTL_OBS_WAY` 60 m. With a circle fence the vehicle flies three ways, and it refuses the next one when the fence goes off. With no fence it flies two ways and refuses the third one, also after LOITER and a new RTL. The disarm starts the sum again | A fence that goes off in the look before a way (the GTest has it) |
| `VortexVerticalCorrection` | gripper rally | Copter, T1o | 2026-12-25 | An updraft and a downdraft move the vehicle away from its height. The correction down comes to the descent speed (1.5 m/s) and the correction up to the climb speed (2.5 m/s), 0.15 m/s more or less. In a wait, a fast descent and a fast climb the correction is less than 0.5 m/s. A landing ends with the disarm | The speeds of a real vehicle. The landing in an updraft (the land detector tests have it) |
| `VortexGripperValues` | gripper rally | Copter, T1o | 2026-12-25 | Only 0 and 1 move the gripper: COMMAND_LONG, COMMAND_INT, the switch function 19, the upload of a mission and a script. Each other value is refused, and the servo keeps its place | A payload board (the values are examined before the gripper type) |
| `VortexRallyOutsideFence` | gripper rally | Copter, T1o | 2026-12-25 | One text in each Return when the best rally point is outside the fence, with the place of the return. No text with no fence, and no text when a different point is nearer | A polygon fence and the altitude fence. A return with terrain data |
| `VortexPlaceOpenGripper` | gripper rally | Copter, T1o | 2026-12-25 | A payload place with an open gripper gives the text "not released", and the mission continues. A correct delivery gives no such text, also when the item starts again after a mode change, with the servo gripper and the EPM gripper | A payload board (`GRIP_TYPE` 3) |
| `VortexPlaceLoadOnBoard` | gripper rally | Copter, T1o | 2026-12-25 | A payload place that comes to its largest descent, or that has `PLDP_RNG_MAX` and no rangefinder, gives the text "not released, load on board". It releases nothing, and the mission continues. Control: with no limit it releases the load | A payload board |
| `VortexPlaceClimbHangs` | gripper rally | Copter, T1o | 2026-12-25 | After a failed release a line to the ground stops the climb. After 60 s with no progress the mission stops, the thrust goes back to the thrust of a hover, and the vehicle does not land. Control: with a long line it climbs to the start height | A vehicle that hangs less than 1 m above the ground. A line with much elasticity |
| `VortexMissionGripperTexts` | gripper rally | Copter, T1o | 2026-12-25 | The texts of the mission item DO_GRIPPER with a board that confirms, refuses and does not answer, with a board that has no link, and with no servo output. The mission continues | A busy link and a replaced command (the GTest has the replaced command) |
| `VortexWindMessage` | gripper rally | Copter, T1o | 2026-12-25 | WIND comes in the air with the drag parameters. It does not come with no drag parameters, on the ground, in dead reckoning and after the landing. It comes again after the GPS is back | The accuracy of the estimate |
| `VortexDeviceSearchInFlight` | gripper rally | Copter, T1o | 2026-12-25 | A gimbal and a camera that start 70 s after the boot, in flight: the vehicle asks them in 10 s and each 10 s, it gives their names, it moves the gimbal, and then it asks no more | A real gimbal and a real camera |
| `VortexReturnDataGap` | return | Copter, T1k | 2026-12-24 | A gap of 1.5 s in the data, and a wall in the range soon after it. The vehicle stops, and it is never nearer than 2 m | Gaps of other lengths, and the limit of the speed in a gap (the GTest has them) |
| `VortexReturnOverTop` | return | Copter, T1k | 2026-12-24 | The top of an obstacle is 0.7 m below the end of the first climb: the vehicle climbs more, and it is 1 m or more above the top. With a ceiling that is too low it holds with a text. More height lets it fly home | An obstacle that goes away at the ceiling: the vehicle also holds |
| `VortexReturnFenceLock` | return | Copter, T1k | 2026-12-24 | `FENCE_OPTIONS` bit 0 and a breach: a mode of the station is refused, and a critical battery gives LAND. At an obstacle and in the flight home | A LAND of a low battery |
| `VortexReturnLandingStays` | return | Copter, T1k | 2026-12-24 | A critical battery at an obstacle gives LAND, with `BATT_FS_CRT_ACT` 2 and no bit 3 of `FS_OPTIONS`. An RC loss, a station loss, a fence breach and a second low battery do not change it. Control: LOITER of the pilot ends the rule | The action 5 (terminate) of a second battery (the GTest has it), dead reckoning |
| `VortexReturnRoomGone` | return | Copter, T1k | 2026-12-24 | `RTL_OBS_CLIMB` gets 0 in the flight back, after a climb of 10 m: the vehicle waits at its height | A ceiling that comes lower in a climb (the GTest has it) |
| `VortexReturnAltitudeFence` | return | Copter, T1k | 2026-12-24 | The altitude fence less its margin is the ceiling: the vehicle holds there, and no breach comes | The height limit of the EKF (the GTest has it) |
| `VortexReturnSensorUp` | return | Copter, T1k | 2026-12-24 | A sensor that looks up gives the ceiling: `AVOID_MARGIN` below the obstacle above. This is also so if the sensor sees it only in the climb | A real sensor, and an obstacle that a sensor does not see |
| `VortexReturnFenceInStop` | return | Copter, T1k | 2026-12-24 | A fence breach in a stop at an obstacle. `FENCE_ACTION` 1: the wait stays. 4: the return of the fence continues, and the return of the station stops: BRAKE, the wait at the fence, and SMART_RTL | The other fence actions |
| `VortexReturnPositionLoss` | return | Copter, T1k | 2026-12-24 | The GPS is lost in a stop: ALT_HOLD, then BRAKE and a wait when the position is back. With a lost RC link: LAND | Wind, and `FS_EKF_ACTION` 1 and 3 |
| `VortexReturnLinkLoss` | return | Copter, T1k | 2026-12-24 | The RC link and the station are lost in the wait, on the way back and in the climb. The states continue, and the vehicle lands at home | A failsafe with a different action |
| `VortexReturnAfterFenceStop` | return | Copter, T1k | CR-0026 | After a stop at a fence with no SmartRTL, RTL does not stop at a second zone. It stops at an obstacle, and a critical battery lands it there | A rally point |
| `VortexReturnRangefinder` | return | Copter, T1m | 2026-12-24 | `RTL_ALT_TYPE` 1 with a rangefinder: after a climb the vehicle keeps its height above the obstacle | Terrain that is not level, and a rangefinder that loses the ground (the GTest has the rule) |
| `VortexReturnLatePosition` | return | Copter, T1m | 2026-12-24 | No position at the start of the return leg: one text, and the function starts when the position is back | A position that never comes back |
| `VortexReturnHomeMoved` | return | Copter, T1m | 2026-12-24 | Home gets 20 m higher in a stop. The height of the flight home does not change | A home at a different place |
| `VortexStatusLinks` | status | Copter, T1b | CR-0022 | Which link gets VX_FENCE, VX_MODE and VX_FSAFE, with no key, with a key, and on a link that accepts unsigned messages. The rate is 1 Hz | A payload board, the ADS-B receiver, a high latency link and VX_CRASH (`VortexStatusOtherLinks` has them) |
| `VortexStatusOtherLinks` | status | Copter, T1b | CR-0022 | A payload board, the ADS-B receiver and a high latency link get no value, also when the port makes signatures. The signed station gets no VX_CRASH, and the companion gets it | A parachute release, and VX_FWAIT on these links |
| `VortexStatusModes` | status | Copter, T1b | CR-0022 | VX_MODE and VX_FSAFE on the two links: the station, the RC switch, the mode switch, the companion, AUTO_RTL, an RC loss, a station loss, a low and a critical battery, and the end of each link loss | The EKF, dead-reckoning and terrain failsafes, a script and the ADS-B avoidance (the GTest has their classes) |
| `VortexStatusFence` | status | Copter, T1b | CR-0022, 2026-12-24 | A fence stop, VX_FWAIT from 20 s to 0 and the return have one class and one start. An RC loss that lands in the wait has the class rc_lost. A low battery return across the zone keeps the class battery_low | A wait that a person ends |
| `VortexPositionJump` | status | Copter, T1b | 2026-12-25 | A GPS position jumps by 200 m in LOITER, and later it jumps back. The bit "estimated" and its text come in 3 s. Then one text with 200 m (190 to 210) comes, the bit "moved" stays for 10 s, and the end text comes | A real spoofer, a jump of the GPS velocity |
| `VortexPositionLoss` | status | Copter, T1b | 2026-12-25 | With no 3D fix the bit and the text come in 3 s, and the end text comes after the fix. With no data they come 4 s or more before the EKF failsafe | A jammed receiver |
| `VortexPositionUsualFlight` | status | Copter, T1b | 2026-12-25 | Two receivers 4.5 m apart: a change of the EKF lane, a change of the receiver, a flight, RTL and the landing give no text, and VX_POS stays 0 | Receivers with a larger difference |
| `VortexFenceChecksum` | status | Copter, T1b | 2026-12-25 | The vehicle has the values of the three examples in section 3.9. Fences with the same number of points have different checksums. The same fence has the same one after a reboot. An upload that stops, and the fence off, give 0 | The calculation time on a board |
| `VortexStatusGripper` | status | Copter, T1b | CR-0046 | VX_GRIP of a servo gripper: the pilot, the station, the companion, a script, a mission item and a grab by time, each with its source. A change comes 5 times in 27 s. A command with no change gives nothing | A release of a failsafe |
| `VortexStatusGripperBoard` | status | Copter, T1b | CR-0046 | VX_GRIP of a payload board: the station, the pilot, an onboard computer on the link of the station, a mission item, a refused release and one with no answer | A real board |
| `VortexContinueNeedsPause` | status | Copter, T1b | 2026-12-25 | Continue is DENIED in AUTO, GUIDED and BRAKE when nothing is paused. Pause and Continue operate | A pause in a companion segment |
| `VortexStatusPlane` | status | Plane, P1m | CR-0022 | An RC loss gives CIRCLE and RTL with one start. A low battery in the same RTL changes the class | The station failsafe and the EKF check of Plane |
| `VortexPositionPlane` | status | Plane, P1m | 2026-12-25 | A GPS position jumps by 200 m: the vehicle takes DCM and tells it, one text has the step, and EKF3 is active again | The `AHRS_OPTIONS` bits that stop the change to DCM |
| `VortexStatusQuadPlane` | status | QuadPlane, QP | CR-0022 | RTL that selects QRTL at once keeps the class of the station | A flight |
| `VortexStatusRover` | status | Rover, R | CR-0022 | The one general reason of Rover gives rc_lost or station_link_lost | A drive |
| `VortexRuleFenceNoPosition` | safety | Copter, T1m | Fence | With `FENCE_ACTION` 4 and no position the vehicle waits 2 s after a breach, and then it lands. A mode that the pilot selects in the 2 s stays | A position that comes back in the 2 s |
| `VortexRuleFirstBreachFar` | safety | Copter, T1m | Fence | A first breach of 150 m gives LAND at once, with `FENCE_ACTION` 4 and 1. A breach of 50 m gives BRAKE and the wait (control) | The exact limit of 100 m: each breach is 50 m from it |
| `VortexRuleFenceWaitLimits` | safety | Copter, T1m | Limits | `FENCE_BRK_WAIT` 0, 1, 10, 900, 1000 and -1: the time that the vehicle uses. With 0 it stays in BRAKE | The value 0 with a low battery |
| `VortexRuleFenceLimits` | safety | Copter, T1m | Limits | A radius, a ceiling, a margin and a type that limit nothing, or that are wrong, stop the arm with a text | The same values in flight |
| `VortexRuleFenceOffAndOn` | safety | Copter, T1m | Fence | A fence that goes off and on above the ceiling, by the parameter and by the command, gives the breach and BRAKE again, also in the 10 s of the manual recovery. No text says that the breach is cleared | A change by the RC switch |
| `VortexRuleFenceSecondBreach` | safety | Copter, T1m | Fence | A second breach in the 10 s of the manual recovery has its text, BRAKE and the wait at the end of the 10 s, and not before. A breach that ends in time gives nothing. The RTL of an RC loss continues | A landing of a failsafe, and a failsafe of the battery or of the station |
| `VortexRuleFenceSecondBreachThrottle` | safety | Copter, T1m | Fence | The same in STABILIZE with a zero throttle in flight: BRAKE, the vehicle stays armed, and BRAKE stops the fall. Control: a new breach with no manual recovery disarms | A landed vehicle, which disarms |
| `VortexRuleParameterNaN` | safety | Copter, T1m | Limits | A write of NaN or infinity changes no parameter of a safety function | A write over DDS, and a value in a file |
| `VortexRuleFailsafeBits` | safety | Copter, T1m | Status | A real GPS loss gives the bit "navigation" of VX_FSAFE, and a real terrain failsafe gives the bit "terrain" | Dead reckoning |
| `VortexRuleFenceWaitLinks` | safety | Copter, T1m | Status | In the wait an unsigned station link, a payload port, the ADS-B port and USB get no VX_FWAIT. The signed station and the companion get it (control) | A high latency link |
| `VortexRuleLoadStays` | safety | Copter, T1m | Load | An RC loss, an EKF failsafe, a critical battery with its landing, and a thrust loss send no release to the drop board. The station releases, and `FLIGHT_OPTIONS` bit 2 releases (controls) | The mechanism of the board |
| `VortexRuleCompanionMission` | safety | Copter, T1m | R4 | In flight the companion joins and cuts the mission, and a stopped upload changes nothing | An upload over DDS |
| `VortexRuleSigningKeyText` | safety | Copter, T1m | Signing | With a companion port and no signing key the station gets one warning. With a key, or with no port, it gets none | The key of a real aircraft |
| `VortexRuleBuildIdentity` | safety | Copter, T1m | Build | The sum in `@SYS/build.json` is the sum of the image. The text and VBLD agree with the file | The image of a board. The state "pending": `test_build_identity_state.cpp` has it |
| `VortexRuleCutOffRally` | safety | Copter, DDS | R3 | With the RC cut-off on, the companion cannot upload or clear the rally points | A real RC receiver |
| `VortexRuleLossNoPosition` | safety | Copter, DDS | Loss | The companion and the position are lost, and `DDS_LOSS_ACT` is 1: the vehicle lands. With a position it returns (control) | The setting `FS_EKF_ACTION` 2: there the EKF failsafe acts first |
| `VortexRuleHoldEnds` | safety | Copter, DDS | Loss | One table of nine cases for the hold after a companion loss: the time, the companion, the station, the pilot, an RC loss and a low battery | A real companion |
| `VortexRuleLossWaitLimits` | safety | Copter, DDS | Limits | `DDS_LOSS_WAIT` 0, 1, 10, 900, 1000 and -1: the time that the vehicle uses. With 0 it holds | The end of a wait of 900 s |
| `VortexRuleMissionPlane` | vehicle | Plane, P1m | R3 | The companion cannot change or select an item of a mission that a failsafe flies (`RTL_AUTOLAND` 1 and 2). With `RTL_AUTOLAND` 3 it can (control) | `RTL_AUTOLAND` 4: only the unit test has it |
| `VortexRuleMissionQuadPlane` | vehicle | QuadPlane, QP | R3 | As on Plane, with a VTOL takeoff and landing | As on Plane |
| `VortexRuleMissionRover` | vehicle | Rover, R | R3 | As on Plane, in the landing part after an RC loss. In RTL the companion can write the mission, and the vehicle goes home | Smart RTL |
| `VortexRuleUploadQuadPlane` | vehicle | QuadPlane, QP | R4 | An upload in hover and in the VTOL landing: the vehicle continues, and it lands at home | An upload in a transition |
| `VortexRuleUploadRover` | vehicle | Rover, R | R4 | An upload while the vehicle drives, a stopped upload, and a cut after the present item | An upload while the vehicle turns |
| `VortexRuleSegmentResumePlane` | vehicle | Plane, P1m | Segment | The time limit of a companion segment stays when a person selects LOITER and then AUTO | The altitude limits |
| `VortexRuleSegmentResumeQuadPlane` | vehicle | QuadPlane, QP | Segment | As on Plane | As on Plane |
| `VortexRuleSegmentResumeRover` | vehicle | Rover, R | Segment | As on Plane, with HOLD, and also the distance limit | A target of a real companion |
| `VortexRuleFenceOffAndOnPlane`, `VortexRuleFenceOffAndOnRover` | vehicle | Plane, P1m, and Rover, R | Fence | As `VortexRuleFenceOffAndOn`, with the parameter: RTL (Plane) and HOLD (Rover) come again | The fence actions other than these two |
| `VortexRuleFenceSecondBreachPlane`, `VortexRuleFenceSecondBreachRover` | vehicle | Plane, P1m, and Rover, R | Fence | As `VortexRuleFenceSecondBreach`: RTL (Plane) and HOLD (Rover) come at the end of the 10 s, and nothing comes if the breach ended | A return of a failsafe in the 10 s, and the other fence actions |
| `VortexRuleCutOffPlane`, `VortexRuleCutOffQuadPlane`, `VortexRuleCutOffRover` | vehicle | Each vehicle, DDS | R2, R3 | With the RC cut-off on, the companion does not disarm, writes no mission, selects no item and selects no mode | A setpoint over DDS: the companion flights have it |
| `VortexRuleUpdateLockPlane`, `VortexRuleUpdateLockQuadPlane`, `VortexRuleUpdateLockRover` | vehicle | Each vehicle, DDS | S-150 | No source arms in the update lease. The motor test (QuadPlane, Rover) does not start. In a motor test the vehicle is armed, and it refuses a lock | A real motor. Plane has no motor test |
| `VortexRuleSegmentFailsafePlane`, `VortexRuleSegmentFailsafeQuadPlane`, `VortexRuleSegmentFailsafeRover` | vehicle | Each vehicle, DDS | R2 | A companion segment in a mission that a failsafe flies ends at once | Copter: `VortexFaultSegmentFailsafe` |

The fw-e2e flight `copter` also has the scenario
`station_target_stays_when_the_stream_ends`: after the stream of the
companion stops, a newer target of the station stays. It proves this in SITL
on Copter only. It does not prove the case with the RC cut-off.

These scenarios prove that the operator wins (2026-12-25). In
`station_target_takes_control` (Copter, Rover, QuadPlane) the companion streams
its setpoints during the complete flight to the target of the station.

| Flight | Scenario | It proves |
|---|---|---|
| `copter`, `rover`, `quadplane` | `station_target_takes_control` | The vehicle arrives at the target. Each setpoint and each safety mode is refused. The reason is 12, with one count. GUIDED of the station gives the control back |
| `copter` | `station_targets_and_pause_end_control` | Each type of target and the pause. Own targets, a speed and a yaw do not end the control |
| `copter` | `no_loss_action_after_a_station_target` | The heartbeat stops after the target: no loss action |
| `copter` | `station_target_in_a_segment` | The companion stays out until the segment ends. The next segment gives control |
| `copter_latch` | `station_takeoff_takes_control` | A take-off of the station, and GUIDED again after it |
| `quadplane_fw` | `a_station_heading_ends_with_the_next_target` | A heading of the station, then a loss of the companion (a circle at that place) and a target of the companion (it is flown) |

The scenario `loiter_of_the_companion_ignores_the_stick` (flight `copter`) has a
high stick, a low stick, and a low stick with no RC input in LOITER of the
companion: the height does not change. After the middle the stick acts.

In the file column, "access" is `vortex_access_tests.py`, "fault" is
`vortex_fault_tests.py`, "wait" is `vortex_fence_wait_tests.py`, "mission"
is `vortex_mission_tests.py`, "obstacle" is `vortex_obstacle_tests.py`,
"pause" is `vortex_pause_tests.py`,
"remoteid" is `vortex_remoteid_tests.py`, "return" is `vortex_return_tests.py`,
"gripper rally" is `vortex_gripper_rally_tests.py`, "safety" is `vortex_safety_tests.py`,
"companion rule" is `vortex_companion_rule_tests.py`,
"segment" is `vortex_segment_tests.py`, "status" is `vortex_status_tests.py`,
"vehicle" is `vortex_vehicle_safety_tests.py` and "vision" is `vortex_vision_tests.py`.

The safety tests and the vehicle tests did not run at the date of their commit. From
their design, the authors estimate 2150 s of vehicle time for the 14 tests in the
Copter group `tests1m`, and 800 s for the 4 rule tests in the part CopterRulesDDS. The
Plane group `tests1m` also has `VortexSigningExemption`,
`VortexUnsignedLinkRestricted` and `VortexLinkClassAtBoot`, and the Rover suite has
them too. `SAFETY_PARAMETERS` in `vortex_safety_tests.py` is the table of the
parameters of the safety functions, with the test of their limits.

The nine gripper and rally tests are in this tree, gate pending. They have no CI run. The author
estimates 220 s, 100 s, 170 s, 330 s, 200 s, 260 s, 260 s, 230 s and 160 s of vehicle
time for them, in the sequence of the table. They are in `tests1o`, and they run at speedup
10.

The VortexStatus tests of CR-0022 ran in SITL on 2026-12-25 and were green. The
authors estimate 90 s, 120 s, 200 s and 220 s of vehicle time for the four Copter
tests. They are in `tests1b`, which had the shortest run time (230 s on
2026-12-07, against 260 s for `tests1c` before the wait tests).

Seven more Copter tests are in the same group and one is in the Plane group. They
are in this tree, gate pending, and they did not run. The authors estimate these
vehicle times: `VortexPositionJump` 100 s, `VortexPositionLoss` 110 s,
`VortexPositionUsualFlight` 150 s, `VortexFenceChecksum` 110 s,
`VortexStatusGripper` 130 s, `VortexStatusGripperBoard` 120 s,
`VortexContinueNeedsPause` 120 s and `VortexPositionPlane` 90 s. The 840 s of the
Copter tests need approximately 2 minutes at speedup 10, without the reboots.

The 11 tests of `vortex_pause_tests.py` are in this tree, gate pending. They did
not run yet. They are in `tests1n` and run at speedup 8. The authors estimate
5000 s of vehicle time for them, thus about 12 minutes and the build. Their
limits come from the source and from calculations.

The Remote ID tests ran in SITL on 2026-12-25 and were green. The authors estimate
110 s, 270 s, 230 s, 200 s and 260 s of vehicle time for them, in the sequence of
the table. They are in `tests1f`, and they run at speedup 10. SITL has no
Remote ID module: the test plays a
MAVLink module on SERIAL2. [Section 3.11](03-11-remote-id.md#tests) gives what only a
bench test proves.

The authors estimate 5490 s of vehicle time for the 20 wait tests: 2280 s for the 13
tests in `tests1c`, and 3210 s for the 7 tests of a lost position in `tests1o`.
They run at speedup 10. The wait tests ran in SITL on 2026-12-25 and were green,
but `VortexFenceWaitBatteryFirst`, `VortexFenceWaitPositionBack`, the
changed `VortexFenceWaitPositionLoss`, `VortexNoPositionLands`, `VortexNoPositionInLanding`,
`VortexNoPositionReturns` and `VortexNoPositionPerson` are in this tree, gate pending, and they did not run.

The authors estimate 3550 s of vehicle time for the 17 return tests in `tests1f`
and `tests1i`. `VortexReturnAlongWall` has 260 s of it.
`VortexReturnNoDataNoClimb` had a fault in the test. The corrected test was
green in 10 of 10 repeats. The other return tests were green.

The authors estimate 2350 s of vehicle time for the 11 return tests in `tests1k` and the 3 in `tests1m`.
These tests are in this tree, gate pending. They did not run when they were
written (rule M-50).

The authors estimate 1915 s of vehicle time for the 16 obstacle tests in
`tests1h`, and 120 s for `VortexObstacleCutOff`. The obstacle tests ran in SITL
on 2026-12-25 and were green.

Each test with a simulated sensor (obstacle data or a landing pad) runs at
speedup 2 (`SENSOR_SPEEDUP`). The vehicle uses the data for 0.5 s. In 160 repeats
on the runners of CI the longest pause of the test was 0.126 s. At speedup 5
this gave a gap of 516 ms for the vehicle, so a test could fail with no fault of
the vehicle. At speedup 2 the same pause is about 0.25 s of vehicle time.

At its end each of these tests prints the lines "SENSOR RECORD": the largest gap
and the largest age of the data. The vehicle itself gives the time at which a
message arrived (TIMESYNC). A gap of more than 0.5 s that the test made has the
line "TEST ERROR" with its numbers. Read these lines before you examine the
flight code.

These tests are in the fleet since `ede993e815` (gate GREEN, 2026-12-25): the
16 VortexObstacle tests, the 17 VortexReturn tests, `VortexGuidedFenceStop` and
the five tests of Remote ID. No aircraft flew these functions. The new tests of the
wait at a fence and `VortexStatusOtherLinks` are in the fleet since
`f22d5ac267` (gate GREEN, 2026-12-24).

The authors estimate 1300 s, 450 s, 500 s and 300 s of vehicle time for the first four tests of the demand for a landing,
650 s for `VortexLandDetectorSecondUpdraft` and 250 s for `VortexLandDetectorUsualLanding`. `VortexGuidedTakeoffState`
needs 150 s. The land detector tests ran in SITL on 2026-12-25 and were green.
They are in `tests1d`.

The authors estimate 200 s of vehicle time for `VortexPrecLandPlaceReturnUpdraft`.
The landing pad tests and the moving pad tests ran in SITL on 2026-12-25 and
were green. The estimates for more of these tests are: `VortexPrecLandDeck`
60 s, `VortexPrecLandMovingFence` 130 s, `VortexPrecLandMovingLastPart` 150 s,
`VortexPrecLandMovingUpdraft` 200 s, `VortexPrecLandMovingBattery` 300 s and
`VortexPrecLandDeckHeave` 750 s.

The run times of the groups, with 4 to 6 minutes for the build. Measured in the CI before the last
division: `tests1a` 5 minutes, `tests1e` 16, `tests1f` 22, `tests1g` 23, `tests1h` 22, `tests1i` 23,
`tests1j` 22 and `tests2a` 8. Calculated for the groups that changed: `tests1b` 18, `tests1c` 19,
`tests1k` 22, `tests1m` 17, `tests1n` 17, `tests1o` 16 and `tests3a` 20 to 24. On Plane:
`tests1b` 22 and `tests1m` 17. No group must need more than 25 minutes. `tests1l` is a new group with no measured time. The authors
estimate 2000 s of vehicle time for it: 700 s for `VortexLandDetectorSecondUpdraftModes`, 220 s for
`VortexPrecLandWind`, 360 s for `VortexFaultLandingFirst`, 160 s for `VortexPayloadPlaceGroundDrift`, and 50 s to 130 s for each other test. `VortexPrecLandCutOff` and
`VortexObstacleCutOff` run only in the DDS job.

The test groups: the Copter tests of the main table are in `tests2b` of `arducopter.py` (CI
job `sitltest-copter-tests2b`), but the tests with T1b, T1c, T1d and T1f to T1o are in the group
with this name (CI job `sitltest-copter-tests1g` for T1g), and the VortexFault tests (F-24, section
[4.8](#48-fault-tests-in-sitl-f-24)) are in `tests3a` (CI job
`sitltest-copter-tests3a`). The Plane tests are in `tests1b` and `tests1m` of
`arduplane.py` (CI jobs `sitltest-plane-tests1b` and `sitltest-plane-tests1m`). The QuadPlane tests are
in `quadplane.py` (CI job `sitltest-quadplane`).

History: the maintenance window (S-100, S-111, S-118, S-119), the
parameter write ban (S-89) and the DDS authority protocol (S-81, S-112:
request, grant, session, waiting request, trust latch) were replaced by
S-121..S-126 on 2026-12-21. The MAVLink commit `da78b6122a` removed the
test of the window and added `VortexCompanionProtectedParameters`. The
companion link tests of that date proved the trusted companion with its short
operator-only list. R1 replaced that model on 2026-12-23, and the tests
changed with it.

Rules for a Vortex test that uses a second MAVLink link (F-18, CI run
50779629679):

- Open a second link with `vortex_link()` or `vortex_station_link()`.
  These give the link the idle hook `vortex_service_own_link()`: a wait
  on the second link reads the SITL output and sends the autotest's
  heartbeats, as a wait on the autotest's own link does. At speedup 100,
  3 s of wall time is 300 s of vehicle time.
- Do not prove "no answer" with a blind wait. Use
  `vortex_assert_no_answer()`: a message hook records each answer, and
  the positive control (`vortex_assert_answers()`) shows that the vehicle
  processed the frames before it. The old FTP waits of 1.5 s to 3 s were
  followed by a positive control with no answer in
  `VortexUnsignedLinkRestricted` and `VortexCompanionLinkRestricted`.
- A route comes from the first frame of a link. The vehicle reads channel
  0 before the other links in each pass. Prove the route (a positive
  control on the new link) before a frame for it is sent
  (`VortexRouteTableLimit`). A loop with a limit in vehicle time and a
  blocking read of 0.5 s of wall time gets only one try at speedup 100.
- Do not use a text of the boot as the only proof. The vehicle sends a
  text only on a link from which it received a message, or which has
  streams. After a reboot the autotest asks at the moment of the
  reconnect (`detect_and_handle_reboot()`), but a text that comes one
  time has no second try. Use a state that stays, for example the arm
  check, or cause the text again when the link is ready.
- After a landing at a different place the next arm sets the home there.
  Reboot the vehicle before the next flight if the test has places from
  the start (`vortex_return_next_flight()`).
- A change of `MAVn_OPTIONS` bit 0 or bit 14, `MAV_CC_PORT`,
  `MAV_ADSB_PORT` or `MAV_PAY_PORTS` acts after a reboot only (S-114).

Known gaps of the F-18 autotests:

- Review finding F4 (a MAVLink1 port with a stored key is UNSIGNED) has
  no SITL test. The SITL tests have no MAVLink1 port. The lead engineer
  accepted the gap.
- The rule for the RC cut-off with no DDS client needs a build with DDS:
  `VortexCutOffMAVLink` runs only in `test dds`.
- MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN of the companion (U-5) has the
  upstream rule. No Vortex autotest sends it.

Attempts (owner ruling S-115):

- Each Vortex test has attempts=1. A Vortex test that fails one time
  fails.
- Upstream tests keep their upstream internal attempts. S-32 applies at
  the workflow level: a flaky result is a failure, and a CI re-run that
  passes does not count for a merge.
- The upstream tests with attempts > 1 today:

| Test | File | Attempts |
|---|---|---|
| GyroFFTHarmonic | `arducopter.py` | 4 |
| GyroFFTContinuousAveraging | `arducopter.py` | 4 |

Update this table when an upstream merge changes the attempts of a test.

Other tests that the Vortex work added or changed, without the "Vortex" name:

| Test | File | Purpose |
|---|---|---|
| BuildIdentity | `arducopter.py` | F-3: `@SYS/build.json` against the binary |
| TestLogDownloadOldestRemoved | `vehicle_test_suite.py` (QuadPlane) | F-14: the log list after the oldest logs are removed, and after an erase |
| QAUTOTUNEYawRepoint | `quadplane.py` | F-14: the upstream AutoTune fixes |
| VectorNavEAHRSInvalidData | `arduplane.py` | F-14: the VectorNav driver rejects invalid frames |
| AeronEAHRSInvalidData | `arduplane.py` (group `tests1b`) | F-12: the Aeron driver drops frames with a correct checksum and an invalid value. It fails with a floating point exception without the fix |
| PrecisionLanding | `arducopter.py` | Upstream test. It keeps the failure of the first backend now: before, a good second backend removed it. Its pad is at 3.8 m now, and not at 5.7 m: the limit is 5 m. It compares the landing with the place where the simulator has its pad, and the limit is 0.5 m. It sets `RNGFND1_GNDCLR` to the reading on the ground, and the speed at the ground proves the straight end. SITL keeps `SIM_PLD_LAT` and `SIM_PLD_LON` as float, with an error of 1 m or more |
| ScriptStats | `arduplane.py` | Upstream test. The test fix `ebdfa1478a` sets `LOG_DARM_RATEMAX` 0 and `LOG_FILE_RATEMAX` 0 ([chapter 7](07-debug-lessons.md)) |
| TakeoffAuto1 to TakeoffAuto4, TakeoffTakeoff1 to TakeoffTakeoff4 | `arduplane.py` | Upstream tests. The test fixes `8dcffef76e` and `6b0818080d` read the altitude bands from a 25 Hz GLOBAL_POSITION_INT stream ([chapter 7](07-debug-lessons.md)) |
| FlyManual | `blimp.py` | Upstream test. The test fixes `ae87d866ed` and `9c6f2106b5` (F-17) start the right leg from rest, keep the 2 m point fixed and put the 4 m point on the course of the coast ([chapter 7](07-debug-lessons.md)) |

### `VortexAirframeParameters` needs inputs

In GitHub CI, `VORTEX_AIRFRAME_PARM` is not set. Then the test group skips
this test and reports the skip. It is not a pass. A run of the test by its
name fails. The airframe files are not in this repository. They are in the
drone-setup repository, a private repository on GitLab only (owner rulings
S-84 and S-95). The fw-e2e airframe job on AWS sets these environment
variables:

| Variable | Description |
|---|---|
| `VORTEX_AIRFRAME_PARM` | The airframe parameter file |
| `VORTEX_AIRFRAME_SCRIPTS` | The SD card scripts, separated by commas (may be empty) |
| `VORTEX_ADMITTED_SYSID` | The `MAV_SYSID` of the airframe's admission record |
| `VORTEX_AIRFRAME_EXPECTED` | The Python file with the safety values that each aircraft must have |
| `VORTEX_RC_ESTOP` | The RC emergency-stop policy (S-59): "switch" (default) or "none" |
| `VORTEX_GRIPPER_RC_RULING` | The owner ruling that permits an RC gripper switch, if one exists |

The test first compares the file with the safety values of the aircraft. They
are in the file `VORTEX_AIRFRAME_EXPECTED`, which is not in this repository. The
admitted `MAV_SYSID` selects them, not the airframe file. They are a copy by
design: a wrong edit of one value in a setup file makes the test red. A decision
that changes a value changes the copy in the same step. If
`VORTEX_AIRFRAME_EXPECTED` is absent, the test fails and its text tells this. A
value that is decided but can be absent in a file has the line "PENDING" in the
log: an absent value is no fault, a different value is a fault. The test first runs
the self test of that file: it changes each value and expects a fault.

At its end the test moves the cut-off channel of the aircraft. The network port of
the file goes to the test, which is the companion on MAVLink. It selects
GUIDED: refused while the channel is high, accepted while it is low.

The test checks `MAV_GCS_SYSID` 255, the admitted `MAV_SYSID`,
`SCR_LD_CHECKSUM` against the script set, `SCR_RUN_CHECKSUM` -1, the S-59
policy, `ARMING_RUDDER`, and the gripper rules ([section 3.5](03-5-payload-and-gripper.md)).
It then starts the vehicle in SITL with the SITL hardware replacements and
the S-77 battery scale ([chapter 7](07-debug-lessons.md)). The test does
not fly the vehicle. On the ground it does these steps:

1. It loads the file two times, with a reboot between, and reads each
   parameter back.
2. It installs the scripts of the airframe, and reboots.
3. It waits until the pre-arm checks pass with a signing key.
4. It arms and disarms with the sticks.
5. With the policy "none", it arms again, and the signed station sends the
   forced disarm.

F-26 (`9a923eea1d`) changed two parts of the test:

- A parameter that a script of the airframe makes exists only after the
  script ran. The test finds the table prefixes in the scripts of the set.
  It sets and reads such a name after the scripts loaded. A name that does
  not come in 60 s of simulated time, or a refused value, fails the test.
- SITL can simulate the battery monitor types 3 and 4 only. For a
  different type in the airframe file, the simulated vehicle gets
  `BATT_MONITOR` 4, with a text. The load check still reads the airframe
  value.

At the date of its commit, the F-26 change did not run. Its first run is
the fw-e2e airframe job on AWS ([chapter 8](08-open-work.md)).

### How CI runs an autotest

```bash
Tools/autotest/autotest.py build.Copter test.Copter.VortexCompanionLinkRestricted
Tools/autotest/autotest.py build.Plane test.Plane.VortexPlaneNavGuided
Tools/autotest/autotest.py build.Plane test.QuadPlane.VortexQuadPlaneNavGuided
```

Some tests need a special build. `disabled_tests()` skips them in the
suites, with the reason:

| Tests | Build | Where they run |
|---|---|---|
| `VortexUpdateLock`, `VortexAccessUpdateLockSources`, `VortexAccessLeaseInFlight`, `VortexAccessLeaseWatchdog`, `VortexAccessCutOff`, `VortexAccessTimeLimits`, `VortexAccessSetupValues`, `VortexAccessFenceRule`, `VortexFaultCutOffInReturn`, `VortexFaultSegmentFailsafe`, `VortexFaultCompanionAndRCLoss`, `VortexPrecLandCutOff`, `VortexObstacleCutOff` | DDS | `test dds`, part CopterDDS |
| `VortexFaultCompanionLossWait`, `VortexFaultCompanionSilent`, `VortexFaultSilentCompanionMode`, `VortexFaultCompanionOwnHold`, `VortexFaultCompanionPositionBack` | DDS | `test dds`, part CopterLossDDS |
| `VortexFaultDDSLinkLog`, `VortexFaultControlStatus`, `VortexFaultPositionTopics`, `VortexFaultHomeAndOrigin`, `VortexVisionDDS`, `VortexRuleCutOffRally`, `VortexRuleLossNoPosition`, `VortexRuleHoldEnds`, `VortexRuleLossWaitLimits` | DDS | `test dds`, part CopterRulesDDS |
| `VortexCompanionWait` | DDS | `test dds`, parts CopterLossDDS, RoverDDS and PlaneDDS |
| `VortexCutOffMAVLink`, `VortexAccessUpdateLockHold` | DDS | `test dds`, parts CopterDDS, PlaneDDS, QuadPlaneDDS and RoverDDS |
| `VortexRuleCutOffPlane`, `VortexRuleUpdateLockPlane`, `VortexRuleSegmentFailsafePlane`, and the same tests with the names of QuadPlane and Rover | DDS | `test dds`, parts PlaneDDS, QuadPlaneDDS and RoverDDS |
| `VortexAccessScriptPinRomfs` | An applet of ArduPilot in ROMFS (`--embed-copter_terrain_brake`) | `test dds`, part CopterRomfsScript |

The `sitltest-*` jobs of `test dds` (`test_dds.yml`) use the image
`ardupilot-dev-ros` with `microxrceddsgen`, and the targets `dds-sitltest-*` of
`Tools/scripts/build_ci.sh`. The part CopterDDS also runs
`VortexCompanionProtectedParameters` and `VortexOperatorOnlyList`. These two
run in `test copter` also, with no DDS. A run by name does not skip a
disabled test:

```bash
Tools/autotest/autotest.py --waf-configure-args=--enable-DDS build.Copter test.Copter.VortexUpdateLock,VortexAccessCutOff
```

`test dds` ignores a change only in `Tools/autotest/**` (upstream
`paths-ignore`). Start it with workflow_dispatch after such a change.

To run one test on CI, trigger the workflow on your topic branch. To run one
test on AWS, ask the vortex-sim session for an autotest job on your head.

## 4.3 Unit tests

| Test file | Workflow |
|---|---|
| `libraries/AP_ExternalControl/tests/test_authority.cpp` | `test unit tests and sitl building` |
| `libraries/AP_DDS/tests/test_ap_dds_frames.cpp` | `test unit tests and sitl building` (on every board, DDS or not) |
| `libraries/AP_BuildIdentity/tests/test_sha256.cpp` | `test unit tests and sitl building` |
| `libraries/AP_BuildIdentity/tests/test_sha256_differential.cpp` | `test unit tests and sitl building` |
| `libraries/AP_BuildIdentity/tests/test_build_identity_state.cpp` | `test unit tests and sitl building` |
| `libraries/GCS_MAVLink/tests/test_access_model.cpp` | the same |
| `libraries/GCS_MAVLink/tests/test_signed_link_reader.cpp` | the same |
| `libraries/AC_PrecLand/tests/test_precland_limit.cpp` | the same |
| `libraries/AC_PrecLand/tests/test_precland_message.cpp` | the same |
| `libraries/AC_PrecLand/tests/test_precland_drop.cpp` | the same |
| `libraries/AC_PrecLand/tests/test_precland_moving.cpp` | the same |
| `libraries/AC_PrecLand/tests/test_precland_lost.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_segment_limits.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_vtol_ground.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_rover_stop.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_fence_rule.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_loss_wait.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_silence.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_update_lock.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_climb_stick.cpp` | the same |
| `libraries/AP_ExternalControl/tests/test_mode_reason.cpp` | the same |
| `libraries/AP_DDS/tests/test_ap_dds_params.cpp` | the same |
| `libraries/AP_DDS/tests/test_ap_dds_external_control.cpp` | `vortex gtest sanitizers` (the DDS job) |
| `libraries/AP_Mission/tests/test_mission_upload.cpp` | `test unit tests and sitl building` |
| `libraries/AP_Rally/tests/test_rally_upload.cpp` | the same |
| `libraries/AP_Scripting/tests/test_script_checksum.cpp` | the same |
| `libraries/StorageManager/tests/test_key_area.cpp` | the same |
| `libraries/AP_Filesystem/tests/test_sys_storage.cpp` | the same |
| `libraries/AP_Filesystem/tests/test_param_stored.cpp` | the same |
| `libraries/AP_Gripper/tests/test_gripper_confirm.cpp` | the same |
| `libraries/AP_Gripper/tests/test_gripper_place.cpp` | the same |
| `libraries/AP_Gripper/tests/test_gripper_record.cpp` | the same |
| `libraries/AP_Gripper/tests/test_gripper_place_ground.cpp` | the same (in this tree, gate pending) |
| `libraries/AP_Gripper/tests/test_gripper_mission.cpp` | the same |
| `libraries/AP_Baro/tests/test_baro_late_cal.cpp` | the same |
| `libraries/AC_AttitudeControl/tests/test_ground_contact_relax.cpp` | the same |
| `libraries/AC_AttitudeControl/tests/test_landing_demand.cpp` | the same |
| `libraries/AC_AttitudeControl/tests/test_ground_reading.cpp` | the same |
| `libraries/AC_AttitudeControl/tests/test_vertical_limits.cpp` | the same |
| `libraries/AP_BattMonitor/tests/test_battery_critical.cpp` | the same |
| `libraries/AP_Rally/tests/test_rally_choice.cpp` | the same |
| `libraries/GCS_MAVLink/tests/test_exact_param.cpp` | the same |
| `libraries/GCS_MAVLink/tests/test_device_search.cpp` | the same |
| `libraries/AC_AttitudeControl/tests/test_wind_drift.cpp` | the same |
| `libraries/AC_Fence/tests/test_polyfence_upload.cpp` | the same |
| `libraries/AC_AttitudeControl/tests/test_landing_signs.cpp` | the same (in this tree, gate pending) |
| `libraries/AC_AttitudeControl/tests/test_landing_failsafe.cpp` | the same (in this tree, gate pending) |
| `libraries/AC_Fence/tests/test_fence_type_change.cpp` | the same |
| `libraries/AC_Fence/tests/test_fence_off_and_on.cpp` | the same |
| `libraries/AC_Fence/tests/test_fence_names.cpp` | the same |
| `libraries/AC_Fence/tests/test_fence_brake_wait.cpp` | the same |
| `libraries/AC_Fence/tests/test_fence_sum.cpp` | the same |
| `libraries/AP_Arming/tests/test_setup_rules.cpp` | the same |
| `libraries/AP_Vehicle/tests/test_mode_status.cpp` | the same |
| `libraries/AP_Vehicle/tests/test_position_watch.cpp` | the same |
| `libraries/AP_Vehicle/tests/test_battery_land.cpp` | the same |
| `libraries/AP_Vehicle/tests/test_wait_again.cpp` | the same |
| `libraries/AP_OpenDroneID/tests/test_remoteid_rules.cpp` | the same |
| `libraries/AC_Avoidance/tests/test_obstacle_stop.cpp` | the same |
| `libraries/AC_Avoidance/tests/test_return.cpp` | the same |
| `libraries/AC_Avoidance/tests/test_return_leg.cpp` | the same |
| `libraries/AC_Avoidance/tests/test_return_view.cpp` | the same |
| `libraries/AC_Avoidance/tests/test_return_switch.cpp` | the same |
| `libraries/AC_Avoidance/tests/test_return_sum.cpp` | the same |
| `libraries/AP_Proximity/tests/test_proximity_mav_distance.cpp` | the same |
| `libraries/AP_Proximity/tests/test_proximity_mav_setup.cpp` | the same |

`Tools/scripts/vortex_run_gtests.py` finds each GTest by its path. A new
test needs no change there.

`test_authority.cpp` tests `AP_ExternalControl` with a fake vehicle and a
clock that the test drives (through `AP_ExternalControl::now_ms()`, so it
operates the same on each board). The fake vehicle is a temporary
exception (S-57).

The tests follow the model of S-122 to S-126 and the rules R1 to R3
([section 3.1](03-1-companion-control.md)):

| Group | What it proves |
|---|---|
| Control | The companion is in control only while the vehicle is armed, in GUIDED or in a companion segment, the RC cut-off is off and the companion is not lost. Each end of control gives its reason. A new segment item is a new start of control. A script item is never control |
| Operator | A target of the station or a script ends the control with the reason 12 and one count. No mode, no setpoint, no loss action and no wait after it. Only GUIDED of a person gives the control back. In a segment the companion cannot change the mission. The segment, the fence, the arm, the owner of the target and the time limit in the status |
| Mode rule | R2: the cut-off refuses each mode. Disarmed: GUIDED and the safety modes. Armed: a safety mode, only with control or from an own safety mode |
| Mission rule and arm rule | R3: the cases that refuse a mission change. R2: no arm by the pilot in a GUIDED that the companion selected |
| Request | S-126: the text at most one time in 10 s, and no change of the state |
| Watchdog | The setpoint timeout holds and the companion stays in control. A heartbeat or link loss does the loss action one time. The lost state ends at the next heartbeat, a disarm, or a selection of GUIDED or a segment by a person. A segment that no person ordered keeps it |
| Fence | With no fence that limits the distance there is no control: the reason, one text, the hold, the gap of 0.5 s, and the safety actions that stay permitted. In a segment: the skip at its start, and the loss action if it has no time limit |
| Cut-off | The hysteresis, the state with no RC input, the arming check and the input on the channel, no lock-out of the gripper while the DDS client does not run |
| Arm | S-125: the arm is always DENIED. The disarm only on the ground, never forced, in the main thread, with the request number |
| Front door | Each value check, each limit of the vehicle, the altitude floor, the fence, the take-off and the commands |

`test_authority.cpp` has 328 test cases (2026-12-25). Each test name says what it proves:

| Fixture | Count | Tests |
|---|---|---|
| `CompanionControl` | 124 | `InControlWhenArmedInGuided`, `NotInControlWhenDisarmed`, `NotInControlOutsideGuidedOrASegment`, `NotInControlWhileCutOff`, `NoVehicleMeansNoControl`, `PilotModeChangeEndsControl`, `ModeChangeIsSeenByTheNextCommand`, `EachPersonReasonIsAPilotModeChange`, `FailsafeEndsControl`, `AutopilotModeChangeIsOtherModeChange`, `DisarmEndsControl`, `CompanionModeChangeEndsControlWithItsOwnReason`, `StationOrPilotSelectsGuidedAgain`, `CompanionSelectsOnlyASafetyModeInFlight`, `CompanionReplacesOnlyItsOwnSafetyMode`, `GuidedOfAFailsafeIsNotReplaced`, `NoControlInGuidedOfASafetyReason`, `FenceTakesGuidedFromTheCompanion`, `ActiveFailsafeOwnsTheSafetyModeOfTheCompanion`, `ModeRuleReadsTheVehicleNow`, `LostCompanionSelectsNoMode`, `LossActionIsNotReplaced`, `OnTheGroundOnlySafetyModesAndGuided`, `PresentModeIsRefusedAndKeepsItsOwner`, `ModeFromBeforeTheArmIsNotTheModeOfTheCompanion`, `NewModeOfTheCompanionBelongsToItAtOnce`, `AutoIsNeverTheModeOfTheCompanion`, `ModeRuleFollowsTheCutoffFilter`, `MissionOfAFailsafeIsNotChanged`, `MissionThatAFailsafeContinues`, `CutoffRefusesEachMissionChange`, `PilotDoesNotArmInGuidedOfTheCompanion`, `CompanionModeIsCutOffWhileCutOff`, `OwnSafetyModeIsCutOffWhileCutOff`, `CompanionNeverArms`, `ArmRequestOfAThreadIsDenied`, `CompanionDisarmOnlyWhenLanded`, `CompanionDisarmIsCutOffWhileCutOff`, `DisarmRequestOfAThreadIsCarriedOut`, `OnlyOneArmRequestAtATime`, `AbandonedArmRequestIsNotCarriedOut`, `ArmResultGoesOnlyToItsOwnRequest`, `SlowDisarmDoesNotTripTheHeartbeatWatchdog`, `SlowDisarmKeepsAHeartbeatThatCameInIt`, `RequestTextAtMostEachTenSeconds`, `StaleStreamHoldsAndTheCompanionKeepsControl`, `FailedHoldIsCommandedOneTime`, `FreshSetpointsKeepTheWatchdogQuiet`, `GoToTargetNeverTimesOut`, `GoToTargetAfterAStreamStopsTheWatchdog`, `NewerTargetOfTheStationStays`, `CutoffDoesNotStopTheTargetOfTheStation`, `NoLossActionWithATargetOfTheStation`, `LossActionAfterTheControlCameBack`, `SetpointWatchdogActsOnlyInControl`, `StreamStartedOnTheGroundIsWatchedOnceArmed`, `OldStreamDoesNotTripTheWatchdogAfterRearming`, `ConfigChangeTakesEffectWhileRunning`, `RejectedSetpointsDoNotFeedTheWatchdog`, `HeartbeatLossHoldsByDefault`, `CompanionThatNeverSendsAHeartbeatLosesControl`, `NoLossActionWithNoCompanion`, `NoLossActionWhenTheCompanionStoppedBeforeGuided`, `CommandWithNoHeartbeatIsWatched`, `HeartbeatLossRtl`, `HeartbeatLossRtlFallsBackToLand`, `HeartbeatLossRtlFallsBackToHoldWhenNothingElseWorks`, `HeartbeatLossLand`, `HeartbeatLossLandFallsBackToHold`, `LossActionIsTakenOnce`, `HeartbeatLossAfterASetpointTimeout`, `NewEntryIntoGuidedEndsTheLoss`, `DisarmEndsTheLoss`, `LinkLostEndsControl`, `LinkLostWithoutControlDoesNothing`, `HeartbeatLossOutsideControlDoesNothing`, `HeartbeatWithSameCounterDoesNotFeed`, `HeartbeatKeepsControl`, `CutoffEndsControlAndHoldsAStream`, `CutoffHoldsOnlyWhenTheVehicleFollowsTheCompanion`, `CutoffWhileDisarmedDoesNotHold`, `CutoffRefusesEachCompanionCommand`, `CutoffThreshold`, `CutoffHysteresis`, `CutoffKeepsItsStateWithoutRcInput`, `ShortLowValuesDoNotEndTheCutoff`, `CutoffChannelZeroDisables`, `NoRcInputIsNotACutoff`, `PrearmNeedsTheCutoffChannel`, `PrearmNeedsInputOnTheCutoffChannel`, `PrearmPassesWithNoRcByDesign`, `PrearmPassesWhenCompanionIsOff`, `StatusReportsAgesAndCounters`, `ChangeCountFollowsEachChange`, `SurvivesMillisecondCounterWrap`, `OwnHoldWithNoHeartbeat`, `FastEntryEndsTheLoss`, `FastEntryOfASafetyReason`, `FastEntryIsReported`, `FastEntryStartsTheWatchdogsAgain`, `FastArmIsReported`, `FastArmTakesTheSafetyModeOfTheCompanion`, `TargetOfTheOperatorEndsTheControl`, `OnlyAPersonGivesTheControlBack`, `ControlIsBackForTheNextSetpoint`, `OwnTargetsKeepTheControl`, `TargetOfTheOperatorAndADifferentReason`, `RefusedTargetThatStopsTheVehicleEndsTheStream`, `OtherActsKeepTheControl`, `TargetOutsideOfTheControlHasNoEffect`, `ModeChangeAndArmEndTheTargetOfTheOperator`, `TargetAndGuidedBetweenTwoRuns`, `RepositionIsOneAct`, `TargetOfTheOperatorReplacesTheLoss`, `AirspeedIsNoTarget`, `OwnerOfTheTarget`, `EndOfTheTargetOfTheStation`, `NoOwnerOutsideOfTheControl`, `NoMissionChangeOnTheGroundInTheMission`, `PrearmNeedsTheTimeLimits`, `OnlyTheGripperIsOpenWhenTheDdsClientDoesNotRun`, `SetpointWatchdogIsNeverOff`, `HeartbeatWatchdogIsNeverOff`, `TakeoffHeightThatIsNoNumber` |
| `ModeRule` | 1 | `CompleteTable` |
| `MissionRule` | 1 | `CompleteTable` |
| `ArmMethodRule` | 1 | `CompleteTable` |
| `FenceMode` | 1 | `OnlyAPersonTakesTheModeAfterTheFenceIsOff` |
| `CutoffFilterTest` | 3 | `OnAtOnceOffAfterTheTime`, `EachBreakStartsTheTimeAgain`, `MillisecondCounterWrap` |
| `CutoffInOneCycle` | 3 | `HeartbeatLoss`, `LinkLoss`, `CutoffAlone` |
| `CounterWrap` | 5 | `Heartbeat`, `Setpoint`, `Lease`, `RequestText`, `Cutoff` |
| `CompanionThreads` | 1 | `CountsAndStatesAgree` |
| `MissionSegment` | 30 | `SetpointsAreAcceptedInTheSegment`, `NoFenceGivesNoControlInTheSegment`, `SkippedWithNoFence`, `SkipTextHasASpacing`, `NoFenceAndNoTimeLimitDoesTheLossAction`, `NoFenceAndNoCompanionLands`, `NoFenceWithNoLossAction`, `FenceOnAgainContinuesTheSegment`, `NewSegmentStartsTheTimeWithNoFenceAgain`, `NoFenceAndNoActionPossibleHoldsOneTime`, `SegmentEndGivesSegmentEnd`, `SegmentOfAFailsafeIsRefused`, `SegmentInTheLandingOfAFailsafe`, `NewSegmentRestartsTheWatchdog`, `OnlyAPersonEndsTheLoss`, `AutoOfThePersonBeforeTheSegment`, `ActBeforeTheLoss`, `NextSegmentOfALostCompanion`, `PilotModeChangeInTheSegment`, `CompanionCommandsInTheSegment`, `TakeoffIsNotReadyInASegment`, `NoCompanionInTheSegmentDoesTheLossAction`, `HeartbeatLossInTheSegmentDoesTheLossAction`, `GuidedAfterTheSegmentEndsTheLoss`, `TargetOfTheOperatorKeepsTheCompanionOutOfTheSegment`, `EndOfTheSegmentEndsTheTargetOfTheOperator`, `TargetInGuidedDoesNotCountInTheSegment`, `OwnerOfTheTargetInTheSegment`, `TimeLimitInTheStatus`, `NextSegmentWithAWrongHeartbeatLimit` |
| `MissionScriptItem` | 4 | `SetpointsAndFlightCommandsAreNotReady`, `SafetyModesAreDenied`, `NoLossActionInAScriptItem`, `RuleAppliesOnlyWhileArmed` |
| `FrontDoor` | 28 | `AcceptedSetpointsReachTheVehicleAndAreRecorded`, `StreamedVelocityIsWatched`, `VelocityAboveTheLimitIsInvalid`, `ClimbAboveTheLimitIsInvalid`, `AccelerationAboveTheLimitIsInvalid`, `LeanAboveTheLimitIsInvalid`, `RateAboveTheLimitIsInvalid`, `EachRateAxisHasItsLimitAndItsTolerance`, `ClimbRateOfAnAttitudeHasItsLimitAndItsTolerance`, `ThrustOutsideTheBandIsInvalid`, `AttitudeWhileLandedIsNotReady`, `QuaternionThatIsNotARotationIsInvalid`, `PositionBelowTheFloorIsInvalid`, `FloorCanBeSwitchedOffAndDoesNotApplyToARover`, `PositionOutsideTheFenceIsDenied`, `PositionOutsideTheFenceIsNotReadyWhenNotInControl`, `ValuesThatAreNotFiniteAreInvalid`, `MalformedSetpointIsRecordedAlsoWhenNotInControl`, `ValuesThatAreNotCommandedReachTheVehicleAsZero`, `YawIsWrapped`, `VehicleRefusalIsNotReadyOrDenied`, `BodyVelocityIsTurnedByTheYawOfTheVehicle`, `TakeoffNeedsArmedLandedGuided`, `TakeoffChecksItsRealEndPoint`, `LandReturnAndHoldCommands`, `HoldDoesNotTakeTheVehicleFromAMission`, `EndSegmentNeedsAnActiveSegment`, `GlobalPositionThatIsAllZeroIsInvalid` |
| `HeadingFrame` | 1 | `HeadingFrameToNedUsesYawOnly` |
| `UpdateLock` | 15 | `LeaseStopsTheArm`, `CountsDownOneSecondAtATimeInRam`, `ExpiryClearsAndReports`, `WriteOfZeroClears`, `WriteStartsTheCountAgain`, `LeaseHoldsAfterAReboot`, `WatchdogResetInFlightClearsTheLease`, `LeaseHasALimit`, `ValuesNearHoldAreALease`, `HoldHasNoEndByTime`, `HoldAfterALeaseAndALeaseAfterHold`, `HoldStaysAfterARestart`, `WhileArmedNoWriteStartsALock`, `AnArmEndsALockThatStarted`, `NoLeaseWithNoParameter` |
| `FenceControl` | 15 | `NoFenceGivesNoControl`, `FenceThatIsNoLimitGivesNoControl`, `FenceOffEndsControlAndHoldsAPositionTarget`, `FenceOffHoldsAStreamAndATakeoff`, `TargetOfTheStationStays`, `NoLossActionInGuided`, `NoCompanionNoText`, `ShortGapDoesNotEndControl`, `SafetyActionsStayPermitted`, `HoldNeedsEachOtherCondition`, `OtherReasonsComeFirst`, `FenceThatStartsAtTheArm`, `FenceOffAndCompanionLost`, `FastEntryGivesTheTextAgain`, `TargetOfTheOperatorReplacesTheReasonOfTheFence` |
| `LossWaitControl` | 29 | `HoldsThenReturns`, `OffHoldsWithNoEnd`, `OnlyWithTheActionHold`, `NoReturnPossible`, `PersonInTheSameMode`, `TargetBeforeTheLoss`, `StickOfThePilot`, `NewModeEndsTheWait`, `DisarmAndLandingEndTheWait`, `HeartbeatDoesNotStopTheTime`, `NewLossesDoNotStartTheTimeAgain`, `AcceptedSetpointEndsTheWait`, `AcceptedCommandEndsTheWait`, `LowBattery`, `NewValueInTheWait`, `LossBeforeTheVehicleShowsAFlight`, `NoReturnFromTheGround`, `FastEntryEndsTheWait`, `FastArmEndsTheLossAndTheWait`, `AgainAfterALostPosition`, `AgainWithACompanionThatIsBack`, `NotAgainAfterAPerson`, `AgainWithALowBattery`, `AgainWithNoWait`, `AgainWithNoReturn`, `ReturnAgainAfterALostPosition`, `ReturnOfABatteryInTheWait`, `ReturnOfADifferentSource`, `ReturnWithNoWait` |
| `LossWaitSegment` | 13 | `LossReturns`, `NextSegmentHasItsOwnWait`, `JumpOfTheLostCompanion`, `JumpOfAPerson`, `JumpOfAPersonToTheSameSegment`, `NoFence`, `NoFenceAndNoWait`, `LossAtTheStartOfTheNextSegment`, `FenceOnAgain`, `FenceOnAgainWithNoCompanion`, `NoFenceWithATimeLimit`, `AgainAfterALostPosition`, `AgainBeforeTheNextRun` |
| `FenceEndsFlight` | 21 | `HoldsThenReturns`, `WithNoSetpoint`, `ShortGap`, `WaitOff`, `OtherLossAction`, `NoReturnFromTheGround`, `TargetOfTheStation`, `SetpointAfterTheTargetOfTheStation`, `RefusedSetpointAfterTheTargetOfTheStation`, `AirspeedAfterTheTargetOfTheStation`, `SelectionAfterTheTargetOfTheStation`, `GuidedAgainAfterTheLastSetpoint`, `GuidedAgainAfterTheTargetOfTheStation`, `StreamThatStopped`, `StickBeforeTheEnd`, `NoCompanion`, `GuidedOfThePersonWithNoFence`, `PersonEndsTheWait`, `FenceOnAgain`, `FenceOnAgainWithNoCompanion`, `AgainAfterALostPosition` |
| `FenceEndSeenByACommand` | 3 | `Returns`, `FenceOnBeforeTheWatchdog`, `NewModeBeforeTheWatchdog` |
| `OwnHold` | 16 | `HoldsThenReturns`, `HealthyCompanionSelectsTheReturn`, `SilentCompanionSelectsTheReturn`, `HeartbeatEndsTheWait`, `TimeStartsWithTheHold`, `TimeOfTheTextWithNoWait`, `NewHoldHasItsOwnWait`, `LowBattery`, `CriticalBattery`, `NoActionPossible`, `StickBeforeTheSilence`, `StickPulseBeforeTheSilence`, `CutOffBeforeTheSilence`, `FlightAfterTheSilence`, `AgainAfterALostPosition`, `TheUsualRuleAfterIt` |
| `OwnHoldActs` | 1 | `InTheWait` |
| `AgainActs` | 1 | `InTheWait` |
| `OwnHoldStarts` | 1 | `BeforeTheSilence` |
| `SilentCompanion` | 10 | `OneWarningAndNoAction`, `NoHeartbeatSinceTheBoot`, `WarningAtTheArm`, `LossActionHasItsOwnText`, `LinkLossHasItsOwnText`, `NoWarningBeforeTheLossAction`, `ControlDoesNotEndTheSilence`, `SegmentInTheSilence`, `WrongTimeLimit`, `TimeLimitOfTheParameter` |

`test_fence_rule.cpp` tests which fence limits the distance: the complete table
of the fence bits, the radius, each `FENCE_ACTION` of each vehicle, and the end
of a segment with no time limit.

`test_loss_wait.cpp` tests the wait after a companion loss: the limits of the
parameter, each event that ends the wait, the events that do not, the times and
the texts. It also tests the pure rules for the end of the state "lost", for the
hold that the companion selected itself, and for a fence that ends a flight.

`test_segment_limits.cpp` also tests the segment that continues: the item, the
flight and each limit. `test_mission_upload.cpp` tests which limits item belongs
to a segment.

`test_silence.cpp` tests the texts about a silent companion: each condition of the
warning, the text back, the 30 s between two warnings, a bad link for 600 s, and
the text of the loss action. `test_ap_dds_params.cpp` tests the counters of the log
record `DDSL`. It does not compile `AP_DDS_Client.cpp`: only the SITL test proves
the record.

`test_rover_stop.cpp` tests when a Rover stands: the speed, `ATC_STOP_SPEED`, and
the motors with no speed estimate. `test_rally_upload.cpp` and
`test_polyfence_upload.cpp` use the real storage of SITL: a rally upload is all or
nothing, and the number of the fence items is correct at once. The library of the
unit tests has the dummy fence loader, so `test_polyfence_upload.cpp` compiles the
real loader.

`test_climb_stick.cpp` tests the throttle stick in a mode that no person selected:
the low and the high stick, the way through the middle, no RC input, each type of
entry, the disarm and the text. It does not compile the vehicles. Only the SITL
test `VortexAccessThrottleStick` proves that Copter and QuadPlane use the rule.

`test_vtol_ground.cpp` tests the rule for a QuadPlane that waits in GUIDED on
the ground. `test_authority.cpp` tests who takes the mode of a fence action.
The unit tests do not compile `quadplane.cpp`, `system.cpp` and `fence.cpp` of
ArduPlane. Only the flights `quadplane` and `quadplane_fw` prove that Plane
uses the two rules. No test proves the end of the throttle passthrough
(`FENCE_ACTION` 7).

`test_mode_reason.cpp` tests which mode reasons obey FLTMODE_GCSBLOCK: the
station and the companion, and no safety action. It also tests which reasons
are a choice of a person or of the companion (CR-0026). It does not compile the
vehicles. Only the companion flights prove that Copter, Plane and Rover use
the rule.

`test_fence_type_change.cpp` tests the rules for a change of `FENCE_TYPE`
([section 3.7](03-7-other-changes.md#a-change-of-the-fence-type-ac_fence)).
It uses the class `AC_Fence_TypeChange` and a copy of the steps of
`AC_Fence::update_type()` and `AC_Fence::enable()`. It does not compile
`AC_Fence.cpp`: only the SITL tests prove that code.

`test_fence_brake_wait.cpp` tests the class `AC_Fence_BrakeWait`
([section 3.7](03-7-other-changes.md#the-wait-in-brake-at-a-fence-copter)). Its
tables have each combination of the mode, the mode reason, the landing state
and the battery. The tests `FenceStopHome` have the target of RTL after a stop
(CR-0026), with each ModeReason between the stop and the RTL. It does not
compile `ArduCopter/fence.cpp` and `ArduCopter/mode_rtl.cpp`: only the SITL
tests prove that code.

`test_mode_status.cpp` tests the class `AP_Vehicle_ModeStatus`
([section 3.9](03-9-companion-events.md#vx_mode)): the class of each ModeReason,
each pair of failsafes, the bits, the sign and the send rule. It does not
compile the code of the vehicles: only the SITL tests prove that code. A new
ModeReason with no row does not compile.

`test_position_watch.cpp` tests the class `AP_Vehicle_PositionWatch`
([section 3.9](03-9-companion-events.md#vx_pos)): the sum of the steps, each
text, the time between the texts and the bits. It does not compile EKF3 and
AP_AHRS: only the SITL tests prove that code.

`test_fence_sum.cpp` tests the class `AC_Fence_Sum`
([section 3.9](03-9-companion-events.md#vx_fsum)). Its numbers come from
`zlib.crc32()` of Python. `test_gripper_record.cpp` tests the class
`AP_Gripper_Record` ([section 3.9](03-9-companion-events.md#vx_grip)): the bits
and the send rule.

`test_battery_land.cpp` tests the class `AP_Vehicle_BatteryLand`
([section 3.7](03-7-other-changes.md#the-landing-of-a-critical-battery)): each
ModeReason, a person who takes over, a second battery and the lock of
`FENCE_OPTIONS` bit 0. It does not compile `events.cpp` and `mode.cpp` of
`ArduCopter`: only the SITL tests prove that code.

`test_wait_again.cpp` tests the class `AP_Vehicle_WaitAgain`
([section 3.7](03-7-other-changes.md#a-lost-position-in-the-wait)): the 5 s of a good
position, a position that comes and goes, each act of a person, a stick at each place
that nobody moves, a lost RC link and
the end on the ground. It also tests the time to the landing with its texts, the landing
that continues, the last part of a landing, the wait in BRAKE, and the rule that finds a pilot at the sticks
([section 3.7](03-7-other-changes.md#a-lost-position-in-a-flight-copter)). It does not compile `ArduCopter/wait_again.cpp`: only the SITL
tests prove that code.

`test_remoteid_rules.cpp` tests the class `AP_OpenDroneID_Rules`
([section 3.11](03-11-remote-id.md)): each fault, the time between the texts with
random faults, and the arm after a restart in flight. It does not compile
`AP_OpenDroneID.cpp`: only the SITL tests prove that code.

`test_precland_limit.cpp` tests the class `AC_PrecLand_Limit`
([section 3.7](03-7-other-changes.md#the-limits-of-the-landing-pad-copter)):
each limit, each refusal and its text. `test_precland_drop.cpp` tests
`AC_PrecLand_Drop`, the rule of a payload place after a refusal.
`test_precland_moving.cpp` tests `AC_PrecLand_Limit::use_moving()`, the limits of
a pad that moves. `test_precland_lost.cpp` tests `AC_PrecLand_Lost`: the action
with no pad, the battery, and the last part.
`test_precland_message.cpp` tests the values of LANDING_TARGET. The tests look
at the FE_INVALID flag of the processor: a GTest does not stop at a comparison
of a value that is not a number, and SITL does. They do not compile
`ArduCopter/mode.cpp` and `mode_auto.cpp`: only the SITL tests prove that code.

`test_obstacle_stop.cpp` tests the classes `AC_Avoid_ObstacleStop` and
`AC_Avoid_DataWatch`
([section 3.7](03-7-other-changes.md#the-stop-at-obstacles-copter)): the speed
that remains, for each direction and with more obstacles, the stick at the
stop, the speed for each range, and the texts. It does not compile
`AC_Avoid.cpp`, `AC_Loiter.cpp` and the arm check: only the SITL tests prove
that code.

`test_return.cpp`, `test_return_leg.cpp`, `test_return_view.cpp`,
`test_return_switch.cpp` and `test_return_sum.cpp` test the classes of the Return
([section 3.7](03-7-other-changes.md#the-return-around-obstacles-copter)): each
state and its end, a critical battery in each stop, the texts, VX_RETURN, a start
with no position, the ceiling, the height of the flight home, the distances, the own track, the checks of a way, the total limit of the ways, and
the table of the auxiliary function 40. They do not compile `mode_rtl_obstacles.cpp`: only the SITL tests
prove that code. `test_proximity_mav_distance.cpp` tests the rule for one
distance of OBSTACLE_DISTANCE. `test_proximity_mav_setup.cpp` tests the ignore
zones and `PRXn_MAX`.

`test_param_stored.cpp` tests the file `@PARAM/param.pck?stored=1` with its own
parameter table and its own reader of the format: the saved values, the
defaults, the vectors, all bits of an INT32, the names of a function that is
off, `start` and `count`, a block that is read again, and a save while the file is
open. It also tests a storage with 4 to 24 free bytes, for each type:
`can_save()` gives the result of the save, and a save that fails writes nothing.
An upload that is not complete gives an error and changes no parameter.
It does not compile `GCS_Param.cpp` and `AP_DDS_Client.cpp`: only the SITL test
proves the PARAM_ERROR.

`test_update_lock.cpp` tests each value of `DDS_UPD_LOCK` (int16) and the writes of
it: only 30000 has no end by time.

`test_access_model.cpp` tests the access model of
[section 3.2](03-2-mavlink-rules.md#the-access-model): each table, each row,
the near misses of names and paths, each source class, the forward rules and
random inputs.

`test_signed_link_reader.cpp` tests the header check of
[section 3.2](03-2-mavlink-rules.md#the-header-check-on-a-link-with-signatures).
It sends 30 messages and removes one piece at each place of the first message.
After 5 messages the reader must accept messages again. The largest number in the
calculation is 4. The test
does not compile `GCS_MAVLINK::update_receive()`: only
`VortexSignedOverRadioBridge` proves that the link uses the check.

## 4.4 ROS 2 tests

The `colcon build/test` workflow builds the ROS 2 workspace from this
repository and the pinned DDS agent, and runs `ardupilot_dds_tests`
([section 8.8](08-open-work.md#88-f-15-the-pinned-inputs-of-the-colcon-job)).
Each test has 300 s.
The test step has 20 minutes. See [section 3.8](03-8-ros2-packages.md).

`test_parameter_service.py` was changed by design (R1, and the ruling of
2026-12-24). It checks that `ATC_INPUT_TC`, `MOT_HOVER_LEARN`,
`FENCE_ENABLE`, `DDS_HB_TIMEOUT` and `LOIT_SPEED_MS` are refused with the
reason "operator-only", and that each value stays. It writes `DDS_UPD_LOCK`
from an integer and from a double. A value above 16 bits becomes the longest
lease. The value 30000 stays, and a time does not replace it. A value that is not
finite changes nothing. The test does not check
the refusal while the vehicle is armed.

`DDS_UPD_LOCK` has the type int16. Thus no test with a vehicle writes an
int8, an int32 or a float over DDS now. `test_ap_dds_params.cpp` proves these
types. No test proves the answers "Busy, try again" and "Parameter storage is
full".

## 4.5 The fw-e2e job on AWS

The vortex-sim session runs
`Tools/ros2/companion_control_tests/aws/fw_e2e_job.sh` on the vortex-sim AWS
account. It is the end-to-end gate for flight code. The workflow
[vortex companion flights](#vortex-companion-flights) flies the same flights
on each push, so that a fault shows before the gate. It does not replace
this job.

| Phase | Flights |
|---|---|
| companion | The Copter, Rover and QuadPlane flights over UDP and serial |
| ppp | The Copter, Rover and QuadPlane flights with DDS and MAVLink on one PPP link. It needs root and a separate PPP build |

The phase vdca was removed on 2026-12-24 with the cloud arming lock. It had
the scenarios of `scenarios_copter.py` with the script of the lock. The
flight `copter` has the same scenarios, also with a Lua script.

The list of the flights is in three places that must agree:
`COMPANION_FLIGHTS` in `fw_e2e_job.sh`, the flight table in `run.py`, and
`AWS_PHASE_SETS` in `Tools/scripts/vortex_fleet_gate.py`. The example record
`Tools/scripts/vortex_gate_aws_record.example.json` has each flight too.
The matrix of the workflow `vortex companion flights` also names each
flight. Its last job compares the results with `AWS_PHASE_SETS`.

### The companion scenarios

Each flight gives one result for each scenario and one for the stall check
(`harness_never_stalled`). `python3 run.py --list` prints the names. Use
it, not a table in a book, as the reference for a gate run.

The scenarios follow the model of S-122 to S-126 and the rules R1 to R3
([section 3.1](03-1-companion-control.md)). They test these rules in SITL:

- The companion is in control only in GUIDED or in a companion segment,
  armed, with the RC cut-off off. It selects GUIDED on the ground, the
  station arms, and the companion takes off.
- In flight the companion selects only a safety mode, with control or from
  its own safety mode. It does not replace a mode of the pilot, the station,
  a failsafe or the loss action. It cannot select GUIDED or AUTO.
- On the ground it selects a safety mode or GUIDED. The sticks do not arm in
  that GUIDED. The control request gives the text to the station, and a
  mode choice of the station gives control.
- The arm service always fails. The disarm operates on the ground only.
- The setpoint timeout holds, and the companion stays in control. A
  heartbeat or link loss gives the loss action, and the next heartbeat
  ends the lost state.
- A failsafe of the vehicle takes the vehicle from the companion (F-24).
  The flight `copter_failsafe` proves this for the RC loss, the GPS loss,
  the EKF failsafe, a breach of the circle fence, a low battery and a
  critical battery. See "The failsafe flight" below.
- The input checks, the vehicle limits, the altitude floor and the fence.
- The RC cut-off refuses each command, also the gripper command on the
  companion's MAVLink link (S-101).
- The companion writes the update lease while disarmed. It writes no tuning
  parameter and no parameter off the permitted list, over DDS and MAVLink
  (R1, and the ruling of 2026-12-24).
- FLTMODE_GCSBLOCK stops a safety mode of the companion over DDS (Copter,
  Rover, QuadPlane in hover and in forward flight). It does not stop the loss
  action (Copter, Rover).
- A companion segment ends at its limit or with `CMD_END_SEGMENT`. In a
  `MAV_CMD_NAV_SCRIPT_TIME` item each command gets NOT_READY.

A new scenario must follow these rules, or it can fail or pass with no
proof ([lesson 7.22](07-debug-lessons.md#722-the-control-status-is-a-state-not-an-answer)):

- The control status is up to 200 ms old. Read the count of refusals before
  a request with `refusals_before()`, not with `rejected()`.
- `last_result` has only the last result. Stop the stream before you check
  the result of a different request.
- A text (MAVLink) and the status (DDS) come on two links. Wait for the
  value in the status after the text.
- The vehicle must be stopped before its speed is the proof of a stream.

The scenarios `cable_unplugged_in_flight_and_plugged_back` and
`pppd_restarts_in_flight` also prove that no setpoint from before the loss of
the link flies the vehicle after it. The unit test of `AP_DDS_Entity_Gate`
(`test_ap_dds_params.cpp`) has the rule. Only these flights have the path
through the DDS client.

The scenario `short_link_loss_bounds_an_old_setpoint` has a loss of 0.9 s.
The session stays, because the vehicle ends it 1.5 s to 2.0 s after the last
answer. The agent then sends the setpoints of the loss, and the vehicle flies
them. The scenario proves for a velocity setpoint that `DDS_SP_TIMEOUT`
bounds the time, the speed and the distance. The stamp of the setpoints is 0,
so the vehicle does not check their age. It also proves that
the control status comes again in 1 s. The unit tests of
`AP_DDS_Stream_Watch` have the decision, and only this flight has the path
through the client library.

The scenario `short_link_loss_refuses_a_late_target` has the same loss with a
position target that has the vehicle time in its stamp (CR-0023). The vehicle
refuses it with DENIED and does not move. The same target with a new stamp
flies the vehicle, so only the age was the cause. The harness makes the stamp
with `Companion.vehicle_stamp()`. Each other setpoint of the harness has the
stamp 0. The unit tests of `AP_DDS_Stamp_Check` have the limits, the step of
the clock and the wrap. No scenario has a late service request.

The scenario `a_restart_of_the_autopilot_forgets_the_target` of
`copter_implicit` restarts the autopilot while the client streams a position
target. The vehicle refuses the stream on the ground. In the next flight no old
target moves the vehicle. The simulator starts again at its start place, so it
does not prove a restart in flight. The clock ratio in the report of the flight
uses only the rows before the restart.

Three scenarios of `copter_ppp` have the landing pad (O4).
`landing_pad_of_the_companion_is_used` lands on a pad at 3 m, after the station
selected LAND. `cut_off_stops_the_landing_pad` and `landing_pad_data_stops` stop
the correction, and the vehicle goes straight down. The companion sends
LANDING_TARGET over the PPP link with the vehicle time. The flight has the
analog rangefinder of SITL: without it the vehicle uses no pad.

The counts below include the stall result of each flight. They are the
counts of this tree (R1 to R3, O4, the fence that control needs, and the target
of the station):

| Phase | Flight | Results |
|---|---|---|
| companion | `copter` | 67 |
| companion | `copter_implicit` | 11 |
| companion | `copter_latch` | 10 |
| companion | `copter_failsafe` | 12 |
| companion | `rover` | 21 |
| companion | `quadplane` | 18 |
| companion | `quadplane_fw` | 14 |
| companion | `copter_serial` | 62 |
| companion | `rover_serial` | 21 |
| ppp | `copter_ppp` | 77 |
| ppp | `rover_ppp` | 21 |
| ppp | `quadplane_ppp` | 18 |

The phase totals are companion 236 and ppp 116. The total is 352. Without the
12 stall results, the total is 340. Before the restart scenario, the fence wait
scenario, the scenario for the throttle stick in LOITER (3) and the scenarios for the
target of the station (14) the total was 333.
Before the fence rule and the three landing
pad scenarios of 2026-12-24 the total was 303. Before 2026-12-24 the total was
360,
with the 58 results of the phase vdca. Before the rulings of 2026-12-23 the
total was 341. The old flight names did not change. The flight
`copter_latch` keeps its name, but it has no latch now: it proves the
failsafe and crash cases, and the fence that control needs.

The harness sets a circle fence of 2000 m for each flight (`harness.py`). The
values are for the tests only.

In the QuadPlane flights:

- The take-off command comes 6 s after the arm, because the upstream landing
  detector has a limit of 5 s.
- After the fence return in GUIDED and the fence off, the aircraft stays in
  GUIDED with no control of the companion, also with the fence on again. GUIDED of the station then gives
  control.
- A scenario that needs a disarmed aircraft or forward flight makes that state
  itself. Thus a failure of an earlier scenario does not cause its failure.

#### The failsafe flight (F-24)

The flight `copter_failsafe` (`scenarios_copter_failsafe.py`) has its own
parameter set, because its scenarios change the state of the vehicle. The
set has the failsafe values of both aircraft (the files `sentinel-cube.parm`
and `ranger-cube.parm` in the drone-setup repository): `FS_OPTIONS` 24,
`FS_EKF_ACTION` 2, `FS_DR_ENABLE` 4, `FS_DR_TIMEOUT` 30,
`BATT_FS_LOW_ACT` 2 and `BATT_FS_CRT_ACT` 1. The battery limits are the
RANGER values with the scale 0.5, because a SITL battery has 12.6 V at most
(S-77): `BATT_LOW_VOLT` 10.0 and `BATT_CRT_VOLT` 9.5.

In each scenario the companion is in control in GUIDED and streams a
velocity setpoint. The scenario starts the failsafe and checks these points:

1. The mode of the failsafe wins over GUIDED.
2. The control status shows that the companion is not in control, with the
   reason FAILSAFE.
3. 30 setpoints of the stream get the result NOT_READY.
4. The cause goes away. The companion stays out of control for 3 s.
5. The mode service of the companion refuses GUIDED and each safety mode
   (DENIED, R2), and a control request gives no control.
6. The station selects GUIDED. The companion is in control again and flies
   the vehicle.

| Scenario | Cause and how the test starts it | Mode that the test expects | Source of the expected value |
|---|---|---|---|
| `rc_loss_takes_the_vehicle_from_the_companion` | `SIM_RC_FAIL` 1 with `FS_THR_ENABLE` 1 | RTL, SMART_RTL or LAND | `FS_THR_ENABLE` 1 is RTL. Bit 2 of `FS_OPTIONS` (continue in GUIDED) is not set in 24 |
| `gps_loss_takes_the_vehicle_from_the_companion` | `SIM_GPS1_ENABLE` 0 | ALT_HOLD, then BRAKE when the position is good. LAND if ALT_HOLD is not possible | `FS_EKF_ACTION` 2. `failsafe_ekf_event` in `ArduCopter/ekf_check.cpp` |
| `ekf_failsafe_takes_the_vehicle_from_the_companion` | `FS_EKF_THRESH` 0.001 | ALT_HOLD, and the text "EKF Failsafe". Then BRAKE | `FS_EKF_ACTION` 2. The threshold is far below the variance of a steady hover, so the check fails after 10 iterations at 10 Hz |
| `circle_fence_breach_takes_the_vehicle_from_the_companion` | The vehicle is 40 m from home. `FENCE_RADIUS` 30, `FENCE_ACTION` 1, then the fence is enabled | RTL, SMART_RTL or LAND | `FENCE_ACTION` 1 is RTL or land. 40 m is more than 30 m plus `FENCE_MARGIN` 2 m |
| `battery_low_takes_the_vehicle_from_the_companion` | `SIM_BATT_VOLTAGE` 9.8 | RTL, SMART_RTL or LAND, and the text "Battery 1 is low" | `BATT_FS_LOW_ACT` 2. 9.8 V is below 10.0 V and above 9.5 V. The failsafe waits `BATT_LOW_TIMER` (10 s) |
| `battery_critical_lands_the_vehicle_and_ends_the_companion_control` | `SIM_BATT_VOLTAGE` 9.2 | LAND, and the text "Battery 1 is critical". The landing continues and the vehicle disarms | `BATT_FS_CRT_ACT` 1. 9.2 V is below 9.5 V |

Three more scenarios have two faults:

| Scenario | What it expects |
|---|---|
| `dds_link_loss_in_the_takeoff_climb_holds` | The DDS agent stops in the take-off climb. The climb stops and the vehicle holds in GUIDED |
| `companion_loss_then_rc_loss_returns` | The companion stops, and the vehicle holds. Then an RC loss gives the return. The companion that comes back gets no control |
| `rc_loss_then_companion_loss_keeps_the_return` | An RC loss gives the return. Then the companion stops. The return goes on with no loss action |

The scenario `fence_wait_and_its_return_refuse_the_companion` has `FENCE_ACTION` 4.
In the wait at the fence and in the return after it, the companion gets a refusal
for each setpoint, mode, command and parameter write. The return comes at the
end of the wait.

The last scenario is the landing: the voltage returns to 12.5 V, and the
companion still cannot stop the landing with GUIDED. The time of the flight
is not measured yet. An estimate from the wait limits: 10 minutes, with the
start of the SITL.

The flight does not test these things:

- The dead-reckoning action (`FS_DR_ENABLE`). The autotest
  `VortexFaultDeadReckoning` has it.
- An RC loss in AUTO, in RTL or in LAND. These cases are autotest cases
  (item F-24, part A), not companion cases.
- The fence breach with the altitude fence. The flight `copter_latch` has it
  (`fence_action_ends_control_with_failsafe`).
- A failsafe in a companion segment of a mission. The autotests
  `VortexFaultFenceInSegment` and `VortexFaultCompanionAndRCLoss` have two
  such cases.

The expected values of this flight come from the code and the parameters
named in the table. The flight was not built and not run when the item was
made. It is a part of the AWS gates of fleet `0ecdbdd169` and
`67859ab324` (GREEN, 2026-12-24). Do not widen a limit without a physical reason with numbers.

A scenario that must now fail by design is changed to expect the refusal,
and marked "inverted by design" with the ruling id.

Inputs, as environment variables: `RESULTS` (default `/results`), `WS`
(default `/ws`), `AP`, PPP_BUILD (default `/opt/build_ppp`) and `PHASES`
(default "companion ppp"). The job sources ROS 2 Jazzy.

The job refuses an unknown phase name in `PHASES`, and a `PHASES` value
with no name. It then stops at the start with a message and exit status 2
(F-23). Before F-23, a wrong name skipped the phase with no message.

Outputs, in `$RESULTS`:

| File | Contents |
|---|---|
| `environment.txt` | Date, fork commit with `git describe --dirty`, host, CPU count, phases |
| `<phase>.exit_code` | The exit status of each phase |
| `manifest.json` | The facts of the job: the fork commit and its dirty state, the start and end times, the phases asked, each phase exit code, the passed and total counts of each flight, the byte count of each `stalls.log`, and the Python and ROS versions (F-23) |
| `verdict.json` | "pass" (true or false) and the list of reasons (F-23) |
| `job.err` | The last command at any exit of the job |
| `<phase>/<flight>/` | `flight.csv`, `statustext.log`, `sitl.log`, `agent.log`, `pppd.log`, the dataflash log, `stalls.log`, `link_budget.json` (PPP) |
| `<phase>/results.json` | The result of every scenario |

At the start, the job removes the old `*.exit_code`, `verdict.json` and
`manifest.json` files in `$RESULTS`. It removes no other file. `run.py`
removes the `results.json` of an earlier run. Thus the results of an earlier
run are not read as the results of this run.

### The verdict of the job (F-23)

At the end of the job, `aws/fw_e2e_verdict.py` writes `manifest.json` and
`verdict.json`. "pass" is true only when all these are true:

- each asked phase has the exit code 0;
- each flight of each asked phase has a result with passed equal to total,
  and total more than 0;
- the `stalls.log` of each such flight exists and is empty;
- the fork tree is the commit as it is. A dirty fork tree is a failure of
  the verdict: a tracked file is different from the commit, or git gave no
  answer.

The first three are the AWS rules of the gate record tool
([chapter 5](05-change-workflow.md)). The keys "fork_commit", "phases",
"sets" and "stalls" of `manifest.json` have the form of one run in the AWS
record of that tool.

| Exit status of the job | Description |
|---|---|
| 0 | "pass" is true |
| The largest phase exit status | A phase failed |
| 1 | No phase failed, and "pass" is false |
| 2 | `PHASES` has an unknown name or no name. No phase started |

> **CAUTION:** Before F-23 (`20b8324f80`), the exit status of
> `fw_e2e_job.sh` was 0 also when a phase failed. Its last command was a
> `grep` of the exit code files. For a run of a head without F-23, read
> each `<phase>.exit_code` file and each `stalls.log`. The vortex-sim job
> makers read them (vortex-sim fix 1431a5f).

### The results of a flight (F-23)

- The harness prints `AHRS_EKF_TYPE`, `EK2_ENABLE` and `EK3_ENABLE` at the start
  of each flight, and the flight fails if they are not 3, 0 and 1: the record
  shows the EKF of the run. This is not a result of its own.
- Each flight has one more result, `harness_never_stalled`. It is PASS only
  when `stalls.log` exists and is empty. A stall of the harness voids the
  timing of the flight.
- After each flight, the runner compares the result names with the expected
  names. A scenario with no result gets the result MISSING, and the flight
  fails.
- A flight process that gives no result file fails the run, also when its
  exit status is 0.
- `--only` with a name that matches no scenario of the asked flights stops
  `run.py` with a message.
- `run.py --list` prints the expected result names of each flight as JSON.
  It starts no flight. It needs the job image, which has rclpy,
  ardupilot_msgs and pymavlink. It does not need a SITL build.

```bash
python3 run.py --list
python3 run.py --list copter rover
```

> **CAUTION:** The suite total of this tree is in section 4.5, with the
> scenarios. Step 1 (`abf4282edf`) has 235: companion 129, ppp 68
> and vdca 38. F-23 gave each of the 11 flights one more result, with no
> change of a scenario or a time limit. A run of a head without F-23 has
> the total 224: companion 122, ppp 65 and vdca 37. Use the total that
> applies to the head of the run.

A gate run is green only when all these are true:

- the image is built from the head as it is, with no overlay;
- every scenario of every phase passes;
- every `stalls.log` is empty;
- the verdict of the job is "pass";
- the head of the run is the gated commit.

The coordination log gives each run an id, for example
fwe2e-cand-item-20261208T043130Z (suite 224 of 224; the total was 224 at
that time). Write that id in the merge commit message.

The vortex-sim session also runs item jobs on AWS: the airframe job
(`VortexAirframeParameters` with the inputs above), item autotests, and
STM32 host checks for the payload board. Their scripts are in vortex-sim,
not here.

At the date of the F-23 commits, the F-23 changes to this job and to the
flights did not run. The gate of step 1 (`abf4282edf`) had an AWS run with
them.

## 4.6 The GitHub workflows

| Workflow (name) | File | Why it matters to Vortex |
|---|---|---|
| test copter | `test_sitl_copter.yml` | Most Vortex autotests (`sitltest-copter-tests2b`) and the fault tests (`sitltest-copter-tests3a`) |
| test plane | `test_sitl_plane.yml` | Plane and QuadPlane Vortex tests, F-14 tests |
| test rover, test sub, test blimp, test tracker | `test_sitl_rover.yml`, `test_sitl_sub.yml`, `test_sitl_blimp.yml`, `test_sitl_tracker.yml` | Upstream tests on the shared code, and the Vortex tests on Rover (`sitltest-rover-tests1m`) |
| test ap_periph | `test_sitl_periph.yml` | DroneCAN and AP_Periph. CANGPSCopterMission found the SITL CAN race |
| test unit tests and sitl building | `test_unit_tests.yml` | Unit tests, SITL builds |
| test dds | `test_dds.yml` | DDS builds. The Vortex `cube` job proves that the Cube Orange+ image builds, fits the flash and has no failure-creation code. It keeps no image (F-23). The five Vortex `sitltest-*` jobs run the tests that need DDS on a build of each vehicle (S-150, U-19, section 4.2) |
| colcon build/test | `colcon.yml` | ROS 2 DDS tests, with Vortex time limits |
| test chibios | `test_chibios.yml` | Flight controller builds |
| test scripting | `test_scripting.yml` | Lua checks |
| test scripts | `test_scripts.yml` | Python checks of `Tools` |
| test size | `test_size.yml` | Image size |
| vortex companion flights | `vortex_companion_flights.yml` | The 12 end-to-end companion flights on each push to `vortex/**`. See [below](#vortex-companion-flights) |
| vortex docs check | `vortex_docs.yml` | The docs check ([chapter 6](06-docs-check.md)). Each push to `vortex/**` and each pull request |
| vortex gtest sanitizers | `vortex_sanitizers.yml` | R7: each GTest with the sanitizers ([section 4.9](#49-a-test-for-each-rule-r7)) |
| vortex static analysis | `vortex_static.yml` | R7: zero findings on the Vortex code |
| vortex mutation check | `vortex_mutation.yml` | R7: each rule has a test that fails when the rule changes |
| vortex sim-only check | `vortex_sim_only.yml` | The flown image is byte-identical after SITL-only changes, and a one-byte flight code change is caught |
| vortex release image | `vortex_release_image.yml` | F-23: two builds of the Cube Orange+ image in a pinned container, a byte compare, and the image artifacts. Each push to `vortex/**` |
| vortex fleet gate | `vortex_gate.yml` | F-23: makes the gate record and the commit status of one commit. workflow_dispatch only ([chapter 5](05-change-workflow.md)) |

The workflow files are in [.github/workflows](../../../.github/workflows).
Many workflows have path filters. A push that changes only some paths
starts only some workflows. For a gate, each expected workflow must have a
run on the gated commit itself, so a person starts the others with
workflow_dispatch ([chapter 5](05-change-workflow.md)).
`Tools/scripts/vortex_gate_workflows.json` has the list of the 27 expected
workflows, and the names of the jobs of test copter, test plane, test rover and
test dds. The workflow `test size` is not in that list: it starts only
for a pull request or with workflow_dispatch.

The workflow `vortex docs check` has a second job since F-23, "gate tool
self test". It runs the self test of the gate record tool, a syntax
check of `aws/fw_e2e_verdict.py` and the self test of `ci/flight_report.py`
on each push. A third job, "source checks",
needs no build. It compares the lists of the aux functions that select a
mode (S-93). It checks that seven defaults have no value of a drone model
(`vortex_check_presets.py`). It checks the security rules of the workflows. It runs the self
tests of the static analysis and mutation tools. It compares the mutant list
with the code.

### `vortex companion flights`

The workflow `.github/workflows/vortex_companion_flights.yml` flies the 12
flights of the fw-e2e job on each push to a `vortex/**` branch. A push that
changes only `.md` files does not start it. Before this workflow, only the
AWS job at the gate flew them.

| Job | What it does |
|---|---|
| build dds | The DDS agent and `ardupilot_msgs`, and Copter, Plane and Rover SITL with DDS |
| build ppp | Copter, Plane and Rover SITL with DDS and PPP |
| flights copter | `copter` |
| flights copter-failsafe | `copter_implicit`, `copter_latch`, `copter_failsafe` |
| flights copter-serial | `copter_serial` |
| flights rover | `rover`, `rover_serial` |
| flights quadplane | `quadplane`, `quadplane_fw` |
| flights copter-ppp | `copter_ppp`, in a privileged container |
| flights rover-quadplane-ppp | `rover_ppp`, `quadplane_ppp`, in a privileged container |
| all flights | It reads the results of all the flight jobs |

No flight is left out. `pppd` operates on the runner in a privileged
container: the Rover autotest NetworkingWebServerPPP does the same in
`test rover`.

Each flight job uses `ci/run_flights.sh`. The job is green only when all
these are true:

- the phase has the exit code 0. The flights of a job have 30 minutes. At
  that limit the exit code is 124;
- `aws/fw_e2e_verdict.py` gives "pass": each flight has passed equal to
  total, and each `stalls.log` is empty;
- `ci/flight_report.py` finds a result for each flight, and each is PASS.

`ci/flight_report.py` writes each result that is not PASS to the log, with
its name and text. It writes a table to the summary of the job. The job
"all flights" does this for all the flights together. It needs a result for
each flight of `AWS_PHASE_SETS`. A flight that is not in the matrix, or a job
that did not start, thus gives a failure.

Each flight job keeps its text logs and `flight.csv` for 14 days. It keeps no
`.BIN` log.

The differences to the AWS job:

| | GitHub | AWS |
|---|---|---|
| ROS 2 | Humble, Python 3.10, in the container of `colcon build/test` | Jazzy, Python 3.12 |
| Processors | 4 for one flight | 16 for one flight |
| Sequence | 7 jobs at the same time | One flight after the other |

#### The time limits on a slow runner

The simulator runs in real time (`SIM_SPEEDUP` 1). Two clocks are in a
flight:

- The clock of the runner: each wait limit and each hold time of the
  harness, the heartbeats (10 Hz) and the setpoint stream (20 Hz).
- The clock of the simulator: the watchdogs of the vehicle
  (`DDS_SP_TIMEOUT`, `DDS_HB_TIMEOUT`), the failsafes, the topic rates and
  the movement.

`ci/flight_report.py` compares the two clocks with `flight.csv`. It gives a
warning if the simulator ran below 0.9 of real time in 5 s. The warning
changes no result. These limits are the first at risk:

| Limit | Value on AWS (2026-12-23) | What a slow runner does |
|---|---|---|
| The harness never stops for more than 1.5 s (`harness_never_stalled`) | No stall | A stop of the runner fails the flight |
| The setpoint stream has no gap above `DDS_SP_TIMEOUT` (0.5 s) | Not measured | A gap makes the vehicle hold in the middle of a scenario |
| `published_topic_rates`: 8 Hz to 11 Hz, and 20 Hz to 35 Hz | 9.6 Hz and 26.8 Hz | A simulator below 0.83 of real time fails it |
| The loss of the companion 1.6 s to 3.2 s after the last heartbeat | 2.0 s | A simulator below 0.63 of real time fails it |
| The hold text in 2.0 s after the stream stops | 0.50 s to 0.55 s | A simulator below 0.28 of real time fails it |

Do not change a limit without a physical reason with numbers. If the report
gives a clock warning in a failed flight, find the cause of the slow runner
first.

### The `cube` job of `test dds`

The `cube` config of `test dds` builds Copter with DDS for the Cube Orange+
through `Tools/scripts/build_ci.sh` (target `dds-cube`). The job fails if
the image does not fit the flash, or if
`Tools/scripts/vortex_check_cube_image.sh` finds a fault: failure-creation code
is in the image, Remote ID is not in it, or the image can write the Remote ID
into the bootloader sector.

> **CAUTION:** Do not use an image from this job on an aircraft.
> `Tools/scripts/build_ci.sh` puts placeholder values for the git version
> into the build. Thus an image from this job was never the image of its
> commit. Before F-23 the job kept the image as the artifact
> vortex-cube-orange-plus-copter-dds. Since F-23 (`317fbf13b8`) it keeps no
> image. The image for an aircraft comes from `vortex release image`.

### `vortex release image`

Owner ruling S-83: the image that goes on an aircraft is a controlled
build. The workflow `.github/workflows/vortex_release_image.yml` (F-23,
`95f7c284d5`) builds Copter with DDS for the Cube Orange+. It starts on
each push to a `vortex/**` branch, with no path filter, and with
workflow_dispatch.

Two jobs, build-a and build-b, do the same steps in the same workspace
path:

- They use the container ardupilot/ardupilot-dev-ros, pinned by its digest.
- They install the code generator Micro-XRCE-DDS-Gen v4.7.1 and make sure
  that it is the pinned commit.
- They use no ccache and no cache action.
- They make sure that the work tree is clean before the build.
- They run
  `./waf configure --board CubeOrangePlus --enable-DDS --enable-opendroneid` and
  `./waf copter` directly, not through `Tools/scripts/build_ci.sh`. The git
  version variables of the environment are not set.
- They make sure that `ap_version.h` has the full commit and the dirty flag
  0, and that the full commit is in the image. Thus the image carries the
  real commit hash.
- They run the image checks of `Tools/scripts/vortex_check_cube_image.sh`.
- They write the FC part descriptor `firmware-part.json` with
  `Tools/scripts/vortex_fc_part.py`.
- They write `SHA256SUMS` (it includes `firmware-part.json`) and
  `BUILD_INFO.txt` (the commit, the container digest, the compiler and the
  generator commit).

Each job keeps `arducopter.apj`, `arducopter.abin`, `arducopter.bin`,
`firmware-part.json`, `SHA256SUMS` and `BUILD_INFO.txt` for 90 days. The
artifacts are `vortex-cube-orange-plus-release-a` and
`vortex-cube-orange-plus-release-b`.

A third job, compare, compares the `.bin`, `.apj`, `.abin` and
`firmware-part.json` files of the two builds byte for byte. A difference
fails the job, and then the images must not be used.

```bash
gh run download <run id> -R Vortex-Autonomous-Systems/ardupilot -n vortex-cube-orange-plus-release-a
sha256sum -c SHA256SUMS
cat BUILD_INFO.txt firmware-part.json
```

#### The FC part descriptor `firmware-part.json`

The OTA update system (decisions U-1 and U-4 of 2026-12-21) has one part
for the autopilot firmware. The release pipeline puts the SHA-256 of
`firmware-part.json` into the signed update manifest. The GCS and the
companion read the descriptor to find the files and to check the aircraft
after the flash.

`Tools/scripts/vortex_fc_part.py` writes the descriptor. It gets each value
from the tree or from the build, and it does not write the file if a check
fails:

| Field | Value | Source |
|---|---|---|
| `schema` | `"vortex.fc-part/1"` | Constant |
| `part` | `"fc-firmware"` | Constant |
| `board` | `"CubeOrangePlus"` | `--board` |
| `board_id` | `1063` | `APJ_BOARD_ID` of the board `hwdef.dat` and `Tools/AP_Bootloader/board_types.txt`. It must be the `board_id` of the `.apj` |
| `vehicle` | `"copter"` | `--vehicle` |
| `version` | `"4.7.3"` | `FW_MAJOR`, `FW_MINOR`, `FW_PATCH` of `ArduCopter/version.h`. The `.apj` field `version` is always `0.1` and is not used |
| `source_sha` | 40 lowercase hex | `GIT_VERSION_FULL` of the build `ap_version.h`. It must be `GITHUB_SHA` |
| `flight_custom_version` | The first 8 hex of `source_sha` | As in `AUTOPILOT_VERSION` |
| `dirty` | `false` | `GIT_VERSION_DIRTY` must be 0, else the tool stops |
| `dds_if_ver` | `6` at this time | `AP_DDS_COMPANION_INTERFACE_VERSION` of `libraries/AP_DDS/AP_DDS_config.h`, 0 if it is not there. The parameter `DDS_IF_VER` reports it |
| `embedded_scripts` | `{}` at this time: the image has no script since 2026-12-24 | Each `ROMFS scripts/<name>.lua` line of the hwdef, with the CRC32 of the source file (start value 0, no final XOR, as `Tools/scripts/crc32.py`). A module in `scripts/modules/` is not a loaded script and is not in the list. `SCR_LD_CHECKSUM` includes these values: it is the sum of (CRC32 + 1) of each script (S-60) |
| `files` | `sha256` and `size` of `arducopter.apj`, `arducopter.bin`, `arducopter.abin` | The released files |
| `image_sha256` | The `sha256` of `arducopter.bin` | The value that `@SYS/build.json` reports |
| `verify` | A short text | The check on the aircraft |

The check on the aircraft after an FC update: read `@SYS/build.json`
([chapter 3.3](03-3-build-identity.md)), wait for `image_hash_state`
`"done"`, then require `dirty` false, the `source_sha` of the descriptor
and the `image_sha256` of the descriptor. Do not use `AUTOPILOT_VERSION`
for this check: it has only 8 hex and no dirty flag.

The descriptor has no date and no path. Thus the two builds give the same
descriptor, byte for byte. The job "gate tool self test" of the workflow
`vortex docs check` runs `Tools/scripts/vortex_fc_part.py --self-test`.

Limits of this workflow:

- S-83 pins only this image build. The other CI workflows are not pinned.
- In this workflow, the versions of the GitHub actions are not pinned. The
  packages that the build of the code generator gets from the network are
  not pinned.
- The build does not use `--consistent-builds`. That option replaces the
  commit by a placeholder and sets the dirty flag.
- A green run is not a release (S-74, S-27a, S-1). No release signature
  exists.

The workflow is a gate workflow. For a green run, the gate record names
the run and its artifacts. The first CI run of this workflow, on the F-23
topic head, was green, and the two builds were the same.

### `vortex sim-only check`

`Tools/scripts/vortex_check_sim_only.sh` builds Cube Orange+ Copter twice
from the same commit with `--consistent-builds`: once as it is, and once
with the SITL-only paths put back to a comparison base. The two images must
be identical. The build has the configuration of the release image: the
same container, the same Micro-XRCE-DDS-Gen, `--enable-DDS` and
`--enable-opendroneid` (F-26 F, CI-1). Exit status 0: identical. 1: different. 2: the check could not run.
3: nothing was compared.

The comparison base is the merge base with `origin/vortex/fleet-4.7`. On the
fleet branch itself the merge base is HEAD, so nothing differs. A topic branch
without a SITL change has the same problem. In these cases the script uses the
tag `Copter-4.7.3` (`FALLBACK_BASE`). This tag always gives a real
comparison, because it covers all the SITL changes of the fleet. The previous
fleet head and the first parent are not used: a merge of other work often has
no SITL change against them, and a push of several commits has no single
previous head. If the tag also gives no difference, the script prints
"NOTHING WAS COMPARED", exits with 3, and the step fails. That is not a pass.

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
   Only attempt 1 of a run counts, and every run on the commit counts
   ([chapter 5](05-change-workflow.md)).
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

The gate record tool (F-23) has no exception for this list. A red attempt 1
of a GitHub run gives the verdict RED ([chapter 5](05-change-workflow.md)).
Ask the coordination session before you use this list for a gate.

## 4.8 Fault tests in SITL (F-24)

CR-0015 rule 11 asks for tests of the firmware reaction to a fault. This
section is the coverage table: each fault, what the firmware must do, the
test that exists today and the gap. The new tests are in the Copter group
`tests3a` of `arducopter.py` (CI job `sitltest-copter-tests3a`). Their names
start with "VortexFault".

The group is a part of the workflow "test copter". A red result blocks a
merge, as for each other Copter group. The row "SIL fault tests, HIL, bench
and flight" in section [4.1](#41-the-test-layers) is the later end-to-end
gate. It is not this group.

The values are the failsafe values of both fleet aircraft (the files
`sentinel-cube.parm` and `ranger-cube.parm` in `autopilot-setup/params` of
the drone-setup repository): FS_OPTIONS 24, FS_EKF_ACTION 2, FS_DR_ENABLE 4,
FS_DR_TIMEOUT 30, FS_THR_ENABLE 1, BATT_FS_LOW_ACT 2 and BATT_FS_CRT_ACT 1.
The battery voltage limits are the `ranger-cube.parm` values times 0.5,
because the SITL battery has 12.6 V at most (S-77).

> **CAUTION:** The result is evidence for a generic quad only (S-77). The
> SITL quad is not a fleet aircraft. These tests did not run when they were
> written (rule M-50). The gate of fleet `67859ab324` (GREEN, 2026-12-24) had
> a green CI run. A failure of a new test can be a fault of the test or a fault
> of the flight code. Read the source comment of the expected value first.

### The coverage table

In the column "Present test", a name without "Vortex" is an upstream test.

| Fault | What the firmware must do | Present test | Gap | New test |
|---|---|---|---|---|
| RC loss in GUIDED | Mode RTL. Bit 2 of FS_OPTIONS (continue in GUIDED) is clear in 24 | `ThrottleFailsafe` (GUIDED only with FS_OPTIONS 4, "continue") | GUIDED with the fleet value 24 | `VortexFaultRCLoss` |
| RC loss in AUTO | Mode RTL. Bit 0 (continue in AUTO) is clear | `ThrottleFailsafe` (FS_OPTIONS 0 gives RTL, 1 continues), `AutoContinueOnRCFailsafe` | Only the value 24 is new: a short check | `VortexFaultRCLoss` |
| RC loss in RTL | RTL continues, no mode change | None | All | `VortexFaultRCLoss` |
| RC loss in LAND | The landing continues ("Continuing Landing") | `BatteryFailsafe` (an RC loss after a critical battery, FS_OPTIONS 0) | An RC loss alone, with FS_OPTIONS bit 3 | `VortexFaultRCLoss` |
| The RC link returns | The failsafe mode stays | `ThrottleFailsafe` (changes the mode after the return, does not check that it stays) | The mode stays | `VortexFaultRCLoss` |
| Battery low, then critical, in LOITER and GUIDED | Low: RTL. Critical: LAND | `BatteryFailsafe` (starts in ALT_HOLD) | LOITER, GUIDED, the fleet voltage limits | `VortexFaultBattery` |
| Battery low and critical in a landing | The landing continues | `BatteryFailsafe` (low stage only, FS_OPTIONS 8) | The critical stage, FS_OPTIONS 24, the landing ends | `VortexFaultBattery` |
| GPS loss in LOITER and GUIDED | EKF failsafe, mode ALT_HOLD (FS_EKF_ACTION 2), then BRAKE and a wait when the GPS returns | None. `ThrottleFailsafe` loses the GPS to test the RC action. `DeadReckoningInWind` sets FS_EKF_ACTION 0 | All | `VortexFaultGPSLoss` |
| EKF failsafe with FS_EKF_ACTION 2 | Mode ALT_HOLD, the text "EKF Failsafe: changed to ..." | None | All | `VortexFaultGPSLoss` |
| Dead reckoning | First the FS_DR_ENABLE action (SmartRTL), after FS_DR_TIMEOUT the EKF action | None. `DeadReckoningInWind` sets FS_DR_ENABLE 0 and checks only the EKF attitude | The action, the timeout and the change to the EKF action | `VortexFaultDeadReckoning` |
| GPS glitch and its return | The texts "GPS Glitch or Compass error" and "Glitch cleared". LOITER holds its position | `GPSGlitchLoiter`, `GPSGlitchLoiter2`, `GPSGlitchAuto` (position and attitude limits, no texts) | The texts and the return | `VortexFaultGPSLoss` |
| One compass of several | The EKF changes the compass. No failsafe | `MagFail` (CIRCLE, the switch text only) | LOITER, no failsafe, hold limits | `VortexFaultSensors` |
| One barometer of several | The flight continues. No failsafe | `SensorErrorFlags` (the log only), `AltEstimation` (both barometers) | The flight with one barometer | `VortexFaultSensors` |
| One IMU | The EKF changes the lane. No failsafe | `GuidedEKFLaneChange` (GUIDED, its own set-up) | LOITER, no failsafe | `VortexFaultSensors` |
| High vibration | The compensation starts. No ground contact and no fly-away | `VibrationFailsafe` (changes to LAND by hand), `VibrationCompensationThrottle` (the throttle only) | An altitude limit in LOITER | `VortexFaultVibration` |
| Wind and gusts | The LOITER hold error stays small | `BaroWindCorrection` (the barometer), `DeadReckoningInWind` (the EKF only) | The LOITER hold accuracy | `VortexFaultWind` |
| One motor with part of its thrust | The text "Potential Thrust Loss (n)". The flight continues | `GripperReleaseOnThrustLoss` (the detection, seen through the gripper) | The text and the flight after the fault | `VortexFaultMotor` |
| A motor with no thrust | No failsafe action. The crash check disarms. The VX_CRASH event | `MotorFail` (octa only), `VortexCompanionCrashEvent` (the event, on the ground, 4 motors) | A quad in flight | `VortexFaultMotor` |
| Fence breach in GUIDED | The fence action (RTL) | `HorizontalFence` (LOITER with sticks) and the other fence tests | GUIDED | `VortexFaultFence` |
| Fence breach with `FENCE_ACTION` 4, and no act of the pilot | BRAKE for `FENCE_BRK_WAIT`, then the return. With a low battery: RTL at once | None | All | `VortexFenceWaitSameWay` and the other wait tests in `tests1c` and `tests1o` |
| A lost link, a fence breach or a second battery in the landing of a critical battery | The landing continues, with each value of FS_OPTIONS | `BatteryFailsafe` (an RC loss, with `BATT_FS_CRT_ACT` 1) | The other values and events | `VortexReturnLandingStays` |
| Fence breach in a landing | The landing continues in LAND with FS_OPTIONS bit 3 | None | All | `VortexFaultLandingFence`, `VortexFaultLandingZone` |
| Dead reckoning in the landing part of RTL | The landing continues in LAND with bit 3 | None | All | `VortexFaultLandingDeadReckoning` |
| Terrain data missing in a landing | The landing continues in LAND with bit 3 | `TerrainFailsafe` (AUTO, not in a landing) | The landing item | `VortexFaultLandingTerrain` |
| RC loss, station loss and battery low in one landing | The landing continues with FS_OPTIONS 10 | `GCSFailsafe` (FS_OPTIONS 8) | The value 10 | `VortexFaultLandingFailsafes` |
| A GUIDED target outside the fence | The target is refused (MAV_RESULT_FAILED) | None | All | `VortexFaultFence` |

Upstream has no test of the EKF failsafe and of the dead-reckoning failsafe
of Copter. A search for "EKF Failsafe" and
for `FS_DR_ENABLE` in `Tools/autotest` finds only `DeadReckoningInWind`, which
switches both off.

### The new tests

| Test | Expected simulated time | What the test proves |
|---|---|---|
| `VortexFaultRCLoss` | 480 s, 4 reboots | An RC loss in GUIDED and in AUTO gives RTL. In RTL the mode stays RTL. In LAND the landing continues and the vehicle disarms. A returned RC link does not change the mode |
| `VortexFaultBattery` | 420 s, 3 reboots | A low battery gives RTL and a critical battery gives LAND, in LOITER and in GUIDED. In a landing, both stages leave the landing in progress and the vehicle disarms |
| `VortexFaultGPSLoss` | 520 s, 3 reboots | A GPS loss gives the EKF failsafe and mode ALT_HOLD in LOITER and in GUIDED. BRAKE and a wait come when the GPS returns. A short GPS glitch gives the two texts and moves the vehicle less than 5 m |
| `VortexFaultDeadReckoning` | 230 s, 2 reboots | With the EKF drag model, a GPS loss starts dead reckoning, the mode SMART_RTL, the timeout after 30 s, and then the EKF failsafe (ALT_HOLD) |
| `VortexFaultSensors` | 180 s | The loss of one compass, one barometer or one IMU gives no failsafe and no mode change. The altitude holds within 2 m and the position within 5 m |
| `VortexFaultVibration` | 130 s | The compensation starts. The true altitude stays from 50 m to 85 m for 45 s, from a start at 60 m |
| `VortexFaultWind` | 130 s | A 5 m/s wind with a gust of 1 m/s holds LOITER within 3 m (horizontal) and 1.5 m (vertical) for 60 s |
| `VortexFaultMotor` | 250 s, 3 reboots | A motor at 50% thrust gives "Potential Thrust Loss (2)". A motor at 0% gives no failsafe, one crash-check disarm and one VX_CRASH event |
| `VortexFaultFence` | 160 s | A GUIDED target outside the fence gets MAV_RESULT_FAILED. A velocity setpoint breaches the circle fence at 300 m and the vehicle changes to RTL |

The times are the estimate of the author. They are the vehicle time, with
the simulator speed up of the autotest. The group has a CI job of its
own. The tests need about 2500 s of vehicle time and
about 30 reboots. The first CI run gives the real time.

The expected values and their limits have a source in the docstring of each
test: a code line, a parameter or a calculation. The wind limit comes from
the drag of the SITL quad and the gains of the position controller. The
vibration test proves only that the vehicle does not fall to the ground and
does not fly away. The first CI run had a limit of 5 m. Its calculation used
a detection after 1.1 s, which was wrong: the velocity variance of the EKF
must first go over its limit. The test prints the altitude for each second.
The present limits (50 m to 85 m) come from the trace of the second CI run.

An altitude check uses the true altitude of the simulator (SIM_STATE). A
sensor fault makes the estimate of the vehicle wrong.

### What these tests do not prove

- The RC receiver, the SBUS failsafe output and the G20 link. The SITL has
  no receiver. SIM_RC_FAIL stops the pulses.
- The voltage source of the battery failsafe. The aircraft use
  `BATT_FS_VOLTSRC` 1 (sag compensated). The SITL battery has a fixed
  voltage, so the tests use the raw voltage. The mAh limits are not tested.
  The SITL pack has 3300 mAh and the aircraft packs have 39000 and 30000 mAh.
- The dead-reckoning action on the aircraft. The test uses the values of
  the SITL model.
- The compass set-up of the aircraft. The aircraft use one compass
  (`COMPASS_USE2` and `COMPASS_USE3` are 0). The test uses the 3 SITL
  compasses.
- The fence avoidance (`AVOID_ENABLE`, stop at the fence). It is the first
  line on the aircraft. `VortexFaultFence` switches it off to test the fence
  action.
- Real vibration spectra, real wind and the aircraft lean limit.
- The effect of the EKF in a full motor loss. `VortexFaultMotor` uses the
  true attitude of the simulator (`AHRS_EKF_TYPE` 10) and holds the frame on
  its tail at the ground, as `VortexCompanionCrashEvent` does.
- A GUIDED setpoint stream of the companion. Companion flights are the
  fw-e2e scenarios.

## 4.9 A test for each rule (R7)

Owner ruling R7: each rule needs a test that fails when somebody changes the
rule. The test has a positive case and a negative case.

Three workflows run on each push to `vortex/**` and on each pull request. A
change of only Markdown files does not start them. They are in the fleet since
`0ecdbdd169` (gate GREEN, 2026-12-24).

| Workflow | What it does |
|---|---|
| `vortex gtest sanitizers` | Each GTest with the address and undefined behaviour sanitizers, with clang, and with DDS and gcc. The GTests with threads also with the thread sanitizer, with gcc |
| `vortex static analysis` | gcc with more warnings, clang-tidy and cppcheck on new files and changed lines. Zero findings |
| `vortex mutation check` | It makes one wrong rule at a time. A GTest must fail. For a table between VORTEX-TABLE-BEGIN and VORTEX-TABLE-END, it removes one row at a time |

To add a rule, do these steps:

1. Write the rule as a function of its inputs, the time also.
2. Write its GTest.
3. Add a mutant to `Tools/scripts/vortex_mutants.json`, or a row to a table.
4. Run `Tools/scripts/vortex_mutation_check.py --check`. It needs no build.

A permitted report of a sanitizer or of the static analysis goes into
`Tools/scripts/vortex_suppressions`, with its reason. Do not add an entry
that hides a fault of Vortex code. The static analysis has four entries: the
ChibiOS `Storage.cpp` and `Util.cpp` are not in the SITL build, cppcheck cannot read
`libraries/RC_Channel/RC_Channel.cpp`, and one cppcheck note names no file.

The mutation check runs the full list each Saturday and on request. A push
runs the rules of the changed directories.
