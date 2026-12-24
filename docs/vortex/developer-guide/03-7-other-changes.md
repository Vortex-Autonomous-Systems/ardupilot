# 3.7 Other changes

[Back to chapter 3](03-architecture.md)

This section covers the smaller Vortex changes: the boot tune, the
simulation, the F-14 flight code fixes, the F-12 Aeron frame checks, the
change of the fence type in flight and the build system.

## Boot tune (`AP_Notify`)

Commit `ccd5ffe268` adds the parameter `NTF_BOOT_TUNE`:

| Value | Tune at boot |
|---|---|
| -1 | None |
| 0 | The ArduPilot start-up tune |
| 1 (default) | The Vortex tune: a spiral up three octaves at about 25 % volume, which ends on a held G6 |
| 2 | The first line of `APM/boot_tune.txt` on the SD card. If the file is not there or is empty, the Vortex tune |

The code is `AP_ToneAlarm::play_boot_tune()` and `play_boot_tune_file()` in
`libraries/AP_Notify/ToneAlarm.cpp`. The tune text is MML, as for the other
ArduPilot tunes.

## Simulation (F-6)

Request F-6 (decision S-22) added simulation fidelity for vortex-sim. All
changes are in the SITL code. The flown firmware does not change, and CI
proves it ([chapter 4](04-tests.md), `vortex sim-only check`).

| Addition | Where | Interface |
|---|---|---|
| Motor rpm from a JSON physics backend | `libraries/SITL/SIM_JSON.cpp` | JSON key "rpm" with "rpm_1" to "rpm_12" (rev/min, by motor number). Each drives the rpm-locked vibration and the ESC telemetry of its output channel |
| An added external magnetic field | `libraries/SITL/SIM_JSON.cpp`, `libraries/SITL/SIM_Aircraft.cpp` | JSON key "mag_ef_add": [N, E, D] in milligauss, earth frame |
| IMU saturation per instance | `libraries/SITL/SITL.cpp`, `libraries/AP_InertialSensor/AP_InertialSensor_SITL.cpp` | `SIM_ACCn_SAT` (m/s/s) and `SIM_GYRn_SAT` (deg/s), n from 1 to 3 |
| GPS fix type | `libraries/SITL/SIM_GPS.cpp`, `SIM_GPS_UBLOX.cpp`, `SIM_GPS_NMEA.cpp` | `SIM_GPSn_FIXTYPE`, and JSON "gps1_fix_type" and "gps2_fix_type" per frame |

The JSON key names are agreed with vortex-sim and frozen. Do not change them
without a decision. The JSON readme
[libraries/SITL/examples/JSON/readme.md](../../../libraries/SITL/examples/JSON/readme.md)
describes them.

Later SITL additions for tests:

| Change | Commit | Why |
|---|---|---|
| VectorNav simulator bad-data option | `2e0a27cd5d` | Test VectorNavEAHRSInvalidData sends invalid frames on every run |
| InertialLabs simulator sends on a fixed 200 Hz grid | `0c3d6ae769` | CI determinism (F-14) |
| Aeron simulator bad-data option | `7146345126`, `fb5a76f999` | Test AeronEAHRSInvalidData sends invalid frames on every run (F-12) |

## SITL HAL fixes (F-14)

These change only `libraries/AP_HAL_SITL`. A flight controller build does
not contain them.

| Commit | Fix | Effect in CI |
|---|---|---|
| `17353ecedd` | Threads check the loop time more rapidly (upstream ec488ac50e) | The logger thread no longer drops log blocks at a high speedup |
| `6203daa328` | `CANIface::_pollRead()` takes the CAN lock across the socket read | Multi-frame DroneCAN transfers no longer arrive out of order. CANGPSCopterMission no longer fails "GPS 2: not healthy" |
| `3e2f16f5a2` | The watchdog persistent data is written atomically | WatchdogHome no longer reads a short file after a reset |
| `4fdfe576a3` | No printf from the watchdog signal handler | |

## F-14 flight code fixes

F-14 (CI determinism) found real faults in flight code. The F-14 rule says
that the merge request names each flight code change and that each has its
own test.

| Library | Commit | Change | Test |
|---|---|---|---|
| `AC_AutoTune` | `d028d6cd85`, `fc48860ea3`, `755f3c54d3` | Upstream fixes: the level check uses the rate magnitude, no level timeout while the yaw target slews, the vehicle settles after the slew | QAUTOTUNEYawRepoint |
| `AP_Logger` (file backend) | `ca69108f76` | `AP_Logger_File::get_num_logs()` counts from the oldest log that exists. Before, the log list had entries for removed logs | TestLogDownloadOldestRemoved |
| `AP_Logger` (block backend) | `c281920d78` | Upstream a602d9a75c: the block backend uses the configured buffer size, not 64 kB at most | DataFlashErase |
| `AP_Baro` | `8181d6806b`, `4e849226ff` | A baro that gave no data at boot is calibrated from the mean of a steady window (at least 2 s and 8 samples, spread at most 50 Pa, F-26 B), only while disarmed. The text "Baro<n>: late calibration" comes one time. A baro that is never healthy still blocks arming | `VortexBaroLateCalibration` |
| `AP_ExternalAHRS` (VectorNav) | `eebb7e6dc8`, `c530d1e6bf`, `2e0a27cd5d` | A position that is not finite or is out of range is not published (no undefined int32 conversion) | VectorNavEAHRSInvalidData |

The Vortex aircraft use a Cube Orange+. It has no dataflash chip and logs to
the microSD card through the file backend. So `c281920d78` does not change
their logs (from its commit message).

## F-12 Aeron frame value checks

The Aeron external AHRS driver checks each frame with an 8-bit XOR
checksum. That checksum accepts about 1 in 256 corrupted frames. Before
F-12, the driver published the values of such a frame with no check. A
NAV_PARA1 frame with a large or NaN position caused a floating point
exception at the int32_t conversion. This stopped arduplane in the AHRSTrim
test (`d0d7d54c29`).

| Part | Code |
|---|---|
| The dispatch of a frame with a correct checksum | `AP_ExternalAHRS_Aeron_plx::handle_chunk_buf_packet()` in `libraries/AP_ExternalAHRS/AP_ExternalAHRS_Aeron_plx.cpp` |
| The value checks, one for each frame type | `nav_para1_valid()`, `nav_para2_valid()`, `sens_para_valid()`, `gps_para_valid()`, `extd_gnss_valid()` |
| The finite test | `bits_finite()` reads the raw bits, so a signalling NaN cannot raise a trap. `in_limits()` compares only a finite value |
| The limits | The constants at the top of the file, for example a latitude limit of 90 degrees and a speed limit of 1000 m/s |
| The text | "Aeron: invalid data rejected", at most one time in 5 s (the constant WARN_THROTTLE_MS) |

Rules of the change:

- A value that the driver uses, converts or logs must be finite. A value
  that the driver uses or converts must also be inside a wide physical
  limit.
- A frame that fails is dropped as a whole. No value of it is published.
- The quaternion of NAV_PARA2 must have a length from 0.9 to 1.1.
- The limits keep each int32_t and float conversion in range. They reject
  corrupted data. They do not judge the sensor quality.
- The change acts only with `EAHRS_TYPE` 10 (Aeron). No Vortex airframe
  uses this driver.

The SITL Aeron simulator has a bad-data option (`7146345126`,
`fb5a76f999`). With it, the simulator sends one more frame every 200 ms,
with a correct checksum and one bad value. The test AeronEAHRSInvalidData
(`arduplane.py`, group `tests1b`) uses it. The test waits for the text,
flies a mission, and checks the published position against the simulator
(`d5925194e1`).

## A change of the fence type (`AC_Fence`)

Upstream copies `FENCE_TYPE` to the enabled fences only when
`FENCE_ENABLE` or `FENCE_AUTOENABLE` changes. Thus a type that a station
added while the fence was on read back, but it was not active. A type that
the station removed ended at once.

`AC_Fence::update_type()` in `libraries/AC_Fence/AC_Fence.cpp` now applies
the change, 10 times each second. The rules are in the class
`AC_Fence_TypeChange` (`libraries/AC_Fence/AC_Fence_TypeChange.h`), which
uses only its arguments.

| Case | Result |
|---|---|
| The fence is on, and a type comes | The type becomes active. The text names it, for example "Max Alt fence now active". The log gets the same events as for a command |
| The polygon type comes, but there is no polygon | No text. The polygon fence is active when the polygon comes |
| The fence is off: a command, the RC switch, a mission item, the landing or the disarm switched it off | It stays off, also if the type goes through 0. If `FENCE_ENABLE` is 1, or if the floor is active, the WARNING text is "Fence is off, new FENCE_TYPE not active" |
| `FENCE_ENABLE` is 1, and the type was 0 or only the minimum altitude | No fence could be active, but the fence is on. The new type becomes active |
| A person disabled one type with a mask, and a different type comes | The disabled type stays off. The new type becomes active |
| A type goes and comes back | It is a new type: it becomes active if the fence is on |
| The minimum altitude type (the floor) comes | The change never starts it. `AC_Fence::auto_enable_fence_floor()` starts it as before. But after the fence was switched off without the floor in the type, that automatic start waits for the next command, arm or change of `FENCE_ENABLE` |
| `FENCE_ENABLE` changes at the same time | As before: the type applies as a whole |
| `FENCE_AUTOENABLE` changes, `FENCE_ENABLE` is 1, and a person switched the fence off | It stays off. The WARNING text is "Fence stays off, FENCE_AUTOENABLE changed". A type that a person disabled stays off too |
| `FENCE_AUTOENABLE` changes, `FENCE_ENABLE` is 1, and the disarm or the landing switched the fence off | As before: the fence starts. Else the next flight has no fence with `FENCE_AUTOENABLE` 0 |
| The boot | Not a change: no text, and no start |

The state "on" is about the fences other than the floor. The active fences
alone cannot give it: a fence that is off and a fence with no type both have
no active fence. `AC_Fence::enable()` sets the state. A
disable switches the fence off if its mask has all fences other than the
floor, or if no active fence stays. A command for the floor only does not
switch the other fences on.

A type that is removed is also not enabled now. Thus `AC_Fence::enabled()`
is false after the removal of the last active type. A Plane in the fence
return then goes back to its mode before the breach, as after a disable of
the fence.

Two threads change the state of the fence. `AC_Fence::update()` and the
commands run in the main thread on each vehicle. `AC_Fence::check()` runs in
the IO thread (`AP_Vehicle::fence_checks_async()`). `AC_Fence::_state_sem`
makes each change of the state one step. Thus an "off" of the pilot is not
lost when the IO thread changes the floor at the same time. The code holds
this semaphore only for the change: it writes the log and the text after it.
No test proves this: in SITL the IO functions run in the main thread.

A `FENCE_ENABLE` value other than 0 and 1 means "on". `AC_Fence::update()`
sees it as one change. Before, it was a new change on each call, and the fence
started again after each "off". A negative `FENCE_AUTOENABLE` had the same
fault.

The names of the fences in a text come from `AC_Fence_Names::add()`
(`libraries/AC_Fence/AC_Fence_Names.h`). It ignores a bit that has no name.
The text "cleared margin breach" (`FENCE_OPTIONS` bit 2) names only the
fences whose margin breach ends. Before, a removed type gave bits with no
name, and the text code read after the end of the list.

The tests: `test_fence_names.cpp` (the names), `VortexFaultFenceMarginText`
(Copter), `test_fence_type_change.cpp` (each rule),
`VortexFaultFenceType` (Copter) and `VortexFaultPlaneFenceType` (Plane).

## The wait in BRAKE at a fence (Copter)

The wait is in the fleet since `67859ab324` (gate GREEN, 2026-12-24). These
points are new in this tree: built, gate pending.

- After a stop, the straight return always goes to home (CR-0026).
- A polygon breach stays while the position is not valid.
- `FENCE_OPTIONS` bit 0 does not lock the mode while the position is not good.
- The fence action waits for the position, 2 s or less.

Owner ruling of 2026-12-24: "Brake is to wait for the pilot to choose the
next path, point and course of action. If the pilot does not do anything,
then we return to home as a failsafe." Upstream stays in BRAKE until the
battery failsafe.

The rule is on with `FENCE_ACTION` 4 and `FENCE_BRK_WAIT` not 0. The rules
are in the class `AC_Fence_BrakeWait`
(`libraries/AC_Fence/AC_Fence_BrakeWait.h`), which uses only its arguments.
The functions `fence_wait_*` in `ArduCopter/fence.cpp` give it the state of
the vehicle and do its steps.

| State | Event | Action |
|---|---|---|
| Each mode | A new breach, the battery is good | BRAKE, and the wait starts. At more than 100 m outside: LAND (upstream) |
| Each mode, the position is not good | A new breach that gives BRAKE, or RTL for a low battery | The action waits for the position, 2 s or less. If the position is then not good: LAND |
| Wait | A new breach | The wait continues. Its time does not start again |
| Wait | The time ends | SMART_RTL, else RTL, else LAND |
| Wait | The low or critical battery level is active | The battery action comes first. If the mode is still BRAKE: RTL, else LAND |
| Wait | RC or station loss, the action is a return or Brake | No action. The wait continues |
| Wait | RC or station loss, the action is Land | LAND (upstream) |
| Wait | A different source selects a mode, also BRAKE | The wait ends. No return |
| Wait | Landed or disarmed, or the rule is set to off | The wait ends. No return |
| Return | A new breach, at each distance | The return continues |
| Return | RC or station loss, the action is a return or Brake | No action. The return continues |
| Return in SMART_RTL | The low or critical battery level is active | RTL |
| Low battery, no return of this rule | A new breach in RTL or AUTO_RTL | That return continues, with the fence reason |
| Low battery, no return of this rule | A new breach in a landing | LAND |
| Low battery, no return of this rule | A new breach in a different mode | RTL. If the battery failsafe demanded a landing before: LAND |

How the vehicle knows its state: a wait is a flag of the class, plus the mode
BRAKE with the reason `ModeReason::FENCE_BREACHED`. A return is SMART_RTL, RTL, AUTO_RTL or
LAND with that reason. There is no flag for the return. (The flag of the stop,
below, is only for the target of RTL.) `Copter::set_mode()`
writes the reason of each source, also when the mode stays the same. Thus each
other mode change ends the wait or the return. A mode that the vehicle refuses
does not write the reason, so it does not end the wait.

The order in `Copter::fence_check()`: first the wait and its end, with no
breach necessary. Then, for a new breach: the disarm on the ground, the
landing rule of `FS_OPTIONS` bit 3, this rule, the 100 m rule, the fence
action.

More facts:

- The reason `ModeReason::FENCE_BREACHED` keeps the companion out of the wait and the
  return (R2). When a low battery lets an RTL continue, that RTL also gets
  this reason.
- The battery level comes from `has_failsafed()`, and not from the action.
  Thus it counts with `BATT_FS_LOW_ACT` 0, which a script can write. A monitor
  that gives no data has the effect of a low battery: the charge is not known.
- A breach stays while the vehicle has no valid position, for the polygon as for
  the circle. A valid position outside the zone ends it. The bit fence of VX_FSAFE
  has the same state.
- `FENCE_OPTIONS` bit 0 refuses each mode change in a breach, but only while the
  position is good (`Copter::position_ok()`). With a lost position the EKF
  failsafe and the pilot get their mode. `Copter::fence_set_mode()` lets the
  return go through.
- A GPS that comes back gives a location at once. The EKF failsafe ends after 10
  good checks at 10 Hz, about 1 s later, and only then can BRAKE start.
  `AC_Fence_BrakeWait::due_breaches()` keeps the breach for this time
  (`POSITION_WAIT_MS`, 2 s). The checks of the fence continue, and the text of
  the breach comes one time.
- In these 2 s, the end of the breach, a mode of a person, the landing and the
  disarm end the late action. A mode of the companion does not. A different
  breach does not start the time again.
- A breach with a position that stays lost, for example at the altitude limit,
  gives LAND after 2 s. LAND has no delay at more
  than 100 m outside, in a landing with `FS_OPTIONS` bit 3, after a critical
  battery, and with an altitude that is not known.
- Limit: with a bad first fix, the EKF checks the GPS for 10 s before it uses it.
  The 2 s are then too short, and LAND comes.
- SmartRTL saves its points in each armed mode other than SMART_RTL, also in
  RTL and BRAKE. It is off for the flight after 15 s with a full buffer or
  with no position. Then `ModeSmartRTL::init()` fails and RTL comes.
- The way back is less than about 5 m from the way out: the simplification
  (`SRTL_ACCURACY` times 0.5), the pruning (times 0.99) and the corners. It
  crosses each zone that the way out crossed with the fence off. The return
  does not stop there.
- When a link loss has no action in the wait, the gripper option (`FS_OPTIONS`
  bit 5) also does nothing.
- Only the main loop uses the class. `Copter::fence_checks_async()` runs in the
  IO thread and does not use it.

### The target of RTL after a stop (CR-0026)

Owner ruling of 2026-12-24: after a stop at the fence, the straight return
always goes to home. `AC_Fence_BrakeWait::returns_home()` has the rule, and
`ModeRTL::compute_return_target()` asks it when RTL starts.

| RTL | Target |
|---|---|
| The autopilot starts it after a stop: at the end of the wait, for a low battery in the wait or in the SMART_RTL after it, or for a different failsafe | Home |
| A person or the companion selects it, also in the wait | The rule of ArduPilot: the nearest rally point in `RALLY_LIMIT_KM` and nearer than home, else home |
| No stop came before it: a failsafe, or a breach with a battery that is low before | The rule of ArduPilot |
| An RTL item of a mission that a person or the companion started | The rule of ArduPilot |
| `FENCE_ACTION` 1, 3 or 5 (no stop in BRAKE) | The rule of ArduPilot |

- The stop is a flag of the class. `start()` sets it when the fence action
  selected BRAKE, also with `FENCE_BRK_WAIT` 0.
- Three events end it: a mode with a reason of `mode_reason_is_selected()`
  (a person or the companion), the landing, and the disarm.
- A mode that the autopilot selects does not end it. An example: the EKF
  failsafe selects ALT_HOLD in the wait, the position comes back, and then the
  battery failsafe selects RTL. This RTL goes to home, also when the position
  comes back in the zone (`VortexFenceWaitPositionLoss`).
- A script on the autopilot is not a person. Its mode does not end the state.
- `fence_check()` looks for the end of the state 25 times each second. RTL
  itself uses the reason at its start, so an RTL of a person has no delay.
- A mode request for RTL in RTL changes only the reason. The target stays. The
  terrain failsafe starts RTL again and computes the target again.
- A failsafe with the action "AUTO_RTL" (`BATT_FS_LOW_ACT` 6) flies the landing
  sequence of the mission. The fence rule never selects it. If it has no
  landing sequence, RTL comes, with the target home.

Limits: a return in SMART_RTL that dead reckoning selects again gets a
different reason, so it stops at the next fence, as in upstream. The ADS-B
avoidance (`AVD_ENABLE`) ends the wait.

The tests: `test_fence_brake_wait.cpp` (each rule, with mutants) and the
autotests `VortexFenceWaitSameWay`, `VortexFenceWaitLinkLoss`,
`VortexFenceWaitLowBattery`, `VortexFenceWaitPerson`,
`VortexFenceWaitNoSmartRTL`, `VortexFenceWaitRally`,
`VortexFenceWaitCriticalBattery`, `VortexFenceWaitBatteryMissing`,
`VortexFenceWaitNoReturn`, `VortexFenceWaitPositionLoss`,
`VortexFenceWaitLateBreach`, `VortexFenceWaitStation`,
`VortexFenceWaitSecondZone` and `VortexFenceWaitCompanion`.

`VortexFenceWaitNoReturn` proves LAND after a failed RTL with `FS_EKF_ACTION` 0.
With the value 2 of the fleet, a lost position starts the EKF failsafe first. RTL
can then fail only in the 1 s before that failsafe.

## A failsafe in a landing (Copter)

The rule: while `FS_OPTIONS` bit 3 (value 8) is set, no failsafe changes a
landing into a return, a climb or a hold. The reason: a landing at a wrong
place is a smaller danger than a climb with an empty battery.

Upstream has this rule for the RC, battery and station failsafes only.
`Copter::landing_continues_in_failsafe()` in `ArduCopter/events.cpp` adds
three failsafes. It is true if `flightmode->is_landing()` is true and bit 3
is set. Without bit 3 the behaviour is the upstream behaviour.

| Failsafe | Function | Before | Now, with bit 3 |
|---|---|---|---|
| Fence breach | `Copter::fence_check()` (`ArduCopter/fence.cpp`) | `FENCE_ACTION`, for example RTL, also from LAND | LAND. The text is "Fence Failsafe - Continuing Landing" |
| Dead reckoning | `Copter::failsafe_deadreckon_check()` | The landing part of RTL or AUTO changed to the `FS_DR_ENABLE` action, for example SmartRTL | LAND. The text is "Dead Reckoning Failsafe - Continuing Landing" |
| Terrain data missing | `Copter::failsafe_terrain_on_event()` | AUTO changed to RTL. RTL started again with its climb | LAND. The text is "Terrain Failsafe - Continuing Landing" |

These modes are a landing: LAND, and the landing part of RTL, SMART_RTL and
AUTO. The payload place of AUTO is not a landing: its behaviour did not
change. The descent of RTL to an `RTL_ALT_FINAL_M` above 0 is not a landing.

The design:

- The vehicle changes to LAND, as upstream does for the other failsafes. It
  does not stay in RTL or AUTO. LAND needs no position, so a later loss of the
  position does not end the landing. A mission item cannot start a climb.
- From RTL, SMART_RTL or AUTO, LAND keeps the horizontal target of the
  position controller. If the mode is already LAND, only the mode reason
  changes.
- For dead reckoning and terrain, a change to LAND waits 4 s before the
  descent continues, as for the other failsafes. The fence has no pause.
- The mode reason is the reason of the failsafe. Thus the companion cannot
  stop the landing (R2).
- A change of the mode in a breach starts the manual recovery of the fence
  (10 s), as before. In LAND there is no change, so it does not start.
- The disarm on the ground, `FENCE_ACTION` 0 (report only), the breach text
  and the log did not change.
- A person can change the mode. With `FENCE_OPTIONS` bit 0, no person can
  change it while the breach stays. This is the upstream function of that
  bit, and it was the same in the RTL of the fence.

After the dead-reckoning timeout (`FS_DR_TIMEOUT`), LAND continues with no
position control: the vehicle drifts with the wind. In the landing part of
RTL, the EKF failsafe selects ALT_HOLD with `FS_EKF_ACTION` 2.

These paths can still change a landing. This change does not touch them:

- The EKF failsafe can select ALT_HOLD from the landing part of RTL,
  SMART_RTL or AUTO.
- The ADS-B avoidance (`AVD_ENABLE`) does nothing in LAND, but it acts in the
  landing part of RTL, SMART_RTL and AUTO.
- A script can select each mode.
- Precision landing can climb to try the landing again (`PLND_RET_MAX`).

The rule also applies in an exclusion zone, and with a good battery (owner
ruling of 2026-12-23). The fence avoidance does not act on the stick in LAND:
a pilot can move a landing into a zone with `AVOID_ENABLE` on.

The tests: `VortexFaultLandingFence`, `VortexFaultLandingZone`,
`VortexFaultLandingDeadReckoning`, `VortexFaultLandingTerrain` and
`VortexFaultLandingFailsafes`. The rule has
no mutant: `vortex_mutation_check.py` runs GTests only, and this rule is in
the vehicle code.

## Build system

| Commit | File | Change |
|---|---|---|
| `c614805ca0` | `Tools/ardupilotwaf/git_submodule.py`, `Tools/ardupilotwaf/boards.py` | The full commit and a dirty flag in `ap_version.h` (build identity) |
| `b8ca767627` | `Tools/ardupilotwaf/chibios.py` | The image bounds are checked against the `.bin` |
| `f8cb347a9e` | `Tools/ardupilotwaf/ardupilotwaf.py` | `AP_BuildIdentity` is built for vehicles |
| `2fdd8988a7` | `Tools/ardupilotwaf/ardupilotwaf.py` | `ap_find_tests` can build a subset of a tests directory |
| `b718ee9850` | `wscript`, `Tools/ardupilotwaf/ap_library.py`, `Tools/ardupilotwaf/ardupilotwaf.py` | The DroneCAN generated sources compile once, into a shared target. Before, many libraries wrote the same object paths (upstream fix, F-14) |
| `01742a4ea2` | `Tools/scripts/build_ci.sh`, `.github/workflows/test_dds.yml` | The `dds-cube` target: Cube Orange+ Copter with DDS. It proves that the image builds. It is not the image for an aircraft ([chapter 4](04-tests.md)) |
| `a6ecf8a997` | `Tools/scripts/vortex_check_cube_image.sh`, `Tools/scripts/build_ci.sh` | F-23: the image checks of the Cube Orange+ are in one script |
| `95f7c284d5` | `.github/workflows/vortex_release_image.yml` | F-23, S-83: the release image is built two times in a pinned container and compared |
| `317fbf13b8` | `.github/workflows/test_dds.yml`, `.github/workflows/vortex_docs.yml` | F-23: the `cube` job keeps no image. The docs workflow runs the self test of the gate tool |
| `71a35b77b0` | `Tools/scripts/vortex_check_sim_only.sh` | The byte-identical check of the flown image |

`Tools/scripts/build_options.py` and `Tools/scripts/extract_features.py`
know the feature `AP_GRIPPER_MAVLINK_ENABLED`.
