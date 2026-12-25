# 3.7 Other changes

[Back to chapter 3](03-architecture.md)

This section covers the smaller Vortex changes: the boot tune, the
simulation, the F-14 flight code fixes, the F-12 Aeron frame checks, the
change of the fence type in flight, the wait at a fence, the stop at obstacles,
the limits of a vertical correction, the message WIND, the search for a gimbal
and a camera, the saved values of the parameters, the pause and the landing of a
mission, the text about a strong wind and the build system.

## Boot tune (`AP_Notify`)

Commit `ccd5ffe268` adds the parameter `NTF_BOOT_TUNE`:

| Value | Tune at boot |
|---|---|
| -1 | None |
| 0 (default) | The ArduPilot start-up tune |
| 1 | The Vortex tune: a spiral up three octaves at about 25 % volume, which ends on a held G6 |
| 2 | The first line of `APM/boot_tune.txt` on the SD card. If the file is not there or is empty, the ArduPilot start-up tune |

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

A fence that is not enabled has no recorded breach. If the vehicle is outside
when the fence is enabled again, this is a new breach with the normal action.
`FENCE_ENABLE` 0 thus has the effect of the command: it removes the breach, and
it ends the 10 s of the manual recovery. A fence that went off does not give the
text "Fence breach cleared".

### A second breach in the manual recovery

A mode change in a breach starts the manual recovery: a person has 10 s with no
fence action to fly back. Owner ruling of 2026-12-25, "Act after the 10 s": a
second breach in this time has its action at the end, if it is still there. This
rule is in this tree, gate pending.

- `AC_Fence::check()` keeps each breach that is new in the 10 s. At the end it
  returns the breach one time, as a new breach. `get_kept_breaches()` tells the
  vehicle that the breach waited.
- A breach that ended in the 10 s, or whose fence went off, gives no action. A
  breach that ended and came again is new.
- A breach that was there before the 10 s gives no action. The person knows it.
  Its next limit stays: 20 m more on Copter for the circle and the ceiling.
- Each further mode change of a person in a breach starts the 10 s again, and the
  breach waits. There is no limit: a person who changes the mode again and again
  has no fence action in this time. 10 s after the last change the action comes.
  The same mode again is not a change.
- A mode change of the companion does not start the 10 s (M-16), and it does not
  move their end. The mode rule R2 does not change.

The 10 s also start when the fence action or a failsafe changes the mode. Copter
does this at the end of them:

| State at the end of the 10 s | Action for the kept breach |
|---|---|
| A mode that a person or the companion selected | The normal fence action. With `FENCE_ACTION` 4: BRAKE and the wait |
| BRAKE in the wait | The wait continues, and its time does not start again. More than 100 m outside: LAND |
| A return or LAND that the autopilot selected: the fence or a failsafe | It continues, at each distance and with each `FENCE_ACTION`. The mode gets the fence reason |
| The same, but a landing on a target that moves | The normal fence action, until the last part of the landing |
| A landing with `FS_OPTIONS` bit 3 | LAND continues |
| A low battery with `FENCE_ACTION` 4 | The rule for a low battery ([below](#the-wait-in-brake-at-a-fence-copter)) |
| Near the ground | The delay of a failsafe near the ground applies |
| On the ground (`ap.land_complete`) | The vehicle disarms |

A kept breach never disarms Copter in flight. The upstream rule "a manual throttle
mode with a zero throttle: disarm" is only for a breach that comes with no manual
recovery.

With a zero throttle stick in a manual throttle mode the motors are at idle, and
`ap.auto_armed` is off. Each mode with a height controller then keeps the motors at
idle until the stick leaves zero. When the fence selects a mode in flight,
`Copter::fence_check()` sets `ap.auto_armed`: the mode starts the motors and stops the
fall. With a sign of the ground (`ap.land_complete_maybe` or a rangefinder that shows
the ground) it does not do this. The rule is for each breach that does not disarm.

A breach that comes in the RTL of a failsafe after the 10 s is not a kept breach:
BRAKE stops this RTL, as before.

Plane and Rover have the same rule with their fence action. A return or a landing
that the autopilot selected continues there too, and its mode reason does not
change. `FENCE_ACTION` 5 of Rover disarms, also for a kept breach: the vehicle is on
the ground. Sub has no manual recovery and no fence action.

The text is the normal text of the breach. The tests: `test_fence_off_and_on.cpp`
(`check()`), `test_fence_brake_wait.cpp` (the return of a failsafe),
`VortexRuleFenceSecondBreach` and `VortexRuleFenceSecondBreachThrottle` (Copter),
`VortexRuleFenceSecondBreachPlane` and `VortexRuleFenceSecondBreachRover`.

### The names in the texts

The names of the fences in a text come from `AC_Fence_Names::add()`
(`libraries/AC_Fence/AC_Fence_Names.h`). It ignores a bit that has no name.
The text "cleared margin breach" (`FENCE_OPTIONS` bit 2) names only the
fences whose margin breach ends. Before, a removed type gave bits with no
name, and the text code read after the end of the list.

The tests: `test_fence_names.cpp` (the names), `VortexFaultFenceMarginText`
(Copter), `test_fence_type_change.cpp` (each rule),
`VortexFaultFenceType` (Copter) and `VortexFaultPlaneFenceType` (Plane).
For a fence that goes off and on: `test_fence_off_and_on.cpp`,
`VortexRuleFenceOffAndOn` (Copter), `VortexRuleFenceOffAndOnPlane` and
`VortexRuleFenceOffAndOnRover`.

## The wait in BRAKE at a fence (Copter)

The wait is in the fleet since `67859ab324` (gate GREEN, 2026-12-24). These
points are in the fleet since `f22d5ac267` (gate GREEN, 2026-12-24):

- After a stop, the straight return always goes to home (CR-0026).
- A polygon breach stays while the position is not valid.
- `FENCE_OPTIONS` bit 0 does not lock the mode while the position is not good.
- The fence action waits for the position, 2 s or less.

Owner ruling of 2026-12-24: "Brake is to wait for the pilot to choose the
next path, point and course of action. If the pilot does not do anything,
then we return to home as a failsafe." Upstream stays in BRAKE until the
battery failsafe.

The default of `FENCE_BRK_WAIT` is -1, "not set". With `FENCE_ACTION` 4 and a
negative value the vehicle does not arm. If a negative value comes in flight,
the wait is 300 s, so the return still comes. In this tree, gate pending.

The rule is on with `FENCE_ACTION` 4 and `FENCE_BRK_WAIT` not 0. The three lines
of a low battery with "no return of this rule" also apply with `FENCE_BRK_WAIT` 0
(in this tree, gate pending): nobody ends a BRAKE that has no wait. The rules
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
| Wait | The EKF failsafe selects ALT_HOLD | The wait stops. A new one comes when the position is good again ([below](#a-lost-position-in-the-wait)) |
| Return | A new breach, at each distance | The return continues |
| A return or LAND of a failsafe | A breach that waited for the end of the manual recovery | The return continues, with the fence reason ([above](#a-second-breach-in-the-manual-recovery)) |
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

### A lost position in the wait

State: in this tree, gate pending. Owner ruling of 2026-12-25: "Wait, then home".
When the position is good again, the vehicle waits again, and then it returns. Each
act of a person stops it.

The rule applies to the wait at a fence and to the wait after a lost companion
([section 3.1](03-1-companion-control.md#the-wait-after-a-loss)). The class
`AP_Vehicle_WaitAgain` (`libraries/AP_Vehicle/AP_Vehicle_WaitAgain.h`) has it, and
`ArduCopter/wait_again.cpp` gives it the state of the vehicle at 10 Hz.

| `FS_EKF_ACTION` | A lost position in the wait | After that |
|---|---|---|
| 0 (report only) | The mode stays, and the time of the wait continues | At its end: the return. With no position: LAND |
| 1, 3 (land) | LAND | The landing continues. No return comes |
| 2 (ALT_HOLD) | ALT_HOLD, with the text "no position, the return waits for it" | The rule below |
| 2, and the RC link is lost | LAND | The landing continues. No return comes |

| Event in this ALT_HOLD | Action |
|---|---|
| The position is good and the EKF failsafe is at its end, for 5 s with no break | BRAKE, and a new wait with its full time. Then the return of that wait |
| The position is lost again before these 5 s | The time starts again |
| The position is lost in the new wait | ALT_HOLD again, and the same rule |
| The position is lost on the return after the wait | ALT_HOLD, and the same rule. After the 5 s the return starts again, with no BRAKE and no new wait |
| A person selects a mode, also ALT_HOLD again | That mode. No return |
| A stick moves by more than its dead zone since the entry of ALT_HOLD, for 0.5 s | No return. ALT_HOLD stays |
| A stick was in its middle at the entry, and it leaves the middle for 0.5 s | No return. ALT_HOLD stays |
| A stick is out of its middle, and nobody moves it | No act. The rule continues |
| A failsafe or a fence selects a mode | That action |
| The low battery failsafe has an action | That action. RTL with no position gives LAND, as in ArduPilot |
| The battery is low with no action | When the position is good: the straight return at once, with no wait |
| The parameter of the wait gets the value 0 | The rule of a flight applies ([below](#a-lost-position-in-a-flight-copter)) |
| No position comes in `FS_EKF_HOLD_S` | LAND ([below](#a-lost-position-in-a-flight-copter)) |
| The vehicle lands or disarms | The rule ends |

- The 5 s are for a wrong first position. The new wait is for the pilot: the vehicle
  can be at a different place, because ALT_HOLD does not hold against the wind.
- The return also comes if the breach ended: the vehicle stopped there.
- The throttle stick is often low in AUTO, GUIDED and RTL, and nobody touches it. So
  only a movement is an act. The sticks are roll, pitch, yaw and throttle. The dead
  zones are the ones of the channels and `THR_DZ`, and 10 us at least for the noise
  of the receiver. The rule does not use the effect of the stick in ALT_HOLD.
- The EKF failsafe selected this ALT_HOLD, so the vehicle holds its height and ignores a
  throttle stick that was not in the middle since then
  ([section 3.1](03-1-companion-control.md#the-throttle-stick-in-a-mode-of-the-companion)).
  A pilot who moves this stick to the middle takes the flight: no return comes.
- At a fence the new BRAKE has the reason of the fence, and `FENCE_OPTIONS` bit 0
  does not stop it. After a lost companion it has the reason `ModeReason::FAILSAFE`.
  The companion cannot select a mode or fly in the two cases, and its heartbeat does
  not end the wait.
- A target of a person before the loss ends the wait of the companion. Then no new
  wait comes.

- On the return no new wait comes: the person had the full time for a choice, and a
  second wait uses the battery that the return needs. With a good battery the return
  is SMART_RTL, else RTL. With a low battery it is RTL.
- In the land part of the return the landing continues in LAND, and no return comes
  ([below](#a-lost-position-in-a-flight-copter)).
- `AC_Fence_BrakeWait::returns_after_wait()`
  and `AP_ExternalControl::loss_wait_returns()` know this return. A different source that
  selects the same mode ends it.
- The rule reads `Copter::position_ok()`, the state of the EKF. A position from an
  other source than the GPS, for example visual odometry, is also a good position.

The tests: `test_wait_again.cpp`, `VortexFenceWaitPositionLoss`,
`VortexFenceWaitPositionBack` and `VortexFaultCompanionPositionBack`.

### A lost position in a flight (Copter)

State: in this tree, gate pending. Owner rulings of 2026-12-25: "Hold 60 s, then land
there", "Stop, wait 5 min, then home" and "Continue the landing". The class
`AP_Vehicle_WaitAgain` has the rules. They start when the EKF failsafe selected ALT_HOLD (`FS_EKF_ACTION` 2). With 0, 1
and 3 nothing changes.

The last part of a landing goes first. The table is for each other flight part.

| Event | Action |
|---|---|
| The loss in the land part of RTL or SMART_RTL, of a land item or an RTL item in AUTO | LAND at once, with no pause and no position. Text: "No position: the landing continues here" |
| The first signs of the ground came in a descent to land, in each mode ([section 3.10](03-10-land-detector.md#a-failsafe-finishes-a-landing)) | The same |
| The loss on the way to the landing place, or in the descent to `RTL_ALT_FINAL_M` above 0 | ALT_HOLD, and the two rules below |
| The loss in a payload place in the air | ALT_HOLD, and the two rules below. AUTO ends, so no release starts |
| The loss while the vehicle climbs or holds after a lost landing target that moves | ALT_HOLD, and the two rules below |
| The loss in the mode LAND | LAND continues with no position, as in ArduPilot |

The land part:

- `Copter::failsafe_sees_landing()` gives it, as for the other failsafes in a landing. It
  has no limit of the height. The vehicle is above its landing place, and a descent moves
  less with the wind than a hold and then the same descent.
- The rule does not use `FS_OPTIONS` bit 3, and it acts with each value of `FS_EKF_HOLD_S`,
  also with 0. It also acts if a pilot moves the vehicle with the sticks in the landing.
- When the position is good for 5 s, the landing holds its place, as below.
- A person can select a mode, or move the vehicle with the sticks (`LAND_REPOSITION`).
- A landing with no position does not use a landing pad: it goes straight down.

| Flight before the loss | The two rules |
|---|---|
| A mode with no throttle stick: AUTO, GUIDED, RTL, SMART_RTL, BRAKE and others | Yes |
| A mode with a throttle stick (`Copter::throttle_stick_flies()`): LOITER, POSHOLD, CIRCLE and others. Each stick is in its middle, and none moved in the last 10 s | Yes: nobody is at the sticks |
| The same, and a stick is out of its middle or moved in the last 10 s | No: a pilot flies. ALT_HOLD stays |
| The same with no RC link, and `FS_THR_ENABLE` 0 | Yes |
| A wait, or the return after it | The landing: yes. The return: the section above |

A throttle stick that has no effect in LOITER of the companion
([section 3.1](03-1-companion-control.md#the-throttle-stick-in-a-mode-of-the-companion))
is no pilot. If it moves, a pilot is there.

The landing:

- ALT_HOLD holds the height, and the vehicle moves with the wind. A WARNING with the time
  comes at the start and each 10 s.
- The time is `FS_EKF_HOLD_S`: 60 s by default, 10 s to 600 s, 0 is off. It starts with
  ALT_HOLD. A position that is good for less than 5 s does not start it again. No landing
  starts while the position is good.
- LAND has the reason `ModeReason::EKF_FAILSAFE`, and it starts with the 4 s of a
  failsafe landing. The pilot can move the vehicle with the sticks (`LAND_REPOSITION`).
- When the position is good for 5 s in this landing, LAND continues and holds its place
  (`ModeLand::use_position()`). It does not climb. If the position is lost again, LAND
  continues with no position. Other landings with no position do not change.

The return:

- The position is good for 5 s: BRAKE with the reason `ModeReason::EKF_FAILSAFE`, the
  wait, and then SMART_RTL, else RTL, else LAND. A text comes at 60 s and at 10 s.
- The time of the wait is `FENCE_BRK_WAIT`, with each `FENCE_ACTION`. With 0 the vehicle
  stays in BRAKE, and no return comes.
- With a low battery RTL starts at once. After a battery failsafe that demanded a landing
  LAND comes.
- If the position is lost on this return, it starts again with no new wait.
- The companion cannot replace BRAKE or the return: the reason is a failsafe.

Each act of a person ends the two rules: a mode, or a stick as in the section above. In
this BRAKE a stick is also an act. The actions of the RC link, the station, the battery
and the fence stay the same. An example: an RC loss with no position gives LAND.

Known behaviour:

- `FENCE_BRK_WAIT` 0 also sets the return after a lost position to off. The vehicle stays
  in BRAKE.
- A flight of the companion, with no loss of the companion before, uses `FENCE_BRK_WAIT`
  and not `DDS_LOSS_WAIT`.
- The EKF failsafe also comes from large variances of the EKF (`FS_EKF_THRESH`). Then the
  vehicle lands after `FS_EKF_HOLD_S`, or continues its landing with no position, although
  the GPS can be good.
- A loss just before the land part gives BRAKE, the wait and a new return when the
  position is good. The mission does not continue by itself.

Limits: a transmitter with a trim that is out of the dead zone counts as a pilot in LOITER.
Then the two rules do not start. Rover and Plane do not have them.

The tests: `test_wait_again.cpp`, `VortexNoPositionLands`,
`VortexNoPositionInLanding`, `VortexNoPositionReturns`,
`VortexNoPositionPerson` and `VortexFaultGPSLoss`.

### The order of the landing rules (Copter)

State: in this tree, gate pending. Five rules can change or continue a landing. The first
row that applies acts.

| Order | State | What occurs |
|---|---|---|
| 1 | The landing of a critical battery ([below](#the-landing-of-a-critical-battery)) | It continues. A lost link, the fence and a second battery do not change it. A person or a termination ends it |
| 2 | The first signs of the ground came in a descent to land | A lost position gives LAND at once. A return of a failsafe waits 13 s at most, and after the landing LAND disarms the vehicle. LAND, BRAKE and a termination act at once |
| 3 | The land part of RTL, SMART_RTL or AUTO, or the mode LAND, and the position is lost | LAND continues with no position |
| 4 | The position is lost in a different part of the flight | ALT_HOLD. With a lost RC link LAND. In ALT_HOLD each action of the battery, the links and the fence acts at once. A return with no position becomes LAND |
| 5 | No position and no act of a person for `FS_EKF_HOLD_S` | LAND. When the position is good for 5 s, this LAND holds its place and continues |
| 6 | The position is good again before that | BRAKE, the wait and the return. After a battery failsafe that demanded a landing LAND comes, and no return |

LIMIT: in the LAND of the rows 3 and 5 with a position that is good again, a lost link
with the action RTL can start a return. This is the same in each landing with
`FS_OPTIONS` bit 3 off. At the first signs of the ground row 2 applies.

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

### A rally point outside the fence

This part is in this tree, gate pending. RTL uses no rally point that is outside the
fence (`AP_Rally_Copter::is_valid()`). `AP_Rally::best_rally_refused()` compares the place of the
return with the place that it has with no check of the fence. If they are different, RTL sends one
warning for each Return:

| Text | The vehicle flies |
|---|---|
| "RTL: rally point outside fence, flies home" | Home |
| "RTL: rally point outside fence, flies to next" | To the nearest rally point in the fence |

There is no text for a refused point that is no choice: it is after `RALLY_LIMIT_KM`, or home or a
different point is nearer. After a stop at the fence, RTL looks at no rally point, so this text
does not come. The tests are `test_rally_choice.cpp` and `VortexRallyOutsideFence`.

Limits: a return in SMART_RTL that dead reckoning selects again gets a
different reason, so it stops at the next fence, as in upstream. The ADS-B
avoidance (`AVD_ENABLE`) ends the wait.

The tests: `test_fence_brake_wait.cpp` (each rule, with mutants) and the
autotests `VortexFenceWaitSameWay`, `VortexFenceWaitLinkLoss`,
`VortexFenceWaitLowBattery`, `VortexFenceWaitPerson`,
`VortexFenceWaitNoSmartRTL`, `VortexFenceWaitRally`,
`VortexFenceWaitCriticalBattery`, `VortexFenceWaitBatteryFirst`,
`VortexFenceWaitBatteryMissing`, `VortexFenceWaitNoReturn`, `VortexFenceWaitPositionLoss`, `VortexFenceWaitPositionBack`,
`VortexFenceWaitLateBreach`, `VortexFenceWaitStation`,
`VortexFenceWaitSecondZone` and `VortexFenceWaitCompanion`.

`VortexFenceWaitNoReturn` proves LAND after a failed RTL with `FS_EKF_ACTION` 0.
With the value 2 of the fleet, a lost position starts the EKF failsafe first. RTL
can then fail only in the 1 s before that failsafe.

## The stop at obstacles (Copter)

Owner ruling of 2026-12-24: the companion computer finds the obstacles and
sends their distances. When the pilot flies in LOITER, the autopilot slows and
stops the vehicle before an obstacle. An obstacle never pushes the vehicle.

> **CAUTION:** This function is new. It is in the fleet since `ede993e815`
> (gate GREEN, 2026-12-25). No aircraft flew it.

The function is off by default. `PRX1_TYPE` is 0: the vehicle then ignores the
distances. `AVOID_OBS_STOP` is 0: a proximity sensor then has the effect of
ArduPilot. The setup of a model switches the function on, for the sensor of that
model. These parameters switch it on:

| Parameter | Value | Reason |
|---|---|---|
| `PRX1_TYPE` | 2 | The distances come over MAVLink. The change needs a reboot |
| `AVOID_ENABLE` | Bit 1 (value 2) | The default 3 has it |
| `AVOID_OBS_STOP` | 1 | New. The default is 0, the behaviour of ArduPilot. With 1, obstacles only slow or stop the vehicle |
| `AVOID_MARGIN` | 2 m, the default | The distance that the vehicle holds. A large or slow vehicle needs more |
| `AVOID_OBS_DELAY` | The measured reaction time and 25 % | New. The default is 0, "not measured": the vehicle then does not arm with one of the obstacle functions. A value of 0 or less in flight acts as 5 s, and the vehicle is slow. A value that is too small is dangerous. Refer to [a heavy vehicle](#a-heavy-or-slow-vehicle) |
| `AVOID_ACCEL_MAX` | 3 m/s/s, the default | The largest deceleration at an obstacle. 0: only the acceleration of the mode limits it |
| `RCx_OPTION` | 40 | The switch of the pilot. Low: no stop at obstacles, in each mode |

With `AVOID_OBS_STOP` 0 these points are as in ArduPilot, also with
`RTL_OBS_ENABLE` 1:

- the slide along an obstacle, the push away from it, and the limit of a climb;
- the speed of LOITER, with no limit from the range;
- the velocity target of GUIDED at an obstacle: the avoidance changes it. At a
  fence the target stays, on each vehicle;
- the arm: a sensor with no data refuses it;
- a distance below the range: it is no data;
- the texts about the data: there are none.

One difference stays: the vehicle refuses the auxiliary function 40 from a link,
a mission or a script. The RC switch operates as in ArduPilot (refer to [the cut-off and the switch](#the-cut-off-and-the-switch)).

The next sections are about `AVOID_OBS_STOP` 1.

### The code

| Part | Code |
|---|---|
| The rule for the message | `obstacle_distance_correct()` in `libraries/GCS_MAVLink/GCS_Companion.cpp` |
| The rules for the speed and for the texts | The classes `AC_Avoid_ObstacleStop` and `AC_Avoid_DataWatch` in `libraries/AC_Avoidance/AC_Avoid_ObstacleStop.h`. They use only their arguments |
| A distance below the range | The class `AP_Proximity_MAV_Distance` in `libraries/AP_Proximity/AP_Proximity_MAV_Distance.h` |
| The rule for the function 40 | The class `AC_Avoid_ReturnSwitch` in `libraries/AC_Avoidance/AC_Avoid_ReturnSwitch.h`, and `Copter::obstacle_switch_command()` |
| The use of the distances | `AC_Avoid::limit_speed_to_obstacles()` |
| The speed for the range | `AP_Proximity::get_range_m()`, `AC_Avoid::speed_max_for_range_ms()` |
| The arm | `AP_Arming_Copter::proximity_checks()` |
| The stick at the stop | `AC_Loiter::calc_desired_velocity()` |
| The texts | `Copter::obstacle_data_check()` in `ArduCopter/avoidance.cpp`, 3 times each second |

- The upstream code removes the part of the velocity that points at an
  obstacle, and adds a speed away from it. With two obstacles, a movement to
  the side then gets a part backward. The new rule multiplies the horizontal
  velocity by a number from 0 to 1. The direction stays.
- The largest speed toward an obstacle is the speed from which the vehicle
  stops at `AVOID_MARGIN` with 1 m/s/s. At the margin it is 0. A movement away
  from the obstacle is free.
- The rule comes after the fence avoidance. The fence code gets the same
  velocity as with no obstacle, and its backup speed does not change. Thus a
  fence can still push the vehicle, also toward an obstacle.
- The rule uses the distance with no filter (`PRX_FILT` has no effect on it).
  The companion makes the filter.
- While an obstacle limits the speed, the lean of the stick has no part in the
  direction of the flight. Without this, the vehicle goes more than 1 m past
  the stop, and it comes back when the pilot releases the stick.
- An upward distance (from a sensor of the autopilot only) stops a climb. It
  does not push the vehicle down.
- The parameter exists on Copter only. On a Rover the upstream behaviour
  applies, with its backup speed.

### What each mode does

"Present" is good data with an obstacle. "Old" is no new message for more than
0.5 s. "False" is an obstacle that is not there, also on each side.

| Mode | Present | Old | False |
|---|---|---|---|
| LOITER, and ZIGZAG with the sticks | Slows and stops `AVOID_MARGIN` before the obstacle. The range limits the speed | One text. The last distances act for 1.75 s at most, then no stop. The speed limit stays until the stick comes back | The vehicle holds its place. The switch, a different mode or the cut-off frees it. Climb and descent are free |
| GUIDED, a velocity target | The same as LOITER | The same | The same. A failsafe or a different mode frees it |
| A companion segment of AUTO, with a velocity target | The same as GUIDED | The same | The same |
| GUIDED, a position target | No effect | No effect | No effect |
| AUTO, the other items | No effect | No effect | No effect |
| POSHOLD, ALT_HOLD | No effect | No effect | No effect |
| BRAKE, also the wait at a fence | No effect | No effect | No effect: the wait has the same time |
| RTL with `RTL_OBS_ENABLE` 0 (the default), SMART_RTL, AUTO_RTL | No effect: the vehicle flies through | No effect | No effect: the vehicle returns |
| RTL with `RTL_OBS_ENABLE` 1, the return leg | Refer to [the Return around obstacles](#the-return-around-obstacles-copter) | The same | The vehicle holds until the battery is critical, or until a person selects "straight home" |
| LAND | No effect | No effect | No effect |

Thus a low or critical battery always gets the vehicle out of a false stop: its
action is RTL or LAND, and no obstacle data acts there. With `RTL_OBS_ENABLE` 1
this is true for the critical battery only: false data can also hold the RTL.
`VortexObstacleFalseData` and `VortexObstacleCriticalBattery` prove it. A
battery failsafe with the action 0 (none) does not do this.

### The data of the companion

| Point | Value |
|---|---|
| Message | OBSTACLE_DISTANCE (330), MAVLink 2, from the companion |
| Rate | 10 Hz is the normal rate. The minimum is 5 Hz |
| Time | `time_usec` is the time of the vehicle (the UTC time or the time since the boot): at most 0.5 s old and at most 0.5 s ahead. 0 is refused (CR-0023) |
| Largest age | 0.5 s: then the sensor is not healthy, and the text comes. 1.75 s: the last distance of a sector ends |
| Frame | `frame` 12 (MAV_FRAME_BODY_FRD): angle 0 is the nose, clockwise. The value 0 (north, the default of the message) is refused |
| Angles | `increment_f`, or `increment` if it is 0: 1 to 45 degrees. `angle_offset`: -360 to 360 degrees. Finite numbers |
| Range | `min_distance` from 1 cm, and `max_distance` larger than `min_distance`. The code has no other limit: the range is a property of the sensor. `min_distance` 0 is refused. A short range makes the vehicle slow, with the text "Obstacle range 2.5 m: slow" at the arm |
| An obstacle nearer than the minimum | A value from 0 to `min_distance` is an obstacle at `min_distance`. `PRX1_MIN` does not remove it |
| The propellers and the arms of the vehicle | The companion must send 65535 for them. A small value would be an obstacle |
| No obstacle | `max_distance` + 1 |
| Not known | 65535. A message with only this value is refused |
| Wrong message | Refused, with a count in the refusal text. The last distances stay for 1.75 s at most |
| Cut-off on | Dropped with no refusal text. The data gets old |
| No data at the arm | The vehicle arms. "No obstacle data: no stop at obstacles", one time for each arm. With `AVOID_OBS_STOP` 0 it does not arm, as in ArduPilot |
| Data stops | "Obstacle data stopped: no stop at obstacles", one time. The flight goes on |
| Data comes back | "Obstacle data is back" after 3 s of good data |
| False data | The vehicle cannot see it. The switch and the cut-off end its effect |

- The companion must stop its messages when its sensor stops. The vehicle
  examines the time of the message. It cannot see a companion that puts a new
  time on old distances.
- `min_distance` 0 is the usual value of a field that nobody filled. The value
  0 of a distance is then "no data" in ArduPilot, and an obstacle that touches
  the sensor is not visible. Thus the vehicle refuses this from the companion. A
  companion must send the smallest distance of its sensor, 1 cm or more. With
  `min_distance` 1, the distance 0 is an obstacle at 1 cm.
- For an other source of the message, `min_distance` 0 stays as in ArduPilot.
- The vehicle has 8 sectors of 45 degrees. The nearest distance of a sector
  counts, with its own angle.
- The vehicle uses the angles in the frame of the body. Old distances turn with
  the nose.

### The cut-off and the switch

The cut-off (`DDS_RC_CUT_CH`) also stops the obstacle data. The reason: a pilot
who does not trust the companion must need one switch only. After the cut-off
the last distances act for 1.75 s at most. The switch with the function 40 acts
at once. It keeps the companion in operation.

No command of a link, no mission item and no script can switch the stop off. A
late or repeated command could remove it in a different mode. The auxiliary
function 40 from these sources acts only on the present Return around obstacles:

| Source | State | Position 0 | Position 1 | Position 2 |
|---|---|---|---|---|
| RC switch, button | Each | Off | No change | On |
| MAVLink, mission, script | A Return around obstacles is active | "Straight home" for this Return | DENIED | The end of "straight home". DENIED if the RC switch is low |
| MAVLink, mission, script | Each other state | DENIED, and the text "Straight home: only in a Return" | The same | The same |

The other functions keep their answer FAILED. The companion gets DENIED in each
state. `GCS_MAVLINK_Copter::handle_command_int_packet()` makes DENIED from
FAILED for this function.

For a faulty sensor outside a Return, the ways out are: the RC switch, the
cut-off, or the parameter `AVOID_ENABLE` from the signed station.

### The arm

The vehicle must fly with no companion, and with the cut-off on. Thus missing
data of the companion does not refuse the arm:

| State | Arm |
|---|---|
| `PRX1_TYPE` 2, no data or old data | Yes, with the text "No obstacle data: no stop at obstacles". With `AVOID_OBS_STOP` 0: no, "PRX1: No Data" |
| `PRX1_TYPE` 2, good data, an obstacle at 0.6 m or less | No: "Proximity 0 deg, 0.50m (want > 0.6m)" |
| The same, with the switch (function 40) low | Yes |
| A sensor that is connected to the autopilot, with no data | No: "PRX1: No Data" or "PRX1: Not Connected", as in ArduPilot |

A companion with false near distances can thus refuse the arm. The pilot sees
the text with the angle and the distance. The switch permits the arm at once.
The cut-off permits it when the data is old (0.5 s) and the next check of the
autopilot ran. The end of the data has the same effect.

After the switch goes from low to high with no data, the text "No obstacle data"
comes again.

### The limits

- The range of the data limits the LOITER speed. The vehicle can then stop
  before an obstacle that comes into the range at the full speed. The range is
  `max_distance` of the message, or `PRX1_MAX` if it is smaller. With more
  sensors, the shortest range applies.
- The rule is: range - `AVOID_MARGIN` = speed x `AVOID_OBS_DELAY` +
  speed^2 / (2 x a). The value a is the smaller one of `AVOID_ACCEL_MAX` and
  `LOIT_ACC_MAX_M`. The delay is the age of the data, the change of the lean and
  the lag of the position controller. The default 0 is "not measured". The table is
  for `AVOID_OBS_DELAY` 1 s and the other defaults. A larger delay gives lower speeds:

| Range of the data | Largest LOITER speed |
|---|---|
| 5 m | 2.2 m/s |
| 10 m | 4.5 m/s |
| 15 m | 6.3 m/s |
| 20 m | 7.8 m/s |
| 30 m | 10.3 m/s |
| 41 m or more | 12.5 m/s, the default of `LOIT_SPEED_MS` |

- If the range permits less than 1 m/s, it is short. With a delay of 1 s this is a
  range of less than about 3.2 m. The vehicle then flies with 1 m/s or less: it stops
  in the range, but not at the margin. The limit is never less than 0.2 m/s, so
  that the pilot can fly away. One text comes for each arm: "Obstacle range
  2.5 m: slow". The Return is slow too: a flight home of 1 km then needs 17
  minutes or more.
- If the limit becomes lower in flight, the vehicle slows with 1 m/s/s.
- When the data stops, the last limit stays while the pilot holds the stick
  (`AC_Avoid_RangeLimit`). It ends when the stick demands less speed than the
  limit one time. Then the vehicle flies as with no sensor. A new start of the
  mode ends the limit too.
- With the switch low the limit ends at once.
- In the same model, a short range makes the end of a movement less smooth. At
  the release of the full stick the vehicle moves back 0.4 m with a range of
  10 m, and 0.1 m with 30 m. With no limit it is less than 0.1 m.
- A velocity target of GUIDED has no limit from the range: the companion plans
  that path. The stop operates between two targets, also with one target each
  second.
- In a stop from the full speed (an obstacle that appears near the vehicle), the
  vehicle passes the target of the position by about 1 m. It then comes back to
  the target. CI had 1.2 m at 3 m/s.
- An acceleration in a GUIDED target has no limit from an obstacle.
- The avoidance does not change the velocity target of GUIDED, at an obstacle
  and at a fence. Thus slow targets have the same effect as fast targets, until
  the target ends after `GUID_TIMEOUT` (`ModeGuided::velaccel_control_run()`).
  With `AVOID_OBS_STOP` 0 an obstacle changes the target, as in ArduPilot.
- There is no protection below the vehicle. Above the vehicle there is one only
  with a sensor that looks up (for example `PRXn_TYPE` 4 with a rangefinder).
  OBSTACLE_DISTANCE has no distance above the vehicle. With such a sensor the
  climb in LOITER slows and stops `AVOID_MARGIN` below the obstacle
  (`AC_Avoid::adjust_velocity_z()`). It never pushes the vehicle down.

### A heavy or slow vehicle

WARNING: A value of `AVOID_OBS_DELAY` that is too small is dangerous with each
rule: the vehicle can hit the obstacle. Do these steps at the factory setup,
before `AVOID_OBS_STOP` or `RTL_OBS_ENABLE` is 1:

1. Measure the time from an obstacle in the range of the sensor to the start of
   the deceleration. It has the age of the data, the change of the lean and the
   lag of the position controller.
2. Set `AVOID_OBS_DELAY` to this time and at least 25 % more.
3. Measure the deceleration, and set `AVOID_ACCEL_MAX` to it or to less.

The largest speed toward an obstacle is the smallest of three values. d is the
distance less `AVOID_MARGIN`, and a is the deceleration:

- the limit of ArduPilot, with 1 m/s/s;
- the speed v with v x `AVOID_OBS_DELAY` + v^2 / (2 x a) = d;
- the speed v with u x `AVOID_OBS_DELAY` + v^2 / (2 x a) = d. u is the speed to
  the obstacle that the vehicle flies now. The vehicle flies on with u until the
  deceleration starts.

A speed away from the obstacle or along it counts as 0. With no velocity
estimate, the larger one of the flown and the commanded speed counts. The same
rule applies to a climb below an obstacle. `speed_at_distance()` and
`toward_speed()` have the rule.

A simple model with a fixed delay gives the distance to the obstacle at the end
of a stop in LOITER. The range is 30 m, and `AVOID_MARGIN` is 2 m. A negative
number is a contact. No flight confirmed the numbers:

| Vehicle | A setup with 1 s and 3 m/s/s | The measured values | The measured time and 25 % | Half of the measured time |
|---|---|---|---|---|
| 0.5 s, 3 m/s/s | 2.0 m | 2.0 m | 2.0 m | -1.0 m |
| 1 s, 3 m/s/s | 2.0 m | 2.0 m | 2.0 m | -3.7 m |
| 1 s, 1.5 m/s/s | -15.6 m | 1.8 m | 2.0 m | -2.2 m |
| 1.5 s, 3 m/s/s | -3.1 m | 2.0 m | 2.0 m | -6.1 m |
| 2 s, 3 m/s/s | -8.3 m | 1.6 m | 2.0 m | -8.3 m |
| 3 s, 1 m/s/s | -53.9 m | 1.5 m | 2.0 m | -7.8 m |

- A vehicle with 3 s of reaction needs more range: with 5 m of range it stops at
  1.5 m, because the smallest speed is 1 m/s.
- With a delay of 1 s, a fast vehicle has a limit that is up to 13 % lower than
  in ArduPilot in the last 3 m.

The tests: `test_obstacle_stop.cpp`, `test_proximity_mav_distance.cpp`,
`test_proximity_mav_setup.cpp`,
`test_return_switch.cpp`, `test_access_model.cpp` and the autotests
of `vortex_obstacle_tests.py` ([chapter 4](04-tests.md#tests-of-the-access-model-and-of-two-faults)).
The upstream tests `AC_Avoidance_Proximity` and
`AC_Avoidance_Proximity_AVOID_ALT_MIN` have no change: they test the slide and
the push with the default 0. `VortexObstacleDefault` tests the arm, the speed and
the texts with 0. The other tests set 1.

## The Return around obstacles (Copter)

Owner rulings of 2026-12-24: the companion finds the obstacles and can propose a
way around them. The autopilot decides at each step, and it always has an end.

> **CAUTION:** This function is new. It is in the fleet since `ede993e815`
> (gate GREEN, 2026-12-25). Its flights were in the simulator only. No
> aircraft flew it.

The function is off by default (`RTL_OBS_ENABLE` 0). RTL then has no change. With
1 it operates only in the return leg of the mode RTL. The climb at the start of
RTL, the landing at home, SMART_RTL, AUTO, AUTO_RTL and the wait at a fence do
not change. The mode stays RTL, and the reason of the mode stays the same.

| Parameter | Default | Range | Content |
|---|---|---|---|
| `RTL_OBS_ENABLE` | 0 | 0 or 1 | 1: the Return stops at obstacles |
| `RTL_OBS_WAIT` | 5 s | 2 to 60 s | The wait at an obstacle before the vehicle climbs |
| `RTL_OBS_CLIMB` | 30 m | 0 to 100 m | The largest climb above the height at the start of the return leg |
| `RTL_OBS_STEP` | 10 m | 1 to 100 m | The height of one climb. `RTL_OBS_CLIMB` limits all climbs |
| `RTL_OBS_BACK` | 5 m | 0 to 15 m | The flight back on the own track before the climb. 0: no flight back |
| `RTL_OBS_WAY` | 200 m | 0 to 1000 m | The longest way of the companion. With no outer limit of the fence: all ways of one flight together. 0: each way is refused |

Only the station writes them. The function also needs `PRX1_TYPE` 2, bit 1 of
`AVOID_ENABLE`, and the RC switch (function 40) not low.

### The code of the Return

| Part | Code |
|---|---|
| The decisions, the texts and the value of VX_RETURN | The class `AC_Avoid_Return` in `libraries/AC_Avoidance/AC_Avoid_Return.h` |
| The distances, the own track and the checks of a way | `AC_Avoid_ReturnView`, `AC_Avoid_ReturnTrack` and `AC_Avoid_ReturnPath` in `libraries/AC_Avoidance/AC_Avoid_ReturnView.h` |
| The start with no position, the ceiling, and the height of the flight home | `AC_Avoid_ReturnStart` and `AC_Avoid_ReturnHeight` in `libraries/AC_Avoidance/AC_Avoid_ReturnLeg.h` |
| The total limit of the ways | `AC_Avoid_ReturnSum` in `libraries/AC_Avoidance/AC_Avoid_ReturnSum.h` |
| The outer limit of the fence | `AP_ExternalControl::fence_limits_distance()`: the rule for the control of the companion. The landing on a pad that moves uses the same function |
| The movements | `ArduCopter/mode_rtl_obstacles.cpp` |

The classes use only their arguments. `AP_Proximity` shows a direction with no
data as free. Thus the Return keeps the distances itself, and "not known" is
different from "free".

The Return uses the setup of the instance with the type 2
(`AP_Proximity::get_mavlink_setup()`, `AP_Proximity_MAV_Setup`). If more
instances have this type, the last one applies:

| Parameter | In the Return | In LOITER |
|---|---|---|
| `PRXn_YAW_CORR`, `PRXn_ORIENT` | The mount of the sensor | The same |
| `PRXn_MAX` | The reliable range is the smaller one of `PRXn_MAX` and `max_distance`. 0: no limit. It gives the speed. An obstacle that is farther away still blocks the way | The same range gives the speed. An obstacle that is farther away has no effect |
| `PRXn_MIN` | No effect. A nearer obstacle blocks the way | With `AVOID_OBS_STOP` 1 it does not remove an obstacle. With 0 it does, as in ArduPilot |
| `PRXn_IGN_ANG1` to `PRXn_IGN_WID4` | A direction in a zone is not known. It is not free, and it is no obstacle | No effect for the type 2, as in ArduPilot |
| `PRX_IGN_GND` | No effect. The ground in the view is an obstacle | It removes a distance near the ground, as in ArduPilot |

- "Free" means: no obstacle in the reliable range. The speed permits a stop in
  this range, and each message is a new check. Thus no flight depends on data
  from a larger distance.
- The way is free only if each direction up to 10 degrees on each side has data.
- If a zone or a gap is in the way, the vehicle turns to the nearest direction
  with data. If a zone is at the nose, the vehicle does not turn its nose to the
  way.
- If the zones have each direction with data, this is the same as no message.
- CAUTION: In LOITER a part of the airframe in the view is an obstacle, also in
  a zone. The companion must send 65535 for these directions.

### The states

| State | Name | What the vehicle does | The end |
|---|---|---|---|
| 1 | clear | Flies home. The range of the data limits the speed | An obstacle in the way: 3. A direction with no data: 2 |
| 2 | look | Holds, and turns the sensor to the next leg | A free way. After 5 s and the time of a half turn (`ATC_RATE_WPY_MAX`, 8 s with the default): 3 on a way of the companion or after a stop with less height for a climb than one step, else 7 or 8 |
| 3 | wait | Holds before the obstacle | A free way for 2 s: 1, or 6 for the rest of the height above the obstacle. A way of the companion: 2 and 4. After `RTL_OBS_WAIT`: 5 or 6. Data that is not good: 7, or no end if the height for this climb is less than `RTL_OBS_STEP` |
| 4 | detour | Flies the way of the companion | An obstacle, or the time limit: 3 |
| 5 | back | Flies `RTL_OBS_BACK` back on its own track with `AVOID_BACKUP_SPD`, one time for each stop | The place, an obstacle, or the time limit: 6. With less than `AVOID_MARGIN` to the ceiling: 3 |
| 6 | climb | Climbs `RTL_OBS_STEP` with `WP_SPD_UP` | The height, a lower ceiling, or the time limit: 3 |
| 7 | rise | Climbs to the ceiling, because the data is not good after a stop | The height, a lower ceiling, or a time: 8. A lower ceiling before one step: 3. Good data for 3 s: 3 |
| 8 | straight | Flies straight home with no check | Two good messages with an obstacle: 3. Good data for 3 s with no obstacle: 1 |
| 9 | switched off | Flies straight home with no check, because a person selected it | The function is on again: 8 |
| 10 | home | Is near the return point: `AVOID_MARGIN` + `WP_RADIUS_M`, and 5 m at least. No check | The end of the return leg |
| 11 | lands | The battery is critical: lands at this place. It holds its place until the mode is LAND, and it asks for LAND each second | |

- One message with an obstacle does not stop the vehicle. Two in sequence do.
- A climb or a leg of the way (4, 6, 7) starts only when the vehicle stands. The
  state comes at once, and the brake ends first. The flight back (5) starts after
  the brake, also if `RTL_OBS_WAIT` is shorter. The start of `AC_WPNav` in the
  brake sets a new stopping point, farther away: 1 m to 2 m with the default
  gains, and more with a small `PSC_NE_POS_P`. `Input::stands` has the rule.
  A critical battery does not wait: LAND has the same brake.
- The ceiling is the lowest of: `RTL_OBS_CLIMB`, the altitude fence less its
  margin, the height limit of the EKF, and a sensor of the autopilot that looks
  up.
- Data that is not good after a stop at an obstacle does not show that the way is
  free. The vehicle climbs to the ceiling, and it does not look again. If this
  climb is less than `RTL_OBS_STEP`, the vehicle thus stays in the state 3
  (owner ruling "wait, climb, or land with a critical battery"). The cause in
  VX_RETURN is then 2 (no data), 3 (no data of the way) or 4 (not plausible). The
  ends are: good data, height for this climb (7), "straight home", a different mode,
  the critical battery, and the time limit of 5 minutes. Good data for 3 s starts
  the normal wait again, and a free way for 2 s ends it. In a flight home with
  no stop at an obstacle lost data gives the state 8 at once, as before.
- The rule for one step applies at the start of the state 7 only: a rest that gets
  small in this climb does not stop it. It has 1 m less than `RTL_OBS_STEP`,
  because the rest of the height is often exactly one step. With a step that is
  more than 1 m larger than `RTL_OBS_CLIMB`, the vehicle always stays in the wait.
  The climb with good data (6) can be smaller, because the vehicle looks after it.
- With less than `AVOID_MARGIN` to the ceiling there is no climb. The vehicle
  holds, and a try has 30 s. A step that is larger than the height to the ceiling
  ends there. The last climb also uses a rest that is less than `AVOID_MARGIN`.
- The time limit of a movement is 10 s, and two times the distance at its speed.
  A way of the companion also gets 10 s and the time of a look for each leg.
- `WP_SPD_UP` has no other limit. The vehicle has no data about obstacles above
  it: a model with a fast climb hits such an obstacle with this speed.
- Only a critical battery ends the tries, and the vehicle lands there, also over
  water. This goes before `BATT_FS_CRT_ACT`: with SMART_RTL or an other action
  the vehicle also lands. A low battery changes nothing: this goes before
  `BATT_FS_LOW_ACT`. `AC_Avoid_Return::battery_action()` has the rule. In a flight
  home with no stop the parameters apply.
- A look for a direction with no data (state 2) is no stop at an obstacle, also
  at the start of the return leg. A return that starts with a critical battery
  thus flies home, for example with `BATT_FS_CRT_ACT` 2 or `PLND_MOV_BATT` 1. If
  an obstacle stops it, it lands at once at that place. In such a flight a
  direction with no data gives no stop: the vehicle flies straight home.
- If the critical battery has no action or no limit, the time limit of 5 minutes
  ends the tries: the vehicle climbs to the ceiling and flies straight home. With
  no height for a climb it flies straight home, also to the obstacle.
- Data that stands still is not plausible (`AC_Avoid_ReturnView::must_change()`).

### The heights at an obstacle

State: in this tree, gate pending.

After a climb the vehicle flies home only with `AVOID_MARGIN` above the last
height at which it saw the obstacle in its way (`AC_Avoid_Return::top_m`). In a
climb, a height with no good data does not show a free way.

| At a free way for 2 s | What the vehicle does |
|---|---|
| The height is sufficient. 0.3 m less than the margin is sufficient too | It flies home |
| The height is too small, and the ceiling permits the rest | It climbs the rest, with the text "Return: way is free, climb above the obstacle". Then it looks for 2 s again |
| The height is too small, and the ceiling does not permit the rest | It holds, with the text "Return: ceiling too low, select a mode" |
| It did not climb in this stop | It flies home: the obstacle went away |

- The ends of the hold are: a way of the companion, "straight home", a different
  mode, the critical battery, more height, and the time limit of 5 minutes.
- Limit: the vehicle does not know if an obstacle went away or if it is below the
  vehicle. After a climb to the ceiling it thus also holds if the obstacle went away.
- Limit: with no climb the vehicle does not know the top. An obstacle whose top is at
  its first height can be less than `AVOID_MARGIN` below it.
- The ceiling can come lower in a movement: a sensor sees an obstacle above the
  vehicle, or the station writes a smaller `RTL_OBS_CLIMB`. If the end of a climb is
  then more than 1 m above the ceiling, the climb stops. A climb never goes down.
- The flight home has the planned height, and it is not lower than the present one.
  With `RTL_ALT_TYPE` 1 the two heights have the same source as the flight: the
  rangefinder or the terrain database. If the height above the terrain is not known,
  the vehicle keeps its present height above the origin.
- With `RTL_ALT_TYPE` 0 the height of the return leg is above the origin of the EKF
  from its start. A new home altitude in the return does not change it.

### A gap of the data, and a late position

State: in this tree, gate pending.

- When data comes back in the state 8, two good messages with an obstacle stop the
  vehicle. The time of 3 s applies only to "the way is free".
- For 3 s after the last good data of the way, the speed stays in the limit of the
  range of that data. Then the vehicle flies with its normal speed.
- After the time limit of 5 minutes no obstacle stops the vehicle.
- An OBSTACLE_DISTANCE with an `angle_offset` that is not a finite number has no
  effect in the Return. The data then gets old, as with no message.
- The function needs a position for its start. With no position in the first loop of
  the return leg, it tries again in each loop. After 1 s the text
  "Return: no position, no check of obstacles" comes one time.

### Data that stands still

A flight along a smooth wall gives equal distances in a correct way, also in a
corridor. A sensor with coarse steps makes this more frequent. So equal data is
wrong only if the movement must change it:

- The smallest distance is square to a surface. The part of the movement to this
  place, or away from it, must be 3 m or more. The error of the direction makes
  this part smaller: half the width of one distance, and 5 degrees for the
  heading and the mount.
- The directions on the two sides of the smallest distance must have an obstacle
  too, farther away and in the range of the message. Without this rule the
  direction can be the start of a wall that is parallel to the flight.
- If a coarse sensor gives the smallest distance in some directions next to each
  other, the rule must be true for each of them.
- If each direction of a full circle has the same distance, each movement of 3 m
  must change it.
- The movement is horizontal and has the frame of the nose. A climb does not count:
  a climb before a smooth wall gives equal data. A jump of the position estimate
  does not count.
- The result stays until one distance changes.

3 m is more than the step of a coarse sensor, and it is less than the flight back
(`RTL_OBS_BACK`, 5 m). So the vehicle finds such data in the flight back, before
its first climb.

These cases have no detection:

| Case | What occurs |
|---|---|
| The sensor stands still in a flight along a wall | It cannot be found: correct data is the same. The vehicle flies on with old data, as with no data. A turn in the flight, or a flight that is not parallel to the wall, finds it |
| The obstacle is smaller than three directions, or the directions next to it are out of the range | The vehicle does not find it. In a stop, the obstacle holds the vehicle: it climbs, and then it holds until the battery is critical. The texts name "straight home" |
| `RTL_OBS_BACK` is less than about 3.5 m | The flight back does not find it. The result is the same as in the line above |

The companion must send no data if its sensor stands still. The vehicle has only
this rule for a sensor with a fault.

### A way of the companion

The companion sends TRAJECTORY_REPRESENTATION_WAYPOINTS (332). The vehicle takes
it only in the state 3 with the cause 1 or 3, and only from the companion. With
no good data of its own (the causes 2 and 4) the vehicle cannot look at a way, so
a way has no effect and no result.

| Field | Rule |
|---|---|
| `time_usec` | The time of the vehicle: at most 1 s old and at most 0.5 s ahead. 0 is refused. A way that is older than the start of the present wait has no effect and no result |
| `valid_points` | 1 to 5 |
| `pos_x`, `pos_y`, `pos_z` | North, east and down in m from the origin of the EKF, as LOCAL_POSITION_NED |
| The other fields | No effect |

VX_RETURN has the result of the last way
([section 3.9](03-9-companion-events.md#vx_return)):

| Result | Reason |
|---|---|
| 1 accepted | |
| 2 form | A wrong number of points, or a number that is not finite |
| 3 height | More than 1 m below the lower one of the present height and the return height, or above the ceiling |
| 4 length | The way is longer than `RTL_OBS_WAY`, or it goes over the total limit |
| 5 not nearer | The last point is not nearer to the return point by 2 x `WP_RADIUS_M`, and 5 m at least |
| 6 fence | A place on the way is outside the fence or in its margin (2 m at least). The vehicle examines a place each 2.5 m |
| 7 way | The distances do not show a free leg in the time of the look |

Before each leg the vehicle holds, turns its sensor to the leg, and looks. It
flies only if its own data shows a free leg.

### The total limit of the ways

Owner ruling of 2026-12-25. A companion with a fault can report an obstacle that
is not there, and propose one way after the other. With no outer limit of the
fence, all ways together have `RTL_OBS_WAY` at most. The outer limit is the one
that the companion needs for control
([section 3.1](03-1-companion-control.md)): a circle fence or an inclusion zone
that is on, with a `FENCE_ACTION` that acts.

| Question | Rule |
|---|---|
| What counts | The full length of each way, when the vehicle starts its first leg. This is also so if an obstacle ends the way early |
| What does not count | A way that the vehicle refused, and a way that it accepted and did not fly. Also the flight back, the climb and the flight home |
| When the sum starts again | Only when the vehicle is disarmed. A new RTL, a change of the mode, SMART_RTL, a failsafe, a landing with no disarm and a change of `RTL_OBS_ENABLE` do not start it again |
| Why | The companion can select a mode in some states, but it cannot arm |
| A change of the fence | The ways count in each case. The limit applies while there is no outer limit. If the fence goes off before the first leg, the vehicle examines the way again. A way that it flies continues to its end |
| The end | The vehicle refuses a way over the rest with the result 4. The wait, the climbs, the critical battery and "straight home" stay the same |

- A second RTL in one flight has only the rest. The station can write a larger
  `RTL_OBS_WAY` in flight.
- Two texts come one time each from the arm to the disarm: at the first way with
  no outer limit, and at the first way that only the total limit refuses.
- A restart of the autopilot in flight starts the sum again.

### The direction of the sensor

The code has no direction, number of sectors or type of a sensor. The message
tells which directions have data (`AC_Avoid_ReturnView::turn()`):

- If the data is on one side, the vehicle turns the middle of the data to the
  flight. This can be a different side than the nose.
- If the data is on each side, `WP_YAW_BEHAVIOR` applies.
- If some directions have no data (a gap of less than about 33 degrees), the
  vehicle turns only if the way is in the gap.

### The limits of the Return

WARNING: The vehicle has no data about obstacles above it. A climb can hit a
bridge, a branch or a line. The flight back before the climb makes this danger
smaller, but they do not remove it. This is an owner ruling.

- False data that changes can hold the vehicle until the battery is critical.
  The text of the wait comes again each 60 s and names the way out.
- The climb at the start of RTL has no check.
- The vehicle needs data for the direction of the flight and for 10 degrees on
  each side. A pilot who turns the vehicle in a stop can turn a sensor with a
  small view away. After the time of the look the vehicle then climbs and
  flies straight home. With less height than `RTL_OBS_STEP` it stays in the wait.
- The companion must correct the lean of the vehicle in its distances.
- A return in RTL after a stop at a fence also has this function.
- The arm does not examine the critical battery action (owner ruling of 2026-12-25). With no
  such action the wait ends after 300 s. `AP_BattMonitor_Critical` has the rule: `BATTn_FS_CRT_ACT`
  above 0, and `BATTn_CRT_VOLT` with `BATTn_LOW_TIMER`, or `BATTn_CRT_MAH` with a current sensor.
- In a stop, a lost position starts the EKF failsafe (`FS_EKF_ACTION`), and the
  Return ends. When the position is good again, the vehicle holds in BRAKE and waits
  ([above](#a-lost-position-in-a-flight-copter)).
- In a stop, the loss of the RC link or of the station changes only the reason of the
  mode. The state continues.

## A failsafe in a landing (Copter)

A failsafe that comes at the first signs of the ground, also in a mode that is no
landing mode, is in [section 3.10](03-10-land-detector.md#a-failsafe-finishes-a-landing).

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
change. The flight of RTL or SMART_RTL to an `RTL_ALT_FINAL_M` above 0 is not a landing.
SMART_RTL reads this value from `mode_rtl`, because the class ModeSmartRTL has its own copy of
the variables with only the defaults. `ModeRTL::set_descent_target_above_home_m()` changes the
height to a height above the EKF origin for the position controller.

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
position control: the vehicle drifts with the wind. In the landing part of RTL, the EKF
failsafe selects LAND also with `FS_EKF_ACTION` 2
([above](#a-lost-position-in-a-flight-copter)).

These paths can still change a landing. This change does not touch them:

- The ADS-B avoidance (`AVD_ENABLE`) does nothing in LAND, but it acts in the
  landing part of RTL, SMART_RTL and AUTO.
- A script can select each mode.
- Precision landing can climb to try the landing again (`PLND_RET_MAX` above 0
  with `PLND_STRICT` 1 or 2). The limits of the next section apply to it.

The rule also applies in an exclusion zone, and with a good battery (owner
ruling of 2026-12-23). The fence avoidance does not act on the stick in LAND:
a pilot can move a landing into a zone with `AVOID_ENABLE` on.

### The landing of a critical battery

State: in this tree, gate pending.

A landing that the battery failsafe selected at the critical level continues, with
each value of `FS_OPTIONS` and `BATT_FS_CRT_ACT`. The class
`AP_Vehicle_BatteryLand` (`libraries/AP_Vehicle/AP_Vehicle_BatteryLand.h`) has the
rule, and `Copter::set_mode()` gives it each mode and its reason.

| Event in this landing | Result |
|---|---|
| The loss of the RC link or of the station, a fence breach, no terrain data, dead reckoning | LAND continues, with its text "Continuing Landing" |
| A second battery with an action | LAND continues. The action 5 (terminate) comes |
| A person selects a different mode | That mode. The rule ends, also for the next LAND of this person |
| A person selects LAND again | LAND continues, and the rule stays |
| A landing on a pad that moves | The fence applies until the last part, as before |

- A LAND that a person selected before the critical level does not have this rule.
  A LAND of the low level does not have it.
- The Return at an obstacle also selects LAND with the reason of the battery. So the
  rule applies there too, also with `BATT_FS_CRT_ACT` 2.
- `FENCE_OPTIONS` bit 0 refuses each mode in a breach, but not the LAND of the
  battery failsafe. The mode change of a person is refused, as before.

The tests: `test_battery_land.cpp`, `VortexReturnLandingStays` and
`VortexReturnFenceLock`.

### The tests of the landing rule

The tests: `VortexFaultLandingFence`, `VortexFaultLandingZone`,
`VortexFaultLandingDeadReckoning`, `VortexFaultLandingTerrain` and
`VortexFaultLandingFailsafes`. The rule has
no mutant: `vortex_mutation_check.py` runs GTests only, and this rule is in
the vehicle code.

## The limits of the landing pad (Copter)

Owner rulings O3 and O4 of 2026-12-24. This part is in the fleet since
`ede993e815` (gate GREEN, 2026-12-25). It
is off: the default of `PLND_ENABLED` is 0, and the aircraft do not set it.

The companion sees a landing pad and sends LANDING_TARGET on its MAVLink link.
A landing in LAND, RTL, SMART_RTL and AUTO uses it, and the descent of a
payload place. The data never starts a landing and never changes a mode. In
the cruise of RTL, in GUIDED and in loiter-to-alt it has no effect.

| Rule | Value | Parameter |
|---|---|---|
| The distance from the start of the landing to the pad | 5 m by default, 1 to 10 m | `PLND_LIM_DIST` |
| The fence | The way to the pad is in the circle and the polygons. The pad also has the margin of the fence: 2 m by default | `FENCE_MARGIN_XY`, or `FENCE_MARGIN` if that is 0 |
| The time in which the pad stops or slows the descent (D3) | 20 s in total for one landing by default, 1 to 60 s | `PLND_LIM_TIME` |
| A step of the pad (D4) | 1 m at most | `PLND_LIM_JUMP` |
| The horizontal speed to the pad | 1 m/s at most | `PLND_LIM_SPD` |
| The last part of the descent | Straight down below 0.5 m by default, 0.3 to 30 m. In a payload place and with a critical battery also in the last seconds (see below) | `PLND_LIM_ALT` |
| The error at which the vehicle reached its point | 0.5 m by default, 0.3 to 2 m | `PLND_LIM_ERR` |
| A critical battery (D5) | The pad never stops or slows the descent. This also applies in each LAND that the battery failsafe selected, for example in a stop of the Return at an obstacle | none |
| The cut-off switch | Stops the use at once, for each source of the pad | none |
| The downward rangefinder | No use before its first good reading in the landing. A gap gives no correction. 1 s with no data ends the use | none |

The setup of each model selects the values (owner ruling of 2026-12-24). The
code has no value for one aircraft or one sensor. The companion can write none
of these parameters.

After a refusal the vehicle holds its place and lands straight down. The same
landing does not use the pad again. The vehicle does not fly to the limit: a
pad at 6 m is not used at all. The pilot gets one text:
"PrecLand: <reason>, straight down". A payload place has a different rule
([below](#the-payload-place)). ArduPilot also sends "PrecLand: Target Found" and
"PrecLand: Target Lost". They give the state of the sensor, not a refusal.

The class `AC_PrecLand_Limit`
(`libraries/AC_PrecLand/AC_PrecLand_Limit.h`) has the rules. It uses only its
arguments. `Mode::landing_target_permitted()` in `ArduCopter/mode.cpp` gives it
the state of the vehicle in each loop, before each use. The rules apply to
each source: the companion, the station and IRLock.

- **Start point.** It is the place where the horizontal speed is
  `PLND_LIM_SPD` or less for the first time in the landing. A vehicle that starts LAND at speed thus
  stops first. A new landing starts with no state. A failsafe that changes
  RTL to LAND in the landing keeps the limits: else each change would permit
  the full distance again. When the pilot moves the landing with the stick, the start point is
  the place that the pilot selects.
- **Jump.** The estimator accepts a target that stays at a new place, after
  three rejected values. The class thus has a slow reference: it follows the
  target at 0.5 m/s. A target that is more than 1 m from it jumped. The
  reference stays when the pad is lost: with `PLND_STRICT` 1 or 2 a pad that
  comes back at a different place jumped.
- **Rangefinder.** The height in the data of the pad can be false, and it
  decides where the last straight part starts. So the vehicle uses the lower
  one of that height and the rangefinder reading less its reading on the ground
  (`RNGFNDn_GNDCLR`). A ground reading that is negative or not finite counts
  as 0. The class uses the state of the driver, and not a height:
  - Before the first good reading in this landing the pad moves nothing. The
    vehicle goes straight down, and there is no refusal.
  - After it, a gap gives no correction. No data for 1 s in a row ends the use:
    "no rangefinder". No data is also a lost connection, and a sensor that the
    pilot switches off.
  - "Out of range high" gives no correction, and never a refusal. The time
    limit counts as before if the descent waits.
  - "Out of range low" is the height 0: the ground is near.

  If the vehicle has no downward rangefinder, each arm gives one text:
  "PrecLand: no downward rangefinder, pad not used". The arm is not refused.
- **The straight part of a descent that does not wait.** Its time is 1.5 times
  the time to stop `PLND_LIM_SPD` with `WP_ACC` and the jerk limit, plus 1 s.
  In SITL the vehicle is 0.3 s behind its commands: the two margins are for
  this and for the wind. With the defaults the time is 2.3 s. A model with 2 m/s,
  `WP_ACC` 0.5 and `PSC_NE_JERK` 1 has 7.8 s.
- **Values that are not a number.** SITL stops at a comparison of such a value
  (a floating point exception). The code examines first if a value is finite.
- **Speed.** Without `PLND_LIM_SPD` the limit is `WP_SPD` (10 m/s by default).
  For a pad at 5 m the acceleration then gives approximately 3.5 m/s.
- **Near the ground.** The upstream code uses the pad until the touchdown. Only
  a landing slows, between 2 m and 0.35 m. A sideways movement at the touchdown
  can turn the vehicle over. The relax of
  [section 3.10](03-10-land-detector.md) comes only after the contact.
- **PLND_STRICT 1 and 2.** They hold or climb after a lost pad. The hold and
  the retry have the same limits of time, distance and fence, and they do not
  start with a critical battery. A retry also has the speed limit, and it does
  not start below `PLND_LIM_ALT`. A retry climbs, so it can continue above the
  range of the rangefinder. So no arming
  check is necessary. The defaults are those of ArduPilot: `PLND_STRICT` 1 and
  `PLND_RET_MAX` 4. With 0 and 0 there is no hold and no climb.
- **Obstacles (a known limit).** The correction to the pad (`PLND_LIM_DIST` at
  most) does not examine obstacles, also not in a landing after a stop at an
  obstacle.
- **Precision loiter.** An RC switch of the pilot (option 39) moves LOITER to the
  pad. Only the cut-off applies there, not `PLND_LIM_DIST`.
- **Other vehicles.** They do not have this class. The gate thus refuses
  LANDING_TARGET of the companion there. The virtual function
  `GCS::landing_target_limited()` is false, and only Copter returns true. The
  station and IRLock can still send a target to a Rover or a Plane, as in
  ArduPilot.

### The payload place

Owner rulings of 2026-12-24. The class `AC_PrecLand_Drop`
(`libraries/AC_PrecLand/AC_PrecLand_Drop.h`) has the rule, and
`PayloadPlace::update_drop_point()` in `ArduCopter/mode_auto.cpp` uses it.

| Condition | Where the load goes |
|---|---|
| A good pad | At the pad |
| No pad in the full descent | At the place where the descent started. No refusal occurs, so the vehicle does not move |
| Each refusal of the table above, also a pad that is lost or not reached | At the planned point. The vehicle climbs straight up to the height where the descent started. It flies back with `PLND_LIM_SPD` or less, and then goes down |
| The cut-off switch, also in the climb and on the way back | Straight down at the present place |
| The stick of the pilot | At the place that the pilot selects |
| The vehicle does not reach the start height or the planned point in its time | No release. The vehicle climbs with the load, and the mission stops |

The planned point is the position of the mission item: the destination of the
waypoint controller, `get_wp_destination_NED_m()`. An item with no position has
no such point. Its planned point is the start point of `AC_PrecLand_Limit`: the
place where the descent started. A vehicle that is nearer than `PLND_LIM_ERR`
(0.5 m by default) to the point does not climb and does not stop. The vehicle
decides one time in each descent.

The climb comes first because a load can hang on a line: a way back near the
ground would pull it over the ground. The way back starts when the vehicle is
at the start height, with an error of `PLND_LIM_ERR` at most.

The time for the climb follows from the height and the speed at the refusal:
1.5 times the flight time plus 5 s. The speed is `WP_SPD_UP`. The time is
never less than 20 s or more than 300 s. The way back has the same rule, and
its time starts after the climb. Its speed is the smaller one of
`PLND_LIM_SPD` and `WP_SPD`, and it has 60 s at most. Examples: 6 m of climb
at 2.5 m/s have 20 s, 5 m of way at 1 m/s have 20 s, 10 m at 0.3 m/s have 55 s.

The thrust of the descent shows that the load is on the ground, as in
ArduPilot. A load on a line touches the ground first, and the vehicle releases
it at this height. The simulated gripper has a line of 2 m, so the vehicle is
nearly 2 m high at a good release. After the way back the vehicle keeps a
complete thrust measurement. A new one would be wrong if the load touches the
ground in its 2 s: a line can be nearly as long as the start height.

A payload place has persons below it. The vehicle cannot know that a pad in
`PLND_LIM_DIST` is false. So the release can be at each place in this
distance. The rule for the mission is thus: no person in `PLND_LIM_DIST` of the
planned point, and not only at the pad.

### A pad that moves

Bit 0 of `PLND_OPTIONS` selects it, for example for a ship. This part is in
the fleet since `ede993e815`. It is off: `PLND_MOV_SPD` and `PLND_MOV_LOST` are 0. A green test
in the simulator does not permit a landing on a real ship.
[The user guide](../user-guide/09-parameter-reference.md#a-landing-pad-that-moves)
has the parameters.

| Part | Where | Work |
|---|---|---|
| The limits | `AC_PrecLand_Limit::use_moving()` | The limits are relative to the pad. A pad is used only after its velocity was stable for 1 s |
| No pad | `AC_PrecLand_Lost` (`libraries/AC_PrecLand/AC_PrecLand_Lost.h`) | The climb, the hold, the new tries, the one return, and the states of the battery |
| The movement | `Mode::moving_target_run()` in `ArduCopter/mode.cpp` | It gives the vehicle a velocity: the one of the pad, and `PLND_LIM_SPD` to the pad at most |
| The events | `ArduCopter/precision_landing.cpp` | The return, the failsafes and the selection of LAND |

- **Fixed pad.** With bit 0 off, `use()` applies. It does not know the values of
  a pad that moves.
- **Setup.** The landing refuses the pad if `PLND_MOV_SPD` or `PLND_MOV_LOST` is
  0, if the estimator is not the Kalman filter, or if no fence limits the
  distance (`AP_ExternalControl::fence_limits_distance()`).
- **The limit of the estimator.** `PLND_MOV_ACC` permits 3 m/s/s, but the
  estimator of the pad (`PosVelEKF`) does not follow this. Its velocity comes
  late, it rejects measurements, and the position then has a step of more than
  1 m. A calculation with the code of the estimator gives the largest steady
  acceleration to 5 m/s with no jump at 8 m height: 0.6, 0.9 and 1.4 m/s/s
  with 10, 20 and 50 measurements in each second. With `PLND_ACC_P_NSE` 5 it is
  1.3, 1.8 and 2.9 m/s/s. In SITL a ship with 3 m/s/s gave "pad jumped". The
  rule stays: a vehicle cannot follow such a pad, because it has only half of
  `WP_ACC` for it. A ship is slower, but a road vehicle that brakes is not.
- **Never seen.** The vehicle goes down to `PLND_ALT_MAX` and waits there for
  `PLND_LIM_TIME`. Then the pad is lost.
- **Failsafes.** The class uses the present state of the battery in each loop. A
  lost link changes nothing. A breach of the fence has its action until the
  last part starts.
- **Critical battery.** `PLND_MOV_BATT` applies only if this landing used the pad
  before. If not, the vehicle lands. It does not matter who started the landing.
- **One return.** One flight has one return of this function. A return that the
  battery stopped counts: RTL, SMART_RTL and AUTO_RTL. `set_mode()` reads the old
  mode before `exit_mode()`, because that function ends AUTO_RTL.
- **The last part** starts at `PLND_LIM_ALT` with an error of `PLND_LIM_ERR` and a
  relative speed of `PLND_MOV_RSPD` at most. It keeps the last velocity of the
  pad and uses no new data. Only a disarm or a different mode ends it.
- **No time limit of the last part.** A climb at such a limit can lift a vehicle
  from the deck if the land detector did not find the landing. A stop holds it
  beside the ship with no data. So the pilot gets a text and decides: "no deck
  below" or "no touchdown".
- **The touchdown** is in
  [section 3.10](03-10-land-detector.md#a-deck-that-moves).

What no test proves:

- A deck that has an angle. The deck of SITL is flat. It can go up and down as one
  sine (`SIM_SHIP_HEAVE`, `SIM_SHIP_HVPER`), and it can have a height
  (`SIM_SHIP_DHGT`). All three are simulator parameters. The first and the last are 0
  by default, and the simulator is then the same as before. A real sea has many
  periods.
- The camera at sea, the wind behind a ship, and compass errors near steel.
- A vehicle that slides on the deck after the motors stop.
- A smooth false pad in all limits. It can lead the vehicle over the full
  `PLND_MOV_DIST`.
- The next arm sets home on the deck. An envelope can then refuse with "home is
  outside".

### The age of the pad data (CR-0023)

The correction of the message time (JitterCorrection) finds only the jitter of
a link. Its reference is the message with the smallest delay, and it limits a
delay to 0.5 s. It cannot find a constant delay, or a group of old messages. A
message that is 2.4 s old then looks 0.5 s old at most.

The gate of the companion thus compares `time_usec` with the clocks of the
vehicle, with `AP_DDS_Stamp_Check`. The companion gets the time from
`/ap/time`. A message that is older than 0.5 s is refused, and also a time of 0.
A message from the station has no such check: `time_usec` is then not the time
of the vehicle.

### What no test proves

- The camera, the detection of the pad and the delay of a real link.
- The horizontal wind: the tests have none. Two tests have an updraft: on the
  way back (`VortexPrecLandPlaceReturnUpdraft`), and in the search and the hold
  with no pad (`VortexPrecLandMovingUpdraft`).
- A rangefinder that gives a false height.
- A climb that does not come to its height. Only the unit tests have it.
- A fence with the union of its areas (`FENCE_OPTIONS` bit 1). The margin then
  uses 8 points around the pad, and it can miss a small exclusion zone.
- A wrong `RNGFNDn_GNDCLR`. If the rangefinder shows more on the ground than
  this value plus `PLND_LIM_ALT`, the last straight part never starts.
- A load on a line with the default `PLND_LIM_ALT`. The movement to the pad can
  then pull the load over the ground.
- A `PLND_LIM_ALT` that is larger than the range of the rangefinder. The vehicle
  then never uses the pad.
- A flight with `PLND_LIM_DIST` 10 m. Only the unit tests have it.
- A step of the position estimate on the way back to the planned point.
- The items of [A pad that moves](#a-pad-that-moves).

The tests are in `Tools/autotest/vortex_precland_tests.py`,
`libraries/AC_PrecLand/tests` and the flight `copter_ppp`
([chapter 4](04-tests.md)).

## The state of a paused mission (Copter)

MISSION_CURRENT gives the mission state "paused" only while AUTO is the flight
mode. `ModeAuto::paused()` also reads the flight mode now. Before, it read only
the flag of the waypoint controller, and that flag stays when AUTO ends. After a
pause and then BRAKE or GUIDED the station thus showed "paused". It now gets
"not started", as for each mission that stopped. AUTO clears the flag and
continues the mission. The test is `VortexMissionPausedState`. This part is
in the fleet since `ede993e815` (gate GREEN, 2026-12-25).

## The saved values of the parameters

State: in this tree, gate pending.

A Lua script or the vehicle code can set a parameter in RAM only. PARAM_VALUE and
`@PARAM/param.pck` give the value in RAM. A copy for a rollback needs the saved
value. This file gives it:

```text
@PARAM/param.pck?stored=1
```

| Part | Rule |
|---|---|
| Value | The value in the parameter storage. If the storage does not have the name, the default |
| Names | Each name of the usual list. Also each saved name of a function that is off (its ENABLE is 0) |
| Format | The format of `param.pck` does not change. The two counts of the header are the counts of this list |
| Other options | `withdefaults=1`, `start` and `count` operate with it |
| Values of the option | 0 is the usual file. Each value above 1 gives the errno 22 (EINVAL) |
| Access | Each source that can read `@PARAM`, thus also the companion. A write with this option is refused |

A firmware with no such option ignores the text and gives the usual file. To see
if the firmware has the option, open the file with `stored=2`. An error shows that
it has the option.

`AP_Param::StoredIndex` reads the headers of the storage one time, at the open. A
name that is new after that has its default in this file. A value comes from the
storage at the time of the read. An INT32 has all its bits, because the file has
no float for it.

Use these rules when you read the file:

- A save is asynchronous. After a PARAM_SET, wait for its PARAM_VALUE. The vehicle
  sends it after the save.
- The value is then in the copy of the storage in RAM. The storage thread writes
  8 bytes each millisecond to the FRAM. Wait 2 s before you remove the power.
- Compare the file only with a second file of the same option.
- A function that is off and has no object in the RAM has no names in this file.
  Its saved values stay in the storage.
- The file gives the default for a value that the vehicle code sets at each boot
  and does not save.

The read runs in the FTP thread. Its priority is below the main loop, so the read
does not stop the main loop (read in the source). With 1400 parameters and 800
saved names, the search in the index is about 1.1 million short steps for the full file. That
is about 10 ms at 480 MHz (calculated, not measured). The index uses 8 bytes for
each saved name while the file is open.

### A parameter storage that is full

State: in this tree, gate pending.

The parameter storage of a Copter with 32 KB of storage has 5376 bytes. A new name
uses 5 to 8 bytes, and a vector 16 bytes. A name that the storage has always keeps
its place.

| Write of a new name with no room | Answer |
|---|---|
| PARAM_SET | PARAM_ERROR with MAV_PARAM_ERROR_READ_ONLY (5) to the sender, on its link. No PARAM_VALUE. One text, at most each 10 s: "Param <name> not saved: storage full" |
| `/ap/set_parameters` | "Parameter storage is full". Nothing changed. The value 0 is always accepted |
| An upload to `@PARAM/param.pck` | The end of the session gives the errno 28 (ENOSPC). The names that have room are saved |
| A script, a mission or the vehicle code | No answer. The arm check gives "parameter storage full" |

After a PARAM_SET the new value operates until the next restart. The MAVLink
version of this firmware has no error code for a write that failed. No other
answer of the vehicle uses the code 5.

`AP_Param::can_save()` gives the answer before the asynchronous save. While the
storage has 21 bytes or more, it does not read the storage.

### A parameter file with an error

State: in this tree, gate pending.

`upload_is_complete()` examines an upload to `@PARAM/param.pck` before the first
change. Each parameter must have a known type, a name of 16 characters at most and
all its bytes, for the number of parameters in the header. A file with an error
changes no parameter. The end of the session gives the errno 22 (EINVAL).

### The storage at a reboot

State: in this tree, gate pending.

A save has two steps: the queue of the saves, then the storage thread. A reboot
command waits for the two steps, 2 s at most (`AP_Param::flush()`,
`Storage::write_pending()` on ChibiOS and in SITL). A power loss does not wait.

The tests are `libraries/AP_Filesystem/tests/test_param_stored.cpp`,
`VortexAccessStoredParameters` and `VortexAccessStorageFull`
([chapter 4](04-tests.md)).

## The Continue command (Copter)

MAV_CMD_DO_PAUSE_CONTINUE with param1 1 gets DENIED when nothing is paused, with
the text "Failed to resume". This part is in this tree, gate pending.

- In AUTO `ModeAuto::resume()` needs a pause of the waypoint controller. The rule
  is the same in a companion segment, because AUTO is not paused there.
- In GUIDED `ModeGuided::resume()` needs a pause of GUIDED. A denied Continue is
  not an act of a person, so it does not end the wait after a loss.
- Each other mode has no pause, so it also gives DENIED.
- A sender that repeats a Continue after a lost answer thus gets DENIED the second
  time. MISSION_CURRENT and the speed tell it if the vehicle flies.
- ArduPilot gives ACCEPTED here in AUTO and in GUIDED. The test `PAUSE_CONTINUE`
  has the rule of this tree.

Plane and Rover have no code for this command: they answer UNSUPPORTED. The test
is `VortexContinueNeedsPause`.

## The limits of a vertical correction (Copter)

This part is in this tree, gate pending. The position controller adds a correction to the desired
vertical speed. The correction has two limits: up it is the climb speed of the mode, and down it is
the descent speed. `AC_VerticalLimits` gives them to the controller. Down is positive on this axis, so
the climb is the lowest output.

The same two limits also give the largest height error. The controller moves its height target to that
distance. With the gain `PSC_D_POS_P` 1, the speeds 2.5 m/s up and 1.5 m/s down, and 1 m/s/s, these are
3.6 m for a target above the vehicle and 1.6 m for a target below it.

The limits act only if the vehicle is more than this distance away from its target. In a calculation
of usual climbs, descents, takeoffs and landings the error is less than 0.9 m. A strong
vertical wind can move the vehicle more. The vehicle then comes back up with 2.5 m/s at most and down
with 1.5 m/s at most, and it holds a height that is nearer to the place where the wind pushed it.
The land detector, the demand for a landing and the fence ceiling do not use these limits.

The tests are `test_vertical_limits.cpp` and `VortexVerticalCorrection`.

## The message WIND (Copter)

This part is in this tree, gate pending. `GCS_MAVLINK_Copter::present_wind()` permits WIND and the two
wind fields of HIGH_LATENCY2 only if all these conditions are true:

- the EKF gives an airspeed vector, so it has a velocity;
- the EKF estimates the wind: the vehicle flies, its yaw is good, and `EK3_DRAG_BCOEF_X`,
  `EK3_DRAG_BCOEF_Y` or `EK3_DRAG_MCOEF` is set;
- the EKF does not use dead reckoning, because dead reckoning uses the last wind as a known value.

If not, the vehicle sends no WIND, and HIGH_LATENCY2 has the wind 0. The estimate starts at 0 after the
takeoff, and it needs some movement or some time. After a GPS loss some seconds go by before the
EKF reports dead reckoning. In this time WIND continues. The test is `VortexWindMessage`.

## The search for a gimbal and a camera

This part is in this tree, gate pending. `GCS_DeviceSearch` has the times of the search of the MAVLink
gimbal (`MNT1_TYPE` 6) and the MAVLink camera (`CAM1_TYPE` 6):

| State | Search |
|---|---|
| The first 10 s after the boot | None |
| Up to 60 s after the boot, or disarmed | Always. The vehicle asks a device each second |
| Armed, more than 60 s after the boot, and no device answered | Each 10 s |
| The device answered | It is found. The vehicle searches no more until the next boot |

A gimbal that the vehicle finds in flight moves at once to the target of its mode. The tests are
`test_device_search.cpp` and `VortexDeviceSearchInFlight`.

## The speeds of a mission after a pause (Copter)

State: in this tree, gate pending.

`AP_Mission_Speeds` keeps the three speeds of DO_CHANGE_SPEED: along the
ground, up and down. A pause is each time in which a different flight mode
stops the mission. The speeds are active again after the pause only if all of
these are equal:

- the present navigation item;
- the mission (`AP_Mission::last_change_time_ms()`);
- the arm. A disarm resets the mission (`AP_Mission::num_resets()`).

After an upload, a jump, a new arm or a restart of the mission (`MIS_RESTART`
1), AUTO starts with `WP_SPD`, `WP_SPD_UP` and `WP_SPD_DN`. AUTO does not
search for the speed items before the new item.

DO_CHANGE_SPEED of the station in the pause sets the present flight mode, if
that mode has a speed. It also sets the speed of the mission that waits. The
answer is ACCEPTED if one of the two took the speed. LOITER has no speed, so
the answer there is FAILED when the mission does not continue at its item. The
companion cannot set a speed of the mission in this way.

`AC_WPNav::wp_and_spline_init_m()` stores the present speed parameters. A
parameter that changed before does not replace a speed of the mission.

Plane and Rover do not have this function. On Plane each change of the mode sets
the airspeed back to its default (`Mode::enter()`). On Rover AUTO starts with
the speed of `WP_SPEED`.

The tests are `VortexMissionSpeedAfterPause` and
`VortexMissionClimbAfterPause`, and the GTests `PausedSpeeds` in
`libraries/AP_Mission/tests/test_mission_upload.cpp`.

## The landing state after a pause

State: in this tree, gate pending. This part is in `AP_Mission`, so it operates
on Copter, Plane and Rover.

`AP_Mission::resume()` at the same item of an armed vehicle keeps the state "in
a landing sequence" and "in a return path". The failsafes and AUTO_RTL then do
the same as before the pause. If an upload changed the item, the state stays
only if the item is in the sequence of the new mission. The selection of an item
ends the state, and a takeoff item never has it.

The tests are `VortexMissionLandingAfterPause` and the GTests
`StoppedSequence`.

## The landing of an RTL item (Copter)

State: in this tree, gate pending.

The landing of a NAV_RETURN_TO_LAUNCH item ends the mission as the landing of a
NAV_LAND item does. `ModeAuto::landing_completes_item()` has the rule for the two
items:

| Condition | Result |
|---|---|
| `MIS_OPTIONS` bit 2 is off | The vehicle disarms |
| Bit 2 is on, and a takeoff is the next navigation item (NAV_DELAY and DO_AUX_FUNCTION can be between them) | The mission continues with the takeoff |
| Bit 2 is on, with no takeoff there | The vehicle disarms |

`DISARM_DELAY` is a different timer and does not change the rule.
`AUTO_OPTIONS` has no effect on it. With `RTL_ALT_FINAL_M` above 0 the item has
no landing, and the mission continues at that height. The disarm occurs in the
RTL item. So the station gets no MISSION_ITEM_REACHED for that item, as for
NAV_LAND.

On Rover and Plane an RTL item has no landing of this type. A Rover drives to
home and continues the mission. A Plane circles.

The test is `VortexMissionRtlItemEnds`. The GTest is
`MissionUpload.ContinueAfterLand`.

## The text about a wind that is too strong (Copter)

State: in this tree, gate pending. The flight does not change, and there is no
new parameter.

`Copter::wind_drift_check()` runs 10 times in each second in each mode that
controls the horizontal position. `AC_WindDrift` has the rule. The text
"Wind too strong, drifting at the lean limit" (CRITICAL) comes when all of
these are true:

| Condition | Value |
|---|---|
| The position controller demands more than the lean limit, with no interruption | 5 s |
| The full lean does not make the vehicle faster | It gets less than 25 % of the acceleration of the lean |
| The vehicle does not come back | Its speed in the direction of the lean is less than the distance below in 5 s |
| The vehicle is not at its place | The error, or the way against the lean, is `WP_RADIUS_M` or more (1 m at least) |

"Drift ended, lean below its limit" (NOTICE) comes when the demand was below the
limit for 5 s. Two warnings have 30 s or more between them. On the ground, and
with no good position, there is no text. A landing or a mode with no position
control ends the state with no text. AUTO and RTL fly back after a drift. Against
the wind the lean can stay at its limit on this way: the second text comes after it.

A calculation with the drag of the simulated quad (it holds 11 m/s at a lean of
30 degrees) gives these results. The firmware did not measure them:

| Case | Result |
|---|---|
| Hold in a wind of 10 m/s | No text |
| Hold in a wind of 11 to 20 m/s | The text 5 s to 10 s after the wind |
| Gusts of 3 s at 16 m/s, and of 4 s at 20 m/s | No text |
| A brake from 10 to 20 m/s with a lean limit of 10 to 30 degrees | No text |

The tests are `VortexWindDriftText`, `VortexWindDriftNoText` and
`libraries/AC_AttitudeControl/tests/test_wind_drift.cpp`.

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
