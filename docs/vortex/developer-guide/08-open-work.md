# 8. Open work

[Back to the contents](README.md)

This chapter gives the state of each Vortex work item on 2026-12-25. The
state is from the commit messages, the CI runs, the gate records and the
vortex-sim coordination log.

Step 1 is in the fleet branch. It moved `vortex/fleet-4.7` to `abf4282edf`
by a fast-forward. Step 1 is fleet `810072ac39` plus F-17, F-23, F-11, the
test part of F-26, F-29 and F-30. The gate record of `abf4282edf` is GREEN.
It was made on 2026-12-21, from all GitHub workflows on attempt 1 and the
AWS run `fwe2e-gate-abf-items-20261221T190513Z`. The later runs of the push
to the fleet branch were also green on attempt 1. No code moves into the
fleet branch before a candidate head has a green gate.

Steps 2 and 3 and the access model of section 8.16 are in the fleet since
`0ecdbdd169`. Step 2 has the items F-18, F-19 and F-22. Chapters 3.2, 3.1 and
3.6 give their rules. Step 3 has the items F-20, F-21, F-26 and the fault
tests of F-24. The fleet head is `ede993e815`.

The fleet branch moved to `ede993e815` on 2026-12-25, after a GREEN gate record
and the approval of the owner.

The gate records of `f22d5ac267` and `ede993e815` are in the contracts repository
(`gate/records/fw-e2e`). The workflow "vortex fleet gate" did not run for them, so
the branch `gate-records` and the commit status do not exist
([chapter 5](05-change-workflow.md)).

The tests of the merged items are defined in this tree, and this chapter
writes their names in backticks.

History: the maintenance window (S-100, S-111, S-118, S-119), the parameter
write ban (S-89) and the DDS authority protocol (S-81, S-112: request,
grant, session, waiting request, trust latch) were replaced by S-121..S-126
on 2026-12-21. Section 8.13 gives the rulings. Section 8.15 gives the work
that stays open after them.

> **CAUTION:** This repository is public. Owner ruling S-86 ("fix first"):
> for an open fault, this book gives only the fault class, the item number
> and the target rule. The full detail comes into the books in the same
> merge as the fix. Do not add the detail of an open fault to a document or
> to a commit message.

## 8.1 Summary

Still open on 2026-12-25:

- the stop at obstacles in LOITER
  ([section 3.7](03-7-other-changes.md#the-stop-at-obstacles-copter)): the
  flight that confirms the speeds. It is in the fleet since `ede993e815`. No
  aircraft flew it;
- the return around obstacles (owner ruling of 2026-12-24,
  [section 3.7](03-7-other-changes.md#the-return-around-obstacles-copter)): the
  flights with a real sensor. It is in the fleet since `ede993e815`. No
  aircraft flew it;
- F-25, the drone-setup corrections;
- the flight measurement of F-24;
- the open parts in sections 8.13 and 8.15 to 8.17.

### Fleet heads and their gates

Each move of `vortex/fleet-4.7` was a fast-forward. It came after a GREEN gate
record (GitHub and AWS) and the approval of the owner.

| Fleet head | Date | Content | Gate evidence |
|---|---|---|---|
| `abf4282edf` | 2026-12-21 | Step 1 | GREEN |
| `0ecdbdd169` | 2026-12-24 | Steps 2 and 3, the access model R1 to R7 of 2026-12-23, and the flight corrections | GREEN. AWS 360 of 360. The SENTINEL and Ranger runs passed |
| `67859ab324` | 2026-12-24 | The wait at a fence (`FENCE_BRK_WAIT`), one normal arm with no cloud arming lock, no tuning by the companion, the stamp check of late setpoints (CR-0023, `DDS_IF_VER` 4), VX_MODE, VX_FSAFE and VX_FWAIT (CR-0022), F-15 | GREEN. 27 GitHub workflows green. AWS 303 of 303 (companion 203, ppp 100). The SENTINEL and Ranger runs passed |
| `f22d5ac267` | 2026-12-24 | The fence rules of CR-0026: after a stop at the fence, each RTL of the autopilot goes to home and uses no rally point. A polygon breach stays while the position is not valid. `FENCE_OPTIONS` bit 0 does not lock the mode while the position is not good. A fence action that needs a position waits for it, 2 s or less. More flight tests of the wait at a fence | GREEN. 27 GitHub workflows green on attempt 1. AWS 303 of 303 (companion 203, ppp 100). The SENTINEL and Ranger runs passed |
| `ede993e815` (the present head) | 2026-12-25 | The stop at obstacles, the Return around obstacles, the landing pad and the moving pad, Remote ID, the demand for a landing, the fence that companion control needs, more commands only for a disarmed vehicle | GREEN. 158 GitHub jobs green on attempt 1. AWS 333 of 333 (companion 222, ppp 111). The SENTINEL and Ranger runs passed |

A green gate is a proof in simulation. No aircraft flew this firmware. A gated
head is not a release.

### New in this tree

These points are in the fleet since `ede993e815` (gate GREEN, 2026-12-25). No
aircraft flew these functions.

- More commands are only for a disarmed vehicle
  ([section 3.2](03-2-mavlink-rules.md#commands-only-for-a-disarmed-vehicle)).
- Remote ID is in the aircraft image, off by default (O6,
  [section 3.11](03-11-remote-id.md)).
- The companion has control only while a fence that limits the distance is
  on (owner ruling of 2026-12-24)
  ([section 3.1](03-1-companion-control.md#the-fence-that-control-needs)).
- A mission skips a companion segment while no such fence is on.
- After a companion loss with the action "hold" the vehicle can return after a
  wait (`DDS_LOSS_WAIT`, off by default, owner ruling of 2026-12-24)
  ([section 3.1](03-1-companion-control.md#the-wait-after-a-loss)).
- The landing pad (O3, O4): LANDING_TARGET from the companion and its limits
  ([section 3.7](03-7-other-changes.md#the-limits-of-the-landing-pad-copter)).
  `DDS_IF_VER` is 5 (MAVLink profile 0.8.x). A payload place goes to its
  planned point after a refused pad
  ([section 3.7](03-7-other-changes.md#the-payload-place)).
- MISSION_CURRENT gives "paused" only in AUTO.
- The stop at obstacles in LOITER, off by default
  ([section 3.7](03-7-other-changes.md#the-stop-at-obstacles-copter)).
- The Return around obstacles, off by default
  ([section 3.7](03-7-other-changes.md#the-return-around-obstacles-copter)).
- The demand for a landing ([section 8.18](#818-the-demand-for-a-landing)).

The suite total is 333 (companion 222, ppp 111). It was 303 before the fence
rule (27 more) and the landing pad (3 more).

### In this tree, gate pending

These points are in this tree. They have no gate record. `DDS_IF_VER` is 6:
ControlStatus has three new fields.

- The rules of the companion in a state of the vehicle: no mission change on the
  ground in the mission, no disarm of a Rover that moves, the RC cut-off with no
  DDS client, and the text about a mission change
  ([section 3.2](03-2-mavlink-rules.md)). After a target of the operator in a
  companion segment the companion changes no mission until the segment ends.
- The rally points are all or nothing, and a jump needs its tag
  ([section 3.2](03-2-mavlink-rules.md)).
- The texts about a silent companion
  ([section 3.1](03-1-companion-control.md#the-texts-about-a-silent-companion)).
- The log record `DDSL` of the DDS link
  ([section 3.1](03-1-companion-control.md#the-log-record-ddsl)).
- The limits belong to the companion segment, on Copter, Rover and Plane
  ([section 3.6](03-6-plane-nav-guided.md#the-limits-belong-to-the-segment)).
- Only a person ends the state "lost" with a new segment, and the wait before the
  return also starts in two more cases
  ([section 3.1](03-1-companion-control.md#the-wait-after-a-loss)).
- The operator wins: a target of the station or of a script ends the control of the
  companion, until a person selects GUIDED (owner ruling of 2026-12-25)
  ([section 3.1](03-1-companion-control.md#a-target-of-the-operator)).
- In a mode that the companion selected, the throttle stick acts after it was in the
  middle one time (owner ruling of 2026-12-25)
  ([section 3.1](03-1-companion-control.md#the-throttle-stick-in-a-mode-of-the-companion)).
- ControlStatus gives the owner of the target, the time limit of the segment and
  the number of the boot
  ([section 3.1](03-1-companion-control.md#the-number-of-the-boot)).
- On Plane a new guided position ends a heading and an altitude command
  ([section 3.6](03-6-plane-nav-guided.md#plane-specific-rules)).
- A time limit of the companion watchdog is never off. The vehicle does not arm
  with a wrong value ([section 3.4](03-4-arming.md)).
- The image has no value of a drone model. Seven defaults are "not set" or the
  value of ArduPilot. The vehicle does not arm if a function needs a value that
  is not set
  ([the table](../user-guide/09-parameter-reference.md#values-that-the-setup-of-each-model-must-have)).
- The vehicle does not arm with a cut-off channel above 16
  ([section 3.4](03-4-arming.md)).
- The external odometry over DDS has the time since the boot, and its values are
  examined ([the contract](../../../libraries/AP_DDS/COMPANION_CONTROL.md)).
- The setup, the limits and the tests of an external position (VIO)
  ([section 3.1](03-1-companion-control.md#an-external-position-vio)).
- No DDS message while a position or a velocity is not known
  ([section 3.1](03-1-companion-control.md#no-message-while-a-value-is-not-known)).
- The header check of the MAVLink reader on a link with signatures
  ([section 3.2](03-2-mavlink-rules.md#the-header-check-on-a-link-with-signatures)).
- The file with the saved values of the parameters
  ([section 3.7](03-7-other-changes.md#the-saved-values-of-the-parameters)).
- The answer to a write when the parameter storage is full
  ([section 3.7](03-7-other-changes.md#a-parameter-storage-that-is-full)). It is
  a new reason text over DDS and a new use of PARAM_ERROR. The contracts
  autopilot-companion-dds-control and autopilot-mavlink-profile need the two texts.
- VX_POS and the texts about the position
  ([section 3.9](03-9-companion-events.md#vx_pos)).
- VX_FSUM, the checksum of the active fence
  ([section 3.9](03-9-companion-events.md#vx_fsum)). The calculation time on a
  flight controller is not measured.
- VX_GRIP, the last change of the gripper with its source
  ([section 3.9](03-9-companion-events.md#vx_grip)).
- The Continue command is DENIED when nothing is paused
  ([section 3.7](03-7-other-changes.md#the-continue-command-copter)).
- The limits of a vertical correction
  ([section 3.7](03-7-other-changes.md#the-limits-of-a-vertical-correction-copter)).
- The values of a gripper command
  ([section 3.5](03-5-payload-and-gripper.md#the-values-of-a-gripper-command)).
- The text about a payload place with an open gripper
  ([section 3.5](03-5-payload-and-gripper.md#a-payload-place-with-an-open-gripper)).
- The text about a payload place that ends in the air
  ([section 3.5](03-5-payload-and-gripper.md#a-payload-place-that-ends-in-the-air)).
- The end of a failed climb with no progress
  ([section 3.5](03-5-payload-and-gripper.md#a-failed-climb-with-no-progress)).
- The texts of the mission item DO_GRIPPER
  ([section 3.5](03-5-payload-and-gripper.md#the-mission-item-do_gripper)).
- The text about a rally point outside the fence
  ([section 3.7](03-7-other-changes.md#a-rally-point-outside-the-fence)).
- The message WIND
  ([section 3.7](03-7-other-changes.md#the-message-wind-copter)).
- The search for a gimbal and a camera in flight
  ([section 3.7](03-7-other-changes.md#the-search-for-a-gimbal-and-a-camera)).
- The speeds of a mission stay after a pause at the same item
  ([section 3.7](03-7-other-changes.md#the-speeds-of-a-mission-after-a-pause-copter)).
- The landing state stays after a pause at the same item
  ([section 3.7](03-7-other-changes.md#the-landing-state-after-a-pause)).
- The landing of an RTL item ends the mission as NAV_LAND does
  ([section 3.7](03-7-other-changes.md#the-landing-of-an-rtl-item-copter)).
- A text about a wind that is too strong
  ([section 3.7](03-7-other-changes.md#the-text-about-a-wind-that-is-too-strong-copter)).
- The update lock with no end by time, `DDS_UPD_LOCK` 30000. While the vehicle is
  armed no source starts a lock (owner decision "Yes, stay locked")
  ([section 3.1](03-1-companion-control.md#the-update-lock)). The contracts
  release-update-manifest, autopilot-mavlink-profile and
  autopilot-companion-dds-control need the value.
- A parameter file with an error changes no parameter, and a reboot waits for the
  storage ([section 3.7](03-7-other-changes.md#a-parameter-file-with-an-error)).
- `boot_count` and `time_since_boot_ms` in `@SYS/build.json`
  ([section 3.3](03-3-build-identity.md#outputs)).
- A board with 1 MB of flash has no VX_ values and no upload of a file with parameters or a mission
  ([the switches](03-architecture.md#compile-time-switches)).
- A payload place that waits on the ground collects no lean demand
  ([section 3.10](03-10-land-detector.md#a-payload-place-on-the-ground)).
- The height decides if a failed release climbs, and a landing in the descent gives a text
  ([section 3.5](03-5-payload-and-gripper.md#the-ground-check-of-a-failed-release)).
- The statement of a landing in GUIDED with an attitude target, and in the loop of a mode
  change ([section 3.10](03-10-land-detector.md#the-statement-of-each-mode)).
- A failsafe finishes a landing before it starts a return
  ([section 3.10](03-10-land-detector.md#a-failsafe-finishes-a-landing)).
- `PLDP_DELAY` starts at the end of the release
  ([section 3.5](03-5-payload-and-gripper.md#payload-place-with-the-mavlink-gripper-f-21)).
- The test group `tests1l` with ten tests ([chapter 4](04-tests.md)).

The number of the companion scenarios is 352 (companion 236, ppp 116). The scenario
`segments_with_no_fence_always_end` permits the new warning now.

These points are also in this tree, and they have no gate record. They are flight
code of Copter. They change no message, and `FS_EKF_HOLD_S` is a new parameter.

- The Return at an obstacle, only with `RTL_OBS_ENABLE` 1
  ([section 3.7](03-7-other-changes.md#the-heights-at-an-obstacle)): the height above
  an obstacle, a gap of the data, a ceiling that comes lower, the heights with a
  rangefinder and with a new home, and a start with no position.
- The landing of a critical battery
  ([section 3.7](03-7-other-changes.md#the-landing-of-a-critical-battery)).
- A low battery at a fence with `FENCE_BRK_WAIT` 0
  ([section 3.7](03-7-other-changes.md#the-wait-in-brake-at-a-fence-copter)).

- A lost position in the wait at a fence or after a lost companion (owner ruling of
  2026-12-25) ([section 3.7](03-7-other-changes.md#a-lost-position-in-the-wait)).
- A landing or a wait after a lost position, if no person acts, and a landing that
  continues with no position (owner rulings of
  2026-12-25) ([section 3.7](03-7-other-changes.md#a-lost-position-in-a-flight-copter)).
  The [order of the landing rules](03-7-other-changes.md#the-order-of-the-landing-rules-copter)
  is in the same section.

The tests are the group `tests1k`, three tests in `tests1m`, `VortexFenceWaitBatteryFirst` in
`tests1c`, and in `tests1o` `VortexFenceWaitPositionBack`, `VortexNoPositionLands`,
`VortexNoPositionInLanding`, `VortexNoPositionReturns` and `VortexNoPositionPerson`, `VortexFaultCompanionPositionBack` in the
DDS job, and the GTests `test_return_leg.cpp`, `test_battery_land.cpp` and
`test_wait_again.cpp`.

### Step 1

Step 1 is fleet `810072ac39` plus these changes. It is in the fleet branch
since 2026-12-21. The fleet head `abf4282edf` of that date has all of them.

| Item | Branch | Head or commits | Content | Section |
|---|---|---|---|---|
| F-17 | `vortex/f17-blimp-flymanual` | `9c6f2106b5` | The fix of the Blimp test FlyManual. A test change only | 8.10 |
| F-23 | `vortex/f23-gate-tools` | `296394c934` | The gate tools: the gate record tool, the workflow "vortex fleet gate", the fw-e2e verdict, the workflow "vortex release image". No flight code | 8.11 |
| F-26 (the test part) | `vortex/f26-airframe-test` | `9a923eea1d` | `VortexAirframeParameters` handles script parameters and a battery monitor type that SITL cannot simulate. A test change only | 8.12 |
| F-11 | `vortex/f11-no-companion-fence` | `26000a6071` | A restricted MAVLink source cannot change the fence or its parameters. Flight code | 8.6 |
| F-29 | `vortex/f29-sim-tsys01` | `fce000efb0`, `083578617b`, `a42f7a1659` | The simulated TSYS01 temperature sensor read outside its data (a fault of the SITL sensor model). No flight code | None |
| F-30 | `vortex/f30-autotest-leaks` | `abf4282edf` | A test put its state into the next test (autotest tests that leak parameters). No flight code | None |

The corrections of these books for step 1 are also a part of step 1.

### Open items and the items of steps 1 to 3

| Item | Subject | Step | State |
|---|---|---|---|
| F-11 | The companion cannot write the fence | 1 | Merged in step 1 (section 8.6) |
| F-17 | The Blimp test FlyManual | 1 | Merged in step 1 (section 8.10) |
| F-18 | The link classes and their lists. The companion has lists of permitted items (R1, R2, R3). The rule of 2026-12-22 (the companion cannot remove the cloud arming lock, CR-0003) was replaced on 2026-12-24: there is no lock | 2 | In the fleet since `0ecdbdd169`. No lock: since `67859ab324` ([chapter 3.2](03-2-mavlink-rules.md)) |
| F-19 | The DDS command checks. The mode is the authority, with the RC cut-off, the watchdog and one loss action (S-122 to S-126, R2), and the stamp check of the setpoints (CR-0023, `DDS_IF_VER` 4) | 2 | In the fleet since `0ecdbdd169`. The stamp check: since `67859ab324` ([chapter 3.1](03-1-companion-control.md)) |
| F-20 | The land detector relax in all position modes, a descent guard fault, and the bounded ground hold | 3 | In the fleet since `0ecdbdd169` ([chapter 3.10](03-10-land-detector.md)) |
| F-21 | The gripper on the payload board, and a payload place with no confirmed release | 3 | In the fleet since `0ecdbdd169`, with R6 and the answer pairing change ([chapter 3.5](03-5-payload-and-gripper.md)) |
| F-22 | Plane segment faults | 2 | In the fleet since `0ecdbdd169` ([chapter 3.6](03-6-plane-nav-guided.md)) |
| F-23 | The gate tools | 1 | Merged in step 1 (section 8.11) |
| F-24 | Firmware-only fault tests in SITL: GPS, EKF, RC, battery, motor, compass, baro, wind, vibration and fence. Each test has the S-77 note: SITL is evidence for a generic quad only | 3 | In the fleet since `0ecdbdd169` ([chapter 4](04-tests.md)). Open: a measurement in flight for the setup of the two aircraft (drone-setup repository) |
| F-25 | The drone-setup corrections | None | Open. In the drone-setup repository, not in this one |
| F-26 | The airframe test part (step 1). The mode button pre-arm check (S-93), the late baro calibration, the crash events, the simulation-only check of CI (step 3) | 1 and 3 | The test part is merged in step 1. The other parts are in the fleet since `0ecdbdd169` (section 8.12) |
| F-29 | A SITL TSYS01 sensor model fault | 1 | Merged in step 1 |
| F-30 | Autotest tests that leak parameters | 1 | Merged in step 1 |
| F-15 | Pin the colcon CI inputs | 3 | In the fleet since `67859ab324` (section 8.8) |
| F-27 | A bound arm token for the cloud arming lock: an Ed25519 signature that the Cube verifies (S-107) | None | Cancelled by the owner ruling of 2026-12-24: one normal arm, and no lock ([section 3.4](03-4-arming.md)). It is not built |
| F-28 | A MAVLink authority protocol in addition to DDS, for an airframe with no DDS (S-104) | None | Closed. It is not built |

Section 8.13 gives the owner rulings that set the target rules of these
items. Step 1 does not have the target rules of F-18 to F-22 and F-24. The
fleet has them since `0ecdbdd169`: F-18, F-19 and F-22 from step 2, and F-20,
F-21 and F-24 from step 3.

### The three gated steps

Owner ruling S-87 sets the order "gate first":

| Step | Content |
|---|---|
| 1 | F-17, F-23, F-11, the test part of F-26, these book corrections, F-29 and F-30 |
| 2 | F-18, F-19, F-22 and the cloud arming lock rule of 2026-12-22 (replaced on 2026-12-24) |
| 3 | F-20, F-21, the other parts of F-26 (with the button pre-arm check, S-93), all fault tests of F-24 |

Each step is one candidate head with a full gate and a gate record. When
the record is green and the owner approves, fleet fast-forwards to that
head on the two remotes. [Chapter 5](05-change-workflow.md) gives the gate
rule and the procedure. A gated head is not a release (S-78).

### Merged items

| Item | Branch head (archive tag) | Merge commit | Into | Date |
|---|---|---|---|---|
| F-10 | `49825d91d4` (`archive/f10-plane-nav-guided`) | `d6b98341d3` | fleet | 2026-12-08 |
| F-8 | `c45b7ed506` (`archive/f8-ranger-fleet`) | `34b78ea744` | fleet | 2026-12-08 |
| F-9 | `583530151d` (`archive/f9-payload-port`) | `e6b86ec658` | fleet | 2026-12-08 |
| F-14 | `85b91d15ab` (`archive/ci-determinism`) | `5f161d6fe5` | fleet | 2026-12-18 |
| F-12 | `79461f0f2f` (`archive/f12-aeron-finite`) | `34a2c2af50` | fleet | 2026-12-18 |
| CI test fixes: ScriptStats, the Plane takeoff altitude bands | `6b0818080d` | `e466e3b056` | rc | 2026-12-18 |
| F-9b | `9b4af2b9a4` (`archive/f9b-gripper-gap-tests`) | `aa4715c75e` | rc | 2026-12-18 |
| F-13 | `2adab9d7c7` (`archive/f13-companion-events`) | `82ae66adbd` | rc | 2026-12-18 |
| F-16 | `1aa050a69a` | `a9ed4594a2` | rc | 2026-12-18 |
| These books | `d1ae1cd174` | `7bcdec4e49` | rc | 2026-12-18 |
| CI test fixes: MISSION_OPTION_CLEAR_MISSION_AT_BOOT and DynamicNotches | `4826bb488b` (`archive/ci-determinism-2`) | `f8fecbc1d3` | rc | 2026-12-18 |
| F-16 test fix: the updraft subtest | `4ae4de9682` (`archive/land-detector-windup`) | `125e1254c6` | rc | 2026-12-18 |
| These books: the three test faults | `8ce35c9afc` (`archive/docs-books`) | `9e8e22ea3a` | rc | 2026-12-18 |
| F-17, first head | `ae87d866ed` | `a335309583` | step 1 | 2026-12-19 |
| F-23, first head | `317fbf13b8` | `bd3e412189` | step 1 | 2026-12-19 |
| F-26, the test part | `9a923eea1d` | `1be499de65` | step 1 | 2026-12-19 |
| F-11 | `26000a6071` | `527a6ab8f1` | step 1 | 2026-12-19 |
| F-17, second head | `9c6f2106b5` | `8ee13f213e` | step 1 | 2026-12-21 |
| F-23, second head | `296394c934` | `22591e2891` | step 1 | 2026-12-21 |
| F-29 | `a42f7a1659` | No merge commit | step 1 | 2026-12-21 |
| F-30 | `abf4282edf` | No merge commit | step 1 | 2026-12-21 |

"rc" is `vortex/fleet-4.7-rc`. Fleet took all the rc merges with the
fast-forward to `9e8e22ea3a`. The F-16 reproduction head `b616fe8620`
(`archive/f16-repro`) is also in fleet. After that, fleet took three
commits that change only `docs/vortex`: `d43ff7ddff`, `2bb0949011` and
`810072ac39`.

### How the items merged

The order from the coordination log: F-14 merged into fleet before the item
branches (`5f161d6fe5`). F-12 merged on its own gate (`34a2c2af50`). At
that time the plan was that F-11 merges last. F-11 then merged in step 1
(section 8.6).

The merged fleet tree must equal a tested head. So the other items went
into one integration branch, `vortex/fleet-4.7-rc`, from fleet
`34a2c2af50`, with one merge commit for each item. The first rc head was
`7bcdec4e49`. It had the merges of ci-determinism-2 (`e466e3b056`), F-9b
(`aa4715c75e`), F-13 (`82ae66adbd`), F-16 (`a9ed4594a2`) and the docs books
(`7bcdec4e49`).

The gate ran one time on an rc head: the first CI attempt of every
workflow, the full fw-e2e, every item test, the Ranger airframe job and the
docs check. When it was green, fleet fast-forwarded to the rc head. A
failure got a fix at its root cause on its item branch. The fix merged into
rc again, and the gate started again on the new rc head. Since 2026-12-18
the gate has a stricter rule and a tool that makes the record
([chapter 5](05-change-workflow.md)).

The first rc head `7bcdec4e49` was not the last. Its first CI attempt gave
19 workflows green and QURT skipped. Copter failed (run 50302760700) only
in `VortexLandDetectorNoFalseGroundContact`, a test fault. The earlier
Copter CI run of F-16 (50295020385) found three test faults: in that F-16
test, in DynamicNotches and in MISSION_OPTION_CLEAR_MISSION_AT_BOOT. None
was a flight code fault (chapter 7, sections 7.17 to 7.19).

Three more merges went into rc. `f8fecbc1d3` (ci-determinism-2
`4826bb488b`) and `125e1254c6` (`4ae4de9682`) add the test fixes.
`9e8e22ea3a` (the docs books `8ce35c9afc`) records the faults and the
fixes in these books. The code diff from
`7bcdec4e49` to `9e8e22ea3a` is only `Tools/autotest/arducopter.py` and
`docs/vortex`.

### The gate of fleet 9e8e22ea3a: not met

On 2026-12-18 the gate record of that day called the gate of `9e8e22ea3a`
met, and fleet moved to that head. The record was not correct. After the
move, the coordinator found a failed first attempt on that commit. The
gate of `9e8e22ea3a` was not met.

The results that the record of that day had, and that are true:

- GitHub CI, first attempt on `9e8e22ea3a`, from the push to the rc branch:
  chibios, ap_periph, unit tests and sitl building, scripts, vortex docs
  check and copter (run 50314728264) were green. The path filters did not
  start the other workflows on that push, because the head changed only
  `Tools/autotest/arducopter.py` and `docs/vortex`. The record used their
  green first attempt on `7bcdec4e49` (the two-head rule of that time,
  [chapter 5](05-change-workflow.md)).
- vortex-sim fw-e2e fwe2e-rc2-items-20261218T143305Z on `9e8e22ea3a`: the
  suite at 224 of 224, with the companion, ppp and vdca phases at exit
  code 0. The suite total was 224 at that time. It is 235 from the step 1
  candidate. [Chapter 4](04-tests.md) gives the total of step 2.
- In the same run, 22 item tests at exit 0: ScriptStats, TakeoffAuto1 to
  TakeoffAuto4, TakeoffTakeoff1 to TakeoffTakeoff4,
  `VortexPayloadGripperResults`, `VortexPayloadGripper`,
  `VortexPayloadGripperLua`, `VortexPayloadGripperAcks`,
  `VortexCompanionFenceMask`, `VortexCompanionCrashEvent`,
  `VortexCompanionParachuteEvent`, `VortexLandDetectorGroundWindup`,
  `VortexLandDetectorNoFalseGroundContact`, DynamicNotches,
  MISSION_OPTION_CLEAR_MISSION_AT_BOOT, AeronEAHRSInvalidData and AHRSTrim.
- fwe2e-rc2-airframe-20261218T143312Z: the Ranger job
  `VortexAirframeParameters` passed.
- On 2026-12-18 the coordinator pinned the vortex-sim stack lock to
  `9e8e22ea3a` (vortex-sim 7c8f5bf). That commit was the fleet code head.
  At that time the fleet head was `810072ac39`.

The result that the record did not see:

- The push of `9e8e22ea3a` to `vortex/fleet-4.7` started all the workflows
  on that commit.
- One of these runs, `test blimp` run 50326409268 (push event, branch
  `vortex/fleet-4.7`), failed on its first attempt. The upstream test
  FlyManual failed.
- The record of that day read only the runs of the rc branch push and of
  one other head (the two-head rule). Thus it did not see that run.
- Rule S-32: a flaky result is a failure, and the first attempt counts.
  Thus the gate of `9e8e22ea3a` was not met.

The consequences:

- The coordinator recorded the fault and kept fleet at `810072ac39` at
  that time. No code moves into fleet before a candidate head has a green
  gate.
- The coordinator opened F-17 for the root cause of the test failure
  (section 8.10).
- The gate rule changed on 2026-12-18: every run on the gated commit
  counts, and the two-head rule is retired
  ([chapter 5](05-change-workflow.md)).
- F-23 adds a tool that makes the gate record from the runs of the commit
  (section 8.11). A developer run of that tool on `9e8e22ea3a` gave RED and
  named run 50326409268. That run of the tool was on a PC and is not
  evidence (M-50).

The results above are CI and simulation results. The SITL flight results
are evidence for a generic quad only (S-77). Fleet is not released: the
SIL fault tests, the HIL gate, the bench gate and the flight card do not
exist yet, and the vortex-sim `stack.lock.json` has `"releasable": false`.
The release rules are S-74 and S-27a
([section 2.8](02-branches-and-releases.md#a-merge-is-not-a-release)).

## 8.2 F-14: CI determinism (merged)

**Purpose.** The owner ordered a root-cause fix for each CI failure that
occurs again and again. The list: Plane autotune, TestLogDownload,
QuadPlane Parameters, the Copter timing tests, the VectorNav and
InertialLabs EAHRS pre-arm, WatchdogHome, the truncated object file and the
ardupilot_dds_tests hang.

**Content.** Five merged fix branches and later commits. The flight code
changes are named for the gate record ([section 3.7](03-7-other-changes.md)):

- (A) AC_AutoTune level timeout and level-rate checks (upstream);
- (B) `AP_Logger_File::get_num_logs()` with the oldest logs removed;
- (C) AP_Baro late calibration, only while disarmed, with the owner's two
  conditions;
- (D) the VectorNav position check;
- (E) `c281920d78`, the block logger buffer size (upstream a602d9a75c).

These letters are the letters of the coordination log. The fleet merge
commit `5f161d6fe5` uses other letters for three items: its (B) is AP_Baro,
its (C) is VectorNav and its (D) is `AP_Logger_File`. Each item in that
message also gives its commit, so use the commit to identify an item.

The rest are test, SITL and CI fixes ([chapter 7](07-debug-lessons.md)).

**State.** Merged into fleet on 2026-12-18 as `5f161d6fe5`, a merge commit
of fleet `e6b86ec658` and the F-14 head `85b91d15ab`, on both remotes. The
branch head is kept as the tag `archive/ci-determinism`. The evidence in
the merge message:

- GitHub CI, first attempt on `85b91d15ab`: 20 workflows, 19 green and
  QURT skipped. The test scripting workflow did not start on that head
  (path filter); its first attempt on `ff2cdd268f` is green.
- vortex-sim fw-e2e on `85b91d15ab`: the Ranger airframe job passed, and
  the item job passed with the suite at 224 of 224 and each F-14 test at
  exit 0. The suite total was 224 at that time.

The last four heads fixed the failures of the earlier first attempts at the
root cause ([chapter 7](07-debug-lessons.md)): `c281920d78` (the block
logger buffer), `b889f00d6f` (RngfndQuality stale reads, upstream
5810830961), `ff2cdd268f` (FenceMargin geometry, upstream 01c7a42ae7) and
`85b91d15ab` (the companion suite waits for the operator's text).

## 8.3 F-9b: gripper answer pairing (merged)

**Purpose.** A fault in F-9 that code review found
([section 3.5](03-5-payload-and-gripper.md#answer-pairing-f-9b)). On fleet
`34a2c2af50`, the Cube applies the next DO_GRIPPER answer from the board to
the command that waits now. A late answer to a replaced or timed-out command
can give a false "released".

**Content.**

- `caaf734640`: the backend keeps the sent commands in order (at most 4,
  each with a number and its send time) and pairs each answer with the
  oldest. An answer to a replaced or timed-out command changes no state and
  sends no text. An entry older than 5 s is dropped. No wire change.
- `4f11aaa267`: a rename that fixed a `-Werror=shadow` build failure.
- Tests: `VortexPayloadGripperResults`, with the results no_link,
  link_busy and replaced, and the answer orders (a)-(e). Case (e): an RC
  grab replaces a release that waits for its answer.

**State.** Merged into rc as `aa4715c75e`, and into fleet with the
fast-forward to `9e8e22ea3a`. The branch head `9b4af2b9a4` (tag
`archive/f9b-gripper-gap-tests`) merges fleet `5f161d6fe5` into the branch.
The coordination log recorded CI green on the first attempt of
`3cbc11f1ca` and a green early AWS proof. CI run 50284304054 on
`9b4af2b9a4` failed the Plane test ScriptStats; ci-determinism-2 fixes that
test (`ebdfa1478a`).

The merge gate was the gate of the rc head. That gate was later found to
be not met (section 8.1). F-9b blocked every release of a fleet that
contains F-9. That block ended when fleet took the rc head. The other
conditions for a release stay.

## 8.4 F-12: Aeron EAHRS finite values (merged)

**Purpose.** The Aeron external AHRS driver published the values of a frame
that passed its 8-bit XOR checksum with no check. A frame with a large or
NaN position caused a floating point exception in SITL (the AHRSTrim CI
failure). The checksum accepts about 1 in 256 corrupted frames.

**Content.**

- `d0d7d54c29`: each frame type gets a value check before it is published.
  A frame that fails is dropped as a whole, with a throttled "Aeron:
  invalid data rejected" text.
- `7146345126`, `fb5a76f999`: a bad-data option in the Aeron simulator.
- `d5925194e1`: the autotest AeronEAHRSInvalidData. It fails with the
  floating point exception without the fix.

**Owner points.** A quaternion with a length outside 0.9 to 1.1 is dropped.
A GPS frame with a NaN position is dropped, so the GNSS is shown as not available.
No Vortex airframe uses this driver.

**State.** Merged into fleet on 2026-12-18 as `34a2c2af50`, a merge
commit of fleet `5f161d6fe5` and `79461f0f2f`. The branch head is kept as
the tag `archive/f12-aeron-finite`. Evidence: the CI first attempt on
`79461f0f2f` (21 green, QURT skipped) and the fw-e2e
fwe2e-f12-items-20261218T122723Z (suite 224 of 224; AeronEAHRSInvalidData
and AHRSTrim exit 0). The suite total was 224 at that time.

## 8.5 F-13: companion events (merged)

**Purpose.** Two NAMED_VALUE_INT messages on the companion's link only
(`MAV_CC_PORT`, or `MAVn_OPTIONS` bit 14), from decisions D-183 and D-176.
The MAVLink pin does not move.

| Name | Value | Rate |
|---|---|---|
| VX_FENCE | Bits 0-7: `AC_Fence::get_enabled_fences()`. Bits 8-15: `AC_Fence::present()` | 1 Hz, and at once on a change, at least 100 ms apart |
| VX_CRASH | The cause shifted left by 24 bits, bitwise OR the count. Cause 1: crash-check disarm. Cause 2: parachute release. Cause 3: other (no source yet) | Three times at 1 Hz, then the last event every 10 s until the next boot |

The count starts at 0 at each boot. `time_boot_ms` is the time of the event.
With the crash check off, there is no crash-check event. The text "Crash:
Disarming" does not change.

**Content.** `0da10bf4e3`, `fcbae0c11c`, `b95be4198e`, `bf0aa7acae`,
`3b6b2f05a0`. Tests: `VortexCompanionFenceMask`, `VortexCompanionCrashEvent`
and `VortexCompanionParachuteEvent`. The design is in
[section 3.9](03-9-companion-events.md).

**State.** Merged into rc as `82ae66adbd`, and into fleet with the
fast-forward to `9e8e22ea3a`. The branch head `2adab9d7c7` (tag
`archive/f13-companion-events`) merges fleet `5f161d6fe5` into the branch.
The coordination log said that the CI failures of `3b6b2f05a0` other than
F-13 are F-14 causes. The merge gate was the gate of the rc head, which
was later found to be not met (section 8.1).

## 8.6 F-11: the companion cannot write the fence (in step 1)

**Purpose.** Owner decision D-97 makes the station the only fence writer. A
restricted message cannot change a FENCE_ parameter (MAVLink or DDS) or
upload, write or clear the fence, armed or disarmed. It can still read the
fence. The DDS fence enable stays. Since S-121 the companion's
MAV_CMD_DO_FENCE_ENABLE is refused. This removes the D-49 right
([section 3.2](03-2-mavlink-rules.md)).

**Content.** `b4ead01af3` (the change, with the function
GCS_MAVLINK::companion_fence_change_allowed() removed), `792bd83c51` and
`be9e2a27c5` (the ground fence scenario holds authority and then waits for
its release). `26000a6071` merges fleet `9e8e22ea3a` into the branch. The
D-49 tests are inverted, not deleted:

- `VortexCompanionLinkRestricted` expects a refusal of a fence upload, a
  fence clear and each fence parameter write from a restricted source,
  disarmed and armed. The signed station still writes the fence.
- The flight copter_ppp has the scenario
  companion_cannot_write_the_fence_on_the_ground, and its scenario in
  flight examines each fence write over MAVLink and DDS.

**State.** Merged in step 1, with the branch head `26000a6071`. The gate of
step 1 (`abf4282edf`) is the gate of this change.

History: the branch started from the older fleet `0aea5453ee`. The proof
run on the older head `be9e2a27c5` was green
(fwe2e-f11-ppp-20261208T122705Z). That run stays as history. It is not the
gate of step 1. Before 2026-12-18 the plan was that F-11 merges
last, after the companion's Phase 4b.

One condition stays: one more companion SITL run on the fleet commit that
contains F-11 is necessary before the lock of the companion moves to that
commit.

The documents that describe the fence right changed with this item:
COMPANION_CONTROL.md, VORTEX.md, the radio bench checklist, sections 3.1
and 3.2 of this book, and the user guide.

## 8.7 F-16: land detector deadlock (merged)

**Purpose.** A possible flight-safety fault, seen in a companion SITL run.
On the ground the vehicle cannot move. A position error then winds up the
NE position and velocity controller to a lean demand of about 30 degrees.
`update_land_detector()` needs a lean demand below 15 degrees, so the land
detector never sees the landing. The modes relax the NE controller only
after the land detector sees a possible landing: a deadlock. The vehicle
stays armed until a forced disarm.

**Content.**

- `fbeb532eed`, `c83f6cd1a6`: a ground-contact signal that does not use the
  lean demand (it also needs a descent demand or a landing mode), and
  `AC_PosControl::NE_relax_for_ground_contact()`. LOITER, POSHOLD, BRAKE,
  ZIGZAG, SYSTEMID, AUTO payload place and the landing control call it. GUIDED
  does not. LDET bit 11 records it.
- Tests: `VortexLandDetectorGroundWindup` and
  `VortexLandDetectorNoFalseGroundContact`.
- The script `Tools/scripts/vortex_land_detector_windup.py`: log analysis
  of the deadlock.
- `1aa050a69a`: both tests set the EXTENDED_SYS_STATE rate
  ([chapter 7](07-debug-lessons.md)).
- `4ae4de9682`: the updraft subtest climbs back before the next subtest
  ([chapter 7](07-debug-lessons.md)).
- `f1ce89340a`, `d0d56d27ba`: corrections from the log analysis. The
  divergence in the air in that run came mostly from the SITL model fault
  S-77 ([chapter 7](07-debug-lessons.md)). The deadlock is real and
  independent of it.

The design is in [section 3.10](03-10-land-detector.md).

Item F-20 (step 3) continued this work, and its code is in the fleet. Owner
ruling S-82 gives its rule (section 8.13). Step 1 did not change the F-16
code.

**State.** Merged into rc as `a9ed4594a2` (branch head `1aa050a69a`) and
`125e1254c6` (branch head `4ae4de9682`). Fleet took both with the
fast-forward to `9e8e22ea3a`. The last branch head is kept as the tag
`archive/land-detector-windup`.

The branch head `1aa050a69a` follows the merge of fleet `5f161d6fe5`
(`4c3d37c1b1`). The first CI run of the branch (50284363942 on
`4c3d37c1b1`) failed both F-16 tests because Copter does not stream
EXTENDED_SYS_STATE by default. `1aa050a69a` fixes the tests. The CI runs
50295020385 on `1aa050a69a` and 50302760700 on the rc head `7bcdec4e49`
then found a fault in the updraft subtest. `4ae4de9682` fixes it. The F-16
relax did not act in those flights. The merge gate was the gate of the rc
head, which was later found to be not met (section 8.1).

The reproduction test alone was on the branch vortex/f16-repro. Its head
`b616fe8620` (fleet plus the test) is kept as the tag `archive/f16-repro`.
It fails on the old code with "Failed to DISARM within 15.000000s". The
owner's interim order sets `PILOT_SPD_DN` 1.5 m/s in the airframe files.
The Sport profile choice goes to the owner with the result.

## 8.8 F-15: the pinned inputs of the colcon job

Before F-15, `.github/workflows/colcon.yml` took `ros2.repos` from ArduPilot
master and an image with the tag `:latest`. Thus the job could change with no
change of the fork. These inputs are pinned now, with the same values as in
`.github/workflows/vortex_companion_flights.yml`:

| Input | Pin |
|---|---|
| The container `ardupilot/ardupilot-dev-ros` | Its digest |
| micro-ROS-Agent | Its commit |
| Micro-XRCE-DDS-Gen | The tag v4.7.1, and a check of its commit |
| The actions `checkout` and `cache` | Their commits |

Not pinned: the packages of apt and rosdep, `flake8`, and the dependencies
that the build of Micro-XRCE-DDS-Gen downloads. Only an installation has 3
tries. Change a pin in each workflow that has it, in one commit.

## 8.9 Archived branches

On 2026-12-18, after fleet took `9e8e22ea3a`, these branches were deleted
on both remotes. Before the delete, each head got an annotated archive tag
on both remotes. The tag message is "Head of vortex/<branch> (<item>),
carried into vortex/fleet-4.7 (fleet 9e8e22ea3a)". Each head is in fleet.

| Tag | Deleted branch | Item | Head |
|---|---|---|---|
| `archive/ci-determinism` | vortex/ci-determinism | F-14 | `85b91d15ab` |
| `archive/ci-determinism-2` | vortex/ci-determinism-2 | CI test fixes after F-14 | `4826bb488b` |
| `archive/docs-books` | vortex/docs-books | These books | `8ce35c9afc` |
| `archive/f10-plane-nav-guided` | vortex/f10-plane-nav-guided | F-10 | `49825d91d4` |
| `archive/f12-aeron-finite` | vortex/f12-aeron-finite | F-12 | `79461f0f2f` |
| `archive/f13-companion-events` | vortex/f13-companion-events | F-13 | `2adab9d7c7` |
| `archive/f16-repro` | vortex/f16-repro | F-16 reproduction | `b616fe8620` |
| `archive/f8-ranger-fleet` | vortex/f8-ranger-fleet | F-8 | `c45b7ed506` |
| `archive/f9-payload-port` | vortex/f9-payload-port | F-9 | `583530151d` |
| `archive/f9b-gripper-gap-tests` | vortex/f9b-gripper-gap-tests | F-9b | `9b4af2b9a4` |
| `archive/fleet-4.7-next` | vortex/fleet-4.7-next | The F-14 integration branch | `e6b86ec658` |
| `archive/land-detector-windup` | vortex/land-detector-windup | F-16 | `4ae4de9682` |

After the delete on 2026-12-18, only these Vortex branches stayed on both
remotes: `vortex/fleet-4.7`, `vortex/fleet-4.7-rc` and
`vortex/f11-no-companion-fence`. The topic branches of step 1 came later
(section 8.1). [Section 2.3](02-branches-and-releases.md#23-tags) gives the
earlier archive tags.

## 8.10 F-17: the Blimp test FlyManual (in step 1)

**Purpose.** The upstream Blimp test FlyManual failed on its first attempt
on the fleet code head `9e8e22ea3a` (CI run 50326409268). The failure text
was "Failed to attain Distance want 0.0, reached 0.6378594317912241", in
the last wait of the right leg. No Blimp code and no Blimp test changed
between that run and the green runs. Rule S-32 makes a flaky result a
failure, so the test needed a fix at its root cause.

**Root cause.** Two AWS log reads gave it
(fwe2e-ciread-blimp-20261218T175106Z and
fwe2e-ciread-blimp-hold-20261218T175744Z):

- The simulated blimp (`libraries/SITL/SIM_Blimp.cpp`) has only quadratic
  drag. The drag force is 0.05 x speed squared, on a mass of 0.07 kg. Thus
  a coast in MANUAL never ends.
- The test started the right leg while the coast of the forward leg still
  moved the blimp north, at about 0.11 m/s.
- The two checks of the right leg used the 2D distance to fixed points,
  with a limit of 0.5 m. Thus they contained the north error of the coast:
  0.43 m in a green run and 0.64 m in the red run.
- The stick changes came at the same time in the two runs. The yaw of the
  blimp in the coast was different, and the simulation does not repeat it.

**Content.** Two commits in `Tools/autotest/blimp.py`:

- `ae87d866ed`: after the forward leg, the test selects RTL and waits at
  the start point (0.5 m for 5 s), then for a ground speed of 0.03 m/s or
  less for 2 s. Then it selects MANUAL again and starts the right leg from
  rest.
- `9c6f2106b5`: the 2 m point is a fixed point to the right of the start
  heading, with the limit 0.5 m. The 4 m point goes on the course of the
  coast after the stick release, measured 1 s to 2 s after the release.
  Its time limit is 15 s, as upstream.
- No limit is wider. The forward leg does not change.

**History.** The first commit alone failed 1 of 20 flights on AWS (0.554 m
from the 4 m point). The right stick moves only the left fin of the model,
and that fin also yaws the blimp: the yaw changed by -29 to +32 degrees in
the leg. The second commit removes the yaw from the 4 m check.

**State.** Merged in step 1. The evidence:

- GitHub CI on the topic head `9c6f2106b5`: `test blimp` was green on the
  first attempt.
- AWS, 20 flights on `9c6f2106b5` (job
  fwe2e-f17v2-20runs-20261221T103330Z): 20 of 20 passed. Cross error at
  the 2 m point -0.248 to +0.065 m, at the 4 m point -0.073 to -0.029 m.
  The 4 m pass came 5.2 to 6.8 s after the start of its 15 s wait.

[Chapter 7](07-debug-lessons.md) has the lesson.

## 8.11 F-23: the gate tools (in step 1)

**Purpose.** Owner rulings S-78, S-83 and S-87: the gate of a fleet head
must not depend on a person who reads results. The target is a gated head
with a gate record that a tool makes. The fault that caused this item is in
section 8.1: a person read the runs of one branch and did not see a red run.

**Content.** The branch `vortex/f23-gate-tools`, head `296394c934`. It
changes no flight code.

| Commit | Change | Described in |
|---|---|---|
| `3f8878f0d7`, `0f0da3c163` | `Tools/scripts/vortex_fleet_gate.py` makes the gate record of a commit. `Tools/scripts/vortex_gate_workflows.json` has the 23 expected workflows | [Chapter 5](05-change-workflow.md) |
| `3de3f61967` | The workflow "vortex fleet gate" (`.github/workflows/vortex_gate.yml`) runs the tool, posts the commit status and keeps the record | [Chapter 5](05-change-workflow.md) |
| `83bd18ccdb` | A stall of the harness or a scenario with no result fails a flight of the companion control tests. The suite total changes from 224 to 235 | [Chapter 4](04-tests.md) |
| `20b8324f80` | The fw-e2e job gives its own verdict and exit status (`Tools/ros2/companion_control_tests/aws/fw_e2e_verdict.py`) | [Chapter 4](04-tests.md) |
| `a6ecf8a997` | The image checks of the Cube Orange+ are in `Tools/scripts/vortex_check_cube_image.sh` | [Chapter 4](04-tests.md) |
| `95f7c284d5` | The workflow "vortex release image" (`.github/workflows/vortex_release_image.yml`) builds the Cube Orange+ image two times and compares the two builds | [Chapter 4](04-tests.md) |
| `317fbf13b8` | The workflow "vortex docs check" runs the self test of the gate tool on each push. The `cube` job of "test dds" keeps no image | [Chapter 4](04-tests.md) |
| `296394c934` | The fw-e2e verdict fails if the fork commit is missing, if git gives no answer, or if a tracked file of the fork tree changed | [Chapter 4](04-tests.md) |

> **CAUTION:** The suite total of the fw-e2e job is 235 from this item, not
> 224: companion 129, ppp 68, vdca 38. Each of the 11 flights has one more
> result, `harness_never_stalled`. No scenario and no time limit changed. A
> record for a head with this item must use the new numbers.
> [Chapter 4](04-tests.md) gives the total of this tree.

**State.** Merged in step 1. The evidence of the topic:

- The first CI run of the workflow "vortex release image", on the topic
  head, was green, and the two builds were the same.
- AWS proof on `317fbf13b8` (job fwe2e-f23-proof-20261218T192758Z): the
  fork job ended with exit 0, the verdict passed with no reasons and no
  warnings, and 235 of 235 results passed. The fork tree was clean. Each of
  the 11 stall logs was empty. A wrong phase name (`PHASES="companion
  wrong"`) gave exit 2, as designed.

At the date of the F-23 commits, the workflow "vortex fleet gate" did not
run on GitHub. GitHub can start it only when its file is on the default
branch. Step 1 put the file there. This book gives no run of this workflow.

Owner ruling S-83 plans the required status check `vortex fleet gate` on
`vortex/fleet-4.7` after step 1. This book does not give the state of that
setting.

## 8.12 F-26: small items (the airframe test part is in step 1)

**Purpose.** `VortexAirframeParameters` could not pass for an airframe file
such as the SENTINEL file. The two causes were in the test, not in the
file.

**Content.** `9a923eea1d`, in `Tools/autotest/arducopter.py`:

- A parameter that a script of the airframe makes exists only after the
  script ran. An example is a parameter of the table that lights.lua adds.
  The test read each name of the file before it installed the scripts, and
  reported such a name as unknown. The test now finds the table prefixes in
  the scripts of the set. It loads the other names as before. It sets and
  reads the script names after the scripts loaded.
- A script name that does not come in 60 s of simulated time, or a refused
  value, still fails the test.
- The SITL build has no model of an INA2xx battery sensor (battery monitor
  type 21). With that type the battery was not healthy in SITL, and the
  pre-arm checks failed for a reason that the aircraft does not have. A
  monitor type that is not 3 or 4 is now replaced by 4 in the simulated
  vehicle only, with a text. The load check still reads the airframe value.
- The docstring names the new folder of the airframe files, drone-setup
  (owner ruling S-84).

No limit and no check of the test is weaker for the Ranger file. That file
has no script parameter line and has `BATT_MONITOR` 4.

**State.** The test part is merged in step 1. At the date of its commit, the
change did not run. Its first run is the fw-e2e airframe job on AWS (M-50).
This book does not give the result of that job.

The other parts are in the fleet since `0ecdbdd169`:

| Part | Change |
|---|---|
| Mode button (S-93) | The pre-arm check fails while an RC button that selects a flight mode is high |
| BARO-1 | The late calibration of a baro uses the mean of a steady window of 2 s, not one sample |
| EV-1, EV-2 | One VX_CRASH event for each parachute release, and one for each crash that a Plane detects |
| BI-2 | The books say correctly when the build hash runs after a reboot in flight |
| CI-1 | The simulation-only check of CI compares something on each branch, and it builds with DDS |

## 8.13 The owner rulings of 2026-12-18 and 2026-12-19

After the audit of fleet `810072ac39` on 2026-12-18, the owner gave these
rulings. The coordinator gave the ids. The locked text is in the vortex-sim
file docs/DECISIONS.md, not in this repository.

> **CAUTION:** Some of these rulings are target rules for later steps.
> Step 1 has only the parts that this table marks "step 1" or "in force".
> The fleet has the parts of steps 2 and 3 since `0ecdbdd169`.

| Ruling | Rule | State |
|---|---|---|
| S-78 | The target of this work is a gated head, not a release. S-74 and S-27a stay the release rules | In force |
| S-79 | The companion boundary becomes an allow list | Step 2 (F-18). S-121 replaced it for the companion source, and R1 (2026-12-23) set it again. Each restricted class has an allow list |
| S-80 | The same authority rules apply on the two companion links, DDS and MAVLink | Step 2: one mode rule and one cut-off for the two links (S-124) |
| S-81 | A companion that fails is not trusted until the vehicle disarms: a latch | Replaced by S-122 on 2026-12-21. No latch |
| S-82 | The land detector relax of F-16 applies in every position mode, in one common place. GUIDED gets a bounded ground hold with a parameter for each airframe, default off. A takeoff command lifts the vehicle | In the fleet since `0ecdbdd169` (step 3, F-20) |
| S-83 | The GitHub gate settings: a required gate check on fleet, the rc branch protected, merge commits only. Only the build of the release image is pinned | The release image build is in step 1. The owner plans the required gate check after step 1 |
| S-84, S-95 | The folder of the airframe files, drone-setup, is its own repository, on GitLab only | In force |
| S-85 | The cleanup of the drone-setup folder deletes the build outputs and the stale files | In the drone-setup repository |
| S-86 | "Fix first": for an open fault, the public documents and commit messages name only the fault class and the item. The detail comes with the fix | In force |
| S-87 | The order "gate first": the gated steps (section 8.1) | In force |
| S-88 | The command classes that stay open to the companion | Replaced by S-121 to S-126 on 2026-12-21 |
| S-89 | A restricted source reads every parameter and writes none | Replaced for the companion by S-121 and then R1. An unsigned link still writes no parameter |
| S-90 | A pre-arm check refuses arming when companion control is on and no RC cut-off channel is set. A protected option declares an airframe with no RC | Step 2 (F-19) |
| S-91 | A payload "place" with no confirmed release after 5 s gives a warning, a climb, a mission stop and a hold | In the fleet since `0ecdbdd169` (step 3, F-21). R6 changes it for a vehicle that landed |
| S-92 | The Plane segment faults (F-22) are in step 2 | In the fleet since `0ecdbdd169` (step 2) |
| S-93 | A firmware pre-arm check refuses arming while a mode-change button is high | In the fleet since `0ecdbdd169` (step 3, F-26) |
| S-94 | The drone-setup values. They are in the drone-setup repository | In the drone-setup repository (F-25) |

The owner gave more rulings on 2026-12-19 (round 3). Step 1 does not have
them.

| Ruling | Rule |
|---|---|
| S-100 | The maintenance window for the companion link. Replaced by S-121 on 2026-12-21 |
| S-101 | The gripper command of the companion is refused while the RC cut-off is on (the latch part ended with S-122) |
| S-102 | An altitude floor for companion targets, default 2 m above home (`DDS_ALT_MIN`) |
| S-103 | The crash latch. Replaced by S-125 on 2026-12-21: the companion never arms |
| S-104 | A MAVLink authority protocol in addition to DDS, for an airframe with no DDS (F-28). F-28 is closed. The MAVLink link of the companion accepts no flight command and no setpoint |
| S-105 | The cut-off pre-arm check (S-90) applies to each arm method, the forced arm of the station included |
| S-106 | Each Plane companion segment has a time limit. The companion can end its own segment early, only to the next mission item |
| S-107 | Item F-27: a bound arm token for the cloud arming lock. Replaced on 2026-12-24: one normal arm. F-27 is cancelled |

### Rounds 4 and 5 (2026-12-21)

The owner gave these rulings after the step 2 reviews. The locked text is
in the vortex-sim decisions file. Round 5 follows the owner direction
"make it normal, trust the companion": the mode is the authority, as in
upstream ArduPilot, PX4 and DJI. Step 2 has these rules.

| Ruling | Rule |
|---|---|
| S-113 | Only INVALID was bad data. The bad-data latch ended with S-122 |
| S-114 | A MAVLink link class changes only at boot, with a pre-arm failure until the reboot |
| S-115 | Upstream tests keep their upstream internal attempts. Each Vortex test has attempts=1 ([chapter 4](04-tests.md)) |
| S-116 | A mission of the pilot or the station permits its companion segments, one mission item at a time |
| S-120 | `DDS_IF_VER`, the companion interface version. 3 since 2026-12-23, 4 since the stamp check (CR-0023), 5 since the landing pad (O4), 6 since the target of the operator (in this tree, gate pending) |
| S-121 | The companion's MAVLink link is trusted like a station. Replaced by R1 on 2026-12-23. Kept: no RC input, flight only over DDS, no station heartbeat credit |
| S-122 | DDS: the mode is the authority. Kept: the RC cut-off, the setpoint checks, the setpoint timeout, one loss action. Gone: the request, the grant, the session, the waiting request, the latch |
| S-123 | The companion never selects GUIDED or AUTO in flight. Each takeover needs a mode choice of the station or the pilot |
| S-124 | In flight the companion selects only a safety mode. R2 adds the condition of control |
| S-125 | Only the pilot or the station arms. On the ground the companion writes `DDS_UPD_LOCK` and missions and selects a mode |
| S-126 | One DDS call sends "Companion requests control" to the station, at most one time in 10 s, with no state |
| S-127 | The companion uploads and clears missions and rally points at any time, also in flight. A new NAV_GUIDED_ENABLE item then gives it a segment (S-116) |
| S-128 | The operator-only list also holds the failsafes and the arming checks. Replaced by R1 |
| S-129 | The companion may install and enable Lua scripts. Changed by R5: the companion copies the file only while disarmed, and the station approves it |
| U-5 | OTA: the companion flashes the FC (U-5). Since R1 it reboots only while disarmed, and into the bootloader only with the update lock |

S-121 to S-126 replace S-89, S-100, S-111, S-118, S-119, and the
authority protocol of S-81 and S-112.

### The rulings of 2026-12-23

The owner gave these rulings after a security review. All are in the fleet
since `0ecdbdd169`.

| Ruling | Rule |
|---|---|
| R1 | The companion has lists of permitted items over MAVLink and DDS |
| R2 | The companion selects a safety mode in flight only with control, or from its own safety mode. On the ground only GUIDED and the safety modes. The pilot cannot arm in a GUIDED that the companion selected. The station can |
| R3 | The companion and the pilot change missions in flight. The RC cut-off stops the companion. Dangerous items are refused |
| R4 | A mission upload is all or nothing, for each source |
| R5 | The companion copies a script only while disarmed. The station or USB writes the pin. A wrong pin runs no script of the microSD |
| R6 | A failed payload release after a landing keeps the vehicle on the ground |
| R7 | Each rule has a test that fails when somebody changes the rule |

### No tuning by the companion (2026-12-24)

Only the station and USB write tuning values. The permitted parameter list
of the companion has only `DDS_UPD_LOCK`, over MAVLink and DDS
([section 3.2](03-2-mavlink-rules.md#the-permitted-parameters-r1)). It is
in the fleet since `67859ab324`. The contracts and the tools of the companion must
follow: a tool such as `cube-params` cannot write a tuning value, and an OTA
update cannot write `FFT_ENABLE` and `MOT_HOVER_LEARN`.

### The rulings of 2026-12-24

**One normal arm.** The owner said: "One normal arm and remove the lock and
make the arming simple (not complicated, stays how the ardupilot default
is)." The cloud commands the station. The station checks the signed command
and does a normal arm on its signed link. The cloud arming lock (F-4), its
rule of 2026-12-22 and S-107 (F-27) are replaced. The other arm rules stay.
[Section 3.4](03-4-arming.md) gives them. It is in the fleet since
`67859ab324`.

**The fence.** The owner gave this ruling for `FENCE_ACTION` 4. The wait is in
the fleet since `67859ab324`. The rally point rule is in the fleet since
`f22d5ac267`
([section 3.7](03-7-other-changes.md#the-wait-in-brake-at-a-fence-copter)).

| Part | Rule |
|---|---|
| Wait | At a fence the vehicle waits 5 minutes in BRAKE for the choice of the pilot (`FENCE_BRK_WAIT`). With a good battery the wait always applies, also when the RC link and the station are lost |
| Way home | The same way back (SmartRTL), else the straight line (RTL), else LAND |
| Rally points | The station and the companion write rally points, as before. After a stop at the fence, each RTL that the autopilot starts goes to home and uses no rally point (CR-0026). In the fleet since `f22d5ac267` |
| Low battery | The straight line home at once, with no wait, also across the zone. The reason: SENTINEL has 1950 mAh between the low and the critical level, which is about 3 minutes in hover |

These parts are open:

| Part | State |
|---|---|
| A battery monitor with no data in the wait | It ends the wait, as a low battery does. `VortexFenceWaitBatteryMissing` shows it. That test is in the fleet since `f22d5ac267` |
| Low battery before the fence | The vehicle does not stop, so its RTL can go to a rally point. The ruling is about the return after a stop |
| `FENCE_ACTION` 4 on the aircraft | The parameter files of the aircraft do not set it. The fence is off there |

**Remote ID (O6).** The owner said: "seperate module for remote ID,
configurable". The model or variant decides if a missing signal refuses an arm. A
failure in flight gives a warning only. [Section 3.11](03-11-remote-id.md) gives the
rules. These points are open: the countries and the setup for each of them, the
module, the station software and the bench test.

## 8.14 Limits that stay

These limits apply to each gated head:

- A limit of the land detector: in a very strong updraft (a design model
  gives 15.4 m/s to 17.2 m/s for the SITL quad), a vehicle with a descent
  demand can look like a landed vehicle. A hold with no demand does not
  ([section 8.18](#818-the-demand-for-a-landing)).
- A green gate is not a release. A gated head is not released, and it is
  not certified.
- SITL evidence is for a generic quad only (S-77). No frame model of an
  aircraft exists.
- The SIL fault tests, the HIL gate, the props-off bench gate and the
  flight card do not exist yet.
- No release signature exists.
- The vortex-sim system lock has `"releasable": false`.
- A release needs a signed system version with every gate green (S-74,
  S-27a, S-1).

## 8.15 Open work after S-121 to S-129

The code of the rulings is in the fleet since `0ecdbdd169`: the MAVLink commit
`da78b6122a` and the DDS change of F-19, both from step 2. The unit tests, the fw-e2e
scenarios, `test_parameter_service.py` and the documents of the new model
are also in the fleet. The scenario total was 333 in step 2. It is 303 in
`67859ab324` and `f22d5ac267`, 333 in `ede993e815`, and 352 in this tree. These parts stay open:

| Part | State |
|---|---|
| The companion software and the ground station | They must move to `DDS_IF_VER` 6 (DDS control 0.6.x, MAVLink profile 0.8.x). The companion must use the new definition of ControlStatus. After the reason 12 it must wait until `in_control` is true. The companion must write the vehicle time into `time_usec` of each LANDING_TARGET, OBSTACLE_DISTANCE and TRAJECTORY_REPRESENTATION_WAYPOINTS. The companion must write the vehicle time into the stamp of each setpoint (CR-0023). The station shows "Companion requests control" to the pilot |
| A late service request | A request has no stamp. After a short loss of the link, a take-off request can run up to 2.4 s late. The companion has the rule in the contract |
| The contracts | The repository vortex-system holds the contracts of each interface. The firmware is the producer of `autopilot-companion-dds-control` and `autopilot-mavlink-profile`. `VortexOperatorOnlyList` compares the writable parameters with the permitted list of the test |
| The climb of a failed release | After a failed release in the air the aircraft climbs to the start height of the payload place. In this tree, gate pending: after 60 s with no progress of 0.5 m the mission stops and the aircraft holds ([section 3.5](03-5-payload-and-gripper.md#a-failed-climb-with-no-progress)) |

The SITL default parameter files of the upstream DDS examples set
`DDS_OPTIONS` 5. Bit 0 has no effect now. No change is necessary for the
tests.

CI found one fault in step 2 on 2026-12-21: with no companion, the loss
action stopped a target of the station in GUIDED after 5 s. The correction
is in step 2 ([chapter 3.1](03-1-companion-control.md)).

## 8.16 The access model of 2026-12-23

The code of R1 to R7 is in the fleet since `0ecdbdd169` (gate GREEN,
2026-12-24). These parts are open:

| Part | State |
|---|---|
| SITL autotests and companion scenarios | Written for R1 to R6 ([chapter 4](04-tests.md#tests-of-the-access-model-and-of-two-faults)). They run in CI and in the AWS job. The gate record of a commit gives their result |
| The contracts in vortex-system | DDS control 0.5.0 and MAVLink profile 0.8.0 describe `ede993e815`. Their status is proposed. This tree needs DDS control 0.6.0 |
| The parameter files of the aircraft | They need the new value of `SCR_LD_CHECKSUM`: the sum of the scripts on the microSD card only, because the image has no script now ([user guide](../user-guide/03-from-build-to-aircraft.md#the-script-checksum-pin)). In the drone-setup repository |
| The station and the cloud | They must remove the steps of the old arming lock. The contracts do not have these steps now |
| Operator step | A new MAVLink signing key on each aircraft and station. Then delete the old backups ([user guide](../user-guide/03-from-build-to-aircraft.md#after-the-first-installation-of-this-build)) |
| Signed firmware image and signed script list | A later step. The script pin finds faults. It is not a signature. A signed script list, with the signed firmware, is the solution |
| `PM.MaxT` with 700 mission items on a Cube | Open. The replacement of a mission needs a measurement of the loop time |
| Boot backup and crash dump | Open. A bench test on a Cube |
| FLTMODE_GCSBLOCK for DDS | Closed. It acts on the companion over MAVLink and over DDS ([section 3.2](03-2-mavlink-rules.md)) |
| Limits of the values that the companion writes | Closed by the ruling of 2026-12-24: the companion writes no tuning parameter |
| A power loss after a mission upload | A limit, as upstream. The vehicle writes the mission to storage in the background. A power loss just after an upload can leave a mixed mission. Upload it again after such a power loss |

## 8.17 CR-0022: the status values for the station

The code of VX_MODE, VX_FSAFE and VX_FWAIT, and VX_FENCE on the signed link of
the station, is in the fleet since `67859ab324` (gate GREEN, 2026-12-24,
[section 3.9](03-9-companion-events.md#vx_mode)). These parts are open:

| Part | State |
|---|---|
| The contract | `autopilot-mavlink-profile` 0.7.0 in vortex-system has the text of the values, also of VX_FWAIT. Its status is proposed |
| Rule 4 of the priority | A failsafe that is not active now does not keep the class when a different failsafe changes the mode. The contract has the same rule |
| The loss of the companion | Its class is companion, with the ModeReason FAILSAFE (25). There is no class of its own |
| VX_CRASH for the station | Not in CR-0022. The station reads the text of a crash |
| Sub, Blimp and AntennaTracker | They send no VX_MODE and no VX_FSAFE |

## 8.18 The demand for a landing

`AC_LandingDemand` gives the rules
([chapter 3.10](03-10-land-detector.md#the-demand-for-a-landing)). This change
is in the fleet since `ede993e815` (gate GREEN, 2026-12-25). These parts are
open:

| Part | State |
|---|---|
| A descent demand in a strong updraft | Open. A longer landing time with a limit of the height change decreases the range of the updraft. It needs the numbers of real landings: `HChg` of the message `LDET` |
| The release of a payload in an updraft | Open. The payload place releases its load on `land_complete_maybe` in its descent, as in upstream |
| The speed limits in `AC_PosControl::D_set_correction_speed_accel_m()` | In this tree, gate pending. A correction up has the climb speed as its limit, and a correction down has the descent speed ([section 3.7](03-7-other-changes.md#the-limits-of-a-vertical-correction-copter)) |
| The check "motor output while landed" | No change. Upstream commit 1182f7eeea makes it less sensitive |
