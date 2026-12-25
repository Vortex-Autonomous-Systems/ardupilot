# 10. Limits and pending changes

[Contents](README.md) | Previous: [9. Parameter reference](09-parameter-reference.md)

## This build is not a release

- A fleet release has a tag `vortex-fleet-<version>-r<n>`. At the date of
  this book, no release tag exists.
- This build is fleet commit ede993e815. The fleet has steps 1 to 3.
- The fleet branch moved to this build on 2026-12-25, after a GREEN gate record
  and the approval of the owner.
- A gate is CI and
  simulation evidence only. Refer to
  [the gate of this build](#the-gate-of-this-build).
- Owner ruling S-78: the target of the current work is a gated head, not a
  release. A green gate is not a release.
- A merge into `vortex/fleet-4.7` is not a release. Owner decision S-74:
  the autopilot firmware and the drone setup are released only as a part
  of a system version (`stack.lock.json` in vortex-sim), when every gate of
  that system version is green. The CI of the firmware is not a release
  gate.
- Owner decision S-27a: a system version is released only when every gate
  passed, and it is signed. Aircraft fly only a signed system version.
- The gate order (S-1): simulation, then HIL, then the bench test with the
  propellers removed, then the flight card.
- The fleet release tag goes only on the autopilot commit of a released
  system version.
- This build is not released. The simulation tests with faults, the HIL
  gate, the bench gate with the propellers removed and the flight card do
  not exist yet. The stack lock has `"releasable": false`. This build is
  not certified.
- The records show that no aircraft flies this build. Refer to
  [chapter 1](01-introduction.md#status-of-the-aircraft).
- Release signing is not in place. No release signature exists. Staff
  admit each build by hand in the staff console.

WARNING: Do not load this build on a real aircraft without the approval of
the owner. Do the first power-up on the bench, with the propellers removed.

## The status of the test evidence

### The gate of this build

The gate record of this build (fleet commit ede993e815) is GREEN. 158 GitHub
jobs were green on attempt 1, and AWS gave 333 of 333 results. The SENTINEL and
Ranger runs passed. The gate record is in the contracts repository
(`gate/records/fw-e2e`). The developer guide
([chapter 5](../developer-guide/05-change-workflow.md)) gives the gate rule.

The gate record of step 1 (fleet commit abf4282edf) is GREEN. It was made on
2026-12-21, from all GitHub workflows on attempt 1 and the AWS run
`fwe2e-gate-abf-items-20261221T190513Z`. That record is for step 1, not for
this build.

The gate records of fleet commits 0ecdbdd169, 67859ab324 and f22d5ac267
(2026-12-24) are GREEN. For f22d5ac267, the fleet head before this build, 27 GitHub
workflows were green on attempt 1, and AWS gave 303 of 303 results. The
SENTINEL and Ranger runs passed. For 67859ab324, 27 GitHub workflows were green, and AWS gave 303 of 303
results. For 0ecdbdd169, AWS gave 360 of 360 results. The SENTINEL and Ranger
runs passed for the two older commits. A green gate is a proof in simulation. No aircraft flew
this firmware.

The evidence of the topics, from before the gates:

- F-17: the first fix failed 1 of 20 flights of the Blimp test on AWS. The
  second fix passed 20 of 20 flights on AWS, and GitHub CI on its head was
  green on the first attempt.
- F-23: the first CI run of the workflow `vortex release image` was green,
  and its two builds were the same. The AWS proof run of the gate tools
  passed 235 of 235 results with a clean fork tree.
- F-26, the test part: at the date of its commit, the change did not run.
  Its first run is the fw-e2e airframe job.
- F-11: an earlier head of the branch had a green proof run in simulation.
- F-18 to F-22, F-24 and F-26 (steps 2 and 3): the developer guide
  ([chapter 4](../developer-guide/04-tests.md)) gives their tests.

### The gate of fleet commit 9e8e22ea3a was not met

Fleet commit 810072ac39 is commit 9e8e22ea3a plus three commits that
change only these books. Earlier versions of this book said that the gate
of 9e8e22ea3a was green. That was not correct.

These results on commit 9e8e22ea3a are true:

- GitHub CI, first attempt, from the push to the integration branch: the
  chibios, ap_periph, unit tests and sitl building, scripts, vortex docs
  check and copter workflows passed. The other workflows did not start on
  that push. The change after the earlier commit 7bcdec4e49 was only one
  test file and these books. The first attempt of these workflows on
  7bcdec4e49 passed.
- The companion flights in the vortex-sim simulator (fw-e2e): 224 of 224
  scenarios passed. The total was 224 at that time. The companion, PPP and
  cloud arming lock phases ended with exit code 0.
- 22 item tests passed. They include the tests of F-9b, F-12, F-13 and
  F-16.
- The Ranger airframe test passed.

This result was found after the fleet branch moved:

- The push of the same commit to the fleet branch started all the CI
  workflows on it. The `test blimp` workflow (run 50326409268) failed on
  its first attempt.
- The gate record of that day read only the runs of the integration branch
  and of one other commit. Thus it did not see that run.
- A flaky result is a failure, and the first attempt counts (rule S-32).
  Thus the gate of 9e8e22ea3a was not met.

The consequences:

- The fleet branch stayed at 810072ac39 at that time. No code moves into the
  fleet branch before a candidate has a green gate.
- Item F-17 corrects the cause of the test failure. The cause was in the
  test, not in the Blimp code.
- Since 2026-12-18, every CI run on the commit counts for a gate, on all
  branches. Item F-23 adds a tool that makes the gate record.

These results come from CI and from simulation. They are not bench tests or
flight tests. Refer also to the next section.

### Simulation results are generic-quad evidence only

The SITL tests fly the generic simulator quad. No frame model of SENTINEL
or Ranger exists. Owner decision S-77 says that, until such models exist,
SITL results about flight behaviour are evidence for a generic quad only.
The protocol and message results of the tests do not depend on the frame
model.

S-77 also sets the SITL battery to 12.6 V. The airframe test scales the
battery voltage thresholds by 0.5 for SITL only. The real values in the
parameter files do not change.

### Items not measured on hardware

- The time that the build identity hash takes on a Cube Orange+. The
  figures are estimates.
- The wiring table of the companion setup. It follows the published pinouts
  only.
- The companion setup script on a real Raspberry Pi 5 or Jetson.
- The PPP link of this firmware with a real cable on a Cube Orange+. The
  SENTINEL record shows the topic rates measured over PPP on the aircraft,
  with the earlier build 410680d9.
- Remote ID with a real DroneCAN module: the messages, the radio signal, a module
  that disconnects, the load of the CAN bus and the loop time. The simulator has no
  module.
- Signed MAVLink through each real telemetry radio. Do the
  [radio signing bench checklist](../../../Tools/ros2/companion_setup/radio_signing_bench.md)
  for each radio model and firmware version.

## The access model of 2026-12-23

The rules R1 to R7 are in the fleet since 0ecdbdd169 (gate GREEN,
2026-12-24). Their tests run in simulation. No flight of an aircraft proves
them. These parts are open:

- a signed firmware image and a signed script list;
- a measurement of the loop time for a mission of 700 items on a Cube;
- a bench test of the boot backup and of the crash dump;
- the parameter files of the aircraft, with the new script pin. The image has
  no script since 2026-12-24, so the pin changes again.

## Known problems in this build

| Problem | Effect | Interim rule | Fix |
|---|---|---|---|
| A strong updraft while a descent is demanded | An updraft of about 15 m/s to 17 m/s (a calculation for the simulator quad) can look like a landing. A level hold with no descent demand does not | Do not fly in such wind | None |
| A payload place after an old release | If the gripper state is "released" before the place item starts, the mission goes on and drops nothing | Command a grab before the flight | A text tells you "not released" (in this tree, gate pending) |
| Values of the setup files (item F-25) | Some values of the parameter files and scripts need a correction (owner ruling S-94) | Read the values from the drone-setup repository. Refer to [chapter 7](07-safety-and-operating-rules.md#failsafes-of-the-aircraft) | In the drone-setup repository |

A build without item F-11, for example fleet commit 810072ac39, has one
more known problem: the companion fence right (D-49). On the ground, the
companion can then tighten the fence, also with the fence floor
(`FENCE_TYPE` bit 3). The interim rule for such a build: make sure that
`FENCE_TYPE` bit 3 is clear before each flight.

## Items in this build

These items were known problems or pending branches before. They are now
in this build:

| Item | What changes for the pilot and the operator | More information |
|---|---|---|
| F-16, land detector | After a fast touchdown, the land detector detects the landing. Then the automatic disarm and the stick disarm operate. The interim rule `PILOT_SPD_DN` 1.5 m/s stays in the parameter files | [Chapter 7](07-safety-and-operating-rules.md#the-land-detector-after-a-fast-touchdown-f-16) |
| F-9b, gripper answer pairing | The MAVLink gripper pairs each answer of the board with its own command. A late answer to a replaced or timed-out command changes nothing. A "released" report always belongs to a release command | [Chapter 6](06-payload-and-plane-guided.md#how-the-autopilot-pairs-the-answers-f-9b) |
| F-13, companion events | The companion learns of fence changes and crash events | [Chapter 5](05-companion-control.md#companion-events-f-13) |
| CR-0022, the status values | A signed ground station gets the reason of the mode, the active failsafes, the fence state and the time to the return after a fence stop. The station software must show them. The flight behaviour does not change | [Chapter 8](08-logs-and-troubleshooting.md#why-the-aircraft-is-in-its-mode) |
| F-12, Aeron frame checks | The Aeron external AHRS driver drops a frame with a value that is not finite or is out of range. No Vortex airframe uses this driver | [Chapter 8](08-logs-and-troubleshooting.md#other) |
| F-11, the fence | Owner decision D-97: the signed ground station is the only fence writer. A restricted message cannot change a fence parameter, or upload or clear the fence, armed or disarmed. The companion cannot enable or disable the fence. The companion cannot mirror its envelope into the fence | [Chapter 5](05-companion-control.md#the-fence) |
| F-23, the gate tools | The image for an aircraft comes from the CI workflow `vortex release image`, not from the `test dds` workflow. A tool makes the gate record of a commit. The flight code does not change | [Chapter 2](02-versions-and-build-identity.md#release-images) |
| F-17, the Blimp test | A fix of one upstream Blimp test. The flight code does not change | The developer guide |
| F-29 and F-30, SITL and autotest fixes | A fix of the SITL TSYS01 sensor model and of tests that leak parameters. The flight code does not change | The developer guide |
| F-26, the airframe test | The airframe gate test handles script parameters and a battery sensor that the simulator does not have. The flight code does not change | [Chapter 3](03-from-build-to-aircraft.md#the-airframe-gate-test) |
| F-20, the touchdown | After a touchdown in each position mode, the land detector detects the landing. The new parameter `GUID_LAND_HOLD` can keep the aircraft armed on the ground in GUIDED for a set time. Its default is 0 (off) | [Chapter 7](07-safety-and-operating-rules.md) |
| F-21, the gripper | Each grab and each release goes to the payload board. A payload place with no confirmed release in 5 s stops the mission. In the air it climbs and holds. After a landing it stays on the ground | [Chapter 6](06-payload-and-plane-guided.md) |
| The wait at a fence (owner ruling of 2026-12-24) | With `FENCE_ACTION` 4 the aircraft waits 5 minutes in BRAKE for a mode of the pilot. Then it returns. With a low battery it returns at once. In the fleet since `67859ab324` (gate GREEN, 2026-12-24) | [Chapter 7](07-safety-and-operating-rules.md#the-wait-in-brake-at-a-fence) |
| The fence rules of CR-0026 | After a stop at the fence, each RTL that the aircraft starts goes to home. A polygon breach stays while the position is not valid. `FENCE_OPTIONS` bit 0 does not lock the mode while the position is not good. The fence action waits for the position, 2 s or less. In the fleet since `f22d5ac267` (gate GREEN, 2026-12-24) | [Chapter 7](07-safety-and-operating-rules.md#the-wait-in-brake-at-a-fence) |
| F-26, the mode button | The aircraft does not arm while an RC button that selects a flight mode is high | [Chapter 4](04-arming.md) |
| One normal arm (owner ruling of 2026-12-24) | The cloud arming lock is gone, with its parameters and messages. The ground station arms on its signed link, also for a cloud flight. In the fleet since `67859ab324` | [Chapter 4](04-arming.md#the-normal-arm) |
| F-18, F-19 and F-22 (step 2) | The flight mode decides who flies (S-122 to S-126, R2). The companion has a list of permitted items (R1). Only a person arms, and only a person selects GUIDED or AUTO in flight. The other restricted links keep their allow lists. The Plane segment faults are closed | [Chapter 3](03-from-build-to-aircraft.md#the-limits-of-a-restricted-link), [chapter 5](05-companion-control.md), [chapter 6](06-payload-and-plane-guided.md) |

## New in this build

These points are in the fleet since `ede993e815` (gate GREEN, 2026-12-25). No
aircraft flew these functions.

- More commands are only for a disarmed aircraft, for example the reset of all
  parameters and the test of an ESC
  ([chapter 8](08-logs-and-troubleshooting.md#other)).
- Remote ID is in the image, off by default
  ([chapter 3](03-from-build-to-aircraft.md#set-up-remote-id)).
- The companion has control only while a fence that limits the distance is
  on (owner ruling of 2026-12-24)
  ([chapter 5](05-companion-control.md#the-fence-that-the-companion-needs)).
- A mission skips a companion segment while no such fence is on.
- The landing pad: the companion can move a landing 5 m at most by default. The function
  is off ([chapter 7](07-safety-and-operating-rules.md#the-landing-pad)).
- The stop at obstacles in LOITER. The function is off
  ([chapter 7](07-safety-and-operating-rules.md#the-stop-at-obstacles)).
- The Return around obstacles. The function is off
  ([chapter 7](07-safety-and-operating-rules.md#the-return-around-obstacles)).
- A landing needs a descent demand, a constant height for 10 s, or a
  rangefinder that shows the ground
  ([chapter 7](07-safety-and-operating-rules.md#when-the-autopilot-detects-a-landing)).

## Release notes of the next fleet version

State: in this tree, gate pending. These notes are for the version after
`ede993e815`. It has no gate record. No aircraft flew it. `DDS_IF_VER` is 6.

### Before you load this version

WARNING: The image has no value of a drone model any more. Do not arm an aircraft
before you load the setup file of its model.

1. Save the parameters of the aircraft in a file.
2. Load the image.
3. Load the setup file of the model. Restart the autopilot. Read each value back
   ([the values](09-parameter-reference.md#values-that-the-setup-of-each-model-must-have)).
4. Make sure that the software of the companion supports `DDS_IF_VER` 6.
5. If the aircraft has a companion link and scripting, set `SCR_LD_CHECKSUM`
   ([chapter 3](03-from-build-to-aircraft.md#the-script-checksum-pin)).

The aircraft does not arm in these new cases
([chapter 4](04-arming.md#summary-of-the-vortex-arming-checks)):

- a function is on, and its model value is not set;
- the cut-off channel is above 16;
- a time limit of the companion watchdog is wrong;
- there is no script pin on an aircraft with a companion link and with scripting on;
- an update is not complete.

### What the aircraft does in a different way

- **A lost position (Copter).** If no pilot flies with the sticks, the aircraft holds its
  height for 60 s (`FS_EKF_HOLD_S`). Then it lands where it is. If the position comes back
  before that, the aircraft stops, waits, and returns
  ([chapter 7](07-safety-and-operating-rules.md#a-lost-position-in-a-flight)).
- **A lost position in the last descent.** The landing continues.
- **A lost position in a wait.** The return waits for the position
  ([chapter 7](07-safety-and-operating-rules.md#a-lost-position-in-the-wait)).
- **A failsafe at the touchdown.** Before a return the aircraft finishes the landing
  ([chapter 7](07-safety-and-operating-rules.md#a-failsafe-at-the-touchdown)).
- **The throttle stick.** If the companion or the autopilot selected the mode, the stick acts
  after it was in the middle one time
  ([chapter 5](05-companion-control.md#the-throttle-stick-after-the-companion-selected-loiter)).
- **The Return around obstacles.** It has new rules for its heights. The function is off
  ([chapter 7](07-safety-and-operating-rules.md#the-return-around-obstacles)).
- **SMART_RTL with `RTL_ALT_FINAL_M` above 0.** The aircraft holds at this height above home, as in
  RTL. It does not land.
- **A strong vertical wind.** The aircraft comes back to its height with the climb speed up and
  the descent speed down at most.

### The companion

- The operator wins: a target of the ground station ends the control of the companion. To give
  it back, select GUIDED ([chapter 5](05-companion-control.md#the-operator-wins)).
- After such a target in a companion segment, the companion cannot change the mission until the
  segment ends.
- The companion cannot change the mission while the aircraft is armed on the ground in its
  mission. It cannot disarm a Rover that moves.
- The cut-off switch also operates with `DDS_ENABLE` 0, but not for the gripper.
- A text comes if the heartbeat of the companion stops while it does not fly the aircraft
  ([chapter 5](05-companion-control.md#a-silent-companion-that-does-not-fly-the-aircraft)).
- The limits of a companion segment belong to the segment
  ([chapter 6](06-payload-and-plane-guided.md#the-time-limit-of-a-segment)).
- The update lock can have no end by time. No source starts a lock while the aircraft is armed
  ([chapter 8](08-logs-and-troubleshooting.md#the-update-is-not-complete)).
- A position from the companion (VIO) has a setup and limits. It is off, and it is not ready for
  a flight ([chapter 5](05-companion-control.md#a-position-from-the-companion-vio)).

### Missions, the fence and the rally points

- An upload of rally points is all or nothing, as for a mission. A mission with a jump to a tag
  that does not exist is refused
  ([chapter 7](07-safety-and-operating-rules.md#how-to-change-a-mission-in-flight)).
- The speeds and the landing state of a mission stay after a pause, and the
  landing of an RTL item disarms a Copter
  ([chapter 7](07-safety-and-operating-rules.md#a-pause-of-the-mission-copter)).
- A Continue command with no pause is DENIED
  ([chapter 8](08-logs-and-troubleshooting.md#missions)).
- A text tells you about a rally point outside the fence.
- If you enable a fence and the aircraft is outside it, the fence does its action.

### The payload

- A gripper command needs exactly 0 or 1
  ([chapter 6](06-payload-and-plane-guided.md#the-answers-to-a-mavlink-requester)).
- Texts tell you if a payload place or the mission item "gripper" releases nothing. The
  mission continues ([chapter 6](06-payload-and-plane-guided.md#the-mission-item-gripper)).
- After a touchdown and a failed release, the aircraft climbs only if its height shows that it
  is in the air. After a failed release in the air, it climbs at once. It stops a climb
  that makes no progress for 60 s
  ([chapter 6](06-payload-and-plane-guided.md#a-payload-place-that-does-not-release-f-21)).
- `PLDP_DELAY` starts when the release is complete.

### What the ground station shows

- Texts for a position that is only an estimate, that moved in one step, or that
  comes from the backup estimator
  ([chapter 8](08-logs-and-troubleshooting.md#the-position-of-the-aircraft)).
- A text if the wind is too strong
  ([chapter 7](07-safety-and-operating-rules.md#a-wind-that-is-too-strong-copter)).
- A checksum of the fence and the source of the last gripper command
  ([chapter 5](05-companion-control.md#the-reason-of-the-mode-and-the-active-failsafes-cr-0022)).
- The wind, only while the aircraft estimates it in flight.
- A text if a parameter is not saved
  ([chapter 8](08-logs-and-troubleshooting.md#a-parameter-is-not-saved)). A parameter file with
  an error changes no parameter.
- `boot_count` and `time_since_boot_ms` in `@SYS/build.json`.

The aircraft also searches for a MAVLink gimbal and a MAVLink camera in flight, each 10 s
until it finds one.

### Boards with 1 MB of flash

A board with 1 MB of flash has no VX_ values, no upload of a parameter file and no
`@MISSION` files. The developer guide has the full list
([compile-time switches](../developer-guide/03-architecture.md#compile-time-switches)). The Cube
Orange+ has all functions.

### The tests of this version

The tree has 325 Vortex autotests. The companion flights give 352 results (companion 236,
ppp 116). The rules have 2401 mutants. These numbers are the size of the tests, not their
result. The gate record will give the result.

## Work not in this build

### The open items and the three gated steps

Owner ruling S-87 sets the order "gate first". Each step is one candidate
with a full gate and a gate record. Then the fleet branch takes it. The fleet
has all three steps.

| Step | Content |
|---|---|
| 1 | F-17, F-23, the corrections of these books, F-11, the test part of F-26, F-29 and F-30. The fleet branch has it |
| 2 | F-18, F-19 and F-22. The fleet has them since 0ecdbdd169. The cloud arming lock rule of 2026-12-22 was replaced on 2026-12-24 |
| 3 | F-20, F-21, the other parts of F-26 (with the button pre-arm check), all fault tests of F-24. The fleet has them since 0ecdbdd169 |

| Item | Subject |
|---|---|
| F-24 | Fault tests of the firmware in simulation: GPS, EKF, RC, battery, motor, compass, baro, wind, vibration and fence. The results are evidence for a generic quad only (S-77). The tests are in this build |
| F-25 | The corrections of the setup files, in the drone-setup repository |
| F-15 | The pinned inputs of the CI of the ROS 2 packages. In this build. It does not change the flight code |
| F-27 | A bound arm token for the cloud arming lock (owner ruling S-107). Cancelled by the owner ruling of 2026-12-24. It is not built |
| F-28 | A MAVLink authority protocol in addition to DDS, for an airframe with no DDS (owner ruling S-104). Closed. It is not built |

Owner ruling S-86 ("fix first"): for an open item, this book names only the
fault class and the item. The full detail comes into this book in the same
merge as the fix.

### The owner rulings for later builds

The owner gave these rulings on 2026-12-18 and 2026-12-19. This build has
the rules of steps 2 and 3, not the rules of a later build.
The rulings S-121 to S-129 of 2026-12-21 replaced some of them (the table
says which). The developer guide
([chapter 8](../developer-guide/08-open-work.md)) has the full list.

| Ruling | Subject |
|---|---|
| S-78 | The target of this work is a gated head, not a release. S-74 and S-27a stay the release rules |
| S-79, S-88, S-89 | The companion boundary becomes an allow list. S-121 replaced it for the companion, and R1 set it again |
| S-80, S-81 | The same rules on the two companion links (in this build). The latch of S-81 was replaced by S-122 |
| S-82 | The land detector fix applies in every position mode. GUIDED gets a limited ground hold (in this build) |
| S-83 | The gate settings of GitHub, and the pinned build of the release image. The pinned build is in this build |
| S-84, S-95 | The setup files are in the drone-setup repository, on GitLab only |
| S-90, S-93 | Two new pre-arm checks: the RC cut-off channel with companion control, and a mode-change button that is high (both in this build) |
| S-91 | A payload "place" with no confirmed release (in this build) |
| S-92 | The Plane segment faults are in step 2 |
| S-94 | The values of the setup files, in the drone-setup repository |
| S-100 | A maintenance window for the companion link. Replaced by S-121 |
| S-101 | The gripper command of the companion |
| S-102 | An altitude floor for companion targets |
| S-103 | No companion arm after a crash disarm. Replaced by S-125: the companion never arms |
| S-104 | A MAVLink authority protocol in addition to DDS, for an airframe with no DDS |
| S-105 | The cut-off pre-arm check for each arm method |
| S-106 | A time limit for each Plane companion segment |
| S-107 | Item F-27, the bound arm token for the cloud arming lock. Replaced on 2026-12-24: one normal arm |
| S-121 to S-129 | The flight mode decides who flies and scripts from the companion. R1 to R7 of 2026-12-23 changed the trust and the script rules (in the fleet since 0ecdbdd169, [chapter 5](05-companion-control.md)) |

[Chapter 7](07-safety-and-operating-rules.md#rules-for-later-builds) gives
the rules that change what the pilot and the operator do.

## Limits that stay

- Simulation results are evidence for a generic quad only (S-77). No frame
  model of an aircraft exists.
- The HIL gate, the bench gate with the propellers removed and the flight
  card do not exist yet.
- After a GPS loss, the action depends on the set-up of each aircraft
  ([chapter 7](07-safety-and-operating-rules.md)).
- No release signature exists.
- The system lock has `"releasable": false`.
- A release needs a signed system version with every gate green (S-74,
  S-27a, S-1).

[VORTEX.md](../../../VORTEX.md) gives the merge rules.
