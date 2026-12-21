# 10. Limits and pending changes

[Contents](README.md) | Previous: [9. Parameter reference](09-parameter-reference.md)

## This build is not a release

- A fleet release has a tag `vortex-fleet-<version>-r<n>`. At the date of
  this book, no release tag exists.
- This build is the step 1 candidate: fleet commit 810072ac39 plus the
  merged topics F-17, F-23, F-11 and the test part of F-26. The fleet
  branch does not have it. The fleet branch takes it only after its gate
  is green and the owner approves.
- The gate of this build did not run before this text was written. A gate
  is CI and simulation evidence only. Refer to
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

The gate of this build did not run before this text was written. This book
gives no gate result for it. The gate record will be the file `<sha>.json`
on the branch `gate-records` of the firmware repository. The commit status
`vortex fleet gate` on the commit of this build will show the verdict. The
developer guide ([chapter 5](../developer-guide/05-change-workflow.md))
gives the gate rule.

The evidence at the date of this book, for the topics of this build:

- F-17: the first fix failed 1 of 20 flights of the Blimp test on AWS. The
  second fix passed 20 of 20 flights on AWS, and GitHub CI on its head was
  green on the first attempt.
- F-23: the first CI run of the workflow `vortex release image` was green,
  and its two builds were the same. The AWS proof run of the gate tools
  passed 235 of 235 results with a clean fork tree.
- F-26, the test part: the change has not run. The next fw-e2e airframe job
  is its first run.
- F-11: an earlier head of the branch had a green proof run in simulation.
  That run is not the gate of this build.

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

- The fleet branch stays at 810072ac39. No code moves into the fleet branch
  before a candidate has a green gate.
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
- Signed MAVLink through each real telemetry radio. Do the
  [radio signing bench checklist](../../../Tools/ros2/companion_setup/radio_signing_bench.md)
  for each radio model and firmware version.

## Known problems in this build

| Problem | Effect | Interim rule | Fix |
|---|---|---|---|
| Cloud arming lock residual risks | A forced arm skips the lock. Some short time windows exist | Refer to [chapter 4](04-arming.md#residual-risks-of-the-cloud-lock) | Recorded as residual risks |
| Ground contact in GUIDED (limit of F-16) | GUIDED does not relax the horizontal controller after a touchdown. The aircraft can stay armed | Land with LAND. If the aircraft stays armed, use the forced disarm from the signed station. Refer to [chapter 7](07-safety-and-operating-rules.md#limits-that-stay) | None in this build. Item F-20, step 3 |
| The open items F-18 to F-22 | An audit on 2026-12-18 found faults in these classes: the companion boundary, the DDS commands and the authority, the land detector, the gripper, and the Plane segments. This book gives no detail before the fix (owner ruling S-86) | Obey the rules of [chapter 7](07-safety-and-operating-rules.md). Set the cut-off switch on each aircraft with a companion | Steps 2 and 3. Refer to [the open items](#the-open-items-and-the-four-gated-steps) |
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
| F-13, companion events | The companion learns of fence changes and crash events. The ground station sees no change | [Chapter 5](05-companion-control.md#companion-events-f-13) |
| F-12, Aeron frame checks | The Aeron external AHRS driver drops a frame with a value that is not finite or is out of range. No Vortex airframe uses this driver | [Chapter 8](08-logs-and-troubleshooting.md#other) |
| F-11, the fence | Owner decision D-97: the signed ground station is the only fence writer. A restricted message cannot change a fence parameter, or upload or clear the fence, armed or disarmed. The companion can still enable the fence. The companion cannot mirror its envelope into the fence | [Chapter 5](05-companion-control.md#the-fence) |
| F-23, the gate tools | The image for an aircraft comes from the CI workflow `vortex release image`, not from the `test dds` workflow. A tool makes the gate record of a commit. The flight code does not change | [Chapter 2](02-versions-and-build-identity.md#release-images) |
| F-17, the Blimp test | A fix of one upstream Blimp test. The flight code does not change | The developer guide |
| F-26, the airframe test | The airframe gate test handles script parameters and a battery sensor that the simulator does not have. The flight code does not change | [Chapter 3](03-from-build-to-aircraft.md#the-airframe-gate-test) |

## Work not in this build

### The open items and the four gated steps

Owner ruling S-87 sets the order "gate first". Each step is one candidate
with a full gate and a gate record. Then the fleet branch takes it.

| Step | Content |
|---|---|
| 1 | F-17, F-23, the corrections of these books, F-11 and the test part of F-26. This build is the step 1 candidate |
| 2 | F-18, F-19, F-22 |
| 3 | F-20, F-21, the button pre-arm check |
| 4 | F-24 |

| Item | Subject |
|---|---|
| F-18 | The companion boundary becomes an allow list |
| F-19 | The DDS command checks and the authority latch, with a session number in the authority response, the control status and the companion heartbeat |
| F-20 | The land detector relax in all position modes, a descent guard fault, and the bounded ground hold |
| F-21 | Gripper faults |
| F-22 | Plane segment faults |
| F-24 | Fault tests of the firmware in simulation: GPS, EKF, RC, battery, motor, compass, baro, wind, vibration and fence. The results are evidence for a generic quad only (S-77) |
| F-25 | The corrections of the setup files, in the drone-setup repository |
| F-26 | Small items. Only the airframe test part is in this build |
| F-15 | A proposal for the CI of the ROS 2 packages. It is not approved. It does not change the flight code |
| F-27 | A bound arm token for the cloud arming lock: an Ed25519 signature that the Cube verifies (owner ruling S-107). It starts after steps 1 to 3. Its bench time measurement is a release gate |
| F-28 | A MAVLink authority protocol in addition to DDS, for an airframe with no DDS (owner ruling S-104). It comes after F-27 (owner ruling S-109), with its own gate. No airframe uses it yet |

Owner ruling S-86 ("fix first"): for the open items F-18 to F-22 and F-24,
this book names only the fault class and the item. The full detail comes
into this book in the same merge as each fix.

### The owner rulings for later builds

The owner gave these rulings on 2026-12-18 and 2026-12-19. This build does
not have the target rules. The developer guide
([chapter 8](../developer-guide/08-open-work.md)) has the full list.

| Ruling | Subject |
|---|---|
| S-78 | The target of this work is a gated head, not a release. S-74 and S-27a stay the release rules |
| S-79, S-88, S-89 | The companion boundary becomes an allow list, with the command classes that stay open to the companion |
| S-80, S-81 | The same authority rules on the two companion links. A companion that fails is not trusted until the aircraft disarms |
| S-82 | The land detector fix applies in every position mode. GUIDED gets a limited ground hold |
| S-83 | The gate settings of GitHub, and the pinned build of the release image. The pinned build is in this build |
| S-84, S-95 | The setup files are in the drone-setup repository, on GitLab only |
| S-90, S-93 | Two new pre-arm checks: the RC cut-off channel with companion control, and a mode-change button that is high |
| S-91 | A payload "place" with no confirmed release |
| S-92 | The Plane segment faults are in step 2 |
| S-94 | The values of the setup files, in the drone-setup repository |
| S-100 | A maintenance window for the companion link, which the signed station opens |
| S-101 | The gripper command of the companion |
| S-102 | An altitude floor for companion targets |
| S-103 | No companion arm after a crash disarm or a parachute event |
| S-104 | A MAVLink authority protocol in addition to DDS, for an airframe with no DDS |
| S-105 | The cut-off pre-arm check for each arm method |
| S-106 | A time limit for each Plane companion segment |
| S-107 | Item F-27, the bound arm token for the cloud arming lock |

[Chapter 7](07-safety-and-operating-rules.md#rules-for-later-builds) gives
the rules that change what the pilot and the operator do.

## Limits that stay

- Simulation results are evidence for a generic quad only (S-77). No frame
  model of an aircraft exists.
- The simulation tests with faults, the HIL gate, the bench gate with the
  propellers removed and the flight card do not exist yet.
- No release signature exists.
- The system lock has `"releasable": false`.
- A release needs a signed system version with every gate green (S-74,
  S-27a, S-1).

[VORTEX.md](../../../VORTEX.md) gives the merge rules.
