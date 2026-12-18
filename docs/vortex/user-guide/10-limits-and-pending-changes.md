# 10. Limits and pending changes

[Contents](README.md) | Previous: [9. Parameter reference](09-parameter-reference.md)

## This build is not a release

- A fleet release has a tag `vortex-fleet-<version>-r<n>`. At the date of
  this book, no release tag exists.
- This build is fleet commit 9e8e22ea3a on `vortex/fleet-4.7`. The fleet
  branch took it from the integration branch `vortex/fleet-4.7-rc` after
  its gate was green. The gate is CI and simulation evidence only. Refer to
  [the gate evidence of this build](#the-gate-evidence-of-this-build).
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
- This build is not released. The HIL, bench and flight gates have not
  run, and the stack lock has `"releasable": false`. This build is not
  certified.
- The records show that no aircraft flies this build. Refer to
  [chapter 1](01-introduction.md#status-of-the-aircraft).
- Release signing is not in place. Staff admit each build by hand in the
  staff console.

WARNING: Do not load this build on a real aircraft without the approval of
the owner. Do the first power-up on the bench, with the propellers removed.

## The status of the test evidence

### The gate evidence of this build

These results on commit 9e8e22ea3a let the fleet branch take this build:

- GitHub CI, first attempt: the chibios, ap_periph, unit tests and sitl
  building, scripts, vortex docs check and copter workflows passed. The
  other workflows did not start. The change after the earlier commit
  7bcdec4e49 was only one test file and these books. The first attempt of
  these workflows on 7bcdec4e49 passed.
- The companion flights in the vortex-sim simulator (fw-e2e): 224 of 224
  scenarios passed. The companion, PPP and cloud arming lock phases ended
  with exit code 0.
- 22 item tests passed. They include the tests of F-9b, F-12, F-13 and
  F-16.
- The Ranger airframe test passed.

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
| Companion fence right (D-49) | On the ground, the companion can tighten the fence, also with the fence floor (`FENCE_TYPE` bit 3) | Make sure that `FENCE_TYPE` bit 3 is clear before each flight | Branch vortex/f11-no-companion-fence (item F-11), not in this build |
| Cloud arming lock residual risks | A forced arm skips the lock. Some short time windows exist | Refer to [chapter 4](04-arming.md#residual-risks-of-the-cloud-lock) | Recorded as residual risks |
| Ground contact in GUIDED (limit of F-16) | GUIDED does not relax the horizontal controller after a touchdown. The aircraft can stay armed | Land with LAND. If the aircraft stays armed, use the forced disarm from the signed station. Refer to [chapter 7](07-safety-and-operating-rules.md#limits-that-stay) | None in this build |

## Items in this build

These items were known problems or pending branches before. They are now
in this build:

| Item | What changes for the pilot and the operator | More information |
|---|---|---|
| F-16, land detector | After a fast touchdown, the land detector detects the landing. Then the automatic disarm and the stick disarm operate. The interim rule `PILOT_SPD_DN` 1.5 m/s stays in the parameter files | [Chapter 7](07-safety-and-operating-rules.md#the-land-detector-after-a-fast-touchdown-f-16) |
| F-9b, gripper answer pairing | The MAVLink gripper pairs each answer of the board with its own command. A late answer to a replaced or timed-out command changes nothing. A "released" report always belongs to a release command | [Chapter 6](06-payload-and-plane-guided.md#how-the-autopilot-pairs-the-answers-f-9b) |
| F-13, companion events | The companion learns of fence changes and crash events. The ground station sees no change | [Chapter 5](05-companion-control.md#companion-events-f-13) |
| F-12, Aeron frame checks | The Aeron external AHRS driver drops a frame with a value that is not finite or is out of range. No Vortex airframe uses this driver | [Chapter 8](08-logs-and-troubleshooting.md#other) |

## Work not in this build

| Item | Branch | Purpose |
|---|---|---|
| F-11 | vortex/f11-no-companion-fence | Owner decision D-97: the ground station is the only fence writer. A restricted message cannot change a fence parameter, or upload or clear the fence, armed or disarmed. The companion can still enable the fence. This branch merges last, only together with the companion change |
| F-15 | None | A proposal for the CI of the ROS 2 packages. It does not change the flight code |

The behaviour of F-11 can change before it merges. When F-11 merges, the
companion cannot mirror its envelope into the fence on the ground. Only the
signed station then writes the fence.

[VORTEX.md](../../../VORTEX.md) gives the merge rules for these branches.
