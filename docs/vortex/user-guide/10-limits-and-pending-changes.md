# 10. Limits and pending changes

[Contents](README.md) | Previous: [9. Parameter reference](09-parameter-reference.md)

## This build is not a release

- A fleet release has a tag `vortex-fleet-<version>-r<n>`. Staff put the
  tag on a commit that passed the bench tests and the flight tests. At the
  date of this book, no release tag exists.
- This build is the integration head `vortex/fleet-4.7-rc`. It is not yet
  in `vortex/fleet-4.7`. The fleet branch takes it when its gate is green.
  This book does not state the result of that gate.
- A merge into `vortex/fleet-4.7` is not a release. Owner decision S-74 says
  that a release to an aircraft needs a system version with every gate
  green.
- The records show that no aircraft flies this build. Refer to
  [chapter 1](01-introduction.md#status-of-the-aircraft).
- Release signing is not in place. Staff admit each build by hand in the
  staff console.

WARNING: Do not load this build on a real aircraft without the approval of
the owner. Do the first power-up on the bench, with the propellers removed.

## The status of the test evidence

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
| F-11 | vortex/f11-no-companion-fence | Owner decision D-97: the ground station is the only fence writer. A restricted message cannot change a fence parameter, or upload or clear the fence, armed or disarmed. The companion can still enable the fence. This branch merges only together with the companion change |
| F-15 | None | A proposal for the CI of the ROS 2 packages. It does not change the flight code |

The behaviour of F-11 can change before it merges. When F-11 merges, the
companion cannot mirror its envelope into the fence on the ground. Only the
signed station then writes the fence.

[VORTEX.md](../../../VORTEX.md) gives the merge rules for these branches.
