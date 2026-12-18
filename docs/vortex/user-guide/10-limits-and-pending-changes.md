# 10. Limits and pending changes

[Contents](README.md) | Previous: [9. Parameter reference](09-parameter-reference.md)

## This build is not a release

- A fleet release has a tag `vortex-fleet-<version>-r<n>`. Staff put the
  tag on a commit that passed the bench tests and the flight tests. At the
  date of this book, no release tag exists.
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
| Land detector deadlock (F-16) | After a fast touchdown, the aircraft can stay armed. The stick disarm does not operate | `PILOT_SPD_DN` 1.5 m/s. Forced disarm from the signed station. Refer to [chapter 7](07-safety-and-operating-rules.md#the-land-detector-problem-f-16) | Branch vortex/land-detector-windup |
| MAVLink gripper answer pairing (F-9b) | The autopilot applies a board answer to the command sent last. A late answer to a replaced command can give a false "released" | No fielded aircraft uses `GRIP_TYPE` 3 | Branch vortex/f9b-gripper-gap-tests |
| Companion fence right (D-49) | On the ground, the companion can tighten the fence, also with the fence floor (`FENCE_TYPE` bit 3) | Make sure that `FENCE_TYPE` bit 3 is clear before each flight | Branch vortex/f11-no-companion-fence |
| Cloud arming lock residual risks | A forced arm skips the lock. Some short time windows exist | Refer to [chapter 4](04-arming.md#residual-risks-of-the-cloud-lock) | Recorded as residual risks |

The F-9b fault blocks each release of a fleet that contains the payload port
work (F-9), under S-74.

## Branches not in this build

These branches are not in this build. This list gives their purpose only.
Their behaviour can change before they merge.

| Branch | Purpose |
|---|---|
| vortex/land-detector-windup | On ground contact, the horizontal controller relaxes its lean demand. Then the land detector can detect the landing, and the stick disarm and the automatic disarm operate again. A new land detector log flag shows the ground contact |
| vortex/f9b-gripper-gap-tests | The MAVLink gripper pairs each answer of the board with its own command, in order. A late answer to a replaced or timed-out command changes nothing. More tests for the "no link", "link busy" and "replaced" results |
| vortex/f11-no-companion-fence | Owner decision D-97: the ground station is the only fence writer. A restricted message cannot change a fence parameter, or upload or clear the fence, armed or disarmed. The companion can still enable the fence. This branch merges only together with the companion change |
| vortex/f12-aeron-finite | The Aeron external AHRS driver drops frames with values that are not finite or are out of range |
| vortex/f13-companion-events | Two NAMED_VALUE_INT messages, on the companion link only. One gives the fence state at 1 Hz and at each change. The other gives the crash events: a crash-check disarm or a parachute release |

## What changes for the pilot when they merge

- **Land detector fix.** After a fast touchdown, the aircraft disarms by
  itself again, and the stick disarm operates after the landing.
- **No companion fence writes.** The companion cannot mirror its envelope
  into the fence on the ground. Only the signed station writes the fence.
- **Gripper answer pairing.** A "released" report always belongs to the
  release command.
- **Companion events.** The companion learns of fence changes and crash
  events. The ground station sees no change.

[VORTEX.md](../../../VORTEX.md) gives the merge rules for these branches.
