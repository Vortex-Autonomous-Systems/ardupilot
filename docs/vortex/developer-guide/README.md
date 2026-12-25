# Vortex fleet firmware: developer guide

This book is for the engineers of the Vortex firmware team. It tells you
where the Vortex changes are in the ArduPilot tree, why they are there, how
they are tested, and how a change gets into the fleet firmware.

The fleet firmware is ArduPilot `Copter-4.7.3` with the Vortex commits, on
the branch `vortex/fleet-4.7`. [VORTEX.md](../../../VORTEX.md) gives the
branch rules. The user guide ([../user-guide/README.md](../user-guide/README.md))
is for pilots, operators and the staff who prepare and admit an aircraft.

## Scope and state

The access model of the owner rulings R1 to R7 of 2026-12-23 is in the fleet
since `0ecdbdd169`
([chapter 3.2](03-2-mavlink-rules.md#the-access-model)). On 2026-12-24 the
owner removed the cloud arming lock: one normal arm
([section 3.4](03-4-arming.md)).

The book describes the next version after fleet `f22d5ac267`. The new points
of this version are built, gate pending
([chapter 8](08-open-work.md#new-in-this-tree)). The fleet branch takes it
only after its gate record is GREEN and the owner approves. Its gate record is
not in this book. A book cannot name the commit that contains it.

The fleet head is `f22d5ac267` (gate GREEN, 2026-12-24).
[Chapter 8](08-open-work.md#fleet-heads-and-their-gates) gives each fleet head
and its gate. Chapters 3.1, 3.2 and 3.6 give the rules of F-19, F-18 and F-22.
Chapters 3.10 and 3.5 give the rules of F-20 and F-21.

Step 1 is fleet `810072ac39` plus F-17 (head `9c6f2106b5`), F-23 (head
`296394c934`), the test part of F-26 (head `9a923eea1d`), F-11 (head
`26000a6071`), F-29 and F-30.

Fleet `810072ac39` is the fleet code head `9e8e22ea3a` plus three commits
that change only `docs/vortex`. It contains F-8, F-9, F-9b, F-10, F-12,
F-13, F-14, F-16, the CI test fixes and these books. The gate of
`9e8e22ea3a` was later found to be not met. Chapter 8 gives the merge
commits, that gate, the open items and the three gated steps.

A green gate is not a release, and no head of this repository is released
([section 2.8](02-branches-and-releases.md#a-merge-is-not-a-release)).

The book is in ASD-STE100 Simplified Technical English. The `vortex docs
check` CI workflow compares each page with the code. Chapter 6 tells you how
to write a page that passes it.

## Contents

| Chapter | Subject |
|---|---|
| 1. [Orientation](01-orientation.md) | The repository layout, where each Vortex change is, the Vortex documents in the tree |
| 2. [Branches, remotes, tags and releases](02-branches-and-releases.md) | `VORTEX.md` in practice, the two remotes, tags, the build-to-drone flow, upstream cherry-picks |
| 3. [Architecture](03-architecture.md) | One section for each Vortex subsystem, with file and function pointers |
| 3.1 [Companion control over DDS](03-1-companion-control.md) | `AP_ExternalControl`, `AP_DDS`, the mode rule, the watchdog, topics, parameters |
| 3.2 [MAVLink rules](03-2-mavlink-rules.md) | Signing exemptions, the access model, the link classes, the companion's permitted lists, refused RC input, `MAVn_OPTIONS` bit 14, no failure creation |
| 3.3 [Build identity](03-3-build-identity.md) | `AP_BuildIdentity`, the hash thread, `@SYS/build.json`, the VBLD log message |
| 3.4 [Arming](03-4-arming.md) | One normal arm: who can arm, and the rules that can refuse it |
| 3.5 [Payload port and MAVLink gripper](03-5-payload-and-gripper.md) | `MAV_PAY_PORTS`, `GCS_Payload.cpp`, `AP_Gripper_MAVLink` |
| 3.6 [Plane companion segments in AUTO](03-6-plane-nav-guided.md) | F-10: NAV_GUIDED_ENABLE and DO_GUIDED_LIMITS on Plane and QuadPlane |
| 3.7 [Other changes](03-7-other-changes.md) | `AP_Notify`, SITL and HAL_SITL, the F-14 flight code fixes, the F-12 Aeron frame checks, the wait in BRAKE at a fence, the build system |
| 3.8 [ROS 2 packages](03-8-ros2-packages.md) | The packages under `Tools/ros2` |
| 3.9 [Companion events and status values](03-9-companion-events.md) | F-13 and CR-0022: VX_FENCE, VX_MODE, VX_FSAFE, VX_FWAIT and VX_CRASH, `GCS_Companion.cpp`, `AP_Vehicle_ModeStatus.h` |
| 3.10 [Land detector ground contact](03-10-land-detector.md) | F-16, F-20: `ground_contact_maybe`, LDET bit 11, `AC_PosControl::NE_set_ground_contact()`, the demand for a landing (`AC_LandingDemand`), the armed ground hold `GUID_LAND_HOLD` |
| 3.11 [Remote ID](03-11-remote-id.md) | O6: the three setups, the DroneCAN module, what the station sends, the texts, no permanent ID, the image option |
| 4. [Tests](04-tests.md) | The Vortex autotests, unit tests, ROS 2 tests, the fw-e2e job and its verdict, the CI workflows, the release image workflow, how to read a CI failure |
| 5. [How to make a change](05-change-workflow.md) | Branch, commit, CI, evidence, the gate rule, the gate record tool, the merge gate, the merge, both remotes, documents |
| 6. [The docs check](06-docs-check.md) | What `vortex_check_docs.py` checks and how to write a page that passes |
| 7. [Debug lessons](07-debug-lessons.md) | Faults that cost time, and how to prevent them |
| 8. [Open work](08-open-work.md) | Step 1, the open items and the three gated steps, the merged items, the gate of fleet `9e8e22ea3a` that was not met, the owner rulings of 2026-12-18 and 2026-12-19, the archived branches |

## Rules that apply to all chapters

- Only GitHub CI and the vortex-sim AWS account give evidence for the merge
  gate. Do not build or test on the owner's PC (decision M-50).
- A green gate is not a release. Do not write that a head is released,
  certified or ready for an aircraft (S-78).
- For an open fault, write only the fault class, the item number and the
  target rule in a public document or commit message (S-86, "fix first").
- Do not rebase, squash or force-push `vortex/fleet-4.7`.
- Push each fleet change to GitHub and GitLab together.
- Write all text (documents, commit messages, comments) in ASD-STE100.
- Do not move the MAVLink submodule pin (288b907c) without a decision.

Chapter 5 gives the full procedure and the merge gate.
