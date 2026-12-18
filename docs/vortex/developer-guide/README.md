# Vortex fleet firmware: developer guide

This book is for the engineers of the Vortex firmware team. It tells you
where the Vortex changes are in the ArduPilot tree, why they are there, how
they are tested, and how a change gets into the fleet firmware.

The fleet firmware is ArduPilot `Copter-4.7.3` with the Vortex commits, on
the branch `vortex/fleet-4.7`. [VORTEX.md](../../../VORTEX.md) gives the
branch rules. The user guide ([../user-guide/README.md](../user-guide/README.md))
is for pilots, operators and the staff who prepare and admit an aircraft.

## Scope and state

The book describes the tree of fleet `9e8e22ea3a`, the head of
`vortex/fleet-4.7` on 2026-12-18. The fleet moved to it by a fast-forward
from fleet `34a2c2af50` to the head of the integration branch
`vortex/fleet-4.7-rc`. Thus the fleet tree is the tree that the gate tested.

The fleet contains F-8, F-9, F-9b, F-10, F-12, F-13, F-14, F-16, the CI
test fixes and these books. Chapter 8 gives the merge commits, the gate
evidence and the work that is not in this tree (F-11 and F-15). This fleet
is not a release ([section 2.8](02-branches-and-releases.md#a-merge-is-not-a-release)).

The book is in ASD-STE100 Simplified Technical English. The `vortex docs
check` CI workflow compares each page with the code. Chapter 6 tells you how
to write a page that passes it.

## Contents

| Chapter | Subject |
|---|---|
| 1. [Orientation](01-orientation.md) | The repository layout, where each Vortex change is, the Vortex documents in the tree |
| 2. [Branches, remotes, tags and releases](02-branches-and-releases.md) | `VORTEX.md` in practice, the two remotes, tags, the build-to-drone flow, upstream cherry-picks |
| 3. [Architecture](03-architecture.md) | One section for each Vortex subsystem, with file and function pointers |
| 3.1 [Companion control over DDS](03-1-companion-control.md) | `AP_ExternalControl`, `AP_DDS`, authority, watchdog, topics, parameters |
| 3.2 [MAVLink rules](03-2-mavlink-rules.md) | Signing exemptions, the companion boundary, refused RC input, `MAVn_OPTIONS` bit 14, no failure creation |
| 3.3 [Build identity](03-3-build-identity.md) | `AP_BuildIdentity`, the hash thread, `@SYS/build.json`, the VBLD log message |
| 3.4 [Cloud arming lock](03-4-cloud-arm-auth.md) | The `vortex_cloud_arm_auth.lua` applet and its `AP_Arming` bindings |
| 3.5 [Payload port and MAVLink gripper](03-5-payload-and-gripper.md) | `MAV_PAY_PORTS`, `GCS_Payload.cpp`, `AP_Gripper_MAVLink` |
| 3.6 [Plane companion segments in AUTO](03-6-plane-nav-guided.md) | F-10: NAV_GUIDED_ENABLE and DO_GUIDED_LIMITS on Plane and QuadPlane |
| 3.7 [Other changes](03-7-other-changes.md) | `AP_Notify`, SITL and HAL_SITL, the F-14 flight code fixes, the F-12 Aeron frame checks, the build system |
| 3.8 [ROS 2 packages](03-8-ros2-packages.md) | The packages under `Tools/ros2` |
| 3.9 [Companion events](03-9-companion-events.md) | F-13: VX_FENCE and VX_CRASH on the companion's link, `GCS_Companion.cpp` |
| 3.10 [Land detector ground contact](03-10-land-detector.md) | F-16: `ground_contact_maybe`, LDET bit 11, `AC_PosControl::NE_relax_for_ground_contact()` |
| 4. [Tests](04-tests.md) | The Vortex autotests, unit tests, ROS 2 tests, the fw-e2e job, the CI workflows, how to read a CI failure |
| 5. [How to make a change](05-change-workflow.md) | Branch, commit, CI, evidence, the merge gate, the merge, both remotes, documents |
| 6. [The docs check](06-docs-check.md) | What `vortex_check_docs.py` checks and how to write a page that passes |
| 7. [Debug lessons](07-debug-lessons.md) | Faults that cost time, and how to prevent them |
| 8. [Open work](08-open-work.md) | The merged items with their merge commits, the gate evidence of the fleet, the work that is not merged (F-11, F-15), the archived branches |

## Rules that apply to all chapters

- Only GitHub CI and the vortex-sim AWS account give evidence for the merge
  gate. Do not build or test on the owner's PC (decision M-50).
- Do not rebase, squash or force-push `vortex/fleet-4.7`.
- Push each fleet change to GitHub and GitLab together.
- Write all text (documents, commit messages, comments) in ASD-STE100.
- Do not move the MAVLink submodule pin (288b907c) without a decision.

Chapter 5 gives the full procedure and the merge gate.
