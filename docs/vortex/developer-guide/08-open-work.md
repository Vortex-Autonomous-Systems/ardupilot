# 8. Open work

[Back to the contents](README.md)

This chapter gives the state of each Vortex work item on 2026-12-18. The
state is from the commit messages and the vortex-sim coordination log. Only
F-11 and the proposed F-15 are not merged into `vortex/fleet-4.7`.

The fleet head is `9e8e22ea3a`. Fleet moved to it by a fast-forward from
fleet `34a2c2af50` to the head of the integration branch
`vortex/fleet-4.7-rc`. Thus the fleet tree is the tree that the gate
tested. To see the merges, use `git log --first-parent -12`. The tests of
the merged items are defined in this tree, and this chapter writes their
names in backticks.

> **CAUTION:** The F-11 changes to the tests are not in this tree. This
> chapter writes the F-11 test names in plain text, so that the docs check
> does not read them.

## 8.1 Summary

### Open items

| Item | Branch | Head | Base | On both remotes | State |
|---|---|---|---|---|---|
| F-11 | `vortex/f11-no-companion-fence` | `be9e2a27c5` | `0aea5453ee` | Yes | Not merged. Proof run green. It waits for the companion's Phase 4b and merges last (section 8.6) |
| F-15 | None | | | | Proposed: pin the colcon CI inputs |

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

"rc" is `vortex/fleet-4.7-rc`. Fleet took all the rc merges with the
fast-forward to `9e8e22ea3a`. The F-16 reproduction head `b616fe8620`
(`archive/f16-repro`) is also in fleet.

### How the items merged

The order from the coordination log: F-14 merged into fleet before the item
branches (`5f161d6fe5`). F-12 merged on its own gate (`34a2c2af50`). F-11
merges last.

The merged fleet tree must equal a tested head. So the other items went
into one integration branch, `vortex/fleet-4.7-rc`, from fleet
`34a2c2af50`, with one merge commit for each item. The first rc head was
`7bcdec4e49`. It had the merges of ci-determinism-2 (`e466e3b056`), F-9b
(`aa4715c75e`), F-13 (`82ae66adbd`), F-16 (`a9ed4594a2`) and the docs books
(`7bcdec4e49`).

The gate runs one time on an rc head: the first CI attempt of every
workflow, the full fw-e2e, every item test, the Ranger airframe job and the
docs check. When it is green, fleet fast-forwards to the rc head. A failure
gets a fix at its root cause on its item branch. The fix merges into rc
again, and the gate starts again on the new rc head.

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

### The gate evidence of fleet 9e8e22ea3a

- GitHub CI, first attempt on `9e8e22ea3a`: chibios, ap_periph, unit tests
  and sitl building, scripts, vortex docs check and copter (run
  50314728264) are green. The path filters did not start the other
  workflows, because the head changed only `Tools/autotest/arducopter.py`
  and `docs/vortex`. Their green first attempt on `7bcdec4e49` is their
  result (the two-head rule, [chapter 5](05-change-workflow.md)).
- vortex-sim fw-e2e fwe2e-rc2-items-20261218T143305Z on `9e8e22ea3a`: the
  suite at 224 of 224, with the companion, ppp and vdca phases at exit
  code 0.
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
- The coordinator pinned the vortex-sim stack lock to `9e8e22ea3a`
  (vortex-sim 7c8f5bf).

This is CI and simulation evidence. The SITL flight results are evidence
for a generic quad only (S-77). Fleet `9e8e22ea3a` is not released: the
HIL, bench and flight gates have not run, and the vortex-sim
`stack.lock.json` has `"releasable": false`. The release rules are S-74
and S-27a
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
  exit 0.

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

The merge gate was the gate of the rc head (section 8.1). F-9b blocked
every release of a fleet that contains F-9. That block ended when fleet
took the rc head. The other conditions for a release stay.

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
and AHRSTrim exit 0).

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
F-13 are F-14 causes. The merge gate was the gate of the rc head
(section 8.1).

## 8.6 F-11: the companion cannot write the fence (`vortex/f11-no-companion-fence`)

**Purpose.** Owner decision D-97 makes the station the only fence writer. A
restricted message can no longer change a FENCE_ parameter (MAVLink or DDS)
or upload, write or clear the fence, armed or disarmed. It can still read
the fence. DO_FENCE_ENABLE 1 and the DDS fence enable stay. This removes the
D-49 right ([section 3.2](03-2-mavlink-rules.md)).

**Content.** `b4ead01af3` (the change, with
`GCS_MAVLINK::companion_fence_change_allowed()` removed), `792bd83c51` and
`be9e2a27c5` (the ground fence scenario holds authority and then waits for
its release). The D-49 tests are inverted, not deleted.

**State.** Not merged. The proof run on `be9e2a27c5` is green
(fwe2e-f11-ppp-20261208T122705Z). The branch starts from the older fleet
`0aea5453ee`. It waits for the companion's Phase 4b. It merges last, after
the companion's D-97 change, in one system version.

Merge the current fleet into the branch first. The gate runs on that merge
head:

- the first CI attempt;
- the full fw-e2e;
- the F-11 tests: copter_ppp at 44 of 44, and the F-11 version of
  VortexCompanionLinkRestricted;
- the companion Phase 4b checks.

When F-11 merges, update COMPANION_CONTROL.md, VORTEX.md and chapter 3.2 of
this book. The branch already changes COMPANION_CONTROL.md.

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
head (section 8.1).

The reproduction test alone was on the branch vortex/f16-repro. Its head
`b616fe8620` (fleet plus the test) is kept as the tag `archive/f16-repro`.
It fails on the old code with "Failed to DISARM within 15.000000s". The
owner's interim order sets `PILOT_SPD_DN` 1.5 m/s in the airframe files.
The Sport profile choice goes to the owner with the result.

## 8.8 F-15: pin the colcon CI inputs (proposed)

`Tools/ros2/ros2.repos` takes its sources from ArduPilot master, and the
colcon image is `:latest`. So the colcon job can change without a fork
change. F-15 proposes a pin of both by commit and digest. It follows F-14.
No branch exists.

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

After the delete, only these Vortex branches stay on both remotes:
`vortex/fleet-4.7`, `vortex/fleet-4.7-rc` and
`vortex/f11-no-companion-fence`. The rc branch stays until F-11 merges.
[Section 2.3](02-branches-and-releases.md#23-tags) gives the earlier
archive tags.
