# 8. Open work

[Back to the contents](README.md)

This chapter lists the work that is not merged into `vortex/fleet-4.7`. The
state is from the commit messages and the vortex-sim coordination log, on
2026-12-18. F-14 and F-12 merged into fleet on 2026-12-18. The fleet head
is then `34a2c2af50` (F-8, F-9, F-10, F-14 and F-12 merged).

This book is on the integration head `vortex/fleet-4.7-rc`. Its tree has
the merges of ci-determinism-2, F-9b, F-13 and F-16. To see them, use
`git log --first-parent -8`. So the tests of these items are defined in
this tree, and this chapter writes their names in backticks. The gate
result on the rc head is not in this tree.

> **CAUTION:** The test names of F-11 are not defined in this tree. This
> chapter writes them in plain text, so that the docs check does not read
> them.

## 8.1 Summary

| Branch | Item | Head | Base | On both remotes | State |
|---|---|---|---|---|---|
| `vortex/ci-determinism-2` | CI | `4826bb488b` | `5f161d6fe5` | Yes | Test fixes: ScriptStats, the Plane takeoff altitude bands, MISSION_OPTION_CLEAR_MISSION_AT_BOOT and DynamicNotches. In the integration head |
| `vortex/f9b-gripper-gap-tests` | F-9b | `9b4af2b9a4` | `5f161d6fe5` | Yes | In the integration head (`aa4715c75e`) |
| `vortex/f13-companion-events` | F-13 | `2adab9d7c7` | `5f161d6fe5` | Yes | In the integration head (`82ae66adbd`) |
| `vortex/f11-no-companion-fence` | F-11 | `be9e2a27c5` | `0aea5453ee` | Yes | Proof run green. Merges last, with the companion's change |
| `vortex/land-detector-windup` | F-16 | `4ae4de9682` | `5f161d6fe5` | Yes | Flight code fix with tests. In the integration head |
| `vortex/f16-repro` | F-16 | `b616fe8620` | `e6b86ec658` | Yes | Fleet plus the reproduction test only |
| None | F-15 | | | | Proposed: pin the colcon CI inputs |

The order from the coordination log: F-14 merges into fleet before the item
branches (done, `5f161d6fe5`). F-12 merged on its own gate (`34a2c2af50`).
F-11 merges last.

The merged fleet tree must equal a tested head. So the other items go into
one integration head, `vortex/fleet-4.7-rc`, from fleet `34a2c2af50`, with
one merge commit for each item. The order is: ci-determinism-2
(`e466e3b056`), F-9b (`aa4715c75e`), F-13 (`82ae66adbd`), F-16
(`a9ed4594a2`) and the docs books (`7bcdec4e49`). The gate runs one time on the rc head: the
first CI attempt of every workflow, the full fw-e2e, every item test, the
Ranger airframe job and the docs check. When it is green, fleet
fast-forwards to the rc head. A failure is fixed at its root cause on its
item branch, merged into rc again, and the gate starts again.

The first rc head `7bcdec4e49` was not the last. A Copter CI run of F-16
(50295020385) found three test faults: in the F-16 test
VortexLandDetectorNoFalseGroundContact, in DynamicNotches and in
MISSION_OPTION_CLEAR_MISSION_AT_BOOT. None was a flight code fault
(chapter 7, sections 7.17 to 7.19). The fixes merged into rc again, so
the gate runs on a later rc head.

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
evidence in the merge message:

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

## 8.3 F-9b: gripper answer pairing (`vortex/f9b-gripper-gap-tests`)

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

**State.** In the integration head as `aa4715c75e`. The branch head
`9b4af2b9a4` merges fleet `5f161d6fe5` into the branch. The coordination
log recorded CI green on the first attempt of `3cbc11f1ca` and a green early
AWS proof. CI run 50284304054 on `9b4af2b9a4` failed the Plane test
ScriptStats; ci-determinism-2 fixes that test (`ebdfa1478a`). The merge
gate is the gate of the rc head. F-9b blocked every release of a fleet that
contains F-9. With F-9b in the rc head, that block ends when fleet takes
the rc head.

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
commit of fleet `5f161d6fe5` and `79461f0f2f`. Evidence: the CI first
attempt on `79461f0f2f` (21 green, QURT skipped) and the fw-e2e
fwe2e-f12-items-20261218T122723Z (suite 224 of 224; AeronEAHRSInvalidData
and AHRSTrim exit 0).

## 8.5 F-13: companion events (`vortex/f13-companion-events`)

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

**State.** In the integration head as `82ae66adbd`. The branch head
`2adab9d7c7` merges fleet `5f161d6fe5` into the branch. The coordination log
said that the CI failures of `3b6b2f05a0` other than F-13 are F-14 causes.
The merge gate is the gate of the rc head.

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

**State.** The proof run on `be9e2a27c5` is green
(fwe2e-f11-ppp-20261208T122705Z). The branch starts from the older fleet
`0aea5453ee`. It merges last, after the companion's D-97 change, in one
system version. Merge fleet into it first. The gate run that counts is the
full suite on that later merge head.

When F-11 merges, update COMPANION_CONTROL.md, VORTEX.md and chapter 3.2 of
this book. The branch already changes COMPANION_CONTROL.md.

## 8.7 F-16: land detector deadlock (`vortex/land-detector-windup`)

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

The design is in [section 3.10](03-10-land-detector.md).
- `f1ce89340a`, `d0d56d27ba`: corrections from the log analysis. The
  divergence in the air in that run came mostly from the SITL model fault
  S-77 ([chapter 7](07-debug-lessons.md)). The deadlock is real and
  independent of it.

**State.** In the integration head as `a9ed4594a2`. The branch head
`1aa050a69a` follows the merge of fleet `5f161d6fe5` (`4c3d37c1b1`). The
first CI run of the branch (50284363942 on `4c3d37c1b1`) failed both F-16
tests because Copter does not stream EXTENDED_SYS_STATE by default.
`1aa050a69a` fixes the tests. The CI run 50295020385 on `1aa050a69a` then
found a fault in the updraft subtest, fixed by `4ae4de9682`. The F-16
relax did not act in that flight. The merge gate is the gate of the rc
head.

The reproduction test alone is on `vortex/f16-repro` (`b616fe8620`, fleet
plus the test). It fails on the old code with "Failed to DISARM within
15.000000s". The owner's interim order sets `PILOT_SPD_DN` 1.5 m/s in the
airframe files. The Sport profile choice goes to the owner with the result.

## 8.8 F-15: pin the colcon CI inputs (proposed)

`Tools/ros2/ros2.repos` takes its sources from ArduPilot master, and the
colcon image is `:latest`. So the colcon job can change without a fork
change. F-15 proposes a pin of both by commit and digest. It follows F-14.
No branch exists.

## 8.9 Branches to clean up

These merged branches are still on both remotes. Their heads are in fleet:

| Branch | Head |
|---|---|
| `vortex/f8-ranger-fleet` | `c45b7ed506` |
| `vortex/f9-payload-port` | `583530151d` |
| `vortex/f10-plane-nav-guided` | `49825d91d4` |
| `vortex/fleet-4.7-next` | `e6b86ec658` |

VORTEX.md says that a merged topic branch is deleted, with an `archive/`
tag if its history matters. The coordination log cites some of these heads
as gate evidence. Tag those heads before the branches are deleted.
