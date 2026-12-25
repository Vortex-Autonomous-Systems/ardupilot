# 2. Branches, remotes, tags and releases

[Back to the contents](README.md)

[VORTEX.md](../../../VORTEX.md) is the authority for the branch layout, the
tags and the build-to-drone flow. This chapter tells you how to apply it.

## 2.1 Remotes

The fork has two remotes that must always show the same fleet commit:

| Remote name | Host | URL |
|---|---|---|
| `origin` | GitHub | `https://github.com/Vortex-Autonomous-Systems/ardupilot.git` |
| `gitlab` | GitLab mirror | `https://gitlab.com/vortex-autonomous-systems/vortex-hardware-and-integrations/ardupilot.git` |
| `upstream` | ArduPilot (read only for us) | `https://github.com/ArduPilot/ardupilot.git` |

GitHub CI runs on `origin`. `vortex/fleet-4.7` is the default branch and is
protected against force pushes on both hosts.

## 2.2 Branches

| Branch | Contents | How it moves |
|---|---|---|
| `vortex/fleet-4.7` | The firmware of every Vortex drone: `Copter-4.7.3` plus the Vortex commits | Fast-forward to a candidate head, after the merge gate of that head ([chapter 5](05-change-workflow.md)) |
| `vortex/fleet-4.7-rc` | The integration branch: the fleet plus one merge commit for each item. On 2026-12-18, fleet fast-forwarded to its head `9e8e22ea3a`. The gate of that head was later found to be not met ([chapter 8](08-open-work.md)). Owner ruling S-83 makes it a protected branch | Takes item merges. Fleet fast-forwards to a candidate head only when the gate record of that head is GREEN and the owner approves |
| `vortex/model/<name>` | A model that needs firmware changes. None exists today | Takes fleet changes by a merge, never by a rebase |
| `vortex/<topic>` | Work in progress | Merges into fleet, then is deleted |
| `ArduPilot-4.7` | Unmodified upstream stable 4.7 | Fast-forward from upstream `ArduPilot-4.7` only |
| `master` | Unmodified upstream `master` | Reset to upstream `master` only |

The two upstream branches never take a Vortex commit.

Most models fly the fleet build. Parameters, RC switches, behaviours and
scripts for one model go on the drone, not into the firmware.

## 2.3 Tags

| Tag | Description | Examples in the repository |
|---|---|---|
| `Copter-4.7.3`, `Copter-4.7.2` | Upstream release tags. `Copter-4.7.3` is the fleet base | |
| `flown/<drone>-<sha>` | A commit that flew on a named aircraft | `flown/sentinel-410680d9` |
| `archive/<topic>` | The head of a branch that was deleted after a merge or a replacement | Before 2026-12-18: `archive/f1-ci-green`, `archive/f3-build-identity`, `archive/f4-arm-auth`, `archive/dds-4.7`, `archive/cct-harness-fixes`, `archive/fw-e2e-harness`, `archive/ros2-dds-compat`, `archive/rover-offboard-extension-plan`. On 2026-12-18: the twelve tags in [section 2.5](#25-topic-branches) |
| `vortex-fleet-<ardupilot version>-r<n>` | A fleet release: the autopilot commit of a released system version (S-74, S-27a; [section 2.8](#a-merge-is-not-a-release)) | None yet |

Before you delete a branch, tag each commit that is evidence (a CI run, a
test run, a flight, an admission) with `archive/` or `flown/`. Push the tag
to both remotes.

## 2.4 The fleet rules

- Fleet changes only through a merge commit or a fast-forward.
- Never rebase, squash or force-push fleet.
- Push fleet to `origin` and `gitlab` together. Then make sure both show the
  same commit:

```bash
git push origin vortex/fleet-4.7
git push gitlab vortex/fleet-4.7
git ls-remote origin refs/heads/vortex/fleet-4.7
git ls-remote gitlab refs/heads/vortex/fleet-4.7
```

- Write the evidence of the merge gate in the merge commit message. See the
  merge of F-9 for an example: `git log -1 e6b86ec658`.
- Work for one drone model goes on `vortex/model/<name>`, never on fleet.

## 2.5 Topic branches

1. Make the branch from the current fleet head: `vortex/<topic>`.
2. Push it to both remotes when the owner permits the push.
3. After the merge, delete it on both remotes.
4. Keep an `archive/<topic>` tag when its history matters, for example when
   a commit on it is cited as evidence.

On 2026-12-18, after fleet took `9e8e22ea3a`, only these Vortex branches
stayed on both remotes:

- `vortex/fleet-4.7`;
- `vortex/fleet-4.7-rc`;
- `vortex/f11-no-companion-fence` (F-11).

The topic branches of step 1 came later: `vortex/f17-blimp-flymanual`,
`vortex/f23-gate-tools` and `vortex/f26-airframe-test`. Step 1
(`abf4282edf`) contains their heads and the F-11 head
([section 8.1](08-open-work.md#81-summary)).

The other merged topic branches were deleted on both remotes. Before the
delete, each head got an annotated archive tag on both remotes. The tag
message is "Head of vortex/<branch> (<item>), carried into vortex/fleet-4.7
(fleet 9e8e22ea3a)". The tags are:

- `archive/ci-determinism` (F-14);
- `archive/ci-determinism-2` (CI test fixes after F-14);
- `archive/docs-books` (these books);
- `archive/f10-plane-nav-guided` (F-10);
- `archive/f12-aeron-finite` (F-12);
- `archive/f13-companion-events` (F-13);
- `archive/f16-repro` (F-16 reproduction);
- `archive/f8-ranger-fleet` (F-8);
- `archive/f9-payload-port` (F-9);
- `archive/f9b-gripper-gap-tests` (F-9b);
- `archive/fleet-4.7-next` (the F-14 integration branch);
- `archive/land-detector-windup` (F-16).

[Section 8.9](08-open-work.md#89-archived-branches) gives the head of each
tag. Each head is in fleet.

## 2.6 Upstream fixes and cherry-picks

Take an upstream fix with `git cherry-pick -x`. The `-x` option adds the
line "(cherry picked from commit ...)" with the upstream hash. Then add a
Vortex note under it with the evidence: the failure, the CI run, and why the
fix applies to the fleet.

```bash
git cherry-pick -x a602d9a75c
git commit --amend      # add the Vortex note under the cherry-pick line
```

The model is `git log -1 c281920d78`. Its message keeps the upstream text,
the line "(cherry picked from commit a602d9a75c...)", and then a "Vortex
F-14" paragraph. That paragraph gives the CI run, the failure text, the
cause found in the log, and the effect on the Vortex aircraft.

`git log -1 17353ecedd` is a cherry-pick with the `-x` line only and no
Vortex note. The reason for it is in the F-14 merge commits and in the
coordination log. Put the note in the commit itself for new cherry-picks.

These commits came from upstream with `-x`:

```bash
git log --format='%h %s' Copter-4.7.3..HEAD --grep="cherry picked"
```

When upstream has a fix that does not apply as it is, port it and name the
upstream commit in the message. An example is `a54652689b` ("DataFlashErase
fits the 4 MB SITL chip (upstream d853f1bc27)").

### Upstream branches

- Fast-forward `ArduPilot-4.7` from upstream `ArduPilot-4.7` only.
- Reset `master` to upstream `master` only.
- Push both to both remotes.

This repository records no procedure for a move of the fleet to a newer
upstream release. The current fleet was made as `Copter-4.7.3` plus the
Vortex commits (request F-2). Ask the owner before such a move.

## 2.7 The MAVLink submodule

The MAVLink submodule `modules/mavlink` is pinned at `288b907c`. Do not move
the pin without a decision. Vortex message and field rules (for example the
companion events in F-13) use only messages that this pin already has.

```bash
git submodule status modules/mavlink
```

## 2.8 From a build to a drone

The firmware does not decide if it is trusted. Vortex staff decide in the
Vortex staff console ([VORTEX.md](../../../VORTEX.md#from-build-to-drone)):

1. Build the firmware for the drone model (fleet, or the model's branch).
2. Prepare the drone: parameters, behaviours, RC switches and scripts.
3. Record what the cloud needs to identify the build: the build identity
   (`@SYS/build.json`, [chapter 3.3](03-3-build-identity.md)), the script
   checksums, the keys and the drone's identity.
4. Admit the firmware for that model in the staff console.

Release signing is not in place yet.

### Where the images come from

Owner ruling S-83: the image that goes on an aircraft is a controlled
build. The workflow `vortex release image`
(`.github/workflows/vortex_release_image.yml`, item F-23) makes it. It
builds Copter with DDS for the Cube Orange+ two times from the same commit,
and compares the two builds byte for byte:

- the build container is pinned by its digest;
- the code generator Micro-XRCE-DDS-Gen is pinned by its commit;
- the build uses no cache;
- the image carries the real commit hash, and its dirty flag is 0;
- the image has no failure-creation code ([chapter 3.2](03-2-mavlink-rules.md));
- each build keeps the `.apj`, `.abin` and `.bin` with the FC part
  descriptor `firmware-part.json` (OTA update system, 2026-12-21), a
  `SHA256SUMS` file and a `BUILD_INFO.txt` file for 90 days. The artifacts are
  `vortex-cube-orange-plus-release-a` and
  `vortex-cube-orange-plus-release-b`.

[Chapter 4](04-tests.md) gives the full description and the limits. S-83
pins only this image build.

> **CAUTION:** Do not take an image for an aircraft from the `cube` job of
> the `test dds` workflow. Before F-23 this book told you to use the
> artifact vortex-cube-orange-plus-copter-dds of that job. That was not
> correct. `Tools/scripts/build_ci.sh` puts placeholder values for the git
> version into that build. Thus an image from that job was never the image
> of its commit. Since F-23 the job keeps no image.

Use an image only from a green run of `vortex release image` on the commit
that you want. Do not use an image that you built on a developer PC. The
build identity that the drone reports must agree with the SHA-256 of the
`.bin`.

A green run of that workflow is not a release. An image goes on an aircraft
only by the rules of the next section and with the approval of the owner.

### A merge is not a release

A merge into fleet is not a release to an aircraft. The locked system
decisions in vortex-sim file docs/DECISIONS.md set the release rules:

- **S-74 (gated component releases).** A component release, the autopilot
  firmware and the drone setup included, is a part of a system version
  (`stack.lock.json` in vortex-sim). It is released only when every gate
  of that system version is green. The CI of each repository checks a
  change. It is not a release gate.
- **S-27a (system release train).** A system version is released only when
  every gate passed, and it is signed. Aircraft fly only a signed system
  version.
- **S-1 (the gate order).** Unit and contract tests, then the end-to-end
  SIL smoke test, then the end-to-end SIL test with faults, then HIL, then
  the bench test with the propellers removed, then the flight card. No gate
  is skipped. A gate that names the aircraft never passes on simulation
  (device decision D-69).

The fleet release tag (`vortex-fleet-<ardupilot version>-r<n>`) goes only on
the autopilot commit of a released system version.
[VORTEX.md](../../../VORTEX.md#tags) gives the tag name:

> `vortex-fleet-<ardupilot version>-r<n>`: a fleet release, tagged on the
> commit that passed bench and flight tests.

Owner ruling S-78 (2026-12-18): the target of the current work is a gated
head, not a release. S-74 and S-27a stay the release rules. A gate record
always has `"not_released": true`.

No head of the fleet branch is released:

- The gate of the fleet code head `9e8e22ea3a` was not met: a first attempt
  of `test blimp` on that commit failed ([chapter 8](08-open-work.md)).
- The gate record of step 1 (`abf4282edf`, 2026-12-21) is GREEN. A GREEN
  record is not a release.
- The gate records of the fleet heads `0ecdbdd169`, `67859ab324` and
  `f22d5ac267` (2026-12-24) and `ede993e815` (2026-12-25) are GREEN
  ([chapter 8](08-open-work.md#fleet-heads-and-their-gates)). They are not a
  release.
- A green merge gate is CI and simulation evidence only. The SITL flight
  results are evidence for a generic quad only (S-77). No frame model
  exists.
- The SIL fault tests, the HIL gate, the props-off bench gate and the
  flight card do not exist yet.
- No release signature exists.
- The vortex-sim `stack.lock.json` has `"releasable": false`.

No head of this repository is certified.
