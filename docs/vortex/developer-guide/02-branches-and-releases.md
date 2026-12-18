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
| `vortex/fleet-4.7` | The firmware of every Vortex drone: `Copter-4.7.3` plus the Vortex commits | Merge commit or fast-forward from a topic branch, after the merge gate ([chapter 5](05-change-workflow.md)) |
| `vortex/fleet-4.7-rc` | The integration branch: the fleet plus one merge commit for each item. On 2026-12-18, fleet fast-forwarded to its head `9e8e22ea3a` after the gate of that head was green. It stays until F-11 merges | Takes item merges. Fleet fast-forwards to its head only when the gate of that head is green ([chapter 8](08-open-work.md)) |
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
stay on both remotes:

- `vortex/fleet-4.7`;
- `vortex/fleet-4.7-rc`, which stays until F-11 merges;
- `vortex/f11-no-companion-fence` (F-11, not merged).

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

The `test dds` workflow has a `cube` job. It builds Copter with DDS for the
Cube Orange+, the flown configuration (`Tools/scripts/build_ci.sh`, target
`dds-cube`). The job:

- fails if the image does not fit the flash;
- fails if the image has any failure-creation code ([chapter 3.2](03-2-mavlink-rules.md));
- keeps the `.apj`, `.abin` and `.bin` with a `SHA256SUMS` file as the
  artifact `vortex-cube-orange-plus-copter-dds`, for 30 days.

Use these CI images for drones. Do not use an image that you built on a
developer PC. The build identity that the drone reports must agree with the
SHA-256 of the `.bin`.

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

Fleet `9e8e22ea3a` is not released. It passed its merge gate in CI and in
simulation only. The HIL, bench and flight gates have not run, and the
vortex-sim `stack.lock.json` has `"releasable": false`. It is not
certified.
