# 5. How to make a change, from start to merge

[Back to the contents](README.md)

This chapter gives the procedure for one change to the fleet firmware. The
rules come from [VORTEX.md](../../../VORTEX.md#keeping-fleet-stable), the
owner's process decisions and the coordination log of vortex-sim.

Since 2026-12-18 the changes go into fleet in gated steps (owner ruling
S-87, [chapter 8](08-open-work.md)). The items of one step merge into one
candidate head. The gate runs on that head, and a tool makes the gate
record. Then fleet takes the head with a fast-forward. Sections 5.6 to 5.8
give the rules.

## 5.1 Before you start

- Each change has a numbered item (for example F-9) with an item gate. The
  owner approves the item before the work starts.
- Read the item text and its gate in the coordination log.
- Find the decisions that the item refers to (D-n, S-n).

> **WARNING:** Only GitHub CI and the vortex-sim AWS account give evidence
> for the merge gate. A local result is not evidence. Do not build or test on
> the owner's PC (decision M-50).

## 5.2 Make the branch

Make the topic branch from the current fleet head:

```bash
git fetch origin
git switch -c vortex/<topic> origin/vortex/fleet-4.7
```

Use one topic branch for one item. Use a name that tells the subject, for
example `vortex/f12-aeron-finite`.

## 5.3 Write the change

- Follow the upstream code style ([AGENTS.md](../../../AGENTS.md), section 3).
- Mark each Vortex change with a comment that starts with "Vortex" and the
  item number, for example `// Vortex F-9: ...`. Write the comment in STE.
- Put a compile-time switch on a new feature, as upstream does.
- Change upstream code only for a Vortex reason.
- Keep the MAVLink submodule pin (288b907c).
- A change to flight code needs its own test. Flight code is any code
  outside `Tools`, the documents and the tests.

### Rules for tests

- Fix the root cause of a failure.
- Do not make a tolerance or a timeout wider, and do not skip or remove a
  test, without a stated physical reason. Write the reason in the commit
  message.
- Use simulation time, not wall-clock time, for waits in an autotest
  ([chapter 7](07-debug-lessons.md)).
- Make a test fail on the old code, then pass on the new code. Record that
  in the commit message when you can.

## 5.4 Commit

The first line has the form "Subsystem: summary", as upstream requires
(AGENTS.md, section 7). Use the library or vehicle name as the subsystem.
Keep the first line under about 72 characters.

```text
AP_Gripper: the MAVLink gripper pairs each board answer with its command (F-9)

The board answers each addressed MAV_CMD_DO_GRIPPER at once with one
COMMAND_ACK, in the order received, and the ACK does not echo the
action. Before this change the Cube applied any answer to the command
sent last. ...
```

The body:

- is in ASD-STE100;
- tells what changed and why, with the item and the decision numbers;
- gives the evidence: the CI run id, the failure text, the log facts, the
  test that fails on the old code;
- names an upstream commit when the change comes from upstream
  ([chapter 2](02-branches-and-releases.md));
- says "Not built or run locally (M-50). CI must build and test it." when
  that applies.

Make one logical change in each commit.

## 5.5 Update the documents

Update the documents in the same branch as the code:

| If the change touches | Update |
|---|---|
| A Vortex parameter | The parameter table in [README.md](../../../README.md), the subsystem document, this book |
| The companion interface | [COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md), `Tools/ros2/ardupilot_msgs`, `libraries/AP_DDS/Idl` |
| A behaviour that VORTEX.md lists | The list in [VORTEX.md](../../../VORTEX.md#what-the-vortex-commits-change) |
| A Vortex autotest | [Chapter 4](04-tests.md) of this book |
| A user-visible behaviour | The user guide ([../user-guide/README.md](../user-guide/README.md)) |

The docs check runs on each push ([chapter 6](06-docs-check.md)).

## 5.6 Push and CI

Push the topic branch only when the owner permits it. Push it to both
remotes:

```bash
git push origin vortex/<topic>
git push gitlab vortex/<topic>
```

GitHub CI runs on the push to `origin`.

### The first attempt is the only one that counts

- The result of attempt 1 of a run is the result of that run.
- A flaky result is a failure (rule S-32).
- Do not run a job again to obtain a pass. A rerun does not repair an
  attempt 1 that is not green.
- A step that only installs a build tool can try a download again. The
  installation of Micro-XRCE-DDS-Gen has 3 tries, because a server fault
  (502) made a job red with no test. A step with a test has one try.
- One red or cancelled attempt 1 blocks its commit for ever. After a fix,
  the gate runs on the new commit.

The owner accepted a list of known upstream failures on 2026-12-08
([chapter 4](04-tests.md)). The gate record tool has no exception for that
list: a red attempt 1 of a GitHub run gives the verdict RED. Ask the
coordination session before you use that list for a gate.

### The gate rule since 2026-12-18

The coordinator set this rule on 2026-12-18, after the gate of fleet
`9e8e22ea3a` was found to be not met ([chapter 8](08-open-work.md)):

- Every run on the gated commit counts, on all branches and for all events
  (push, workflow_dispatch and schedule).
- Only attempt 1 of each run counts. One red or cancelled attempt 1 blocks
  the commit for ever. A rerun does not repair it.
- Each expected workflow must have a run on the gated commit itself. Many
  workflows have path filters, so a push does not start each workflow. A
  person starts a workflow that did not start on the candidate, with
  workflow_dispatch.
- The push of the candidate commit to fleet starts more runs on the same
  commit. These runs are a part of the gate. Make the record again after
  they end.
- The gate record of a head is final only when the push runs after the
  fleet fast-forward are completed. Until then the gate is pending.
- A red result after the move opens an item and blocks the next gate.
- Never start a workflow by hand while a push run of the same workflow is
  active on that branch.
- List the runs by commit, never by branch.

The two-head rule is retired. Before 2026-12-18, the coordination session
accepted this rule for F-14 and for the gate of `9e8e22ea3a`: the gate used
the workflows on the new head, plus the other workflows on the head before
it. A record that reads only the runs of some branches and heads can miss a
run. The record of `9e8e22ea3a` did not see a red run on that commit.

## 5.7 The merge gate

A candidate head moves into fleet only when all five parts are true:

| Part | Requirement |
|---|---|
| 1. GitHub CI | Each of the 27 expected workflows has a run on the candidate commit. Attempt 1 of every run on that commit is green (section 5.6) |
| 2. fw-e2e | One run of the full fw-e2e job on the vortex-sim AWS account, on the candidate commit, is green ([chapter 4](04-tests.md)) |
| 3. Item tests | The tests that the item gates name are green |
| 4. Gate record | The gate record of the candidate commit has the verdict GREEN |
| 5. Owner | The owner approves the move |

Notes on part 2:

- The run must use the candidate head, built as it is, with no overlay.
- If fleet moved after the branch was made, merge fleet into the branch
  first. The gate run that counts is on that later head. A run on an older
  base proves only the change.
- The job gives its own verdict. Read `verdict.json` and `manifest.json` of
  the job ([chapter 4](04-tests.md)).
- [VORTEX.md](../../../VORTEX.md#keeping-fleet-stable) requires the fw-e2e
  run for a change to flight code. The gate record tool requires an AWS
  record for each gated head: with no AWS record, the verdict is RED.

A green gate is not a release. A gated head is not released and is not
certified ([section 2.8](02-branches-and-releases.md#a-merge-is-not-a-release)).

### The gate record tool

`Tools/scripts/vortex_fleet_gate.py` (item F-23) reads the facts of one
commit and writes the gate record, a JSON file with a verdict. It reads
each GitHub Actions run of the commit from the GitHub API, and the AWS
record of the fw-e2e operator. It is pure Python and builds nothing.

```bash
Tools/scripts/vortex_fleet_gate.py --sha <40 hex> --aws-record aws.json \
    --out record.json
Tools/scripts/vortex_fleet_gate.py --sha <40 hex> --github-only
Tools/scripts/vortex_fleet_gate.py --self-test
Tools/scripts/vortex_fleet_gate.py --help
```

| Option | Description |
|---|---|
| `--sha` | The gated commit: 40 hexadecimal characters in lower case |
| `--aws-record` | The JSON file of the fw-e2e operator with the facts of the AWS runs |
| `--github-only` | Make a record without the AWS part. The record is not complete (exit status 2). Do not use it together with `--aws-record` |
| `--previous-gate-sha` | The gated commit before this one. The record then lists the changed files. The local repository must have the two commits |
| `--out` | The path of the record to write |
| `--repo` | The GitHub repository. The default is Vortex-Autonomous-Systems/ardupilot |
| `--workflows-file` | The lists of workflows. The default is `Tools/scripts/vortex_gate_workflows.json` |
| `--self-test` | Run the rules on the fixture cases in `Tools/scripts/vortex_gate_fixtures`. It needs no network |

The token for the API comes from the environment variable GITHUB_TOKEN or
GH_TOKEN. Without a token, the calls are anonymous.

The tool also prints a summary: one line for each expected workflow, each
reason, each warning, and the verdict of each part.

#### The workflow lists

`Tools/scripts/vortex_gate_workflows.json` has two lists.

The list "expected" has the 27 gate workflows. Each one must have one run
or more on the gated commit, and attempt 1 of each run must have the
conclusion "success":

- colcon build/test, Cygwin Build, ESP32 Build, Macos Build, QURT Build;
- test ccache, test chibios, test dds, test Linux SBC, test replay, test
  scripting, test scripts;
- test blimp, test copter, test ap_periph, test plane, test rover, test
  sub, test tracker, test unit tests and sitl building;
- vortex companion flights, vortex docs check, vortex gtest sanitizers, vortex
  mutation check, vortex release image, vortex sim-only check, vortex static
  analysis.

Only "QURT Build" has `may_skip`: the conclusion "skipped" is also
permitted for it, because its one job starts only in the upstream
repository.

The workflows test copter, test plane, test rover and test dds also have a list
"jobs". Attempt 1 of each run must have each of these jobs with the conclusion
"success". A job that is absent or skipped makes the gate RED. The self test
compares the list with the matrix of the workflow file. When you add or remove a
test group, change the two files together.

The list "not_expected" has the seven other workflow files, each with a
reason. A run of one of them on the gated commit counts all the same: an
attempt 1 that is not green blocks. The one exception is the workflow
"vortex fleet gate" itself. Its workflow_dispatch runs do not count,
because such a run is in progress while the tool reads the runs.

A workflow file of the commit that is in neither list stops the tool with
exit status 4. Add each new workflow file to one of the two lists.

#### The AWS record

The operator of the fw-e2e runs (vortex-sim) gives the facts of the AWS
runs as a JSON file. `Tools/scripts/vortex_gate_aws_record.example.json` is
an example, and `--help` gives the schema. The file `manifest.json` of the
fw-e2e job has the keys "fork_commit", "phases", "sets" and "stalls" in the
form of one run of this record. The AWS rules:

1. The fork commit of each run is the gated commit.
2. The status of each run is "succeeded".
3. One run carries all the phases: companion and ppp.
4. Each phase exit code is 0. A value that is null or absent is a failure.
5. Each flight of each phase that a run carries is in "sets". Each one has
   passed equal to total, and total more than 0.
6. Each flight has a "stalls" value of 0. A value that is null or absent is
   a failure.
7. Each item test value is 0.
8. An airframe result is "pass".

The record can have a list of accepted failures. The tool gives a warning
for it and does not use it to change a verdict.

> **CAUTION:** This repository is public, and the gate record contains the
> AWS record. Do not put data that must stay private into the AWS record.
> The AWS record must contain no S3 URL, no bucket name and no account id.
> While a fix is open, the operator note must contain no detail of the
> fault (S-86).

#### Verdicts and exit status

The GitHub part is GREEN, RED or PENDING. The AWS part is GREEN, RED,
ABSENT (no AWS record) or NOT_EVALUATED (`--github-only`).

| Exit status | Overall verdict | When |
|---|---|---|
| 0 | GREEN | The GitHub part and the AWS part are GREEN, and the record has the SHA-256 of each release image file |
| 1 | RED | An attempt 1 is not green, or an expected workflow has no run on the commit, or the AWS part is RED or ABSENT, or a SHA-256 of the release image is absent or different |
| 2 | INCOMPLETE | `--github-only`, and the GitHub part is GREEN |
| 3 | PENDING | A run is not completed, and nothing is RED |
| 4 | None | A usage error, an API error, a workflow file in neither list, or an AWS record with an absent key |

An expected workflow with no run has the text "not run on this commit:
start it with workflow_dispatch".

The record has the verdict, the reasons, the warnings, each run with the
result of its attempt 1, and the AWS record with its SHA-256. For a green
run of "vortex release image", it names the run and its artifacts. The
workflow downloads the artifact, and the tool calculates the SHA-256 of each
image file (`--release-image-dir`). With no artifact, the AWS record must give
the values (`release_image_sha256`). The record always has
`"not_released": true`, with the reasons (S-74, S-27a, S-1, S-78).

#### The self test

`--self-test` runs the rules on 37 fixture cases and examines the workflow
lists against the workflow files of the checkout. It ends with this line
when all cases agree:

```text
self test: 37 cases, 0 difference(s)
```

The workflow "vortex docs check" runs the self test on each push
([chapter 6](06-docs-check.md)). You can run the self test and `--help` on
a developer PC, because they build nothing and need no network. The result
on a PC is not evidence (M-50).

### The workflow "vortex fleet gate"

The workflow file is `.github/workflows/vortex_gate.yml` (item F-23). It
starts only with workflow_dispatch. Its inputs are `sha`, `aws_record` (the
JSON text of the AWS record), `previous_gate_sha` and `github_only`. It
does these steps:

1. It refuses a branch that is not a fleet branch, and it examines the
   inputs.
2. It runs the self test of the gate record tool. A failure stops the job.
3. It runs the tool and keeps the record as the artifact
   `vortex-gate-record-<sha10>` for 90 days.
4. It posts a commit status on the gated commit, with the context
   `vortex fleet gate`.
5. For a GREEN or a RED verdict, it commits the record as `<sha>.json` to
   the branch `gate-records`.
6. The job fails when the verdict is RED.

| Verdict | Commit status |
|---|---|
| GREEN | success |
| RED | failure |
| PENDING, or a record that is not complete | pending |
| The tool gave no verdict | error |

The branch `gate-records` is an orphan branch: it has no common history
with the code. It has one file for each gated commit and a README. It has
no workflow file, and its name does not start with "vortex/". Thus a new
record starts no CI workflow.

Start the workflow on a fleet branch (`vortex/fleet-4.7`, or a name that
ends with `-rc`). The job refuses each other branch, because the tool comes
from the branch that you select, not from the gated commit.

CAUTION: The refusal stops a mistake, not an attack. The branch rules and
the status source of the GitHub settings are necessary for more.

```bash
gh workflow run vortex_gate.yml -R Vortex-Autonomous-Systems/ardupilot \
    --ref vortex/fleet-4.7 -f sha=<40 hex> -f aws_record="$(cat aws.json)"
```

GitHub can start a workflow_dispatch workflow only when its file is on the
default branch. Step 1 put the file there. Owner ruling S-83 makes
`vortex fleet gate` a required status check on `vortex/fleet-4.7`. The owner
planned that setting after step 1. This book does not give its state.

### How to make the gate of a candidate

> **CAUTION:** Do not push a second commit to the candidate branch while
> runs are active. Each gate workflow has `cancel-in-progress` for its
> branch. A new push cancels the active runs of the commit before it. A
> cancelled attempt 1 is red for ever.

1. Push the candidate branch one time. Its head is the candidate commit.
2. Wait until all the runs that the push started are completed.
3. Run the tool with `--github-only`. It lists each expected workflow that
   has no run on the commit.

> **CAUTION:** Never start a workflow by hand while a push run of the same
> workflow is active on that branch. The manual start cancels the push
> run, and a cancelled attempt 1 is red for ever. First wait for all the
> push runs to end. Then start only the workflows that did not start.

4. Start each workflow that did not start, with workflow_dispatch on the
   candidate branch:

```bash
gh workflow run <workflow file> -R Vortex-Autonomous-Systems/ardupilot \
    --ref vortex/<candidate branch>
```

5. Ask the vortex-sim session for the fw-e2e run, the item tests and the
   airframe job on the candidate commit. The operator gives the AWS record.
6. When all runs are completed, run the tool with `--aws-record` and
   `--out`. The verdict must be GREEN.
7. Get the approval of the owner. Then move fleet (section 5.8).
8. The push to fleet starts more runs on the same commit. Until they are
   completed, the gate of the head is pending. Wait until they are
   completed. Then make the record again. Only this record is final.
9. If a run after the move is red, the gate of that head is not met. Tell
   the coordination session. A red result opens an item and blocks the
   next gate.

> **CAUTION:** A scheduled run on the head of the default branch counts.
> The workflows "test coverage" and "test environment setup" start on a
> schedule. If such a run is on the gated commit, its attempt 1 must be
> green.

## 5.8 Merge and push

Each item merges into the candidate branch with a merge commit. The
candidate branch starts from the fleet head. The gate runs on the candidate
head (section 5.7).

```bash
git switch vortex/<candidate branch>
git merge --no-ff vortex/<topic>
```

The merge commit message states what the item adds and its evidence. Use
the F-9 merge as a model (`git log -1 e6b86ec658`): what the item adds, the
contract version, where the gate ran, and the owner's approval with its
date.

When the gate record is GREEN and the owner approves, fleet takes the
candidate head with a fast-forward. Thus the fleet tree is the tree that
the gate tested. Never rebase, squash or force-push fleet.

```bash
git switch vortex/fleet-4.7
git pull --ff-only origin vortex/fleet-4.7
git merge --ff-only vortex/<candidate branch>
```

Then push to both remotes and make sure they agree:

```bash
git push origin vortex/fleet-4.7
git push gitlab vortex/fleet-4.7
git ls-remote origin refs/heads/vortex/fleet-4.7
git ls-remote gitlab refs/heads/vortex/fleet-4.7
```

After the merge:

1. Wait for the runs that the fleet push started on the commit. Then make
   the gate record again (section 5.7). The gate record is final only
   then.
2. Tag each commit that is evidence with `archive/<topic>`, if its history
   matters. Push the tag to both remotes.
3. Delete the topic branch on both remotes.
4. Tell the vortex-sim session the new fleet head. It pins the head in its
   stack lock.

## 5.9 Work by background agents

A background agent that changes code has these limits:

- It works in a local clone with no remotes.
- It does not push and does not send messages.
- The main session reviews the work, pushes it and merges it.

After each agent, the main session runs `git ls-remote` on both remotes. It
checks all `vortex/*` branches before any other action. This found one case
where an agent pushed a head (F-14 `7425cc053e`); the head was kept, with
no force push.

## 5.10 Checklist

1. The item is approved, and you know its gate.
2. The branch starts from the current fleet head.
3. Each flight code change has its own test.
4. The commit messages follow 5.4 and are in STE.
5. The documents are updated, and the docs check passes.
6. Each expected workflow has a run on the candidate commit, and attempt 1
   of every run on that commit is green.
7. The fw-e2e run on the candidate commit is green.
8. The item tests are green.
9. The gate record of the candidate commit is GREEN.
10. The owner approved the move.
11. The merge commits state the evidence.
12. Both remotes show the same fleet commit.
13. The gate record is made again after the runs of the fleet push. Only
    that record is final, and it is GREEN.
14. The archive tag exists where necessary, and the topic branch is deleted.
