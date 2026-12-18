# 5. How to make a change, from start to merge

[Back to the contents](README.md)

This chapter gives the procedure for one change to the fleet firmware. The
rules come from [VORTEX.md](../../../VORTEX.md#keeping-fleet-stable), the
owner's process decisions and the coordination log of vortex-sim.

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

- The result of the first CI attempt on a head is the result for that head.
- A flaky result is a failure.
- Do not run a job again to obtain a pass.
- After a fix, the first attempt on the new head counts.

A first-attempt failure that is on the accepted list of known upstream
failures, with the same error text, does not block the merge
([chapter 4](04-tests.md)). Any other failure blocks it.

When a head changes only some paths, the path filters start only some
workflows. The coordination session accepted one such case for F-14: the
gate used the workflows on the new head, plus the other workflows on the
head before it. The gate of fleet `9e8e22ea3a` used the same rule
([chapter 8](08-open-work.md)). Ask the coordination session before you use
this.

## 5.7 The merge gate

A topic merges into fleet only when all four parts are true:

| Part | Requirement |
|---|---|
| 1. GitHub CI | Green on the first attempt of the head |
| 2. fw-e2e | For flight code: the full fw-e2e run on the vortex-sim AWS account is green ([chapter 4](04-tests.md)) |
| 3. Item tests | The tests that the item gate names are green |
| 4. Owner | The owner approves the merge |

Notes on part 2:

- The run must use the merge head, built as it is, with no overlay.
- If fleet moved after the branch was made, merge fleet into the topic
  branch first. The gate run that counts is on that later head. A run on an
  older base proves only the change.
- Every `stalls.log` must be empty. Read each `<phase>.exit_code` file.

## 5.8 Merge and push

Merge with a merge commit, or with a fast-forward when fleet has not moved.
Never rebase, squash or force-push fleet.

```bash
git switch vortex/fleet-4.7
git pull --ff-only origin vortex/fleet-4.7
git merge --no-ff vortex/<topic>     # or: git merge --ff-only vortex/<topic>
```

The merge commit message states the evidence. Use the F-9 merge as a model
(`git log -1 e6b86ec658`): what the item adds, the contract version, where
the gate ran, and the owner's approval with its date.

Then push to both remotes and make sure they agree:

```bash
git push origin vortex/fleet-4.7
git push gitlab vortex/fleet-4.7
git ls-remote origin refs/heads/vortex/fleet-4.7
git ls-remote gitlab refs/heads/vortex/fleet-4.7
```

After the merge:

1. Tag each commit that is evidence with `archive/<topic>`, if its history
   matters. Push the tag to both remotes.
2. Delete the topic branch on both remotes.
3. Tell the vortex-sim session the new fleet head. It pins the head in its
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
6. CI is green on the first attempt of the head.
7. The fw-e2e run on the merge head is green (flight code).
8. The item tests are green.
9. The owner approved the merge.
10. The merge commit states the evidence.
11. Both remotes show the same fleet commit.
12. The archive tag exists where necessary, and the topic branch is deleted.
