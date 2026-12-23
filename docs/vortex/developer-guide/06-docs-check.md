# 6. The docs check

[Back to the contents](README.md)

The script `Tools/scripts/vortex_check_docs.py` compares the Vortex
documents with the code. The workflow `vortex docs check`
(`.github/workflows/vortex_docs.yml`) runs it on each push to a `vortex/**`
branch, on each pull request, and on request. A failure blocks the merge,
as any CI failure does.

CI runs the check. Write each page so that it passes, and let CI prove it.
The check starts the parameter documentation generator three times, so it
takes some time.

Since F-23 the workflow has a second job, "gate tool self test". It runs
`Tools/scripts/vortex_fleet_gate.py --self-test`, a syntax check of the
fw-e2e verdict script and the self test of the report of the companion
flights. It does not change the docs check
([chapter 5](05-change-workflow.md)).

## 6.1 Which documents it reads

- The fixed list `DOCS` in the script: `README.md`, `VORTEX.md`,
  `libraries/AP_DDS/COMPANION_CONTROL.md`, `libraries/AP_BuildIdentity/README.md`,
  `libraries/AP_Scripting/applets/vortex_cloud_arm_auth.md`,
  `Tools/ros2/companion_setup/README.md`,
  `Tools/ros2/companion_setup/radio_signing_bench.md` and
  `Tools/ros2/companion_control_tests/README.md`.
- Every `.md` file under `docs/vortex`, in all folders (`book_pages()`).

A file in `DOCS` that does not exist is a problem too.

## 6.2 What it checks

Before the checks, the script blanks every fenced code block (text between
two lines of three backticks). It keeps the line numbers. So nothing in a
fenced code block is checked.

Then it checks two kinds of text in each document.

### Links

For each Markdown link with a target:

| Target | Check |
|---|---|
| `http://...`, `https://...`, `mailto:` | None |
| A relative path | The file or folder must exist, relative to the folder of the document. It must stay inside the repository |
| A path with an anchor (`file.md#heading`) | The file must exist, and the heading must exist in that file |
| An anchor only (`#heading`) | The heading must exist in the same document |

The anchor of a heading is made like GitHub makes it: lower case, every
character removed that is not a letter, a digit, "_", "-" or a space, and
each space replaced by "-". Headings in fenced code blocks do not count.

### Words in backticks

For each text between two single backticks on one line, in this order:

| The text | Check |
|---|---|
| Starts with "/ap/" | It must be a DDS topic or service name in `libraries/AP_DDS`. The text `/ap/` alone (the namespace) passes |
| Matches "Vortex" + an upper-case letter + word characters | It must be an autotest: a line `def <name>(self` in a `.py` file in `Tools/autotest` |
| A path (word characters, ".", "-", with at least one "/") whose first part is a top-level folder or file of the repository | It must exist, relative to the document's folder or to the repository root |
| Looks like a parameter | It must be a parameter of Copter, Plane or Rover, or of a Lua applet |

"Looks like a parameter" means all of these:

- upper-case letters, digits and "_" only, with at least one "_" (a
  lower-case "n" for an index is permitted, as in `MAVn_OPTIONS`);
- the first part (before the first "_", without an index) is the prefix of
  a known parameter;
- it is not in the exception list.

The exception list in the script has the prefixes MAV_CMD_, MAV_COMP_ID,
MAV_RESULT_, MAV_SEVERITY_, MAV_FRAME_, MAV_MODE_, MAV_TYPE_, MAV_STATE_,
MAV_PROTOCOL_, MAVLINK_, AP_, HAL_, GIT_ and RC_CHANNELS. It also has some
message names (for example COMMAND_ACK, STATUSTEXT, HEARTBEAT, VBLD).

A lower-case "n" before "_" or at the end is an index. So `SERIALn_PROTOCOL`
matches SERIAL1_PROTOCOL, and `NET_Pn` matches the group NET_P1. A text
that names a group (the parameter name without its last part) also passes.

The parameter list comes from `Tools/autotest/param_metadata/param_parse.py`
for ArduCopter, ArduPlane and Rover. That script reads the `@Param`
comments, also those of the Lua applets in
`libraries/AP_Scripting/applets` and `libraries/AP_Scripting/drivers`. If
it finds fewer than 1000 parameters, the check stops with status 2.

## 6.3 Output and exit status

Each problem is printed as `file:line: message`, then a count:

```text
docs/vortex/developer-guide/example.md:12: parameter ARMING_CHECK does not exist
docs/vortex/developer-guide/example.md:20: autotest VortexNoSuchTest is not defined in Tools/autotest
docs/vortex/developer-guide/example.md:31: no heading #no-such-heading in 01-orientation.md
42 documents checked, 3 problems
```

| Exit status | Description |
|---|---|
| 0 | Every document agrees with the code |
| 1 | At least one problem |
| 2 | The check could not run (for example `param_parse.py` failed) |

The workflow installs `lxml` for `param_parse.py`, on Python 3.10.

## 6.4 How to write a page that passes

1. Put each parameter, path, DDS topic and autotest name in backticks only
   if it exists in the tree of your branch.
2. Put a name that does not exist in this tree in plain text or in a fenced
   code block. Examples: a test on another branch that is not merged, a
   parameter of a Lua script on the SD card, a removed parameter, a path in
   another repository.
3. Write a link to a repository file as a relative path from the page. From
   a page in `docs/vortex/developer-guide`, the repository root is
   `../../../`.
4. Link to a heading only if it exists. Do not change a heading that other
   pages link to without a change to those links.
5. Write a placeholder path with angle brackets, for example
   `vortex/<topic>`. A text with "<" is not a path, a parameter or a test
   name for the check.
6. Put examples of wrong names in a fenced code block, as in 6.3.

### Traps

| Trap | Why it fails | What to do |
|---|---|---|
| A test name from a branch that is not merged, in backticks | The test is not defined in this tree | Plain text |
| A removed parameter, for example the 4.6 ARMING_CHECK, in backticks | It is not in the parameter list of 4.7 | Plain text, or the new name `ARMING_SKIPCHK` |
| A C macro whose first part is a parameter prefix, in backticks | It looks like a parameter. Example: LAND_DETECTOR_MAYBE_TRIGGER_SEC (prefix LAND) | Plain text, or a fenced code block |
| A SITL device name, for example SIM_JEDEC_MX25L3206E, in backticks | SIM is a parameter prefix | Plain text |
| A path to a build output, for example under `build/` | Not checked, because `build` is not in the repository. A path under an existing folder is checked | Make sure the path exists, or use plain text |
| A path to a file in another repository with the same first folder name | The first folder is a top-level folder here, so the path must exist here | Plain text |
| An anchor with a number in the heading | The number stays in the anchor: "## 6.2 What it checks" becomes "62-what-it-checks" | Copy the anchor rule exactly |

## 6.5 Change the check

Obey these rules when you change the check:

- Keep the exit status meanings.
- Keep the check of the books in `docs/vortex` (commit `f70ddc5172`).
- Add a word to the exception list only when it is not a parameter and a
  document needs it in backticks.
- Describe each change in this chapter.
