#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Vortex: check the security rules of the GitHub workflows.

  1. Each workflow has "permissions" at its top level. A workflow that is
     not in WRITERS gives no write permission there.
  2. In the Vortex workflows (vortex_*.yml), each action has the full commit
     SHA, with the version in a comment. A tag can move, a commit cannot.
  3. In each workflow, an action that is not from GitHub (actions/) has the
     full commit SHA too.

    Tools/scripts/vortex_check_workflows.py

Exit status 0: the rules are obeyed. 1: a difference.
"""

import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
FOLDER = os.path.join(ROOT, ".github", "workflows")

# the workflows that write with the token, with the reason
WRITERS = {
    "vortex_gate.yml": "it adds the gate record to a branch and posts the commit status",
}
USES = re.compile(r"^\s*(?:-\s+)?uses:\s*(\S+)\s*(#.*)?$")
PINNED = re.compile(r"^[\w.-]+/[\w./-]+@[0-9a-f]{40}$")


def check(name, text):
    problems = []
    block = re.search(r"^permissions:(.*)\n((?:[ \t]+.*\n|[ \t]*\n)*)", text, re.M)
    if block is None:
        problems.append(f"{name}: no 'permissions' at the top level")
    elif "write" in re.sub(r"#.*", "", block.group(0)) and name not in WRITERS:
        problems.append(f"{name}: a write permission at the top level. Give it to the job that needs it")
    for number, line in enumerate(text.splitlines(), 1):
        match = USES.match(line)
        if not match or match.group(1).startswith("./"):
            continue
        action, comment = match.group(1), match.group(2)
        if action.startswith("actions/") and not name.startswith("vortex_"):
            continue
        if not PINNED.match(action):
            problems.append(f"{name}:{number}: {action} has no full commit SHA")
        elif not re.match(r"#\s*v\d", comment or ""):
            problems.append(f"{name}:{number}: {action} has no version comment")
    return problems


def self_test():
    sha = "0" * 40
    top = "permissions:\n  contents: read\n\njobs:\n"
    cases = [
        ("vortex_a.yml", f"{top}  - uses: actions/checkout@{sha}  # v6.1.0\n", 0),
        ("vortex_a.yml", f"{top}  - uses: actions/checkout@v6\n", 1),
        ("vortex_a.yml", f"{top}  - uses: actions/checkout@{sha}\n", 1),
        ("other.yml", f"{top}  - uses: actions/checkout@v6\n", 0),
        ("other.yml", f"{top}    uses: someone/action@master\n", 1),
        ("other.yml", "jobs:\n", 1),
        ("other.yml", "permissions: write-all\njobs:\n", 1),
        ("other.yml", "permissions:\n  contents: write\njobs:\n", 1),
    ]
    return [case for case in cases if len(check(case[0], case[1])) != case[2]]


def main():
    bad = self_test()
    if bad:
        print(f"ERROR: the self test failed: {bad}")
        return 1
    problems = []
    names = sorted(name for name in os.listdir(FOLDER) if name.endswith((".yml", ".yaml")))
    for name in names:
        with open(os.path.join(FOLDER, name), encoding="utf-8") as fh:
            problems += check(name, fh.read())
    for problem in problems:
        print(f"ERROR: {problem}")
    print(f"{len(names)} workflows, {len(problems)} problem(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
