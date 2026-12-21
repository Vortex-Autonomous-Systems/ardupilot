#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Write manifest.json and verdict.json of one fw-e2e job (Vortex F-23).

Owner rulings S-78 and S-87: the result of a gate run must not depend on a
person who reads files. fw_e2e_job.sh calls this script at the end of the
job. The script reads the files that the phases wrote in the results
directory. It uses the standard library only and starts no flight.

    python3 fw_e2e_verdict.py --results /results --ardupilot /ws/src/ardupilot \\
        --phases "companion ppp vdca" --flights "companion=copter rover" ...

manifest.json gives the facts of the job:

  fork_commit, fork_dirty   git rev-parse HEAD, and true if a tracked file
                            is different from that commit
  started, finished         UTC
  phases_asked              the phases in PHASES
  flights                   the flights that each asked phase must fly
  phases                    phase -> exit code, or null if there is none
  sets                      flight -> {"passed": n, "total": n}
  stalls                    flight -> byte count of stalls.log, or null
  tools                     python, ROS distro and other cheap facts

"fork_commit", "phases", "sets" and "stalls" have the form of one run in the
AWS record of Tools/scripts/vortex_fleet_gate.py.

verdict.json gives "pass" (true or false) and the list of reasons. The rules
are the same as the AWS rules of Tools/scripts/vortex_fleet_gate.py (and
vortex-sim eb53231). Keep them the same:

 - Each asked phase has the exit code 0. No exit code is a failure.
 - Each flight of each asked phase has a result with passed equal to total,
   and total more than 0.
 - The stalls.log of each such flight exists and is empty. A stall voids
   the timing of the flight.
 - The fork tree is the commit as it is: git names the commit, and no
   tracked file is different from it (this rule is of this job only).

Exit status: 0 if "pass" is true, 1 if not.
"""

import argparse
import datetime
import json
import os
import platform
import subprocess
import sys


def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def git(ardupilot, *args):
    """Return the output of a git command, or None if the command fails."""
    try:
        result = subprocess.run(
            ("git", "-C", ardupilot) + args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, universal_newlines=True
        )
    except OSError:
        return None
    return result.stdout.strip() if result.returncode == 0 else None


def read_exit_code(results, phase):
    """The exit code of a phase, or None if the file is absent or is not a number."""
    try:
        with open(os.path.join(results, f"{phase}.exit_code")) as fh:
            return int(fh.read().strip())
    except (OSError, ValueError):
        return None


def read_sets(results, phase):
    """flight -> {"passed", "total"} from the results.json of a phase. Empty if there is no file."""
    try:
        with open(os.path.join(results, phase, "results.json")) as fh:
            data = json.load(fh)
        return {name: {"passed": entry["passed"], "total": entry["total"]} for name, entry in data.items()}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {}


def stalls_size(results, phase, flight):
    """The byte count of the stalls.log of a flight, or None if the file is absent."""
    try:
        return os.path.getsize(os.path.join(results, phase, flight, "stalls.log"))
    except OSError:
        return None


def is_int(value):
    return isinstance(value, int) and not isinstance(value, bool)


def make(results, ardupilot, phases_asked, flights, started):
    """Return (manifest, verdict)."""
    commit = git(ardupilot, "rev-parse", "HEAD")
    changes = git(ardupilot, "status", "--porcelain", "--untracked-files=no")
    manifest = {
        "schema_version": 1,
        "fork_commit": commit,
        "fork_dirty": None if changes is None else changes != "",
        "started": started,
        "finished": utc_now(),
        "phases_asked": phases_asked,
        "flights": {phase: flights.get(phase, []) for phase in phases_asked},
        "phases": {},
        "sets": {},
        "stalls": {},
        "tools": {
            "python": platform.python_version(),
            "ros_distro": os.environ.get("ROS_DISTRO"),
            "ros_version": os.environ.get("ROS_VERSION"),
            "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION"),
            "kernel": platform.release(),
            "machine": platform.machine(),
        },
    }
    reasons = []
    warnings = []
    if not phases_asked:
        reasons.append("no phase was asked")
    for phase in phases_asked:
        code = read_exit_code(results, phase)
        manifest["phases"][phase] = code
        if code is None:
            reasons.append(f"phase {phase} has no exit code")
        elif code != 0:
            reasons.append(f"phase {phase} has the exit code {code}")
        sets = read_sets(results, phase)
        expected = flights.get(phase, [])
        if not expected:
            reasons.append(f"phase {phase} has no list of flights")
        for flight in expected:
            if flight not in sets:
                reasons.append(f"the flight {flight} of phase {phase} has no result")
        for flight in sorted(set(expected) | set(sets)):
            if flight in sets:
                manifest["sets"][flight] = sets[flight]
                passed, total = sets[flight]["passed"], sets[flight]["total"]
                if not is_int(passed) or not is_int(total) or total <= 0 or passed != total:
                    reasons.append(f"the flight {flight} has {passed}/{total} passed, not n/n with n > 0")
            size = stalls_size(results, phase, flight)
            manifest["stalls"][flight] = size
            if size is None:
                reasons.append(f"the flight {flight} has no stalls.log")
            elif size != 0:
                reasons.append(f"the stalls.log of the flight {flight} has {size} bytes; a stall voids the timing")
    # The flights must come from the commit as it is. A result from a tree
    # with a changed tracked file, or from a tree that git cannot name, is
    # not a result of fork_commit, so it fails the verdict.
    if commit is None:
        reasons.append("git gave no fork commit")
    if manifest["fork_dirty"] is None:
        reasons.append("git gave no answer on the state of the fork tree")
    elif manifest["fork_dirty"]:
        reasons.append("the fork tree is not the commit as it is: a tracked file is different")
    verdict = {
        "schema_version": 1,
        "pass": not reasons,
        "reasons": reasons,
        "warnings": warnings,
        "fork_commit": commit,
        "finished": manifest["finished"],
    }
    return manifest, verdict


def write_json(path, data):
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(json.dumps(data, indent=2, sort_keys=True) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--results", required=True, help="the results directory of the job")
    parser.add_argument("--ardupilot", required=True, help="the ardupilot source directory (a git work tree)")
    parser.add_argument("--phases", required=True, help="the phases that the job was asked to run, with spaces between")
    parser.add_argument(
        "--flights",
        action="append",
        default=[],
        metavar="PHASE=FLIGHT FLIGHT ...",
        help="the flights that a phase must fly; give it one time for each phase",
    )
    parser.add_argument("--started", help="the start time of the job (UTC)")
    args = parser.parse_args()

    flights = {}
    for item in args.flights:
        phase, separator, names = item.partition("=")
        if not separator or not phase.strip():
            parser.error(f"--flights needs PHASE=FLIGHT ..., not '{item}'")
        flights[phase.strip()] = names.split()

    manifest, verdict = make(args.results, args.ardupilot, args.phases.split(), flights, args.started)
    write_json(os.path.join(args.results, "manifest.json"), manifest)
    write_json(os.path.join(args.results, "verdict.json"), verdict)

    print("=== verdict: " + ("PASS" if verdict["pass"] else "FAIL"))
    for reason in verdict["reasons"]:
        print(f"  reason: {reason}")
    for warning in verdict["warnings"]:
        print(f"  warning: {warning}")
    return 0 if verdict["pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
