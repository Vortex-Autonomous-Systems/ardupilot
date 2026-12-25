#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Report the results of the companion flights in a GitHub job.

The workflow "vortex companion flights" uses this script two times:

    python3 flight_report.py --results /tmp/results --flights "rover rover_serial"
    python3 flight_report.py --results downloads --all

The first form is for one flight job. The second form reads the results of
all the flight jobs, and expects each flight of the release gate
(AWS_PHASE_SETS of Tools/scripts/vortex_fleet_gate.py). Thus a flight that
is not in the workflow is a failure, not a flight that nobody sees.

The script reads the results.json files of run.py. If a time-out stopped
run.py, it reads the results_<flight>.json files of the flights that ended.
It writes each result that is not PASS as an error line with the name and the
text, and a table for the summary of the job.

It also compares the clock of the vehicle with the clock of the runner
(flight.csv has the two). The simulator runs in real time. If it was slower,
a time limit can fail because of the runner. This gives a warning. It
changes no result.

    python3 flight_report.py --self-test

The script uses the standard library only and starts no flight.

Exit status: 0 if each expected flight has a result and each result is PASS,
1 if not.
"""

import argparse
import csv
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "..", "..", "..", "scripts")

# Below this ratio of the two clocks in 5 s the report gives a warning. The
# scenario published_topic_rates is the first one that fails on a slow
# simulator: it needs 8 Hz of 9.6 Hz, a ratio of 0.83
SLOW_RATIO = 0.9
WINDOW_S = 5.0


def gate_flights():
    """Each flight of the release gate, in the sequence of the phases."""
    sys.path.insert(0, SCRIPTS)
    from vortex_fleet_gate import AWS_PHASE_SETS

    return [flight for flights in AWS_PHASE_SETS.values() for flight in flights]


def result_files(names):
    """The result files of one directory: results.json, or else the file of each flight that ended."""
    if "results.json" in names:
        return ["results.json"]
    return sorted(name for name in names if name.startswith("results_") and name.endswith(".json"))


def read_results(root):
    """Return (flight -> entry, flight -> directory of its logs, problems)."""
    flights, folders, problems = {}, {}, []
    for folder, _, names in sorted(os.walk(root)):
        for name in result_files(names):
            path = os.path.join(folder, name)
            try:
                with open(path, encoding="utf-8") as fh:
                    data = json.load(fh)
                for flight, entry in data.items():
                    if flight in flights:
                        problems.append(f"{flight}: more than one result ({path})")
                        continue
                    results = [(r["scenario"], r["outcome"], r["note"]) for r in entry["results"]]
                    flights[flight] = {"passed": entry["passed"], "total": entry["total"], "results": results}
                    flights[flight]["seconds"] = entry.get("seconds")
                    folders[flight] = os.path.join(folder, flight)
            except (OSError, ValueError, KeyError, TypeError, AttributeError) as error:
                problems.append(f"{path}: not a result file ({type(error).__name__}: {error})")
    return flights, folders, problems


def clock_ratio(rows):
    """The clock of the vehicle compared with the clock of the runner.

    rows: (runner s, vehicle s). Returns (ratio of the flight, smallest
    ratio in WINDOW_S), or None if there is not sufficient data."""
    if len(rows) < 2 or rows[-1][0] - rows[0][0] < WINDOW_S:
        return None
    slowest = None
    first = 0
    for runner, vehicle in rows:
        # the shortest window of WINDOW_S or more that ends at this row
        while runner - rows[first + 1][0] >= WINDOW_S:
            first += 1
        if runner - rows[first][0] >= WINDOW_S:
            ratio = (vehicle - rows[first][1]) / (runner - rows[first][0])
            slowest = ratio if slowest is None else min(slowest, ratio)
    return (rows[-1][1] - rows[0][1]) / (rows[-1][0] - rows[0][0]), slowest


def until_restart(rows):
    """The rows before the vehicle clock goes back."""
    for index in range(1, len(rows)):
        if rows[index][1] < rows[index - 1][1]:
            return rows[:index]
    return rows


def read_clocks(folder):
    """The (runner s, vehicle s) rows of a flight.csv. Empty if there is no such file. A scenario can restart the
    autopilot: the rows end there, because the vehicle clock starts again."""
    try:
        with open(os.path.join(folder, "flight.csv"), encoding="utf-8", newline="") as fh:
            return until_restart([(float(row["t"]), float(row["boot_ms"]) / 1000.0) for row in csv.DictReader(fh)])
    except (OSError, ValueError, KeyError, TypeError):
        return []


def one_line(text):
    return " ".join(str(text).split())


def workflow_command(kind, text):
    """An error or a warning line of GitHub. A percent sign needs an escape."""
    return f"::{kind}::{one_line(text).replace('%', '%25')}"


def report(root, expected):
    """Return (lines for the log, lines for the summary, True if all is correct)."""
    flights, folders, problems = read_results(root)
    log, failed = [], []
    table = ["| Flight | Passed | Time | Vehicle clock / runner clock (slowest 5 s) |", "|---|---|---|---|"]
    passed_sum = total_sum = 0
    for flight in expected + sorted(set(flights) - set(expected)):
        if flight not in flights:
            problems.append(f"{flight}: the flight has no result")
            table.append(f"| {flight} | no result | | |")
            continue
        entry = flights[flight]
        passed = sum(1 for _, outcome, _ in entry["results"] if outcome == "PASS")
        total = len(entry["results"])
        if total == 0 or (entry["passed"], entry["total"]) != (passed, total):
            problems.append(f"{flight}: the file gives {entry['passed']}/{entry['total']}, its list has {passed}/{total}")
        passed_sum += passed
        total_sum += total
        failed += [(flight, name, outcome, note) for name, outcome, note in entry["results"] if outcome != "PASS"]
        clocks = clock_ratio(read_clocks(folders[flight]))
        clock_text = "no data" if clocks is None else f"{clocks[0]:.3f} ({clocks[1]:.2f})"
        seconds = "" if entry["seconds"] is None else f"{entry['seconds']:.0f} s"
        table.append(f"| {flight} | {passed}/{total} | {seconds} | {clock_text} |")
        log.append(f"{flight}: {passed}/{total} passed, {seconds}, vehicle clock / runner clock {clock_text}")
        if clocks is not None and clocks[1] < SLOW_RATIO:
            text = f"{flight}: the simulator ran at {clocks[1]:.2f} of real time in 5 s. "
            text += "A failed time limit in this flight can come from the runner"
            log.append(workflow_command("warning", text))
    log += [workflow_command("error", f"{flight}/{name}: {outcome}: {note}") for flight, name, outcome, note in failed]
    log += [workflow_command("error", problem) for problem in problems]
    log.append(f"=== {passed_sum}/{total_sum} results passed, {len(failed)} not passed, {len(problems)} problem(s)")
    summary = [f"{passed_sum}/{total_sum} results passed", ""] + table
    if failed or problems:
        summary += ["", "| Not passed | Result | Text |", "|---|---|---|"]
        for flight, name, outcome, note in failed:
            summary.append(f"| {flight}/{name} | {outcome} | {one_line(note).replace('|', '/')} |")
        summary += [f"| | PROBLEM | {one_line(problem).replace('|', '/')} |" for problem in problems]
    return log, summary, not failed and not problems and total_sum > 0


def self_test():
    """Return the list of the faults that the test found."""
    faults = []

    def expect(what, value, wanted):
        if value != wanted:
            faults.append(f"{what}: {value!r}, expected {wanted!r}")

    def write(folder, name, flights):
        os.makedirs(folder, exist_ok=True)
        data = {}
        for flight, outcomes in flights.items():
            results = [{"scenario": f"s{i}", "outcome": o, "note": "5 % off"} for i, o in enumerate(outcomes)]
            data[flight] = {"passed": outcomes.count("PASS"), "total": len(outcomes), "seconds": 1.0, "results": results}
        with open(os.path.join(folder, name), "w", encoding="utf-8") as fh:
            json.dump(data, fh)

    with tempfile.TemporaryDirectory() as root:
        expect("no result", report(root, ["rover"])[2], False)
        write(os.path.join(root, "a", "companion"), "results.json", {"rover": ["PASS", "PASS"]})
        # the file of one flight does not count twice when results.json is there
        write(os.path.join(root, "a", "companion"), "results_rover.json", {"rover": ["PASS", "PASS"]})
        expect("all passed", report(root, ["rover"])[2], True)
        expect("a flight with no result", report(root, ["rover", "copter"])[2], False)
        write(os.path.join(root, "b", "companion"), "results_copter.json", {"copter": ["PASS", "FAIL", "MISSING"]})
        log, summary, good = report(root, ["rover", "copter"])
        expect("a failed result", good, False)
        expect("the line of a failed result", "::error::copter/s1: FAIL: 5 %25 off" in log, True)
        expect("the line of a missing result", "::error::copter/s2: MISSING: 5 %25 off" in log, True)
        expect("the sum", summary[0], "3/5 results passed")
        write(os.path.join(root, "c", "companion"), "results.json", {"rover": ["PASS"]})
        expect("two results for one flight", any("more than one" in line for line in report(root, ["rover"])[0]), True)
    with tempfile.TemporaryDirectory() as root:
        write(root, "results.json", {"rover": []})
        expect("a flight with an empty list", report(root, ["rover"])[2], False)
        with open(os.path.join(root, "results.json"), "w", encoding="utf-8") as fh:
            fh.write("{")
        expect("a file that is not JSON", report(root, ["rover"])[2], False)

    # 20 s at 10 Hz in real time, then 10 s with the vehicle at half the speed
    rows = [(i / 10, i / 10) for i in range(201)]
    expect("real time", [round(value, 3) for value in clock_ratio(rows)], [1.0, 1.0])
    rows += [(20 + i / 10, 20 + i / 20) for i in range(1, 101)]
    expect("half the speed", [round(value, 3) for value in clock_ratio(rows)], [0.833, 0.5])
    expect("a short flight", clock_ratio(rows[:10]), None)
    expect("a restart of the autopilot", until_restart([(1, 5.0), (2, 6.0), (30, 1.0), (31, 2.0)]), [(1, 5.0), (2, 6.0)])
    expect("no restart", until_restart([(1, 5.0), (2, 6.0)]), [(1, 5.0), (2, 6.0)])
    expect("the flights of the gate", "copter_ppp" in gate_flights() and "copter" in gate_flights(), True)

    # the check of the EKF parameters at the start of each flight (harness.py)
    sys.path.insert(0, os.path.join(HERE, ".."))
    from ekf_values import ekf_line, ekf_problems

    # the vehicle sends each value as a float
    correct = {"AHRS_EKF_TYPE": 3.0, "EK2_ENABLE": 0.0, "EK3_ENABLE": 1.0}
    expect("the correct EKF", ekf_problems(correct), [])
    expect("the line of the EKF", ekf_line(correct), "EKF: AHRS_EKF_TYPE 3, EK2_ENABLE 0, EK3_ENABLE 1")
    for name, value, text in (
        ("AHRS_EKF_TYPE", 2.0, "AHRS_EKF_TYPE is 2, expected 3"),
        ("EK2_ENABLE", 1.0, "EK2_ENABLE is 1, expected 0"),
        ("EK3_ENABLE", 0.0, "EK3_ENABLE is 0, expected 1"),
        ("EK2_ENABLE", None, "EK2_ENABLE has no value, expected 0"),
    ):
        expect(f"{name} {value}", ekf_problems(dict(correct, **{name: value})), [text])
        absent = {key: number for key, number in correct.items() if key != name}
        expect(f"no {name}", len(ekf_problems(absent)), 1)
    expect("no EKF value", len(ekf_problems({})), 3)
    return faults


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--results", help="the directory that has the result files")
    parser.add_argument("--flights", help="the expected flights, with spaces between")
    parser.add_argument("--all", action="store_true", help="expect each flight of the release gate")
    parser.add_argument("--self-test", action="store_true", help="test this script")
    args = parser.parse_args()
    if args.self_test:
        faults = self_test()
        for fault in faults:
            print(f"ERROR: {fault}")
        print(f"self test: {len(faults)} fault(s)")
        return 1 if faults else 0
    if args.results is None or args.all == bool(args.flights):
        parser.error("give --results, and --flights or --all")

    expected = gate_flights() if args.all else args.flights.split()
    log, summary, good = report(args.results, expected)
    print("\n".join(log), flush=True)
    path = os.environ.get("GITHUB_STEP_SUMMARY")
    if path:
        with open(path, "a", encoding="utf-8") as fh:
            fh.write("\n".join(summary) + "\n")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
