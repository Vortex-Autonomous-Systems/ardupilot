#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Fly the copter companion scenarios with vortex_cloud_arm_auth.lua installed.

With VDCA_ENABLE 0 (cleared at every boot) the script must not change
anything the companion does: DDS arming, take-off, setpoints and every
way control is taken away must pass exactly as without it.

    python3 vdca_flight.py --ardupilot /path/to/ardupilot --out /results/vdca

Vortex F-23: --list prints the expected result names as JSON and starts no
flight. As run.py --list, it needs rclpy, ardupilot_msgs and pymavlink.
"""

import argparse
import json
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from harness import STALL_CHECK, Flight, init_ros, missing_results, shutdown_ros  # noqa: E402
import scenarios_copter  # noqa: E402

MODULES = ("mavlink_msgs.lua", "mavlink_msg_COMMAND_LONG.lua", "mavlink_msg_COMMAND_ACK.lua")
FLIGHT = "copter_vdca"
SCRIPT_CHECK = "script_was_running"


def expected_names():
    """Vortex F-23: the result names that this flight must give."""
    return [s.__name__ for s in scenarios_copter.SCENARIOS] + [STALL_CHECK, SCRIPT_CHECK]


def install_script(ardupilot, run_dir):
    """put the script and its MAVLink modules where SITL looks for them"""
    scripts = os.path.join(run_dir, "scripts")
    modules = os.path.join(scripts, "modules", "MAVLink")
    os.makedirs(modules, exist_ok=True)
    lib = os.path.join(ardupilot, "libraries", "AP_Scripting")
    shutil.copy(os.path.join(lib, "applets", "vortex_cloud_arm_auth.lua"), scripts)
    for name in MODULES:
        shutil.copy(os.path.join(lib, "modules", "MAVLink", name), modules)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ardupilot")
    parser.add_argument("--out")
    parser.add_argument("--list", action="store_true", help="print the expected result names as JSON and start no flight")
    args = parser.parse_args()
    if args.list:
        print(json.dumps({FLIGHT: expected_names()}, indent=2))
        return 0
    if args.ardupilot is None or args.out is None:
        parser.error("the flight needs --ardupilot and --out")
    os.makedirs(args.out, exist_ok=True)
    # Vortex F-23: the results of an earlier run in the same directory must not stay
    try:
        os.remove(os.path.join(args.out, "results.json"))
    except FileNotFoundError:
        pass

    params = dict(scenarios_copter.PARAMS)
    params["SCR_ENABLE"] = 1
    init_ros()
    started = time.monotonic()
    try:
        flight = Flight(FLIGHT, args.ardupilot, "arducopter", "+", "copter.parm", params, args.out)
        install_script(args.ardupilot, flight.sitl.run_dir)
        scenarios_copter.setup_pilot(flight)
        try:
            flight.start()
            results = flight.run(scenarios_copter.SCENARIOS)
        except Exception as error:
            results = flight.results + [("startup", "ERROR", f"{type(error).__name__}: {error}")]
        finally:
            flight.stop()
        # Vortex F-23: a stalls.log that is not empty fails the flight
        results = results + [flight.stall_result()]
    finally:
        shutdown_ros()

    # the script must actually have been running
    texts = ""
    path = os.path.join(args.out, FLIGHT, "statustext.log")
    if os.path.exists(path):
        with open(path) as fh:
            texts = fh.read()
    loaded = "Cloud arming authorisation loaded" in texts
    results.append((SCRIPT_CHECK, "PASS" if loaded else "FAIL",
                    "" if loaded else "no 'Cloud arming authorisation loaded' in statustext.log"))
    # Vortex F-23: each scenario must have a result
    results += missing_results(expected_names(), results)
    for label, outcome, note in results:
        if label == STALL_CHECK or outcome == "MISSING":
            print(f"  [{outcome}] {label} {note}", flush=True)

    passed = sum(1 for _, outcome, _ in results if outcome == "PASS")
    summary = {
        FLIGHT: {
            "passed": passed,
            "total": len(results),
            "seconds": round(time.monotonic() - started, 1),
            "results": [dict(scenario=s, outcome=o, note=n) for s, o, n in results],
        }
    }
    with open(os.path.join(args.out, "results.json"), "w") as fh:
        json.dump(summary, fh, indent=2)
    print(f"--- {FLIGHT}: {passed}/{len(results)} passed", flush=True)
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
