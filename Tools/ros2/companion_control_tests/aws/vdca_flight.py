#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Fly the copter companion scenarios with vortex_cloud_arm_auth.lua installed.

With VDCA_ENABLE 0 (cleared at every boot) the script must not change
anything the companion does: DDS arming, take-off, setpoints and every
way control is taken away must pass exactly as without it.

    python3 vdca_flight.py --ardupilot /path/to/ardupilot --out /results/vdca
"""

import argparse
import json
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from harness import Flight, init_ros, shutdown_ros  # noqa: E402
import scenarios_copter  # noqa: E402

MODULES = ("mavlink_msgs.lua", "mavlink_msg_COMMAND_LONG.lua", "mavlink_msg_COMMAND_ACK.lua")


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
    parser.add_argument("--ardupilot", required=True)
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)

    params = dict(scenarios_copter.PARAMS)
    params["SCR_ENABLE"] = 1
    init_ros()
    started = time.monotonic()
    try:
        flight = Flight("copter_vdca", args.ardupilot, "arducopter", "+", "copter.parm", params, args.out)
        install_script(args.ardupilot, flight.sitl.run_dir)
        scenarios_copter.setup_pilot(flight)
        try:
            flight.start()
            results = flight.run(scenarios_copter.SCENARIOS)
        except Exception as error:
            results = flight.results + [("startup", "ERROR", f"{type(error).__name__}: {error}")]
        finally:
            flight.stop()
    finally:
        shutdown_ros()

    # the script must actually have been running
    texts = ""
    path = os.path.join(args.out, "copter_vdca", "statustext.log")
    if os.path.exists(path):
        with open(path) as fh:
            texts = fh.read()
    loaded = "Cloud arming authorisation loaded" in texts
    results.append(("script_was_running", "PASS" if loaded else "FAIL",
                    "" if loaded else "no 'Cloud arming authorisation loaded' in statustext.log"))

    passed = sum(1 for _, outcome, _ in results if outcome == "PASS")
    summary = {
        "copter_vdca": {
            "passed": passed,
            "total": len(results),
            "seconds": round(time.monotonic() - started, 1),
            "results": [dict(scenario=s, outcome=o, note=n) for s, o, n in results],
        }
    }
    with open(os.path.join(args.out, "results.json"), "w") as fh:
        json.dump(summary, fh, indent=2)
    print(f"--- copter_vdca: {passed}/{len(results)} passed", flush=True)
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
