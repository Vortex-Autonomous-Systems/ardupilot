#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Run the DDS companion control end to end flights.

    python3 run.py --ardupilot /path/to/ardupilot --out /tmp/e2e copter rover quadplane

Requires a SITL build with DDS enabled (./waf configure --board sitl
--enable-DDS && ./waf copter plane rover) and a ROS 2 workspace with
ardupilot_msgs and micro_ros_agent sourced.

Vortex F-23: --list prints the expected result names of each flight as JSON
and starts no flight:

    python3 run.py --list
    python3 run.py --list copter rover

--list imports the scenario modules, and they import rclpy, ardupilot_msgs
and pymavlink. Thus --list needs the same environment as a flight (the job
image has it). It does not need a SITL build.
"""

import argparse
import importlib
import json
import os
import shutil
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from harness import STALL_CHECK, Flight, init_ros, missing_results, shutdown_ros  # noqa: E402

VEHICLES = {
    # Vortex F-19: the Copter scenarios, then two missions of the station (a Lua script for one of them)
    "copter": dict(module="scenarios_copter_mission", binary="arducopter", model="+", defaults="copter.parm"),
    "copter_implicit": dict(module="scenarios_copter_implicit", binary="arducopter", model="+", defaults="copter.parm"),
    # Vortex F-19: the failsafe and crash cases of the companion control. The last scenario releases a parachute
    "copter_latch": dict(module="scenarios_copter_latch", binary="arducopter", model="+", defaults="copter.parm"),
    # Vortex F-24: a failsafe takes the vehicle from the companion (RC loss, GPS loss, EKF, fence, battery). The last
    # scenario lands the vehicle
    "copter_failsafe": dict(
        module="scenarios_copter_failsafe", binary="arducopter", model="+", defaults="copter.parm"
    ),
    "rover": dict(module="scenarios_rover", binary="ardurover", model="rover", defaults="rover.parm"),
    "quadplane": dict(module="scenarios_quadplane", binary="arduplane", model="quadplane", defaults="quadplane.parm"),
    # a QuadPlane with the default Q_GUIDED_MODE, through forward flight
    "quadplane_fw": dict(
        module="scenarios_quadplane_fw", binary="arduplane", model="quadplane", defaults="quadplane.parm"
    ),
    # the same flights with DDS on a serial port instead of UDP
    "copter_serial": dict(
        module="scenarios_copter", binary="arducopter", model="+", defaults="copter.parm", link="serial"
    ),
    "rover_serial": dict(
        module="scenarios_rover", binary="ardurover", model="rover", defaults="rover.parm", link="serial"
    ),
    # DDS and MAVLink sharing one PPP serial link; needs a build with PPP and root for pppd
    "copter_ppp": dict(
        module="scenarios_copter_ppp", binary="arducopter", model="+", defaults="copter.parm", link="ppp"
    ),
    "rover_ppp": dict(module="scenarios_rover", binary="ardurover", model="rover", defaults="rover.parm", link="ppp"),
    "quadplane_ppp": dict(
        module="scenarios_quadplane", binary="arduplane", model="quadplane", defaults="quadplane.parm", link="ppp"
    ),
}


def select(scenarios, only):
    """The scenarios of a module that run: all, or with --only those named and the prerequisites."""
    if not only:
        return list(scenarios.SCENARIOS)
    return [s for s in scenarios.SCENARIOS if s.__name__ in only or getattr(s, "critical", False)]


def install_scripts(flight, scripts):
    """Vortex F-19: put the Lua scripts of a flight where the SITL looks for them. The flight needs SCR_ENABLE 1
    in its PARAMS."""
    if not scripts:
        return
    directory = os.path.join(flight.sitl.run_dir, "scripts")
    os.makedirs(directory, exist_ok=True)
    for path in scripts:
        shutil.copy(path, directory)


def expected_names(name, only=None):
    """Vortex F-23: the result names that a flight must give, without a flight.

    They are the names of the scenarios that run, then the stall check.
    """
    scenarios = importlib.import_module(VEHICLES[name]["module"])
    return [s.__name__ for s in select(scenarios, only)] + [STALL_CHECK]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("vehicles", nargs="*", metavar="vehicle", help="one or more of: " + " ".join(sorted(VEHICLES)))
    parser.add_argument("--ardupilot", help="ardupilot source directory containing the SITL build")
    parser.add_argument("--out", help="directory for logs and results")
    parser.add_argument("--only", nargs="*", help="run only the scenarios with these names (prerequisites still run)")
    parser.add_argument(
        "--list",
        action="store_true",
        help="print the expected result names of each flight as JSON and start no flight",
    )
    parser.add_argument(
        "--ppp-build",
        help="waf output directory of a SITL build configured with --enable-DDS --enable-PPP, for the *_ppp flights",
    )
    parser.add_argument(
        "--same-process",
        action="store_true",
        help="fly every vehicle in this process and ROS 2 domain (by default each gets its own)",
    )
    # internal: where a per-vehicle child process writes its results
    parser.add_argument("--results-file", help=argparse.SUPPRESS)
    args = parser.parse_args()
    unknown = [name for name in args.vehicles if name not in VEHICLES]
    if unknown:
        parser.error(f"unknown vehicle: {' '.join(unknown)} (the vehicles are: {' '.join(sorted(VEHICLES))})")
    if args.list:
        print(json.dumps({name: expected_names(name, args.only) for name in args.vehicles or VEHICLES}, indent=2))
        return 0
    if not args.vehicles or args.ardupilot is None or args.out is None:
        parser.error("a flight needs one or more vehicles, --ardupilot and --out")
    if args.only and args.results_file is None:
        # Vortex F-23: a name that matches no scenario must not give a run
        # that passes with only the prerequisites. (The process of one
        # flight does not make this check: a name can be of another flight.)
        known = set(name for vehicle in args.vehicles for name in expected_names(vehicle))
        unmatched = [name for name in args.only if name not in known]
        if unmatched:
            parser.error(f"--only: no scenario of {' '.join(args.vehicles)} has the name: {' '.join(unmatched)}")
    if any(VEHICLES[name].get("link") == "ppp" for name in args.vehicles):
        if args.ppp_build is None:
            parser.error("the PPP flights need --ppp-build")
        if os.geteuid() != 0:
            parser.error("the PPP flights start pppd and have to run as root")

    os.makedirs(args.out, exist_ok=True)
    if args.results_file is None:
        # Vortex F-23: the results of an earlier run in the same directory must not stay
        try:
            os.remove(os.path.join(args.out, "results.json"))
        except FileNotFoundError:
            pass
    if len(args.vehicles) > 1 and not args.same_process:
        return run_isolated(args)
    return run_flights(args)


def run_isolated(args):
    """Fly each vehicle in a child process with its own ROS 2 domain.

    Nothing then carries over from one vehicle to the next: not the DDS
    discovery state of the agent the previous flight killed (whose services a
    client could still match until the lease runs out), nor threads, sockets
    or rclpy state in this process.
    """
    base_domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    summary = {}
    failed = False
    for index, name in enumerate(args.vehicles):
        results_file = os.path.join(args.out, f"results_{name}.json")
        cmd = [sys.executable, os.path.abspath(__file__), name, "--ardupilot", args.ardupilot, "--out", args.out]
        cmd += ["--results-file", results_file]
        if args.only:
            cmd += ["--only"] + args.only
        if args.ppp_build:
            cmd += ["--ppp-build", args.ppp_build]
        env = dict(os.environ, ROS_DOMAIN_ID=str((base_domain + 1 + index) % 100))
        # Vortex F-23: the result file of an earlier run must not be read as the result of this flight
        try:
            os.remove(results_file)
        except FileNotFoundError:
            pass
        rc = subprocess.call(cmd, env=env)
        try:
            with open(results_file) as fh:
                summary[name] = json.load(fh)[name]
        except (OSError, ValueError, KeyError):
            crashed = dict(scenario="startup", outcome="ERROR", note=f"flight process exited {rc}")
            summary[name] = {"passed": 0, "total": 1, "results": [crashed]}
        # a flight with no result file fails also when its process exited 0
        failed = failed or rc != 0 or summary[name]["passed"] != summary[name]["total"]
    with open(os.path.join(args.out, "results.json"), "w") as fh:
        json.dump(summary, fh, indent=2)
    return 1 if failed else 0


def run_flights(args):
    init_ros()
    summary = {}
    failed = False
    try:
        for name in args.vehicles:
            spec = VEHICLES[name]
            scenarios = importlib.import_module(spec["module"])
            print(f"\n=== {name} ===", flush=True)
            link = spec.get("link", "udp")
            flight = Flight(
                name,
                args.ardupilot,
                spec["binary"],
                spec["model"],
                spec["defaults"],
                scenarios.PARAMS,
                args.out,
                link=link,
                build_dir=args.ppp_build if link == "ppp" else None,
            )
            install_scripts(flight, getattr(scenarios, "SCRIPTS", ()))
            scenarios.setup_pilot(flight)
            started = time.monotonic()
            selected = select(scenarios, args.only)
            try:
                flight.start()
                results = flight.run(selected)
            except Exception as error:
                results = flight.results + [("startup", "ERROR", f"{type(error).__name__}: {error}")]
                print(f"  [ERROR] startup: {error}", flush=True)
            finally:
                flight.stop()
            # Vortex F-23: a stalls.log that is not empty fails the flight,
            # and so does a selected scenario with no result
            results = results + [flight.stall_result()]
            results += missing_results([s.__name__ for s in selected] + [STALL_CHECK], results)
            for label, outcome, note in results:
                if label == STALL_CHECK or outcome == "MISSING":
                    print(f"  [{outcome}] {label} {note}", flush=True)
            passed = sum(1 for _, outcome, _ in results if outcome == "PASS")
            summary[name] = {
                "passed": passed,
                "total": len(results),
                "seconds": round(time.monotonic() - started, 1),
                "results": [dict(scenario=s, outcome=o, note=n) for s, o, n in results],
            }
            failed = failed or passed != len(results)
            print(f"--- {name}: {passed}/{len(results)} passed", flush=True)
            # let the sockets close before the next vehicle starts
            time.sleep(3)
    finally:
        shutdown_ros()

    with open(args.results_file or os.path.join(args.out, "results.json"), "w") as fh:
        json.dump(summary, fh, indent=2)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
