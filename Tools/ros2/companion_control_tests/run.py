#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Run the DDS companion control end to end flights.

    python3 run.py --ardupilot /path/to/ardupilot --out /tmp/e2e copter rover quadplane

Requires a SITL build with DDS enabled (./waf configure --board sitl
--enable-DDS && ./waf copter plane rover) and a ROS 2 workspace with
ardupilot_msgs and micro_ros_agent sourced.
"""

import argparse
import importlib
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from harness import Flight, init_ros, shutdown_ros  # noqa: E402

VEHICLES = {
    "copter": dict(module="scenarios_copter", binary="arducopter", model="+", defaults="copter.parm"),
    "copter_implicit": dict(module="scenarios_copter_implicit", binary="arducopter", model="+", defaults="copter.parm"),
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


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("vehicles", nargs="+", choices=sorted(VEHICLES))
    parser.add_argument("--ardupilot", required=True, help="ardupilot source directory containing the SITL build")
    parser.add_argument("--out", required=True, help="directory for logs and results")
    parser.add_argument("--only", nargs="*", help="run only the scenarios with these names (prerequisites still run)")
    parser.add_argument(
        "--ppp-build",
        help="waf output directory of a SITL build configured with --enable-DDS --enable-PPP, for the *_ppp flights",
    )
    args = parser.parse_args()
    if any(VEHICLES[name].get("link") == "ppp" for name in args.vehicles):
        if args.ppp_build is None:
            parser.error("the PPP flights need --ppp-build")
        if os.geteuid() != 0:
            parser.error("the PPP flights start pppd and have to run as root")

    os.makedirs(args.out, exist_ok=True)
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
            scenarios.setup_pilot(flight)
            started = time.monotonic()
            try:
                flight.start()
                selected = scenarios.SCENARIOS
                if args.only:
                    selected = [s for s in selected if s.__name__ in args.only or getattr(s, "critical", False)]
                results = flight.run(selected)
            except Exception as error:
                results = flight.results + [("startup", "ERROR", f"{type(error).__name__}: {error}")]
                print(f"  [ERROR] startup: {error}", flush=True)
            finally:
                flight.stop()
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

    with open(os.path.join(args.out, "results.json"), "w") as fh:
        json.dump(summary, fh, indent=2)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
