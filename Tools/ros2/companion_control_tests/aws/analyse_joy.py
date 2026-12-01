#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Summarise the repeated colcon joystick test runs written by fw_e2e_job.sh.

For each run_NN directory: pass or fail, the achieved SITL speed-up (sim
clock against the wall clock), how long the autopilot took over each DDS arm
request (sim time between "Request for arming received" and its result), the
gap from the first successful arm to the test's next request (the test waits
0.2 s for the reply and then 1 s, so ~1.2 s of wall time means it missed the
reply), the disarm method, when the joystick throttle (RC3 > 1700) first
reached the vehicle, and the ControlStatus transitions.

    python3 analyse_joy.py /results/joy_fleet
"""

import glob
import json
import os
import sys

ARM_METHODS = {
    0: "RUDDER", 1: "MAVLINK", 2: "AUXSWITCH", 4: "SCRIPTING", 12: "CRASH", 13: "LANDED",
    16: "RADIOFAILSAFE", 17: "DISARMDELAY", 18: "GCSFAILSAFE", 24: "EKFFAILSAFE", 35: "DDS", 100: "UNKNOWN",
}
REASONS = {
    0: "NONE", 1: "GRANTED", 2: "RELEASED_BY_COMPANION", 3: "PILOT_MODE_CHANGE", 4: "GCS_MODE_CHANGE",
    5: "FAILSAFE_MODE_CHANGE", 6: "RC_CUTOFF", 7: "GCS_OVERRIDE", 8: "SETPOINT_TIMEOUT", 9: "SETPOINT_RESUMED",
    10: "HEARTBEAT_TIMEOUT", 11: "PILOT_DISARM", 12: "GCS_DISARM",
}


def speedup(records):
    """least-squares slope of sim time against wall time"""
    pts = [(r["wall"], r["sim"]) for r in records if r.get("topic") == "time"]
    if len(pts) < 10:
        return None
    n = len(pts)
    mw = sum(p[0] for p in pts) / n
    ms = sum(p[1] for p in pts) / n
    var = sum((p[0] - mw) ** 2 for p in pts)
    if var == 0:
        return None
    return sum((p[0] - mw) * (p[1] - ms) for p in pts) / var


def status_transitions(records):
    out = []
    last = None
    t0 = None
    for r in records:
        if r.get("topic") != "control_status":
            continue
        key = (r.get("authority"), r.get("reason"))
        if t0 is None:
            t0 = r["wall"]
        if key != last:
            out.append("%+.2fs authority=%s reason=%s" % (r["wall"] - t0, key[0], REASONS.get(key[1], key[1])))
            last = key
    return out


def dataflash(path):
    """arm requests, arm/disarm events and the first high throttle, in sim seconds"""
    from pymavlink import DFReader
    log = DFReader.DFReader_binary(path)
    msgs, arms, throttle_high = [], [], None
    while True:
        m = log.recv_match(type=["MSG", "ARM", "RCIN"])
        if m is None:
            break
        t = m.TimeUS * 1e-6
        kind = m.get_type()
        if kind == "MSG":
            if "Request for" in m.Message:
                msgs.append((t, m.Message))
        elif kind == "ARM":
            arms.append((t, m.ArmState, ARM_METHODS.get(m.Method, m.Method)))
        elif kind == "RCIN" and throttle_high is None and m.C3 > 1700:
            throttle_high = t
    return msgs, arms, throttle_high


def analyse_run(run):
    res = {"run": os.path.basename(run)}
    try:
        with open(os.path.join(run, "exit_code")) as fh:
            res["passed"] = fh.read().strip() == "0"
    except OSError:
        res["passed"] = None
    records = []
    try:
        with open(os.path.join(run, "recorder.jsonl")) as fh:
            records = [json.loads(line) for line in fh if line.strip()]
    except OSError:
        pass
    k = speedup(records)
    res["speedup"] = round(k, 2) if k else None
    res["control_status"] = status_transitions(records)

    bins = sorted(glob.glob(os.path.join(run, "*.BIN")), key=os.path.getsize, reverse=True)
    if not bins:
        res["note"] = "no dataflash log"
        return res
    try:
        msgs, arms, throttle_high = dataflash(bins[0])
    except Exception as error:  # noqa: BLE001
        res["note"] = "could not read %s: %s" % (bins[0], error)
        return res

    # handling time of each arm request, and the gap after the first success
    handling = []
    first_success = None
    pending = None
    for t, text in msgs:
        if "Request for arming received" in text:
            if first_success is not None and "gap_after_success_sim_s" not in res:
                res["gap_after_success_sim_s"] = round(t - first_success, 3)
                if k:
                    res["gap_after_success_wall_s"] = round((t - first_success) / k, 3)
            pending = t
        elif "Arming/Disarming" in text and pending is not None:
            handling.append(round((t - pending) * 1000, 1))
            if "SUCCESS" in text and first_success is None:
                first_success = t
            pending = None
    res["arm_handling_sim_ms"] = handling
    armed_at = next((t for t, state, _ in arms if state == 1), None)
    disarm = next(((t, method) for t, state, method in arms if state == 0 and armed_at is not None and t > armed_at),
                  None)
    res["armed_at_sim_s"] = armed_at
    if disarm:
        res["disarmed_after_sim_s"] = round(disarm[0] - armed_at, 2)
        res["disarm_method"] = disarm[1]
    if throttle_high is not None and armed_at is not None:
        res["joy_throttle_after_arm_sim_s"] = round(throttle_high - armed_at, 2)
    return res


def main():
    out = sys.argv[1]
    runs = sorted(glob.glob(os.path.join(out, "run_*")))
    results = [analyse_run(r) for r in runs]
    with open(os.path.join(out, "analysis.json"), "w") as fh:
        json.dump(results, fh, indent=2)
    passed = sum(1 for r in results if r.get("passed"))
    print("%s: %d/%d runs passed" % (os.path.basename(out), passed, len(results)))
    for r in results:
        print(json.dumps({k: v for k, v in r.items() if k != "control_status"}))
        for line in r.get("control_status", []):
            print("    " + line)


if __name__ == "__main__":
    main()
