#!/usr/bin/env python3
"""
Vortex: analyse a Copter dataflash log for the land-detector deadlock after
a hard touchdown (companion SITL run sitl-20261208T163527Z-102f8e5b).

It prints, around the impact (-10 s .. +60 s), the land-detector state
(LDET), the attitude target and attitude (ATT), the horizontal position
controller (PSCN, PSCE), the NE velocity PID (PIDN, PIDE, if logged), the
throttle and climb rate (CTUN), and the MODE, EV, ERR, ARM and MSG
messages. Then a summary to the end of the log:
- the first time the attitude target was over 15 degrees (the land
  detector's LAND_CHECK_LARGE_ANGLE_RAD, ArduCopter/land_detector.cpp);
- why it did not go back under 15 degrees: the part of the horizontal
  acceleration target that comes from the velocity I term (windup), and the
  position error that the vehicle could not remove (target not reachable).

LDET flag bits are from ArduCopter/Copter.h LandDetectorLoggingFlag. NOTE:
in 4.7, LARGE_ANGLE_ERROR and LARGE_ANGLE_REQUEST share bit 8. So this
script computes the angle request from ATT (DesRoll, DesPitch), as the land
detector does (the length of the roll/pitch target vector).

Requirements: python3 and pymavlink. Run it where the log is (AWS), not
on the owner's PC (M-50):
  python3 Tools/scripts/vortex_land_detector_windup.py 00000004.BIN \\
      --impact-us 1225193893 \\
      --sha256 9c7988b6a8a32024d96eec236eec56431e76e1ed658331e236038a7d9af6123f
"""

import argparse
import hashlib
import math
import sys

from pymavlink import DFReader

GRAVITY_MSS = 9.80665
LARGE_ANGLE_DEG = 15.0          # land_detector.cpp LAND_CHECK_LARGE_ANGLE_RAD
CRASH_ANGLE_ERROR_DEG = 30.0    # land_detector.cpp LAND_CHECK_ANGLE_ERROR_DEG, crash_check.cpp CRASH_CHECK_ANGLE_DEVIATION_DEG
CRASH_LEAN_MIN_DEG = 15.0       # crash_check.cpp CRASH_CHECK_ANGLE_MIN_DEG: the ACTUAL lean must be over this

# ArduCopter/Copter.h LandDetectorLoggingFlag (bit 8 is shared, see above)
LDET_FLAGS = [
    (1 << 0, "LANDED"),
    (1 << 1, "LANDED_MAYBE"),
    (1 << 2, "LANDING"),
    (1 << 3, "STANDBY_ACTIVE"),
    (1 << 4, "WOW"),
    (1 << 5, "RANGEFINDER_BELOW_2M"),
    (1 << 6, "DESCENT_RATE_LOW"),
    (1 << 7, "ACCEL_STATIONARY"),
    (1 << 8, "LARGE_ANGLE_ERR_OR_REQ"),
    (1 << 9, "MOTOR_AT_LOWER_LIMIT"),
    (1 << 10, "THROTTLE_MIX_AT_MIN"),
    (1 << 11, "GROUND_CONTACT_MAYBE"),   # Vortex fix only; absent in the old firmware
]

TYPES = ["LDET", "ATT", "PSCN", "PSCE", "PIDN", "PIDE", "CTUN", "MODE", "EV", "ERR", "ARM", "MSG"]


def flag_names(flags):
    return ",".join(name for (bit, name) in LDET_FLAGS if flags & bit) or "-"


def lean_deg(roll_deg, pitch_deg):
    """length of the roll/pitch vector, as the land detector computes it"""
    return math.degrees(math.hypot(math.radians(roll_deg), math.radians(pitch_deg)))


def accel_to_lean_deg(accel_mss):
    return math.degrees(math.atan2(accel_mss, GRAVITY_MSS))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("log", help="dataflash .BIN log")
    ap.add_argument("--impact-us", type=int, required=True, help="TimeUS of the impact ('SIM Hit ground')")
    ap.add_argument("--before-s", type=float, default=10.0)
    ap.add_argument("--after-s", type=float, default=60.0)
    ap.add_argument("--rate-hz", type=float, default=2.0, help="print rate of the periodic rows in the window")
    ap.add_argument("--sha256", help="expected sha256 of the log; the script stops if it differs")
    args = ap.parse_args()

    with open(args.log, "rb") as f:
        digest = hashlib.sha256(f.read()).hexdigest()
    print("log %s sha256 %s" % (args.log, digest))
    if args.sha256 and digest != args.sha256.lower():
        print("sha256 differs from the expected %s" % args.sha256)
        return 1

    log = DFReader.DFReader_binary(args.log, zero_time_base=False)
    t0 = args.impact_us
    w_start = t0 - int(args.before_s * 1e6)
    w_end = t0 + int(args.after_s * 1e6)
    period_us = int(1e6 / args.rate_hz)

    last = {}             # latest message of each type
    next_print_us = w_start
    seen_types = set()

    # summary state
    first_over = None     # (TimeUS, lean) first attitude target over 15 deg
    first_over_after_impact = None
    over_since = None     # start of the present run over 15 deg
    longest_over = (0, None, None)
    last_ldet_flags = None
    ldet_changes = []
    armed_at_end = None
    last_time = None
    post_rows = []        # samples after the impact for the cause analysis

    def row(now_us):
        att = last.get("ATT")
        ldet = last.get("LDET")
        ctun = last.get("CTUN")
        pn = last.get("PSCN")
        pe = last.get("PSCE")
        pidn = last.get("PIDN")
        pide = last.get("PIDE")
        parts = ["%+8.2fs" % ((now_us - t0) / 1e6)]
        if att is not None:
            req = lean_deg(att.DesRoll, att.DesPitch)
            err = lean_deg(att.DesRoll - att.Roll, att.DesPitch - att.Pitch)
            parts.append("Des %5.1f/%5.1f Att %5.1f/%5.1f req %4.1f err %4.1f" %
                         (att.DesRoll, att.DesPitch, att.Roll, att.Pitch, req, err))
        if ctun is not None:
            parts.append("ThO %.2f CRt %+.2f Alt %.2f" % (ctun.ThO, ctun.CRt, ctun.Alt))
        if pn is not None and pe is not None:
            perr = math.hypot(pn.TPN - pn.PN, pe.TPE - pe.PE)
            tv = math.hypot(pn.TVN, pe.TVE)
            v = math.hypot(pn.VN, pe.VE)
            ta = math.hypot(pn.TAN, pe.TAE)
            parts.append("posErr %.2fm TV %.2f V %.2f TA %.2f(%.1fdeg)" % (perr, tv, v, ta, accel_to_lean_deg(ta)))
        if pidn is not None and pide is not None:
            i_ne = math.hypot(pidn.I, pide.I)
            p_ne = math.hypot(pidn.P, pide.P)
            parts.append("velPID P %.2f I %.2f(%.1fdeg)" % (p_ne, i_ne, accel_to_lean_deg(i_ne)))
        if ldet is not None:
            parts.append("LDET %s cnt %u" % (flag_names(ldet.Flags), ldet.Count))
        return "  ".join(parts)

    print("\n== window %.0f s before to %.0f s after the impact (TimeUS %u) ==" % (args.before_s, args.after_s, t0))
    while True:
        m = log.recv_match(type=TYPES)
        if m is None:
            break
        mtype = m.get_type()
        seen_types.add(mtype)
        now = getattr(m, "TimeUS", None)
        if now is None:
            continue
        last[mtype] = m
        last_time = now

        if mtype == "ATT":
            req = lean_deg(m.DesRoll, m.DesPitch)
            if req > LARGE_ANGLE_DEG:
                if first_over is None:
                    first_over = (now, req)
                if first_over_after_impact is None and now >= t0:
                    first_over_after_impact = (now, req)
                if over_since is None:
                    over_since = now
            else:
                if over_since is not None and now - over_since > longest_over[0]:
                    longest_over = (now - over_since, over_since, now)
                over_since = None
            if now >= t0 and len(post_rows) < 100000:
                pn, pe = last.get("PSCN"), last.get("PSCE")
                pidn, pide = last.get("PIDN"), last.get("PIDE")
                post_rows.append((now, req, lean_deg(m.Roll, m.Pitch),
                                  None if pn is None or pe is None else math.hypot(pn.TPN - pn.PN, pe.TPE - pe.PE),
                                  None if pn is None or pe is None else math.hypot(pn.TAN, pe.TAE),
                                  None if pidn is None or pide is None else math.hypot(pidn.I, pide.I),
                                  None if pidn is None or pide is None else math.hypot(pidn.P, pide.P)))
        if mtype == "LDET" and m.Flags != last_ldet_flags:
            ldet_changes.append((now, m.Flags))
            last_ldet_flags = m.Flags
        if mtype == "ARM":
            armed_at_end = getattr(m, "ArmState", None)

        if w_start <= now <= w_end:
            if mtype in ("MODE", "EV", "ERR", "ARM", "MSG"):
                fields = {k: v for k, v in m.to_dict().items() if k not in ("mavpackettype", "TimeUS")}
                print("%+8.2fs %s %s" % ((now - t0) / 1e6, mtype, fields))
            elif now >= next_print_us:
                print(row(now))
                next_print_us = now + period_us
        elif mtype in ("MODE", "ERR", "ARM") and now > w_end:
            fields = {k: v for k, v in m.to_dict().items() if k not in ("mavpackettype", "TimeUS")}
            print("%+8.2fs %s %s (after the window)" % ((now - t0) / 1e6, mtype, fields))

    if over_since is not None and last_time is not None and last_time - over_since > longest_over[0]:
        longest_over = (last_time - over_since, over_since, last_time)

    print("\n== summary to the end of the log ==")
    print("message types found: %s" % ", ".join(sorted(seen_types)))
    for t in ("PIDN", "PIDE"):
        if t not in seen_types:
            print("NOTE: no %s messages (LOG_BITMASK without PID): the I term is inferred from PSCN/PSCE only" % t)
    if last_time is not None:
        print("log ends %.1f s after the impact" % ((last_time - t0) / 1e6))
    if first_over is not None:
        print("first attitude target over %.0f deg: %+.2f s (%.1f deg)" %
              (LARGE_ANGLE_DEG, (first_over[0] - t0) / 1e6, first_over[1]))
    if first_over_after_impact is not None:
        print("first over %.0f deg at or after the impact: %+.2f s (%.1f deg)" %
              (LARGE_ANGLE_DEG, (first_over_after_impact[0] - t0) / 1e6, first_over_after_impact[1]))
    if longest_over[1] is not None:
        print("longest run over %.0f deg: %.1f s, from %+.2f s to %+.2f s" %
              (LARGE_ANGLE_DEG, longest_over[0] / 1e6, (longest_over[1] - t0) / 1e6, (longest_over[2] - t0) / 1e6))
    print("LDET flag changes (time from impact, flags):")
    for (t, flags) in ldet_changes:
        if t >= w_start:
            print("  %+8.2fs %s" % ((t - t0) / 1e6, flag_names(flags)))
    if armed_at_end is not None:
        print("last ARM message ArmState: %s" % armed_at_end)

    # cause: compare the I term and the position error over time after the impact
    print("\n== cause of the lean demand after the impact (1 s steps) ==")
    print("  t_s    req_deg  posErr_m  TA(deg)  I(deg)   P(deg)")
    step_us = 1000000
    next_t = t0
    for (t, req, _lean, perr, ta, i_ne, p_ne) in post_rows:
        if t < next_t:
            continue
        next_t = t + step_us

        def fmt(v, conv=None, width=7, prec=2):
            if v is None:
                return " " * (width - 1) + "-"
            return "%*.*f" % (width, prec, conv(v) if conv else v)
        cells = (fmt(perr, width=8), fmt(ta, accel_to_lean_deg, 7, 1),
                 fmt(i_ne, accel_to_lean_deg, 7, 1), fmt(p_ne, accel_to_lean_deg, 7, 1))
        print("%+6.1f  %7.1f  %s  %s  %s  %s" % (((t - t0) / 1e6, req) + cells))
    late = [r for r in post_rows if r[0] >= t0 + 10e6]
    if late:
        n = len(late)
        mean_req = sum(r[1] for r in late) / n
        mean_lean = sum(r[2] for r in late) / n
        perrs = [r[3] for r in late if r[3] is not None]
        is_ = [r[5] for r in late if r[5] is not None]
        tas = [r[4] for r in late if r[4] is not None]
        print("\nfrom +10 s to the end: mean attitude target %.1f deg, mean actual lean %.1f deg" %
              (mean_req, mean_lean))
        if perrs:
            print("  mean position error %.2f m (the vehicle cannot remove it on the ground)" %
                  (sum(perrs) / len(perrs)))
        if tas:
            print("  mean NE acceleration target %.1f deg" % accel_to_lean_deg(sum(tas) / len(tas)))
        if is_ and tas:
            mean_i = sum(is_) / len(is_)
            mean_ta = sum(tas) / len(tas)
            share = mean_i / mean_ta if mean_ta > 0 else float("nan")
            print("  mean velocity I term %.1f deg = %.0f%% of the acceleration target" %
                  (accel_to_lean_deg(mean_i), 100 * share))
            if share > 0.5:
                print("  READ: the demand is mostly I-term windup (the vehicle cannot move on the ground)")
            else:
                print("  READ: the demand is mostly the position/velocity error path "
                      "(a target the vehicle cannot reach)")
        if mean_req > LARGE_ANGLE_DEG:
            print("  the demand stays over the land detector's %.0f deg: the land detector is blocked" %
                  LARGE_ANGLE_DEG)
        if mean_lean <= CRASH_LEAN_MIN_DEG:
            print("  the actual lean stays at or under %.0f deg, so the crash check cannot fire "
                  "(it needs an actual lean over %.0f deg and an angle error over %.0f deg)" %
                  (CRASH_LEAN_MIN_DEG, CRASH_LEAN_MIN_DEG, CRASH_ANGLE_ERROR_DEG))
    return 0


if __name__ == "__main__":
    sys.exit(main())
