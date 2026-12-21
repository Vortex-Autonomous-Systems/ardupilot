#!/usr/bin/env bash
# fw-e2e job for vortex/fleet-4.7, run by vortex-sim on AWS (privileged
# instance, ppp modules loaded). Everything goes to $RESULTS.
#
# Phases (PHASES, space separated, default all):
#   companion  - DDS companion control flights over UDP and serial
#   ppp        - the same over PPP, DDS and MAVLink on one link (root)
#   vdca       - copter flights with vortex_cloud_arm_auth.lua installed
#                and VDCA_ENABLE 0: DDS arming must be unaffected
#
# (The joystick phases are gone: the Vortex build has no /ap/joy, S-64.)
#
# Vortex F-23 (owner rulings S-78, S-87): the job gives its own verdict.
#   - An unknown name in PHASES stops the job at the start (exit status 2).
#   - The old *.exit_code, verdict.json and manifest.json of an earlier run
#     in $RESULTS are removed at the start.
#   - At the end, fw_e2e_verdict.py writes $RESULTS/manifest.json (the facts
#     of the job) and $RESULTS/verdict.json ("pass" and the reasons).
#   - The exit status is 0 only when "pass" is true. If a phase failed, the
#     exit status is the largest phase exit status.
set -u -o pipefail

RESULTS=${RESULTS:-/results}
WS=${WS:-/ws}
AP=${AP:-$WS/src/ardupilot}
PPP_BUILD=${PPP_BUILD:-/opt/build_ppp}
PHASES=${PHASES:-"companion ppp vdca"}

# the flights of each phase; Tools/scripts/vortex_fleet_gate.py
# (AWS_PHASE_SETS) has the same lists
COMPANION_FLIGHTS="copter copter_implicit copter_latch copter_failsafe rover quadplane quadplane_fw copter_serial rover_serial"
PPP_FLIGHTS="copter_ppp rover_ppp quadplane_ppp"
VDCA_FLIGHTS="copter_vdca"

HERE=$(cd "$(dirname "$0")" && pwd)
CCT=$(cd "$HERE/.." && pwd)

mkdir -p "$RESULTS"
# Output goes to stdout/stderr for the runner's wrapper to capture (it tees
# everything to wrapper.log). Any exit is also recorded in job.err with the
# command that ran last, so a failure at start-up is never silent.
# (inside a trap, BASH_COMMAND is the command that was running when it fired)
trap 'echo "exit $? after: $BASH_COMMAND at $(date -u +%FT%TZ)" >> "$RESULTS/job.err"' EXIT

started=$(date -u +%FT%TZ)

# the results of an earlier run must not be read as the results of this run
rm -f "$RESULTS"/*.exit_code "$RESULTS/verdict.json" "$RESULTS/manifest.json"

# PHASES with one space between the names, then refuse an unknown name: a
# name that is not correct must not skip a phase with no message
# (-d '' reads all of PHASES, also after a line end; read then gives a
# non-zero status, which is not an error)
read -r -d '' -a phase_list <<< "$PHASES" || true
PHASES="${phase_list[*]}"
if [ -z "$PHASES" ]; then
    echo "fw_e2e_job: PHASES names no phase; the phases are: companion ppp vdca" >&2
    exit 2
fi
for phase in "${phase_list[@]}"; do
    case "$phase" in
        companion|ppp|vdca) ;;
        *)
            echo "fw_e2e_job: unknown phase '$phase' in PHASES ('$PHASES'); the phases are: companion ppp vdca" >&2
            exit 2
            ;;
    esac
done

worst=0  # the largest phase exit status
phase_rc() {  # name rc
    echo "$2" > "$RESULTS/$1.exit_code"
    echo "=== phase $1 finished with $2 at $(date -u +%FT%TZ)"
    if [ "$2" -gt "$worst" ]; then
        worst=$2
    fi
}

# the ROS 2 setup scripts use unset variables, so not under nounset
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

{
    echo "date: $(date -u +%FT%TZ)"
    echo "fork: $(git -C "$AP" rev-parse HEAD) $(git -C "$AP" describe --always --dirty 2>/dev/null)"
    echo "host: $(uname -a)"
    echo "cpus: $(nproc)"
    echo "phases: $PHASES"
} | tee "$RESULTS/environment.txt"

has_phase() { [[ " $PHASES " == *" $1 "* ]]; }

# ---------------------------------------------------------------- companion
if has_phase companion; then
    echo "=== phase companion"
    # shellcheck disable=SC2086
    (cd "$CCT" && python3 run.py --ardupilot "$AP" --out "$RESULTS/companion" \
        $COMPANION_FLIGHTS)
    phase_rc companion $?
fi

# ---------------------------------------------------------------------- ppp
if has_phase ppp; then
    echo "=== phase ppp"
    # shellcheck disable=SC2086
    (cd "$CCT" && python3 run.py --ardupilot "$AP" --out "$RESULTS/ppp" --ppp-build "$PPP_BUILD" \
        $PPP_FLIGHTS)
    phase_rc ppp $?
fi

# --------------------------------------------------------------------- vdca
if has_phase vdca; then
    echo "=== phase vdca"
    (cd "$CCT" && python3 "$HERE/vdca_flight.py" --ardupilot "$AP" --out "$RESULTS/vdca")
    phase_rc vdca $?
fi

echo "=== job done at $(date -u +%FT%TZ)"
grep -H . "$RESULTS"/*.exit_code

# The verdict of the job: manifest.json and verdict.json. The exit status
# of the job comes from the phases and from the verdict, not from the grep.
python3 "$HERE/fw_e2e_verdict.py" --results "$RESULTS" --ardupilot "$AP" --phases "$PHASES" --started "$started" \
    --flights "companion=$COMPANION_FLIGHTS" --flights "ppp=$PPP_FLIGHTS" --flights "vdca=$VDCA_FLIGHTS"
verdict_rc=$?
if [ "$worst" -ne 0 ]; then
    exit "$worst"
fi
exit "$verdict_rc"
