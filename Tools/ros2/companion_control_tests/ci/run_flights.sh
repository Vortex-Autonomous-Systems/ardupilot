#!/usr/bin/env bash
# One flight job of the GitHub workflow "vortex companion flights"
# (.github/workflows/vortex_companion_flights.yml).
#
#   run_flights.sh <phase> <flight> [<flight> ...]
#
# The phases and the flights are those of aws/fw_e2e_job.sh, which is the
# job of the release gate. This script flies only the flights that it gets.
#
# Environment:
#   WS          the ROS 2 workspace, with install/ (necessary)
#   AP          the ardupilot directory (default $WS/src/ardupilot)
#   PPP_BUILD   the SITL build with PPP (default /tmp/build_ppp)
#   RESULTS     the directory for the results (default /tmp/results)
#   TIME_LIMIT  the time limit for all the flights of this job (default 30m)
#
# The exit status is 0 only when each result of each flight is PASS:
#   - run.py fails a flight with a missing result or a stall;
#   - a crash or a time-out gives an exit code of the phase that is not 0,
#     and a flight with no result;
#   - aws/fw_e2e_verdict.py gives the verdict from these facts;
#   - ci/flight_report.py writes each result that is not PASS to the log.
set -u -o pipefail

if [ $# -lt 2 ]; then
    echo "usage: run_flights.sh <phase> <flight> [<flight> ...]" >&2
    exit 2
fi
PHASE=$1
shift
FLIGHTS="$*"

WS=${WS:?WS must name the ROS 2 workspace}
AP=${AP:-$WS/src/ardupilot}
PPP_BUILD=${PPP_BUILD:-/tmp/build_ppp}
RESULTS=${RESULTS:-/tmp/results}
TIME_LIMIT=${TIME_LIMIT:-30m}

CI=$(cd "$(dirname "$0")" && pwd)
CCT=$(cd "$CI/.." && pwd)

case "$PHASE" in
    companion)
        cmd=(python3 run.py --ardupilot "$AP" --out "$RESULTS/$PHASE" "$@")
        list=(python3 run.py --list "$@")
        ;;
    ppp)
        cmd=(python3 run.py --ardupilot "$AP" --out "$RESULTS/$PHASE" --ppp-build "$PPP_BUILD" "$@")
        list=(python3 run.py --list "$@")
        ;;
    vdca)
        if [ "$FLIGHTS" != "copter_vdca" ]; then
            echo "run_flights: the phase vdca has only the flight copter_vdca, not '$FLIGHTS'" >&2
            exit 2
        fi
        cmd=(python3 aws/vdca_flight.py --ardupilot "$AP" --out "$RESULTS/$PHASE")
        list=(python3 aws/vdca_flight.py --list)
        ;;
    *)
        echo "run_flights: unknown phase '$PHASE'; the phases are: companion ppp vdca" >&2
        exit 2
        ;;
esac

mkdir -p "$RESULTS"
started=$(date -u +%FT%TZ)

# the ROS 2 setup scripts use unset variables, so not under nounset
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
# shellcheck disable=SC1091
source "$WS/install/setup.bash"
set -u

{
    echo "date: $started"
    echo "fork: $(git -C "$AP" rev-parse HEAD)"
    echo "kernel: $(uname -r)"
    echo "cpus: $(nproc)"
    echo "memory: $(awk '/^MemTotal/ {print $2, $3}' /proc/meminfo)"
    echo "ros: ${ROS_DISTRO:-unknown}"
    echo "pymavlink: $(python3 -c 'import pymavlink; print(pymavlink.__version__)')"
    echo "phase: $PHASE"
    echo "flights: $FLIGHTS"
} | tee "$RESULTS/environment.txt"

# Before the first flight: the agent has its libraries, and the scenarios
# have their Python modules. If not, no flight gives a useful result.
agent=$(ros2 pkg prefix micro_ros_agent)/lib/micro_ros_agent/micro_ros_agent
libraries=$(ldd "$agent") || {
    echo "::error::ldd cannot read the DDS agent $agent"
    exit 1
}
if grep "not found" <<< "$libraries"; then
    echo "::error::The DDS agent does not have all its libraries"
    exit 1
fi
if ! (cd "$CCT" && "${list[@]}") > "$RESULTS/expected.json"; then
    echo "::error::The list of the expected results failed: a Python module or a flight name is not correct"
    exit 1
fi

# SIGINT lets the flight write its logs. SIGKILL comes 90 s later
(cd "$CCT" && timeout --signal=INT --kill-after=90 "$TIME_LIMIT" "${cmd[@]}")
phase_rc=$?
echo "$phase_rc" > "$RESULTS/$PHASE.exit_code"
if [ "$phase_rc" -eq 124 ] || [ "$phase_rc" -eq 137 ]; then
    echo "::error::The flights ($FLIGHTS) did not end in $TIME_LIMIT"
fi

python3 "$CCT/aws/fw_e2e_verdict.py" --results "$RESULTS" --ardupilot "$AP" --phases "$PHASE" \
    --started "$started" --flights "$PHASE=$FLIGHTS"
verdict_rc=$?
python3 "$CI/flight_report.py" --results "$RESULTS" --flights "$FLIGHTS"
report_rc=$?

if [ "$phase_rc" -ne 0 ] || [ "$verdict_rc" -ne 0 ] || [ "$report_rc" -ne 0 ]; then
    exit 1
fi
exit 0
