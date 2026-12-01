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
set -u -o pipefail

RESULTS=${RESULTS:-/results}
WS=${WS:-/ws}
AP=${AP:-$WS/src/ardupilot}
PPP_BUILD=${PPP_BUILD:-/opt/build_ppp}
PHASES=${PHASES:-"companion ppp vdca"}

HERE=$(cd "$(dirname "$0")" && pwd)
CCT=$(cd "$HERE/.." && pwd)

mkdir -p "$RESULTS"
# Output goes to stdout/stderr for the runner's wrapper to capture (it tees
# everything to wrapper.log). Any exit is also recorded in job.err with the
# command that ran last, so a failure at start-up is never silent.
# (inside a trap, BASH_COMMAND is the command that was running when it fired)
trap 'echo "exit $? after: $BASH_COMMAND at $(date -u +%FT%TZ)" >> "$RESULTS/job.err"' EXIT

phase_rc() {  # name rc
    echo "$2" > "$RESULTS/$1.exit_code"
    echo "=== phase $1 finished with $2 at $(date -u +%FT%TZ)"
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
    (cd "$CCT" && python3 run.py --ardupilot "$AP" --out "$RESULTS/companion" \
        copter copter_implicit rover quadplane quadplane_fw copter_serial rover_serial)
    phase_rc companion $?
fi

# ---------------------------------------------------------------------- ppp
if has_phase ppp; then
    echo "=== phase ppp"
    (cd "$CCT" && python3 run.py --ardupilot "$AP" --out "$RESULTS/ppp" --ppp-build "$PPP_BUILD" \
        copter_ppp rover_ppp quadplane_ppp)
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
