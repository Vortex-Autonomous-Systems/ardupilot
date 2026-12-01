#!/usr/bin/env bash
# fw-e2e job for vortex/fleet-4.7, run by vortex-sim on AWS (privileged
# instance, ppp modules loaded). Everything goes to $RESULTS.
#
# Phases (PHASES, space separated, default all):
#   companion  - DDS companion control flights over UDP and serial
#   ppp        - the same over PPP, DDS and MAVLink on one link (root)
#   vdca       - copter flights with vortex_cloud_arm_auth.lua installed
#                and VDCA_ENABLE 0: DDS arming must be unaffected
#   joy_fleet  - the upstream colcon joystick test, JOY_RUNS times, on the fork
#   joy_stock  - the same on stock ArduPilot STOCK_REF, for comparison
#
# The joystick runs record, per run: pass/fail, the SITL dataflash log,
# ControlStatus transitions and /ap/time against the wall clock (achieved
# speed-up). analyse_joy.py then reports arm handling time, the gap from the
# arm reply to the test's next request, the disarm method, and when the
# joystick throttle first reached the vehicle.
set -u -o pipefail

RESULTS=${RESULTS:-/results}
WS=${WS:-/ws}
AP=${AP:-$WS/src/ardupilot}
PPP_BUILD=${PPP_BUILD:-/opt/build_ppp}
JOY_RUNS=${JOY_RUNS:-20}
STOCK_REF=${STOCK_REF:-Copter-4.7.3}
STOCK_WS=${STOCK_WS:-/ws_stock}
PHASES=${PHASES:-"companion ppp vdca joy_fleet joy_stock"}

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
    echo "joy runs: $JOY_RUNS, stock ref: $STOCK_REF"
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

# ---------------------------------------------------------------------- joy
run_joy() {  # label workspace
    local label=$1 ws=$2 out="$RESULTS/joy_$1" pkg rc i d
    pkg="$ws/src/ardupilot/Tools/ros2/ardupilot_dds_tests"
    mkdir -p "$out"
    (
        set +u
        # shellcheck disable=SC1091
        source "$ws/install/setup.bash"
        set -u
        for i in $(seq 1 "$JOY_RUNS"); do
            d="$out/run_$(printf %02d "$i")"
            mkdir -p "$d"
            # every run starts like a fresh CI run: no parameters, logs or
            # pytest step-wise state left by the previous one
            find "$ws/build/ardupilot_dds_tests" "$pkg" -maxdepth 4 \
                \( -name eeprom.bin -o -name .pytest_cache -o -name logs -o -name terrain \) \
                -prune -exec rm -rf {} + 2>/dev/null
            touch "$d/.start"
            python3 "$HERE/joy_recorder.py" "$d/recorder.jsonl" &
            local rec=$!
            (cd "$ws" && timeout 600 colcon test --packages-select ardupilot_dds_tests \
                --python-testing pytest --pytest-args " --verbose" " -k" " test_dds_udp_joy_msg_recv" \
                --executor sequential --parallel-workers 0 --base-paths src/ardupilot \
                --event-handlers=console_cohesion+) > "$d/colcon.log" 2>&1
            (cd "$ws" && colcon test-result --verbose --test-result-base build/ardupilot_dds_tests) \
                > "$d/test_result.txt" 2>&1
            rc=$?
            kill "$rec" 2>/dev/null
            wait "$rec" 2>/dev/null
            echo "$rc" > "$d/exit_code"
            cp -r "$ws/log/latest_test" "$d/colcon_log" 2>/dev/null
            find "$ws" /root /tmp -xdev -name '*.BIN' -newer "$d/.start" -exec cp {} "$d/" \; 2>/dev/null
            echo "joy $label run $i: test-result exit $rc"
        done
    )
    python3 "$HERE/analyse_joy.py" "$out" > "$out/summary.txt" 2>&1
    cat "$out/summary.txt"
}

if has_phase joy_fleet; then
    echo "=== phase joy_fleet"
    run_joy fleet "$WS"
    phase_rc joy_fleet 0
fi

if has_phase joy_stock; then
    echo "=== phase joy_stock"
    if [ ! -d "$STOCK_WS/install" ]; then
        echo "building stock $STOCK_REF in $STOCK_WS"
        mkdir -p "$STOCK_WS/src"
        git clone --depth 1 --branch "$STOCK_REF" https://github.com/ArduPilot/ardupilot.git "$STOCK_WS/src/ardupilot" &&
            git -C "$STOCK_WS/src/ardupilot" submodule update --init --recursive --depth 1 &&
            # the stock workspace gets the same micro-ROS agent and msgs as the image
            cp -r "$WS/src/micro_ros_agent" "$WS/src/micro_ros_msgs" "$STOCK_WS/src/" 2>/dev/null
        (cd "$STOCK_WS" && colcon build --packages-up-to ardupilot_dds_tests micro_ros_agent) \
            > "$RESULTS/stock_build.log" 2>&1 || echo "stock build FAILED, see stock_build.log"
    fi
    if [ -d "$STOCK_WS/install" ]; then
        run_joy stock "$STOCK_WS"
        phase_rc joy_stock 0
    else
        phase_rc joy_stock 1
    fi
fi

echo "=== job done at $(date -u +%FT%TZ)"
grep -H . "$RESULTS"/*.exit_code
