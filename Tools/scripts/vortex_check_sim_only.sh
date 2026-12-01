#!/usr/bin/env bash
# Vortex (decision S-22, request F-6): prove that the simulation-only changes
# on this branch leave the flown firmware unchanged.
#
# Builds Copter for a flight controller twice from the same commit: once as it
# is, and once with the simulation-only paths put back to their state at the
# merge base with BASE. Both are --consistent-builds builds of the same commit,
# so the embedded version and dirty flag are the same, and the two firmware
# images must be identical byte for byte.
#
#   Tools/scripts/vortex_check_sim_only.sh [BASE]
#
# BASE defaults to origin/vortex/fleet-4.7; BOARD (default CubeOrangePlus) and
# OUT (default /tmp/vortex_sim_only, logs and images) can be set in the
# environment. Exit status 0: identical; 1: they differ; 2: could not check.
#
# Build identity (AP_BuildIdentity, F-3): a --consistent-builds build embeds
# fixed placeholders for the commit, the full commit, the dirty flag (always
# 1) and the build root, and no build date, so both images carry the same
# identity whatever the commit and work tree. The image SHA-256 is measured
# at run time, never embedded.
#
# EXTRA_SIM_ONLY (space-separated paths) adds paths to the simulation-only
# set; CI uses it with a deliberate one-byte flight-code change to prove the
# comparison fails when it should.
set -euo pipefail

BASE=${1:-origin/vortex/fleet-4.7}
BOARD=${BOARD:-CubeOrangePlus}
OUT=${OUT:-/tmp/vortex_sim_only}
SIM_ONLY=(
    libraries/SITL
    libraries/AP_InertialSensor/AP_InertialSensor_SITL.cpp
    libraries/AP_InertialSensor/AP_InertialSensor_SITL.h
)
# shellcheck disable=SC2206
SIM_ONLY+=(${EXTRA_SIM_ONLY:-})

cd "$(git rev-parse --show-toplevel)"
mkdir -p "$OUT"

if ! git diff --quiet || ! git diff --cached --quiet; then
    echo "the working tree has changes; run this on a clean checkout" >&2
    exit 2
fi
base=$(git merge-base "$BASE" HEAD) || { echo "no merge base with $BASE" >&2; exit 2; }
echo "HEAD $(git rev-parse HEAD), merge base with $BASE: $base, board $BOARD"
echo "simulation-only changes:"
git diff --stat "$base" HEAD -- "${SIM_ONLY[@]}"

build() {  # label
    ./waf configure --board "$BOARD" --consistent-builds > "$OUT/configure_$1.log" 2>&1
    ./waf copter > "$OUT/build_$1.log" 2>&1
    cp "build/$BOARD/bin/arducopter.bin" "$OUT/arducopter_$1.bin"
}

build head

# put the simulation-only paths back as they were at the merge base, files
# added since then included, and restore them however this script ends
trap 'git checkout -q HEAD -- "${SIM_ONLY[@]}"; git clean -fdq -- "${SIM_ONLY[@]}"' EXIT
git diff --binary "$base" HEAD -- "${SIM_ONLY[@]}" > "$OUT/sim_only.patch"
if [ -s "$OUT/sim_only.patch" ]; then
    git apply -R "$OUT/sim_only.patch"
fi
build without_sim_changes

sha256sum "$OUT/arducopter_head.bin" "$OUT/arducopter_without_sim_changes.bin"
if cmp -s "$OUT/arducopter_head.bin" "$OUT/arducopter_without_sim_changes.bin"; then
    echo "identical: the simulation-only changes do not change the $BOARD firmware"
    exit 0
fi
echo "DIFFERENT: the simulation-only changes change the $BOARD firmware" >&2
cmp -l "$OUT/arducopter_head.bin" "$OUT/arducopter_without_sim_changes.bin" | head -20 >&2 || true
exit 1
