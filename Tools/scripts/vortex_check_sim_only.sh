#!/usr/bin/env bash
# Vortex (decision S-22, request F-6): prove that the simulation-only changes
# on this branch leave the flown firmware unchanged.
#
# Builds Copter for a flight controller twice from the same commit: once as it
# is, and once with the simulation-only paths put back to their state at a
# comparison base. Both are --consistent-builds builds of the same commit,
# so the embedded version and dirty flag are the same, and the two firmware
# images must be identical byte for byte.
#
#   Tools/scripts/vortex_check_sim_only.sh [BASE]
#
# BASE defaults to origin/vortex/fleet-4.7; BOARD (default CubeOrangePlus) and
# OUT (default /tmp/vortex_sim_only, logs and images) can be set in the
# environment.
#
# The comparison base (F-26 F, CI-1). First the merge base of BASE and HEAD.
# On the fleet branch itself, HEAD is the same as BASE (or an ancestor of it),
# so the merge base is HEAD and nothing differs: a check against it compares
# nothing and passes with no meaning. The same is true for a topic branch that
# has no simulation-only change. In these cases the script uses FALLBACK_BASE
# (default: the tag Copter-4.7.3, the upstream release that the fleet branch
# starts from). The tag always gives a real comparison: it covers all the
# simulation-only changes of the fleet. The previous fleet head and the first
# parent are not used: a merge of other work often has no simulation-only
# change against them, and a push of several commits has no single previous
# head. If the fallback also gives no difference, the script says that nothing
# was compared and exits with 3. This is not a pass.
#
# The configuration is the one of the release image (workflow vortex release
# image): ./waf configure --board BOARD --enable-DDS --enable-opendroneid, plus
# --consistent-builds.
# That needs Micro-XRCE-DDS-Gen (microxrceddsgen) on the PATH. To build without
# DDS, set CONFIGURE_ARGS to an empty string.
#
# Exit status 0: identical; 1: they differ; 2: could not check;
# 3: nothing was compared (no simulation-only change against any base).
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
FALLBACK_BASE=${FALLBACK_BASE:-Copter-4.7.3}
BOARD=${BOARD:-CubeOrangePlus}
OUT=${OUT:-/tmp/vortex_sim_only}
# the configuration of the release image: it has DDS and Remote ID
if [ -z "${CONFIGURE_ARGS+x}" ]; then
    CONFIGURE_ARGS="--enable-DDS --enable-opendroneid"
fi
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
if [[ " $CONFIGURE_ARGS " == *" --enable-DDS "* ]] && ! command -v microxrceddsgen > /dev/null; then
    echo "microxrceddsgen is not on the PATH: the build with --enable-DDS needs it" >&2
    exit 2
fi

# true if the simulation-only paths of HEAD differ from the commit $1
sim_only_differs() {
    ! git diff --quiet "$1" HEAD -- "${SIM_ONLY[@]}"
}

base=""
why=""
if merge_base=$(git merge-base "$BASE" HEAD 2> /dev/null); then
    if sim_only_differs "$merge_base"; then
        base=$merge_base
        why="merge base with $BASE"
    elif [ "$merge_base" = "$(git rev-parse HEAD)" ]; then
        echo "HEAD is the same as $BASE or an ancestor of it: nothing to compare with the merge base"
    else
        echo "no simulation-only change since the merge base $merge_base with $BASE"
    fi
else
    echo "no merge base with $BASE"
fi
if [ -z "$base" ]; then
    if ! fallback=$(git rev-parse -q --verify "$FALLBACK_BASE^{commit}"); then
        echo "no comparison base: $FALLBACK_BASE does not exist (fetch the tags)" >&2
        exit 2
    fi
    if sim_only_differs "$fallback"; then
        base=$fallback
        why="fallback base $FALLBACK_BASE"
    else
        echo "NOTHING WAS COMPARED: the simulation-only paths of HEAD are the same as at $BASE and at $FALLBACK_BASE." >&2
        echo "This is not a pass. Check that SIM_ONLY names the right paths." >&2
        exit 3
    fi
fi
echo "HEAD $(git rev-parse HEAD), comparison base: $base ($why), board $BOARD, configure: $CONFIGURE_ARGS"
echo "simulation-only changes:"
git diff --stat "$base" HEAD -- "${SIM_ONLY[@]}"

build() {  # label
    # shellcheck disable=SC2086
    ./waf configure --board "$BOARD" $CONFIGURE_ARGS --consistent-builds > "$OUT/configure_$1.log" 2>&1
    ./waf copter > "$OUT/build_$1.log" 2>&1
    cp "build/$BOARD/bin/arducopter.bin" "$OUT/arducopter_$1.bin"
}

build head

# put the simulation-only paths back as they were at the comparison base, files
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
