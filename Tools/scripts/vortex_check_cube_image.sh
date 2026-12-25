#!/usr/bin/env bash
# Vortex (owner ruling on failure creation, F-7; ruling S-83): the checks of
# a Cube Orange+ Copter image that goes on an aircraft.
#
#   Tools/scripts/vortex_check_cube_image.sh build/CubeOrangePlus/bin/arducopter.bin
#
# The developer failure-creation commands are compiled out of flight
# controllers. Thus none of their messages can be in the image, while a
# message that the image must carry is in it. The second check proves that
# the first check can find a text in this image.
#
# Remote ID (owner ruling of 2026-12-24): the function must be in the image. A
# build without --enable-opendroneid fails here. The part of ArduPilot that
# writes the ID into the bootloader sector must not be in the image: a power
# loss in that write can stop the board for ever.
#
# Tools/scripts/build_ci.sh (target dds-cube) and the workflow "vortex
# release image" call this script, thus the two builds get the same checks.
# Exit status 0: the image passed. 1: it did not.
set -eu

image=${1:?usage: vortex_check_cube_image.sh IMAGE.bin}

grep -a -q -F "Signing setup refused on MAV" "$image" || { echo "check broken: expected string not in $image"; exit 1; }
for s in "entering lockup" "dereferencing a bad thing" "calling AP_HAL::panic" "wiping parameter storage header" \
         "Creating long loop" "Creating internal error" "Creating mutex deadlock" "YOU~RE WELCOME"; do
    if grep -a -q -F "$s" "$image"; then
        echo "failure creation is compiled into $image: found \"$s\""
        exit 1
    fi
done
echo "no failure-creation handler in $image"

grep -a -q -F "ODID: lost transmitter" "$image" || { echo "Remote ID is not in $image: configure with --enable-opendroneid"; exit 1; }
if grep -a -q -F "DID_UAS_ID=" "$image"; then
    echo "$image can write the Remote ID into the bootloader sector: found \"DID_UAS_ID=\""
    exit 1
fi
echo "Remote ID is in $image, and it does not write the bootloader sector"
