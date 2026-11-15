#!/usr/bin/env bash
# Check the link between this companion computer and the autopilot, layer by
# layer: PPP, IP, MAVLink, the DDS agent and the DDS topics.
#
#   ./check_companion_link.sh [--autopilot-ip ADDRESS] [--mavlink-port PORT] [--ros-ws DIR]
#
# Exit status is 0 only if every check passes.
set -uo pipefail

AUTOPILOT_IP=
MAVLINK_PORT=14550
ROS_WS=$HOME/ardupilot_ws

while [ $# -gt 0 ]; do
    case "$1" in
    --autopilot-ip) AUTOPILOT_IP=$2; shift 2 ;;
    --mavlink-port) MAVLINK_PORT=$2; shift 2 ;;
    --ros-ws) ROS_WS=$2; shift 2 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
    esac
done

FAILED=0
pass() { echo "  [ ok ] $*"; }
fail() { echo "  [FAIL] $*"; FAILED=1; }

# the addresses pppd was given, unless told otherwise
if [ -z "$AUTOPILOT_IP" ] && [ -r /etc/ppp/peers/autopilot ]; then
    AUTOPILOT_IP=$(grep -oE '^[0-9.]+:[0-9.]+$' /etc/ppp/peers/autopilot | cut -d: -f2)
fi
AUTOPILOT_IP=${AUTOPILOT_IP:-192.168.144.14}

echo "PPP link"
if ip -4 -o addr show 2>/dev/null | grep -q ' ppp[0-9]'; then
    pass "ppp interface is up: $(ip -4 -o addr show | awk '/ ppp[0-9]/ {print $2, $4, $5, $6}')"
else
    fail "no ppp interface.  Is ap-ppp.service running (systemctl status ap-ppp)?  Is the autopilot powered,"
    fail "wired TX to RX and RX to TX, and set to SERIALn_PROTOCOL 48 at the same baud rate?"
fi

echo "IP"
if ping -c 3 -W 1 -q "$AUTOPILOT_IP" >/dev/null 2>&1; then
    pass "autopilot answers ping at $AUTOPILOT_IP"
else
    fail "autopilot does not answer ping at $AUTOPILOT_IP"
fi

echo "MAVLink"
# the autopilot sends MAVLink to this port; a MAVLink 2 packet starts with 0xFD
if command -v python3 >/dev/null 2>&1; then
    if python3 - "$MAVLINK_PORT" <<'EOF'; then
import socket
import sys

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
try:
    sock.bind(("0.0.0.0", int(sys.argv[1])))
except OSError:
    # something else is already listening there, which is as it should be in service
    sys.exit(2)
sock.settimeout(5)
try:
    data, _ = sock.recvfrom(2048)
except socket.timeout:
    sys.exit(1)
sys.exit(0 if data[:1] in (b"\xfd", b"\xfe") else 1)
EOF
        pass "MAVLink is arriving on UDP port $MAVLINK_PORT"
    elif [ $? -eq 2 ]; then
        pass "UDP port $MAVLINK_PORT is in use by another program (a MAVLink router or MAVSDK, presumably)"
    else
        fail "no MAVLink on UDP port $MAVLINK_PORT.  Check NET_P1_TYPE 1, NET_P1_PROTOCOL 2, NET_P1_PORT and NET_P1_IP0..3"
    fi
else
    fail "python3 not found, MAVLink not checked"
fi

echo "DDS agent"
if pgrep -f micro_ros_agent >/dev/null 2>&1; then
    pass "micro_ros_agent is running"
else
    fail "micro_ros_agent is not running (systemctl status ap-dds-agent)"
fi

echo "DDS topics"
ROS_SETUP=
for distro in jazzy humble; do
    [ -f "/opt/ros/$distro/setup.bash" ] && ROS_SETUP=/opt/ros/$distro/setup.bash && break
done
if [ -z "$ROS_SETUP" ] || [ ! -f "$ROS_WS/install/setup.bash" ]; then
    fail "no ROS 2 workspace at $ROS_WS, topics not checked"
else
    # shellcheck disable=SC1090,SC1091
    set +u && source "$ROS_SETUP" && source "$ROS_WS/install/setup.bash" && set -u
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    if timeout 15 ros2 topic echo --once /ap/control_status >/tmp/ap_control_status.$$ 2>/dev/null; then
        pass "autopilot is publishing /ap/control_status:"
        sed 's/^/         /' /tmp/ap_control_status.$$ | head -8
    else
        fail "nothing on /ap/control_status.  Check DDS_ENABLE 1, DDS_UDP_PORT and DDS_IP0..3 (this computer's address"
        fail "on the PPP link), and that the firmware was built with --enable-DDS"
    fi
    rm -f /tmp/ap_control_status.$$
    if timeout 10 ros2 service list 2>/dev/null | grep -q '^/ap/control_authority$'; then
        pass "service /ap/control_authority is offered"
    else
        fail "service /ap/control_authority not found"
    fi
fi

echo
if [ "$FAILED" -eq 0 ]; then
    echo "All checks passed."
else
    echo "Some checks failed."
fi
exit "$FAILED"
