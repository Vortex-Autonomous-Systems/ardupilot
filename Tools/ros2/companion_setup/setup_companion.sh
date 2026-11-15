#!/usr/bin/env bash
# Set up a companion computer for the ArduPilot DDS companion interface.
#
# Supported boards: Raspberry Pi 5 and NVIDIA Jetson (Orin Nano / Orin NX
# developer kit carrier).  One serial cable to the autopilot carries PPP, and
# over it DDS and MAVLink.  See README.md for the wiring and the autopilot
# parameters.
#
# The script
#   1. frees the header UART and sets up flow control where it can,
#   2. installs pppd and a service that keeps the PPP link up,
#   3. builds the ROS 2 workspace (messages and the XRCE-DDS agent) and
#      installs a service that runs the agent.
#
# Run it as root on the companion:   sudo ./setup_companion.sh
# Run it again at any time; it only changes what differs.
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

PLATFORM=auto
DEVICE=auto
BAUD=921600
FLOW_CONTROL=auto
COMPANION_IP=192.168.144.15
AUTOPILOT_IP=192.168.144.14
DDS_PORT=2019
ROS_WS=
RUN_USER=${SUDO_USER:-root}
BUILD_ROS=1
ROOT=
REBOOT_NEEDED=0

usage() {
    cat <<EOF
Usage: sudo $0 [options]

  --platform pi5|jetson|generic  board type (default: detect)
  --device PATH                  serial device wired to the autopilot (default: by board)
  --baud RATE                    serial speed, must match SERIALn_BAUD (default: $BAUD)
  --flow-control on|off|auto     RTS/CTS flow control (default: on for the Pi 5, off for a Jetson)
  --companion-ip ADDRESS         this computer's address on the link (default: $COMPANION_IP)
  --autopilot-ip ADDRESS         the autopilot's address on the link (default: $AUTOPILOT_IP)
  --dds-port PORT                UDP port of the DDS agent, must match DDS_UDP_PORT (default: $DDS_PORT)
  --user NAME                    user that runs the DDS agent (default: the user calling sudo)
  --ros-ws DIR                   ROS 2 workspace to build (default: that user's ~/ardupilot_ws)
  --no-ros                       set up the link only
  --root DIR                     for testing: write the system configuration under DIR instead of /,
                                 and do not touch services or users.  Packages are still installed and
                                 the workspace is still built.
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
    --platform) PLATFORM=$2; shift 2 ;;
    --device) DEVICE=$2; shift 2 ;;
    --baud) BAUD=$2; shift 2 ;;
    --flow-control) FLOW_CONTROL=$2; shift 2 ;;
    --companion-ip) COMPANION_IP=$2; shift 2 ;;
    --autopilot-ip) AUTOPILOT_IP=$2; shift 2 ;;
    --dds-port) DDS_PORT=$2; shift 2 ;;
    --user) RUN_USER=$2; shift 2 ;;
    --ros-ws) ROS_WS=$2; shift 2 ;;
    --no-ros) BUILD_ROS=0; shift ;;
    --root) ROOT=$2; shift 2 ;;
    -h | --help) usage; exit 0 ;;
    *) echo "unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

say() { echo "[companion] $*"; }
die() { echo "[companion] ERROR: $*" >&2; exit 1; }

# commands that change services and users are skipped when staging into --root
system() {
    if [ -n "$ROOT" ]; then
        say "would run: $*"
    else
        "$@"
    fi
}

if [ "$(id -u)" -ne 0 ]; then
    die "run as root (sudo $0)"
fi

case "$FLOW_CONTROL" in on | off | auto) ;; *) die "--flow-control must be on, off or auto" ;; esac
case "$BAUD" in '' | *[!0-9]*) die "--baud must be a number" ;; esac
case "$DDS_PORT" in '' | *[!0-9]*) die "--dds-port must be a number" ;; esac

# ---------------------------------------------------------------------------
# which board is this
# ---------------------------------------------------------------------------
if [ "$PLATFORM" = auto ]; then
    MODEL=$(tr -d '\0' </proc/device-tree/model 2>/dev/null || true)
    case "$MODEL" in
    *"Raspberry Pi 5"*) PLATFORM=pi5 ;;
    *Jetson* | *NVIDIA*) PLATFORM=jetson ;;
    *) PLATFORM=generic ;;
    esac
    say "board: ${MODEL:-unknown} -> $PLATFORM"
fi

# replace a line matching a pattern in a file, or append the line
set_line() {
    local file=$1 pattern=$2 line=$3
    mkdir -p "$(dirname "$file")"
    touch "$file"
    if grep -qxF "$line" "$file"; then
        return 1
    fi
    if grep -qE "$pattern" "$file"; then
        sed -i -E "s|$pattern.*|$line|" "$file"
    else
        echo "$line" >>"$file"
    fi
    return 0
}

case "$PLATFORM" in
pi5)
    # GPIO14 (pin 8) TX, GPIO15 (pin 10) RX, GPIO16 (pin 36) CTS, GPIO17 (pin 11) RTS
    [ "$DEVICE" = auto ] && DEVICE=/dev/ttyAMA0
    [ "$FLOW_CONTROL" = auto ] && FLOW_CONTROL=on
    CONFIG=$ROOT/boot/firmware/config.txt
    CMDLINE=$ROOT/boot/firmware/cmdline.txt
    if [ "$DEVICE" = /dev/ttyAMA0 ]; then
        if [ "$FLOW_CONTROL" = on ]; then
            WANTED="dtoverlay=uart0-pi5,ctsrts"
        else
            WANTED="dtoverlay=uart0-pi5"
        fi
        if set_line "$CONFIG" '^dtoverlay=uart0-pi5' "$WANTED"; then
            say "$CONFIG: $WANTED"
            REBOOT_NEEDED=1
        fi
        # a login console on the header UART would talk over the link
        if [ -f "$CMDLINE" ] && grep -qE 'console=(ttyAMA0|serial0)[^ ]*' "$CMDLINE"; then
            if grep -qE 'console=ttyAMA0' "$CMDLINE" || [ "$(readlink -f "$ROOT/dev/serial0" 2>/dev/null)" = "$ROOT/dev/ttyAMA0" ]; then
                sed -i -E 's/console=(ttyAMA0|serial0)[^ ]* ?//g' "$CMDLINE"
                say "$CMDLINE: serial console removed from the header UART"
                REBOOT_NEEDED=1
            fi
        fi
        system systemctl disable --now serial-getty@ttyAMA0.service 2>/dev/null || true
    fi
    ;;
jetson)
    # 40 pin header: pin 8 TX, pin 10 RX, pin 11 RTS, pin 36 CTS.
    # JetPack 6 names the port ttyTHS1, JetPack 5 names it ttyTHS0.
    if [ "$DEVICE" = auto ]; then
        if [ -e "$ROOT/dev/ttyTHS1" ]; then
            DEVICE=/dev/ttyTHS1
        elif [ -e "$ROOT/dev/ttyTHS0" ]; then
            DEVICE=/dev/ttyTHS0
        else
            die "no /dev/ttyTHS* found; pass --device"
        fi
    fi
    if [ "$FLOW_CONTROL" = auto ]; then
        # RTS and CTS are plain GPIO until the header is reconfigured
        FLOW_CONTROL=off
        say "flow control is off.  To use it, run sudo /opt/nvidia/jetson-io/jetson-io.py,"
        say "choose 'Configure Jetson 40pin Header' and enable uarta-cts/rts, reboot,"
        say "then run this script again with --flow-control on."
    fi
    # the NVIDIA console service holds the header UART
    system systemctl disable --now nvgetty.service 2>/dev/null || true
    ;;
generic)
    [ "$DEVICE" = auto ] && die "unknown board; pass --device, and --platform if it is a Pi 5 or a Jetson"
    [ "$FLOW_CONTROL" = auto ] && FLOW_CONTROL=off
    ;;
*) die "--platform must be pi5, jetson or generic" ;;
esac

say "serial device $DEVICE at $BAUD baud, flow control $FLOW_CONTROL"

# ---------------------------------------------------------------------------
# PPP link
# ---------------------------------------------------------------------------
export DEBIAN_FRONTEND=noninteractive
if ! command -v pppd >/dev/null 2>&1; then
    apt-get update -qq
    apt-get install -y -qq ppp
fi
if [ "$RUN_USER" != root ]; then
    system usermod -a -G dialout "$RUN_USER"
fi

PEER=$ROOT/etc/ppp/peers/autopilot
mkdir -p "$(dirname "$PEER")"
{
    echo "# PPP link to the ArduPilot autopilot.  Written by setup_companion.sh."
    echo "$DEVICE"
    echo "$BAUD"
    echo "$COMPANION_IP:$AUTOPILOT_IP"
    if [ "$FLOW_CONTROL" = on ]; then echo crtscts; else echo nocrtscts; fi
    echo lock
    echo
    cat "$SCRIPT_DIR/ppp-options"
} >"$PEER"
say "wrote $PEER"

UNIT_DIR=$ROOT/etc/systemd/system
mkdir -p "$UNIT_DIR"
cat >"$UNIT_DIR/ap-ppp.service" <<EOF
[Unit]
Description=PPP link to the ArduPilot autopilot
After=network.target

[Service]
ExecStart=/usr/sbin/pppd call autopilot
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
say "wrote $UNIT_DIR/ap-ppp.service"

# ---------------------------------------------------------------------------
# ROS 2 workspace and DDS agent
# ---------------------------------------------------------------------------
ROS_DISTRO_FOUND=
for distro in jazzy humble; do
    if [ -f "/opt/ros/$distro/setup.bash" ]; then
        ROS_DISTRO_FOUND=$distro
        break
    fi
done

if [ "$BUILD_ROS" = 1 ] && [ -z "$ROS_DISTRO_FOUND" ]; then
    say "no ROS 2 Humble or Jazzy found under /opt/ros: the link is set up, the DDS agent is not."
    say "Install ROS 2 (Jazzy on Ubuntu 24.04, Humble on Ubuntu 22.04 / JetPack 6) and run this script again,"
    say "or run the agent in a container with host networking."
    BUILD_ROS=0
fi

if [ "$BUILD_ROS" = 1 ]; then
    if [ -z "$ROS_WS" ]; then
        ROS_WS=$(getent passwd "$RUN_USER" | cut -d: -f6)/ardupilot_ws
    fi
    say "ROS 2 $ROS_DISTRO_FOUND, workspace $ROS_WS"
    apt-get update -qq
    apt-get install -y -qq git build-essential cmake python3-colcon-common-extensions         "ros-$ROS_DISTRO_FOUND-rmw-fastrtps-cpp" "ros-$ROS_DISTRO_FOUND-rmw-dds-common"         "ros-$ROS_DISTRO_FOUND-rosidl-default-generators" "ros-$ROS_DISTRO_FOUND-std-msgs"         "ros-$ROS_DISTRO_FOUND-geometry-msgs"
    BUILD="
set -eo pipefail
mkdir -p '$ROS_WS/src'
cd '$ROS_WS/src'
[ -d micro-ROS-Agent ] || git clone -q --depth 1 -b $ROS_DISTRO_FOUND https://github.com/micro-ROS/micro-ROS-Agent.git
[ -d micro_ros_msgs ] || git clone -q --depth 1 -b $ROS_DISTRO_FOUND https://github.com/micro-ROS/micro_ros_msgs.git
rm -rf ardupilot_msgs
cp -r '$SCRIPT_DIR/../ardupilot_msgs' ardupilot_msgs
cd '$ROS_WS'
source /opt/ros/$ROS_DISTRO_FOUND/setup.bash
build() { colcon build --event-handlers console_cohesion- console_direct- --packages-up-to micro_ros_agent ardupilot_msgs --cmake-args -DBUILD_TESTING=OFF; }
# the agent's nested build has been seen to fail once and pass when run again
build || build
"
    if [ "$RUN_USER" = root ]; then
        bash -c "$BUILD"
    else
        sudo -u "$RUN_USER" -H bash -c "$BUILD"
    fi

    cat >"$UNIT_DIR/ap-dds-agent.service" <<EOF
[Unit]
Description=Micro XRCE-DDS agent for the ArduPilot autopilot
After=network.target

[Service]
User=$RUN_USER
# ROS 2 nodes that call the autopilot's services must use Fast DDS as well
Environment=RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ExecStart=/bin/bash -c 'source /opt/ros/$ROS_DISTRO_FOUND/setup.bash && source $ROS_WS/install/setup.bash && exec ros2 run micro_ros_agent micro_ros_agent udp4 -p $DDS_PORT'
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF
    say "wrote $UNIT_DIR/ap-dds-agent.service"
fi

system systemctl daemon-reload
system systemctl enable ap-ppp.service
[ "$BUILD_ROS" = 1 ] && system systemctl enable ap-dds-agent.service

# ---------------------------------------------------------------------------
say "done."
say "Autopilot parameters: see cube_orange_plus_ppp.parm (DDS_IP and NET_P1_IP = $COMPANION_IP,"
if [ "$FLOW_CONTROL" = on ]; then
    say "BRD_SER2_RTSCTS = 1, SERIAL2_BAUD to match $BAUD)."
else
    say "BRD_SER2_RTSCTS = 0, SERIAL2_BAUD to match $BAUD)."
fi
if [ "$REBOOT_NEEDED" = 1 ]; then
    say "Reboot this computer for the serial port changes to take effect."
else
    say "Start the services now with: sudo systemctl start ap-ppp ap-dds-agent"
fi
say "Then check the link with: ./check_companion_link.sh"
