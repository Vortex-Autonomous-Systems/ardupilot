# Companion computer setup

Sets up a Raspberry Pi 5 or an NVIDIA Jetson as the companion computer for the
ArduPilot DDS companion interface (`libraries/AP_DDS/COMPANION_CONTROL.md`).

One serial cable to the autopilot runs PPP. DDS (the control lane and
telemetry) and MAVLink (missions, logs, a ground station) both travel over it.
A vehicle has one companion, of either kind; the autopilot firmware and its
parameters are the same for both.

| | Raspberry Pi 5 | Jetson Orin Nano / Orin NX |
|---|---|---|
| Operating system | Ubuntu 24.04 | JetPack 6 (Ubuntu 22.04) |
| ROS 2 | Jazzy | Humble |
| Serial device | `/dev/ttyAMA0` | `/dev/ttyTHS1` (`/dev/ttyTHS0` on JetPack 5) |
| Flow control | set up by the script | needs `jetson-io` once, see below |

The script also runs on other combinations. Raspberry Pi OS and JetPack 5 have
no ROS 2 packages: there the script sets up the link, and the DDS agent has to
run in a container.

## Wiring

Cube Orange+ TELEM2 to the 40 pin header. The header pins are the same on both
boards. All signals are 3.3 V.

| TELEM2 pin | Signal | Header pin | Pi 5 | Jetson |
|---|---|---|---|---|
| 1 | +5 V | not connected | | |
| 2 | TX (out) | 10 | GPIO15 RXD | UART1 RX |
| 3 | RX (in) | 8 | GPIO14 TXD | UART1 TX |
| 4 | CTS (in) | 11 | GPIO17 RTS | UART1 RTS |
| 5 | RTS (out) | 36 | GPIO16 CTS | UART1 CTS |
| 6 | GND | 6 | GND | GND |

Do not connect pin 1: the companion has its own supply. Transmit goes to
receive, and each side's RTS goes to the other side's CTS. Pins 4 and 5 are
only needed for flow control; without them the link runs at 921600 baud on
three wires.

The table follows the published pinouts. It has not been checked on hardware
here, so confirm it against the pinout of your carrier board before powering
up.

## Companion

Copy this repository (or at least `Tools/ros2`) to the companion, then:

```bash
cd Tools/ros2/companion_setup
sudo ./setup_companion.sh
sudo reboot                      # if the script says so
./check_companion_link.sh
```

The script works out which board it is on. It

1. frees the header serial port: on the Pi 5 it enables the port with RTS and
   CTS and removes the login console from it, on the Jetson it stops the
   console service that holds the port;
2. installs `pppd` and `ap-ppp.service`, which keeps the PPP link up and
   brings it back by itself after the autopilot reboots or the connector is
   reseated;
3. builds a ROS 2 workspace in `~/ardupilot_ws` with `ardupilot_msgs` and the
   Micro XRCE-DDS agent, and installs `ap-dds-agent.service`.

`./setup_companion.sh --help` lists the options: another serial device, baud
rate, addresses, workspace, or the link without ROS.

**Jetson flow control.** On the Jetson the RTS and CTS header pins are plain
GPIO until the header is reconfigured. Run
`sudo /opt/nvidia/jetson-io/jetson-io.py`, choose *Configure Jetson 40pin
Header*, enable `uarta-cts/rts`, reboot, and run
`sudo ./setup_companion.sh --flow-control on`. Until then the script sets the
link up without flow control.

## Autopilot

Build the firmware with DDS and Remote ID and load `cube_orange_plus_ppp.parm`:

```bash
./waf configure --board CubeOrangePlus --enable-DDS --enable-opendroneid
./waf copter        # or plane, rover
```

Set `BRD_SER2_RTSCTS` to 1 when RTS and CTS are wired and enabled on the
companion, and to 0 when they are not. Reboot the autopilot.

## What you get

| | |
|---|---|
| PPP link | companion `192.168.144.15`, autopilot `192.168.144.14` |
| DDS | topics and services under `/ap/` for every ROS 2 node on the companion |
| MAVLink | UDP port 14550 on the companion, for MAVSDK, a MAVLink router or a ground station |

ROS 2 nodes that call the autopilot's services have to use Fast DDS:

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source ~/ardupilot_ws/install/setup.bash
ros2 topic echo /ap/control_status
```

With CycloneDDS the topics arrive but service calls are never answered.

## Checking the link

`check_companion_link.sh` tests the link layer by layer and says what to look
at when a layer fails: the ppp interface, ping to the autopilot, MAVLink
arriving, the agent running, `/ap/control_status` arriving and the control
authority service being offered.

## How this was tested

- The `pppd` options in `ppp-options` are the ones the simulated flights in
  `../companion_control_tests` run with. Those flights cover the whole Copter
  flight over PPP with MAVLink alongside, the connector being pulled in flight
  and put back, and `pppd` being restarted.
- The flights are run with the companion on ROS 2 Humble (Ubuntu 22.04) and on
  ROS 2 Jazzy (Ubuntu 24.04).
- `setup_companion.sh` is run in containers, where it builds the workspace and
  writes the configuration into a staging directory: Ubuntu 24.04 with Jazzy
  on emulated arm64 (the Pi 5 case), and Ubuntu 22.04 with Humble on x86-64
  and on emulated arm64 (the Jetson case). On emulated arm64 with Humble the
  agent's build failed once and passed when run again; the script now runs
  the build a second time if the first fails.

Not tested: the script on a real Raspberry Pi 5 or Jetson, the serial port
configuration it writes there, and the link over a real cable. Do the first
run on the bench with the propellers off, and use `check_companion_link.sh`.
