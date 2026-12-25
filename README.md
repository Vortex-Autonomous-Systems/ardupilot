# Vortex fleet firmware

The flight controller firmware for Vortex Autonomous Systems drones
(SENTINEL, Ranger and the models that follow). It is
[ArduPilot](https://ardupilot.org) `Copter-4.7.3` plus the Vortex changes:

- a companion computer can fly the drone over DDS (ROS 2) without ever
  becoming RC input;
- the ground station's MAVLink is signed;
- only the pilot and the Vortex ground station arm the drone, never the
  companion;
- the firmware reports exactly which build is running.

The branch to build is **`vortex/fleet-4.7`**. It is the same on GitHub and
GitLab. Most models fly the same fleet build. Each model's own setup
(parameters, RC switches, scripts) goes on the drone, not into the firmware.

This repository is not a general ArduPilot distribution. For ArduPilot
itself, see [README.ArduPilot.md](README.ArduPilot.md) and
[ardupilot.org](https://ardupilot.org).

| | |
|---|---|
| Base | ArduPilot `Copter-4.7.3` (tag `Copter-4.7.3`, the same commit as Plane and Rover 4.7.3) |
| Reference hardware | Cube Orange+, Copter, with DDS and PPP |
| Companion computers | Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy) or NVIDIA Jetson Orin (JetPack 6, ROS 2 Humble) |
| Branch and release rules | [VORTEX.md](VORTEX.md) |

## Contents

- [Who controls the drone](#who-controls-the-drone)
- [What the Vortex changes add](#what-the-vortex-changes-add)
- [Getting the firmware](#getting-the-firmware)
- [Setting up a drone](#setting-up-a-drone)
- [Vortex parameters](#vortex-parameters)
- [Tests](#tests)
- [Documentation](#documentation)
- [Branches, tags and releases](#branches-tags-and-releases)
- [Licence](#licence)

## Who controls the drone

Three sources can command the drone. A higher one always takes the vehicle
from a lower one:

1. **The pilot's RC transmitter.** The physical sticks and switches always
   win.
2. **The ground station**, over signed MAVLink.
3. **The companion computer**, over DDS or its own MAVLink link. It flies
   only through position, velocity and attitude setpoints and guided
   commands, and only while the vehicle is armed in GUIDED (or in its
   mission segment) and the RC cut-off is off: the flight mode is the
   authority (S-122). It never arms the vehicle (S-125). It is never RC
   input:
   - `/ap/joy` is not built;
   - RC overrides and manual control are refused from its component ids and
     its link;
   - it has a list of permitted items. Each other parameter, command,
     message and file operation is refused (owner rulings of 2026-12-23,
     in the fleet since `0ecdbdd169`).

A watchdog holds the drone when the companion's setpoints stop. It then runs
`DDS_LOSS_ACT` when the companion's heartbeat stops. The pilot can lock the
companion out with an RC switch (`DDS_RC_CUT_CH`).

The full rules are in
[libraries/AP_DDS/COMPANION_CONTROL.md](libraries/AP_DDS/COMPANION_CONTROL.md).

## What the Vortex changes add

| Feature | What it does | Details |
|---|---|---|
| Companion control over DDS | The flight mode is the authority (GUIDED or a mission segment), a request text to the station, heartbeat watchdog, trajectory, attitude and velocity setpoints, vehicle commands and a control status topic, for Copter, Plane, QuadPlane and Rover | [COMPANION_CONTROL.md](libraries/AP_DDS/COMPANION_CONTROL.md) |
| Companion segments in AUTO for Plane and QuadPlane | `MAV_CMD_NAV_GUIDED_ENABLE` with the limits of `MAV_CMD_DO_GUIDED_LIMITS` gives control to the companion for one part of a mission, as on Copter. A segment keeps its flight type: no VTOL transition inside it (Vortex F-10) | [COMPANION_CONTROL.md](libraries/AP_DDS/COMPANION_CONTROL.md#companion-segments-in-auto) |
| Permitted lists for the companion | The companion (component ids 191 to 194, or the link on `MAV_CC_PORT` or with `MAVn_OPTIONS` bit 14) can use only the items of its tables, over MAVLink and DDS. It writes only `DDS_UPD_LOCK` and no tuning parameter, changes missions under a mission rule, and selects a safety mode under a mode rule. It cannot arm, send RC input or fly with MAVLink setpoints. A link other than USB that accepts unsigned messages keeps its short allow list. In the fleet since `67859ab324` (gate GREEN, 2026-12-24) | [3.2 MAVLink rules](docs/vortex/developer-guide/03-2-mavlink-rules.md#the-boundary-for-restricted-sources-f-18) |
| Signing exemptions only on declared ports | With a signing key set, a port that accepts unsigned MAVLink must be the companion's (`MAV_CC_PORT`), a MAVLink 1 ADS-B receiver's (`MAV_ADSB_PORT`) or a payload board's (`MAV_PAY_PORTS`). Otherwise arming is refused | [VORTEX.md](VORTEX.md#what-the-vortex-commits-change) |
| Payload boards on a restricted port | A payload board (lights, drop release) on a port in `MAV_PAY_PORTS` must use this vehicle's system id and a component id from 25 to 99. The vehicle processes only its heartbeat, command answers and status texts, forwards only 7 of its messages to the station and the companion, and forwards to it only frames addressed to it. A drop board releases on `MAV_CMD_DO_GRIPPER` (`GRIP_TYPE` 3, MAVLink): from a mission item, the station, the companion or the pilot's switch, one command each time, never by itself (decision D-135, F-9). A MAVLink requester gets `IN_PROGRESS`, then one final `COMMAND_ACK` with the board's answer. The vehicle signs the board's forwarded frames again for a signed link; frames from other links go out as received | [VORTEX.md](VORTEX.md#what-the-vortex-commits-change) |
| Signed MAVLink over off-the-shelf radios | SiYi and Skydroid links carry signed MAVLink as a transparent transport. A bench checklist checks each radio model | [radio_signing_bench.md](Tools/ros2/companion_setup/radio_signing_bench.md) |
| One normal arm | The pilot arms with the sticks or an RC switch, the ground station with `MAV_CMD_COMPONENT_ARM_DISARM` on its signed link. A cloud-commanded flight has the same arm. The cloud arming lock of earlier builds is gone (owner ruling 2026-12-24) | [3.4 Arming](docs/vortex/developer-guide/03-4-arming.md) |
| Build identity | The full commit, a dirty flag and a SHA-256 of the running image, in `@SYS/build.json` (MAVLink FTP) and the `VBLD` log message, so the staff console can match a drone to an admitted build | [AP_BuildIdentity/README.md](libraries/AP_BuildIdentity/README.md) |
| DDS topic rates for a serial link | The setup of a model can set longer periods for the IMU, the time and the clock topic, for example 10 Hz (decision D-50), so DDS and MAVLink fit one 921600 baud PPP link. The defaults are ArduPilot's 200/100/100 Hz | [COMPANION_CONTROL.md](libraries/AP_DDS/COMPANION_CONTROL.md#parameters) |
| No developer failure creation on flight controllers | The reboot command's lock-up, panic and parameter-wipe sequences are compiled out of every ChibiOS board (`AP_MAVLINK_FAILURE_CREATION_ENABLED` 0). SITL keeps them for fault tests | [VORTEX.md](VORTEX.md#what-the-vortex-commits-change) |
| Status for the station and the companion | A signed link of the station and the companion's link get the reason of the mode (`VX_MODE`), the active failsafes (`VX_FSAFE`) and the seconds to the return after a fence stop (`VX_FWAIT`) as `NAMED_VALUE_INT` (CR-0022) | [VORTEX.md](VORTEX.md#what-the-vortex-commits-change) |
| Companion events | The companion's link gets `VX_FENCE` (the enabled and present fences, at 1 Hz and at once on a change, at most every 100 ms) and `VX_CRASH` (cause and count of a crash-check disarm, a Plane crash detection or a parachute release, three times at 1 Hz, then every 10 s until reboot) as `NAMED_VALUE_INT` (F-13). A signed link of the station gets `VX_FENCE` too | [VORTEX.md](VORTEX.md#what-the-vortex-commits-change) |
| Vortex boot tune | The buzzer can play the Vortex tune at boot (`NTF_BOOT_TUNE` 1) | [Vortex parameters](#vortex-parameters) |
| Simulation additions | SITL JSON RPM and compass inputs, IMU saturation and GPS fix type, for vortex-sim. CI proves they leave the flight controller image byte for byte unchanged | [SITL JSON readme](libraries/SITL/examples/JSON/readme.md), [vortex_check_sim_only.sh](Tools/scripts/vortex_check_sim_only.sh) |

For every commit, run `git log --first-parent Copter-4.7.3..vortex/fleet-4.7`.

## Getting the firmware

### Release images from CI

The image that goes on an aircraft is a controlled build (owner ruling
S-83). Every push to a `vortex/**` branch runs the workflow
`vortex release image`. It builds Copter with DDS for the Cube Orange+ (the
flown configuration) two times from the same commit. The workflow:

- uses a container that is pinned by its digest and a code generator that
  is pinned by its commit, with no cache;
- makes sure that the image carries the real commit hash;
- fails if the image carries any of the failure-creation code;
- compares the two builds byte for byte, and fails if they are different.

Each build keeps the `.apj`, `.abin` and `.bin` with a `SHA256SUMS` file
and a `BUILD_INFO.txt` file for 90 days. The artifacts are
`vortex-cube-orange-plus-release-a` and `vortex-cube-orange-plus-release-b`.
The build identity a drone reports must match the `.bin`'s SHA-256.

```bash
gh run download <run id> -R Vortex-Autonomous-Systems/ardupilot -n vortex-cube-orange-plus-release-a
sha256sum -c SHA256SUMS
```

Do not take an image from the `cube` job of the `test dds` workflow. That
build has placeholder values for the git version, so its image was never
the image of its commit. That job keeps no image now.

A green run of this workflow is not a release. No fleet release exists at
this time (see [VORTEX.md](VORTEX.md#tags)).

### Building it yourself

The build is the standard ArduPilot one
([build instructions](BUILD.md)), with DDS turned on:

```bash
git clone --recursive -b vortex/fleet-4.7 https://github.com/Vortex-Autonomous-Systems/ardupilot.git
cd ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y   # once

# Cube Orange+, as flown
./waf configure --board CubeOrangePlus --enable-DDS
./waf copter            # build/CubeOrangePlus/bin/arducopter.apj

# SITL, for the tests
./waf configure --board sitl --enable-DDS
./waf copter plane rover
```

Building DDS needs `microxrceddsgen` on the `PATH`, as described in
[libraries/AP_DDS/README.md](libraries/AP_DDS/README.md). Flash the `.apj`
with a ground station or `Tools/scripts/uploader.py`.

## Setting up a drone

The firmware does not decide whether a drone is trusted. Vortex staff do,
in the staff console. To set up a drone:

1. **Flash** the fleet image (or the model's build, see
   [VORTEX.md](VORTEX.md)).
2. **Connect the companion.** Load
   [cube_orange_plus_ppp.parm](Tools/ros2/companion_setup/cube_orange_plus_ppp.parm)
   on the autopilot. Run
   [setup_companion.sh](Tools/ros2/companion_setup/setup_companion.sh) on
   the Raspberry Pi 5 or Jetson, then check with
   [check_companion_link.sh](Tools/ros2/companion_setup/check_companion_link.sh).
   One serial cable carries PPP, with DDS and MAVLink on it. See
   [companion_setup/README.md](Tools/ros2/companion_setup/README.md).
3. **Make the link safe:**
   - set `DDS_RC_CUT_CH` to the pilot's cut-off switch. The vehicle does
     not arm with companion control on and no cut-off channel;
   - keep `DDS_OPTIONS` at 0;
   - choose `DDS_LOSS_ACT`.
4. **Sign MAVLink.** Have the ground station provision the signing key, for
   example over USB. Declare the companion's port in `MAV_CC_PORT` and give its link
   `MAVn_OPTIONS` bits 0 and 14 (16385). If a MAVLink 1 ADS-B receiver is
   fitted, declare it in `MAV_ADSB_PORT` with bit 0. Declare each payload
   board's port in `MAV_PAY_PORTS`, with bit 0 on its link; for a drop
   board set `GRIP_ENABLE` 1, `GRIP_TYPE` 3 and `GRIP_MAV_COMPID`. Arming is refused while
   any other port except USB accepts unsigned messages. For telemetry radios, follow the
   [radio signing bench checklist](Tools/ros2/companion_setup/radio_signing_bench.md).
5. **Pin the script set.** Where the drone has Lua scripts, set `SCR_ENABLE`
   to 1 and `SCR_LD_CHECKSUM` to the value of the scripts on the microSD
   card. The firmware image has no script.
6. **Record the build** in the staff console:
   - the build identity from `@SYS/build.json`;
   - the script checksums;
   - the keys and the drone's identity.

   Then admit the firmware for that model. Release signing will be added to
   this step later.

Do the first power-up of a new setup on the bench, with the propellers off.

## Vortex parameters

Parameters the Vortex changes add or change. Everything else is upstream
ArduPilot 4.7: see the
[Copter parameter list](https://ardupilot.org/copter/docs/parameters.html).

| Parameter | Default | Meaning |
|---|---|---|
| `DDS_OPTIONS` | 0 | Bits 0 and 1: reserved, with no function. Bit 2: the airframe has no RC by design. Bit 3: use external odometry from DDS. Leave 0 on a vehicle that flies |
| `DDS_SP_TIMEOUT` | 500 ms | Hold when no setpoint arrives for this long, 1 to 1000 ms. With a different value the vehicle does not arm |
| `DDS_HB_TIMEOUT` | 5000 ms | Run `DDS_LOSS_ACT` when no companion heartbeat arrives for this long. 1 to 10000 ms. With a different value the vehicle does not arm |
| `DDS_LOSS_ACT` | 0 | 0 Hold, 1 RTL (SmartRTL first where available), 2 Land |
| `DDS_LOSS_WAIT` | 0 s | With `DDS_LOSS_ACT` 0, hold for this long and then return. 0: no return |
| `DDS_RC_CUT_CH` | 0 | RC channel of the pilot's companion cut-off switch (high locks the companion out). With 0 and companion control on, the vehicle does not arm |
| `DDS_SERVO_MASK` | 0 | Output channels the companion may drive |
| `DDS_IMU_MS` | 5 | Period of the DDS IMU topic in ms, never shorter than 5. A model with a serial link needs a longer period |
| `DDS_TIME_MS` | 10 | Period of `/ap/time` in ms, never shorter than 10. The same applies |
| `DDS_CLK_MS` | 10 | Period of `/ap/clock` in ms, never shorter than 10. The same applies |
| `MAV_CC_PORT` | -1 | The companion's port, which may accept unsigned MAVLink (1 to 9: `SERIALn`; 21 to 24: `NET_Pn`) |
| `MAV_ADSB_PORT` | -1 | A MAVLink 1 ADS-B receiver's port, which may accept unsigned MAVLink |
| `MAV_PAY_PORTS` | 0 | Bitmask of the payload boards' ports (bit n: `SERIALn`; bit 20+n: `NET_Pn`). Such a port may accept unsigned MAVLink and is restricted |
| `GRIP_TYPE` | 0 | Upstream, plus 3: MAVLink, a payload board that releases on `MAV_CMD_DO_GRIPPER` |
| `GRIP_MAV_COMPID` | 0 | The component id of that payload board, 25 to 99. 0: not set. The vehicle then does not arm with `GRIP_TYPE` 3 |
| `MAVn_OPTIONS` | 0 | Upstream bitmask, plus bit 14: this link is the companion's, so it is restricted. A link that had bit 0 (accept unsigned messages) since the boot is restricted also |
| `NTF_BOOT_TUNE` | 0 | -1 silent, 0 ArduPilot's tune, 1 the Vortex tune, 2 the first line of `APM/boot_tune.txt` |

The companion reads each parameter. It writes only `DDS_UPD_LOCK`, on DDS
and on MAVLink, and only while disarmed. The value 0 is permitted at all
times. Only the station and USB write tuning values. The rule is in
[the developer guide](docs/vortex/developer-guide/03-2-mavlink-rules.md#the-permitted-parameters-r1).
`SCR_LD_CHECKSUM` pins the script set: with a wrong value no script of the
microSD card runs.

## Tests

| What | Where | Runs |
|---|---|---|
| Upstream ArduPilot CI plus the Vortex autotests (`Vortex*` in [arducopter.py](Tools/autotest/arducopter.py), [arduplane.py](Tools/autotest/arduplane.py) and [quadplane.py](Tools/autotest/quadplane.py)): the companion is never RC input, the restricted companion link, signing exemptions, signed MAVLink through a lossy 57600 baud radio, the normal arm, the companion events, the simulation additions | [.github/workflows](.github/workflows) | GitHub Actions, every push |
| Companion control unit tests | [libraries/AP_ExternalControl/tests](libraries/AP_ExternalControl/tests) | `test unit tests and sitl building` |
| Cube Orange+ image: fits, no failure creation | `test dds`, job `cube` | every push that touches the firmware |
| Cube Orange+ release image: two builds in a pinned container, byte for byte the same, SHA-256 | [vortex_release_image.yml](.github/workflows/vortex_release_image.yml) | every push to `vortex/**` |
| The gate record of a commit, from every CI run on it and the AWS record | [vortex_fleet_gate.py](Tools/scripts/vortex_fleet_gate.py), workflow [vortex_gate.yml](.github/workflows/vortex_gate.yml) | on demand, for each candidate head |
| Simulation changes leave the flight image unchanged | [vortex_sim_only.yml](.github/workflows/vortex_sim_only.yml) | pushes touching SITL |
| Documentation matches the code | [vortex_check_docs.py](Tools/scripts/vortex_check_docs.py), workflow [vortex_docs.yml](.github/workflows/vortex_docs.yml) | every push to `vortex/**` |
| End-to-end companion flights over DDS, serial and PPP, with a separate MAVLink ground station checking what the vehicle did | [companion_control_tests](Tools/ros2/companion_control_tests/README.md) | every push to `vortex/**` ([vortex_companion_flights.yml](.github/workflows/vortex_companion_flights.yml)), and as the vortex-sim AWS gate ([fw_e2e_job.sh](Tools/ros2/companion_control_tests/aws/fw_e2e_job.sh)) |
| Signed MAVLink through a real radio | [radio_signing_bench.md](Tools/ros2/companion_setup/radio_signing_bench.md) | on the bench, per radio model |

A change merges into fleet only after the full GitHub CI is green. A change
to flight code also needs the vortex-sim AWS end-to-end run (see
[VORTEX.md](VORTEX.md#keeping-fleet-stable)). Since 2026-12-18 fleet takes
a candidate head only when the gate record of that head is green: every
run on the commit counts, and only its first attempt. A green gate is not a
release.

To run one Vortex autotest locally:

```bash
Tools/autotest/autotest.py build.Copter test.Copter.VortexCompanionLinkRestricted
```

## Documentation

| Document | For |
|---|---|
| [VORTEX.md](VORTEX.md) | Branches, tags, merge rules, how a build gets onto a drone |
| [libraries/AP_DDS/COMPANION_CONTROL.md](libraries/AP_DDS/COMPANION_CONTROL.md) | The companion interface: control by the flight mode, watchdog, topics, services, parameters, the MAVLink rules |
| [Tools/ros2/companion_setup/README.md](Tools/ros2/companion_setup/README.md) | Wiring and setting up a Raspberry Pi 5 or Jetson companion |
| [Tools/ros2/companion_setup/radio_signing_bench.md](Tools/ros2/companion_setup/radio_signing_bench.md) | Proving signed MAVLink through a telemetry radio |
| [Tools/ros2/companion_control_tests/README.md](Tools/ros2/companion_control_tests/README.md) | Running the end-to-end companion flights |
| [libraries/AP_BuildIdentity/README.md](libraries/AP_BuildIdentity/README.md) | Build identity and the release record |
| [README.ArduPilot.md](README.ArduPilot.md) | Upstream ArduPilot's README |

## Branches, tags and releases

| Branch | What it is |
|---|---|
| `vortex/fleet-4.7` (default, protected) | The fleet firmware |
| `ArduPilot-4.7` | Unmodified upstream stable 4.7 |
| `master` | Unmodified upstream `master` |

Tags:

- `Copter-4.7.3` and `Copter-4.7.2` are the upstream bases.
- `flown/<drone>-<sha>` marks a commit that has flown on a named aircraft.
- `archive/<topic>` keeps the history of merged or superseded branches.
- `vortex-fleet-<version>-r<n>` marks a fleet release, once it has passed
  bench and flight tests.

Work happens on `vortex/<topic>` branches. They merge into fleet by
fast-forward or a merge commit, and fleet is never rebased or force-pushed.
GitHub and GitLab are pushed together. The full rules are in
[VORTEX.md](VORTEX.md).

## Licence

ArduPilot, and therefore this firmware, is free software under the GNU
General Public License version 3 ([COPYING.txt](COPYING.txt)). The Vortex
changes are under the same licence. ArduPilot is developed by the ArduPilot
team and community: see [README.ArduPilot.md](README.ArduPilot.md) and
[ardupilot.org](https://ardupilot.org).
