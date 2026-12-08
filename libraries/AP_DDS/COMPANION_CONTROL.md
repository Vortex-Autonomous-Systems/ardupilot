# Companion control over DDS

This document describes how a companion computer takes control of the vehicle
over DDS, what it can command, and what the autopilot does when the companion
misbehaves or goes silent.

It applies to Copter, Rover and Plane (including QuadPlane). The companion can
be any computer running ROS 2; setting up a Raspberry Pi 5 or an NVIDIA Jetson
is covered in `Tools/ros2/companion_setup/README.md`.

## Who is in control

Three sources can command the vehicle. They are ranked, and a higher ranked
source always takes the vehicle from a lower one:

1. the pilot's RC transmitter
2. the ground station
3. the companion computer

The companion must hold **control authority** before the autopilot accepts
anything from it. Telemetry is always published, with or without authority.

| Event | Effect on the companion |
|---|---|
| Companion calls `/ap/control_authority` with `acquire: true` | Authority granted, unless the RC cut-off switch is on |
| Pilot changes flight mode with the mode switch or an aux switch | Authority removed |
| Ground station changes flight mode | Authority removed |
| Ground station directs the vehicle in guided mode (a position, velocity or attitude target, "fly to here", reposition, take-off, yaw, pause, or a guided speed, altitude or heading change) | Authority removed, vehicle holds and then follows the ground station |
| Pilot disarms (sticks or an RC switch) or the ground station disarms over MAVLink | Authority removed; an arm the companion asked for just before is refused |
| A failsafe changes flight mode | Authority removed |
| The autopilot changes flight mode by itself, for example at the end of a mission | Authority removed |
| Pilot turns the RC cut-off switch on (`DDS_RC_CUT_CH`) | Authority removed, vehicle holds, requests refused until it is off |
| Companion heartbeat stops for `DDS_HB_TIMEOUT` | Authority removed, `DDS_LOSS_ACT` carried out |
| Companion calls `/ap/control_authority` with `acquire: false` | Authority given up, vehicle holds |

Changing into guided mode does not remove authority, and neither does a mode
change the companion makes itself through `/ap/mode_switch` or
`/ap/vehicle_command`. Once authority has been removed the companion has to
request it again; it is never handed back automatically.

**When authority is removed the vehicle stops doing what the companion asked
for.** If it is armed in guided mode and following anything the companion
commanded (a setpoint stream, a position target on its way, a take-off), it
stops and holds position. A mode change by the pilot or the ground station needs no
hold: the vehicle is already in their mode.

Without authority the autopilot refuses the companion's setpoints, arming and
disarming, mode changes, take-off, vehicle commands and parameter changes.

The companion is never RC input (owner decision S-64): it flies the vehicle
only through setpoints and guided commands. The Vortex build does not
subscribe to `/ap/joy` (`AP_DDS_JOY_SUB_ENABLED` 0), and MAVLink
`RC_CHANNELS_OVERRIDE` and `MANUAL_CONTROL` are refused from an
onboard-computer component id (191 to 194) and on a link marked as the
companion's (`MAVn_OPTIONS` bit 14), so the RC-loss failsafe and the pilot's
sticks always see the real receiver.

A ground station is recognised by its MAVLink system ID (`MAV_GCS_SYSID`). A
companion that also sends MAVLink guided commands under the ground station's
system ID takes authority away from itself.

## The watchdog

Two stages protect the vehicle from a companion that stops talking.

**Stage 1, setpoint timeout.** Velocity, acceleration, attitude and body-rate
setpoints are streaming setpoints: they must be refreshed. If the stream stops
for longer than `DDS_SP_TIMEOUT` (default 500 ms) while the vehicle is armed in
guided mode, the vehicle stops, stops turning, and holds position. The
companion keeps authority and resumes simply by sending setpoints again. A
position target is not a streaming setpoint: it is sent once and flown to
completion.

**Stage 2, heartbeat timeout.** While it holds authority the companion must
publish `/ap/companion_heartbeat`. If the heartbeat stops for longer than
`DDS_HB_TIMEOUT` (default 5000 ms) authority is removed. If the vehicle is
armed in guided mode at that moment, `DDS_LOSS_ACT` is carried out:

| `DDS_LOSS_ACT` | Action |
|---|---|
| 0 (default) | Hold position and wait for the pilot |
| 1 | Return to launch (SmartRTL first on Copter and Rover). Falls back to Land, then Hold |
| 2 | Land. Falls back to Hold |

If the vehicle is not in guided mode, for example because the companion
started an AUTO mission, the heartbeat loss removes authority and the mission
carries on.

The watchdog runs in the autopilot's main loop, not in the DDS thread, so it
keeps working if the DDS link or the DDS thread stops. It also follows changes
to its parameters with the DDS link down.

## Topics

Names are as seen from ROS 2.

### Published by the autopilot

| Topic | Type | Notes |
|---|---|---|
| `/ap/control_status` | `ardupilot_msgs/msg/ControlStatus` | Authority state and the reason it last changed, watchdog ages, accepted and refused counts, result of the last command. 5 Hz, and immediately on a change |
| `/ap/status` | `ardupilot_msgs/msg/Status` | `external_control` is true while the companion holds authority |

### Subscribed by the autopilot

| Topic | Type | Notes |
|---|---|---|
| `/ap/companion_heartbeat` | `ardupilot_msgs/msg/CompanionHeartbeat` | Proof of life. Publish at 5 Hz or faster |
| `/ap/cmd_traj` | `ardupilot_msgs/msg/TrajectorySetpoint` | Position, velocity and acceleration in any combination, with optional heading or yaw rate. NED or ENU. NaN marks a group as not commanded |
| `/ap/cmd_attitude` | `ardupilot_msgs/msg/AttitudeSetpoint` | Attitude or body rates, with thrust or climb rate. NED/FRD or ENU/FLU. Copter only |
| `/ap/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Velocity in `map` (ENU) or `base_link` (forward, left, up) |
| `/ap/cmd_gps_pose` | `ardupilot_msgs/msg/GlobalPosition` | Global position target |

What each vehicle accepts on `/ap/cmd_traj`:

| Setpoint | Copter | Rover | Plane / QuadPlane |
|---|---|---|---|
| Position | yes | yes (horizontal) | yes, see below |
| Velocity | yes | yes (horizontal, with heading or turn rate) | no |
| Position with velocity and acceleration | yes | no | no |
| Acceleration | yes | no | no |

A setpoint the vehicle cannot follow is refused and counted in
`/ap/control_status`; it never reaches the flight code. A position target
outside an enabled fence is refused.

### QuadPlane

Plane's guided mode takes position targets, and an airspeed command
(`/ap/cmd_vel` in `base_link` with only `linear.x` set), so a QuadPlane is
flown with take-off, position targets, hold, return and land.

- **Position target.** With `Q_GUIDED_MODE` 0 (the default) the aircraft flies
  to the target as a fixed wing, transitioning to forward flight if it was
  hovering, and circles the target. This is how the companion takes it into
  forward flight. With `Q_GUIDED_MODE` 1 it arrives and hovers at the target.
- **Hold.** An aircraft that is hovering keeps hovering where it is, whatever
  `Q_GUIDED_MODE` is; a hold never starts a transition. An aircraft in forward
  flight circles where it is.
- **Return to launch.** In VTOL flight the aircraft returns in QRTL. In
  forward flight it returns in RTL, and what happens at home is decided by
  `Q_RTL_MODE`.
- **Land.** QLAND, a vertical landing where the aircraft is. From forward
  flight the aircraft slows to a hover first.

### Companion segments in AUTO

A mission can give control to the companion for one part of the flight,
then take it back. The item `MAV_CMD_DO_GUIDED_LIMITS` sets the limits, and
the item `MAV_CMD_NAV_GUIDED_ENABLE` (param1 1) after it starts the segment.
In the segment the vehicle stays in AUTO, and it accepts the companion's
setpoints as in guided mode. It holds its position until the first
setpoint arrives. When a limit trips, the segment ends and AUTO continues
with the next item. The companion can also end the segment with
`MAV_CMD_DO_SET_MISSION_CURRENT`.

| Limit (`DO_GUIDED_LIMITS`) | Meaning |
|---|---|
| param1 | time in seconds from the start of the segment |
| param2, param3 | lowest and highest height in metres above the EKF origin |
| param4 | largest horizontal distance in metres from the start of the segment |

A zero disables a limit. AUTO clears the limits each time it starts. On
Plane and QuadPlane, a segment that AUTO resumes (for example after a fence
return) keeps its limits, its start time and its start position.

- **Copter** uses the upstream behaviour: the AUTO submode NAVGUIDED.
- **Plane and QuadPlane** (Vortex F-10) have the same items and the same
  limit meanings. A segment keeps the flight type of its start: a plane in
  forward flight loiters at the companion's target, and a QuadPlane that
  hovers stays a VTOL and flies to each target in VTOL flight. In a
  segment, `MAV_CMD_DO_VTOL_TRANSITION` is refused, and `Q_GUIDED_MODE`
  does not change a forward flight segment into a VTOL loiter. Position
  targets, hold, a station `MAV_CMD_DO_REPOSITION` (the vehicle stays in
  AUTO) and the altitude of `SET_POSITION_TARGET_GLOBAL_INT` work in a
  segment. The guided slews (`MAV_CMD_GUIDED_CHANGE_SPEED`,
  `MAV_CMD_GUIDED_CHANGE_ALTITUDE`, `MAV_CMD_GUIDED_CHANGE_HEADING`), the
  airspeed setpoint and `SET_ATTITUDE_TARGET` work only in
  GUIDED mode. A segment uses `WP_LOITER_RAD`, not the radius of a
  reposition.

### Input checks

Every setpoint is checked before it is used. It is refused if any value is
infinite or absurdly large (beyond 1000 km, 1000 m/s, 1000 m/s/s or
100 rad/s), if a required value is NaN, if the frame is unknown, if nothing is
commanded, if thrust is outside 0 to 1, or if the attitude is not a rotation.
A refused setpoint does not count as a refresh, so a stream of bad setpoints
ends in a hold exactly as silence does.

## Services

| Service | Type | Notes |
|---|---|---|
| `/ap/control_authority` | `ardupilot_msgs/srv/ControlAuthority` | Request or give up authority |
| `/ap/vehicle_command` | `ardupilot_msgs/srv/VehicleCommand` | Hold, land, return to launch, set home, enable fences, set a servo. Returns a result code |
| `/ap/arm_motors` | `ardupilot_msgs/srv/ArmMotors` | Needs authority |
| `/ap/mode_switch` | `ardupilot_msgs/srv/ModeSwitch` | Needs authority |
| `/ap/experimental/takeoff` | `ardupilot_msgs/srv/Takeoff` | Needs authority |
| `/ap/set_parameters` | `rcl_interfaces/srv/SetParameters` | Off unless `DDS_OPTIONS` bit 1 is set; then needs authority. Protected parameters are always refused |
| `/ap/get_parameters` | `rcl_interfaces/srv/GetParameters` | Upstream: read parameters |
| `/ap/prearm_check` | `std_srvs/srv/Trigger` | Upstream: whether the pre-arm checks pass |

Result codes are listed in `ControlStatus.msg`: accepted, no authority, not
ready (not armed or not in guided mode), invalid, unsupported, denied.

The services are answered through Fast DDS. **A ROS 2 node that calls them must
use `rmw_fastrtps_cpp`**: with `rmw_cyclonedds_cpp` the topics arrive but
service calls are never answered, because the DDS vendors do not share a
request/reply format. On a system that uses CycloneDDS elsewhere, start the
node that talks to the autopilot with `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`.

Every service can safely be called again. If a call gets no answer, repeat
it; `/ap/control_status` and `/ap/status` show what the vehicle actually did.
Make one call at a time on each service: with several calls to the same
service in flight at once, an rclpy client was seen to lose about one response
in 150 on its own side, although the autopilot had answered every request.

The set servo command only drives channels allowed by `DDS_SERVO_MASK`
(default none), never a channel assigned to a motor, control surface or
steering, and limits the PWM to the channel's configured range.

The fence command only switches the configured fences on. The fence is the
operator's limit on where the vehicle may go, so the companion cannot switch
it off.

The companion can never change the parameters that limit it or that the pilot
and the operator rely on: `DDS_*`, `RC*`, `FLTMODE*`, `MODE_CH`, `FS_*` and
any other failsafe parameter, `FENCE_*`, `ARMING_*`, `BRD_*`, `SERIAL*`,
`NET_*`, `MAV*`, `BATT*`, `SERVO*`, `SCR_*`, `VDCA_*` (the cloud
arming lock), `AHRS_*`, `EK2_*`, `EK3_*`, `DISARM_*` and `GRIP_*` (the
gripper's setup; the companion may still command a release). Parameter names are
not case sensitive.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `DDS_OPTIONS` | 0 | Bit 0: implicit authority, for older clients (below). Bit 1: allow the companion to change parameters |
| `DDS_SP_TIMEOUT` | 500 ms | Stage 1 timeout. 0 disables |
| `DDS_HB_TIMEOUT` | 5000 ms | Stage 2 timeout. 0 disables |
| `DDS_LOSS_ACT` | 0 | Stage 2 action: 0 Hold, 1 RTL (SmartRTL first where the vehicle has it), 2 Land |
| `DDS_RC_CUT_CH` | 0 | RC channel of the pilot's cut-off switch. High (above 1700) locks the companion out. 0 disables |
| `DDS_SERVO_MASK` | 0 | Output channels the companion may drive |
| `DDS_IMU_MS` | 100 ms | Period of `/ap/imu/experimental/data` (upstream 5 ms). Never shorter than 5 ms |
| `DDS_TIME_MS` | 100 ms | Period of `/ap/time` (upstream 10 ms). Never shorter than 10 ms |
| `DDS_CLK_MS` | 100 ms | Period of `/ap/clock` (upstream 10 ms). Never shorter than 10 ms |

The watchdog and topic period parameters take effect at once, without a
reboot. The companion can never change any `DDS_` parameter itself.

The topic periods follow owner decision D-50: at upstream's 200 Hz IMU and
100 Hz time and clock, DDS alone used 59 of the 92 KB/s a 921600 baud PPP
link carries; at 10 Hz the whole link (DDS and MAVLink) ran at 21 %. The
other topics keep upstream's rates: pose, twist and geopose about 30 Hz,
control status 5 Hz and at once on a change, RC 10 Hz, status only when
it changes, NavSatFix at the GPS rate, battery and GPS origin 1 Hz.

Set `DDS_RC_CUT_CH` on a vehicle that flies. After the pilot or the ground
station has taken the vehicle, a companion can ask for authority again and
switch back to guided mode; the cut-off switch is the one thing it cannot get
past.

**Implicit authority** (`DDS_OPTIONS` bit 0) is for clients written before the
handshake existed. A command takes authority without a request, and the
heartbeat is only enforced once one has been received. After authority has
been taken away by the pilot, the ground station, the cut-off switch or the
watchdog, a setpoint stream that simply carries on does not take it back; a
service call does. Leave it off on a vehicle that flies.

## A minimal session

```bash
# take authority and keep the heartbeat going
ros2 service call /ap/control_authority ardupilot_msgs/srv/ControlAuthority "{acquire: true}"
ros2 topic pub -r 10 /ap/companion_heartbeat ardupilot_msgs/msg/CompanionHeartbeat "{counter: 0}" &

# guided mode (4 on Copter), arm, take off to 10 m
ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch "{mode: 4}"
ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors "{arm: true}"
ros2 service call /ap/experimental/takeoff ardupilot_msgs/srv/Takeoff "{alt: 10.0}"

# fly east at 2 m/s; stop publishing and the vehicle holds
ros2 topic pub -r 20 /ap/cmd_traj ardupilot_msgs/msg/TrajectorySetpoint \
  "{frame: 2, position: {x: .nan, y: .nan, z: .nan}, velocity: {x: 2.0, y: 0.0, z: 0.0}, acceleration: {x: .nan, y: .nan, z: .nan}, yaw: .nan, yaw_rate: .nan}"

# watch who is in control
ros2 topic echo /ap/control_status
```

## The link to the companion

DDS reaches the companion in one of three ways. All three are flown by the
companion control tests.

| Link | Autopilot | Companion |
|---|---|---|
| PPP over a serial port | `SERIALn_PROTOCOL 48`, `NET_ENABLE 1`, `DDS_IP0..3` | `pppd`, agent on UDP |
| Serial | `SERIALn_PROTOCOL 45` | agent on the serial device |
| Ethernet | `NET_ENABLE 1`, `DDS_IP0..3` | agent on UDP |

**PPP is the one to use with a single cable**, because MAVLink travels over the
same link: missions, logs, file transfer and a ground station connection stay
on MAVLink, on UDP port 14550 of the companion. PPP is compiled into the Cube
Orange+ firmware; DDS has to be enabled at build time
(`./waf configure --board CubeOrangePlus --enable-DDS`).

`Tools/ros2/companion_setup` sets up a Raspberry Pi 5 or a Jetson for this:
the serial port, `pppd` as a service that brings the link back by itself, and
the DDS agent as a service. `cube_orange_plus_ppp.parm` there has the
autopilot's side.

### The companion's MAVLink link

The companion's MAVLink link stays unsigned once the station's links are
signed: declare its port in `MAV_CC_PORT` and set bits 0 and 14 of its
`MAVn_OPTIONS` (16385; `NET_P1` is port 21). Like DDS, that link can fly the
vehicle but cannot cross the companion boundary. A message is restricted when
it comes from an onboard-computer component id (191 to 194) on any link, from
a link marked as the companion's (bit 14), or from a link other than USB that
accepts unsigned messages (bit 0, so a MAVLink 1 ADS-B receiver too). A
restricted message cannot:

- set up or change the signing key
- change a parameter protected from the companion (the same list DDS uses),
  except that on the ground it may tighten the fence (owner decision D-49):
  `FENCE_ENABLE` to 1, `FENCE_ACTION` to Brake (4), `FENCE_TYPE` only adding
  fence types, and `FENCE_ALT_MAX` and `FENCE_MARGIN`; over DDS too
- write, create, rename or remove files over MAVLink FTP, so neither scripts
  nor `@PARAM` files; reading is allowed
- upload or clear the fence while armed (on the ground it may: the companion
  mirrors its envelope into the fence, D-49), or put a refused command into a
  mission
- reset parameters, force arming or disarming, disable the fence (directly
  or by the fence auxiliary function), terminate the flight, set the safety
  switch, stop or restart the scripts (which run the cloud arming lock),
  flash the bootloader, or reboot while armed, into the bootloader or with
  the developer failure-creation sequences

Refusals are announced to every link. USB (channel 0) stays the recovery path
for every other component id, and the station's signed link may rotate the
key.

In simulation the PPP link carries the whole Copter flight with MAVLink
alongside, and recovers by itself from the connector being pulled in flight
and from `pppd` being restarted. It has not yet been run on a Cube Orange+
with a real cable: do that on the bench, with the propellers off, before
flying.

## Tests

- `libraries/AP_ExternalControl/tests/test_authority.cpp`: the authority state
  machine and watchdog, with a fake vehicle and a clock the test drives
  (through `AP_ExternalControl::now_ms()`, so it runs the same on every
  board). The fake vehicle is a temporary exception: it goes once these cases
  run as real-SITL scenarios in CI.
- `libraries/AP_DDS/tests/test_ap_dds_frames.cpp`: ROS to ArduPilot axis
  conversions, both directions, from `AP_DDS_Frames.h`. It does not need DDS,
  so it is built and run on every board, DDS enabled or not.
- `Tools/ros2/companion_control_tests`: simulated flights of Copter, Rover and
  QuadPlane driven over DDS, including every way control is taken away, every
  watchdog stage, and each kind of link.
- `VortexPlaneNavGuided` (`Tools/autotest/arduplane.py`) and
  `VortexQuadPlaneNavGuided` (`Tools/autotest/quadplane.py`): companion
  segments in AUTO over MAVLink. They trip each limit, hand control back with
  `MAV_CMD_DO_SET_MISSION_CURRENT`, and run each kind of item after a
  segment. The QuadPlane test also refuses a VTOL transition in a segment.
