# 4. Arming

[Contents](README.md) | Previous: [3. From build to aircraft](03-from-build-to-aircraft.md) |
Next: [5. Companion computer control](05-companion-control.md)

This chapter describes the Vortex checks that can stop an arm. All upstream
ArduPilot pre-arm checks also apply.

## How the messages show

An arming check sends its message as a STATUSTEXT. The prefix tells you
when the check failed:

- `PreArm: <text>`: the periodic pre-arm check failed. The aircraft is not
  ready to arm.
- `Arm: <text>`: the check failed during an arm attempt.

The text after the prefix is the same in the two cases. In this book, the
tables show the text with the `PreArm:` prefix.

## Summary of the Vortex arming checks

| Check | Message | Can a forced arm skip it? | Section |
|---|---|---|---|
| Signing exemption on an undeclared port | `PreArm: MAV<n> unsigned, SERIAL<p> not exempt port` or `PreArm: MAV<n> unsigned, NET_P<p> not exempt port` | No | [The signing exemption check](#the-signing-exemption-check) |
| Cloud arming lock | `PreArm: Cloud: launch not authorised` | Yes, but not from a restricted link | [The cloud arming lock](#the-cloud-arming-lock) |
| Script checksum pin | `PreArm: Scripting: loaded CRC incorrect want: 0x<value>` | Yes, but not from a restricted link | [The script checksum pin](#the-script-checksum-pin) |
| Barometer without data at boot | `PreArm: Baro: not healthy` | Yes, but not from a restricted link | [Barometer late calibration](#barometer-late-calibration) |

The script checksum check and the barometer check are upstream checks. The
Vortex setup pins the script set, and a Vortex commit changes the barometer
calibration.

## The signing exemption check

With a MAVLink signing key, each channel except channel 0 drops unsigned
MAVLink. A device that cannot sign needs a channel that accepts unsigned
messages (bit 0 of `MAVn_OPTIONS`). The firmware numbers the channels in
port order. Thus a new MAVLink port can move this bit to a different link.
The check stops this hazard.

### What the check does

The check runs only when a signing key is stored. It examines each MAVLink
channel except channel 0. A channel accepts unsigned messages if one of
these conditions is true:

- Bit 0 of its `MAVn_OPTIONS` is set now. This bit has an effect only after
  the next boot.
- No signing key was loaded for the channel at boot. This occurs when bit 0
  was set at boot.

Such a channel must be on a declared port:

- the port in `MAV_CC_PORT` (the companion computer);
- the port in `MAV_ADSB_PORT` (a MAVLink 1 ADS-B receiver);
- a port in `MAV_PAY_PORTS` (a payload board).

If a channel is not on a declared port, the check fails. The message names
the first such channel and its port:

```
PreArm: MAV2 unsigned, SERIAL1 not exempt port
```

MAV2 is the channel. SERIAL1 is the port of that channel. For a network
port, the message shows NET_P<p>.

The check is mandatory. It also runs for a forced arm and with
`ARMING_SKIPCHK` -1. It only stops an arm. It never acts while the aircraft
is armed.

Channel 0 is not checked. It always accepts unsigned messages. On a Cube,
channel 0 is USB. Thus a person with physical access to the USB port has
unsigned control.

### What to do when the check fails

To clear the failure, do these steps:

1. Read the message. Find the channel and the port.
2. Connect the ground station over USB (channel 0).
3. Find which device is on that port.
4. If the device is the companion computer, set `MAV_CC_PORT` to the port
   number.
5. If the device is a MAVLink 1 ADS-B receiver, set `MAV_ADSB_PORT` to the
   port number.
6. If the device is a payload board, add the port to `MAV_PAY_PORTS`.
7. If the device can sign, clear bit 0 of the `MAVn_OPTIONS` of the channel.
   Then reboot the autopilot.
8. Wait for the pre-arm checks. Make sure that the message does not come
   again.

The port number is n for SERIALn and 20 + n for NET_Pn. For example, NET_P1
is 21. As an alternative to steps 4 to 7, remove the signing key. Then the
aircraft flies without MAVLink signing.

CAUTION: A declared port accepts unsigned commands within the limits of a
restricted link. Declare a port only for a device that is installed in the
airframe.

### Who can set the signing key

- USB (channel 0) can set or change the key.
- A signed message on a channel that checks signatures can change the key.
- When no key is stored, the first key can come over any link that is not
  restricted. A link with bit 0 of its `MAVn_OPTIONS` set is restricted.
- A restricted link cannot set or change the key. The autopilot then sends
  `Signing setup refused on MAV<n>` to all links.

## The cloud arming lock

The script `vortex_cloud_arm_auth.lua` lets the Vortex ground station
authorise each arm of a cloud-commanded flight. Pilot-flown flights arm
normally. On the Cube Orange+, the script is in the firmware image. It runs
when `SCR_ENABLE` is 1. Read
[vortex_cloud_arm_auth.md](../../../libraries/AP_Scripting/applets/vortex_cloud_arm_auth.md)
for the full rules.

### The parameters

| Parameter | Values | Description |
|---|---|---|
| `VDCA_ENABLE` | 0 Off, 1 Enforce | 1 stops each arm until the station authorises it. Any value other than 0 also enforces. The station writes 1 when it applies a cloud session, and 0 at take-back. The script sets it to 0 at each boot |
| `VDCA_STATE` | 0 Off, 1 Enforcing | The script writes it. It is 1 when the lock is in force. The station reads it to confirm the lock |

### The station authorises an arm

The station sends `MAV_CMD_ARM_AUTHORIZATION_REQUEST` (3001). The script
accepts it only when all these conditions are true:

- `VDCA_ENABLE` is not 0.
- The command came on a channel other than channel 0.
- That channel checks signatures. A channel without a key, or with bit 0 of
  `MAVn_OPTIONS` set at boot, does not.
- The sender system ID is `MAV_GCS_SYSID`.
- The target system and param1 are the `MAV_SYSID` of the aircraft.

The script answers each 3001 with a `COMMAND_ACK`:

- ACCEPTED, with `result_param2` 5: one arm is permitted in the next 5
  seconds. The script sends `Cloud: launch authorised`.
- DENIED: the request did not meet the conditions.

The window closes at the first arm or after 5 seconds. The station arms only
after an ACCEPTED answer.

### The operator procedure

To arm a cloud-commanded flight, the ground station does these steps:

1. Write `VDCA_ENABLE` 1.
2. Read `VDCA_STATE`. Make sure that it is 1. The STATUSTEXT
   `Cloud: arming lock on` also comes, but a STATUSTEXT can be lost.
3. Send the 3001 command on the signed link.
4. Make sure that the answer is ACCEPTED.
5. Arm within 5 seconds.
6. At the take-back, write `VDCA_ENABLE` 0. The text
   `Cloud: arming lock off` comes.

### The pilot always arms

The pilot outranks the cloud. An arm with the sticks or with a physical RC
switch skips the cloud lock, also while `VDCA_ENABLE` is 1. All other
pre-arm checks still apply.

The arm counts as the pilot's only when these conditions are true:

- The arm comes from the RC receiver: the sticks, or an RC switch.
- No RC override is active. `RC_CHANNELS_OVERRIDE` and `MANUAL_CONTROL`
  from a ground station drive the same channels. The companion can send
  neither.

`MAV_CMD_DO_AUX_FUNCTION`, a script and a button use the same arming method
as an RC switch. They still need the cloud authorisation.

### What the cloud lock never stops

- With `VDCA_ENABLE` 0, each arming method operates as without the script.
- The script does not change these functions:
  - disarm and the motor emergency stop;
  - flight termination and the parachute;
  - the failsafes and the fence;
  - mode changes and RC control;
  - MAVLink and DDS traffic.
- After the arm, nothing changes.

### Start-up and errors

| Message | Description | What to do |
|---|---|---|
| `Cloud arming authorisation loaded` | The script started | Nothing |
| `Cloud arming lock cleared at boot` | `VDCA_ENABLE` was not 0 at boot. The script set it to 0 | The station must apply the cloud session again before a cloud launch |
| `VDCA not started: <error>` followed by `VDCA: arming unaffected, cloud launch refused` | The script could not start. Arming is not changed. Each 3001 gets no ACCEPTED answer | Tell the firmware team. Pilot flights are possible |
| `VDCA: <error>` | A Lua error occurred while the script ran. While `VDCA_ENABLE` is not 0, the script stops arms. When `VDCA_ENABLE` is 0, arming is possible again | Tell the firmware team. Write `VDCA_ENABLE` 0 for a pilot flight |

### Residual risks of the cloud lock

The firmware team recorded these residual risks:

- A forced arm from the signed station or from USB skips each pre-arm check,
  also the cloud lock.
- The script sees an arm every 100 ms. An arm and a disarm in one such period
  can leave the window open for a second arm within its 5 seconds.
- An arm within 100 ms after `VDCA_ENABLE` changes from 0 to 1 is not yet
  stopped.
- If a person stops scripting, the last answer of the script stays. A
  refusal then stops station and DDS arms, also with `VDCA_ENABLE` 0. Only
  the signed station or USB can stop scripting. The sticks still arm. To
  clear it, start scripting again or reboot.

### Script requirements

- The cloud lock script must be the only script that reads MAVLink. All
  scripts share one receive buffer.
- The script uses the parameter table key 75 (`VDCA_`). An airframe script
  must not use it.
- Pin `SCR_LD_CHECKSUM` to the script set of the airframe.

## The script checksum pin

`SCR_LD_CHECKSUM` contains the XOR of the CRC32 of each loaded script. If a
script on the microSD card is added, changed or removed, the aircraft does
not arm:

```
PreArm: Scripting: loaded CRC incorrect want: 0x<value>
```

To clear the failure, do these steps:

1. Make sure that the scripts on the card are the scripts of the admitted
   set.
2. If the set is correct and changed on purpose, calculate the pin again.
3. Write the new value to `SCR_LD_CHECKSUM`.
4. Record the new script checksums in the staff console.

[Chapter 3](03-from-build-to-aircraft.md#the-script-checksum-pin) tells how to
calculate the pin.

## Barometer late calibration

In upstream ArduPilot, a barometer that gives no data during the boot
calibration stays uncalibrated. It is then never healthy, and the aircraft
does not arm until a reboot. The message is `PreArm: Baro: not healthy`.

In this build, while the aircraft is disarmed, the autopilot calibrates such
a barometer after one second of healthy data. It then sends
`Baro<n>: late calibration`. It never calibrates while the aircraft is
armed. A barometer that is never healthy still stops arming.

If `Baro<n>: late calibration` comes, the aircraft can arm when the other
checks pass. If `PreArm: Baro: not healthy` stays, do not fly. Find the
cause.

## Arming from the companion

The companion computer can arm in two ways. Refer to
[chapter 5](05-companion-control.md).

- Over DDS, it can arm only while it holds control authority.
- Over its MAVLink link, it can send a normal arm command. A forced arm or a
  forced disarm from a restricted link gets the answer DENIED.
- All pre-arm checks apply. With the cloud lock on, an arm from the
  companion also needs the station's authorisation.
- An arm that the companion asked for over DDS just before a pilot or
  station disarm does not occur.

## Stick arm and stick disarm

The stick arming of upstream ArduPilot applies. `ARMING_RUDDER` sets it:
0 disabled, 1 arm only, 2 arm and disarm. For a Copter, the default is 2.

- To arm: throttle stick fully down, yaw stick fully right, for 3 seconds.
- To disarm: throttle stick fully down, yaw stick fully left, for 3 seconds.

[Chapter 7](07-safety-and-operating-rules.md#stick-disarm) gives the
conditions for a stick disarm.
