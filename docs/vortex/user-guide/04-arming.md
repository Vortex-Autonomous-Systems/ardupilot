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
| Companion cut-off channel not set | `PreArm: Companion cut-off not set (DDS_RC_CUT_CH)` | No | [The companion cut-off check](#the-companion-cut-off-check) |
| The number of the cut-off channel is above 16 | `PreArm: DDS_RC_CUT_CH is not a channel (1 to 16)` | No | [The companion cut-off check](#the-companion-cut-off-check) |
| A time limit of the companion watchdog is wrong | `PreArm: DDS_SP_TIMEOUT is not 1 to 1000 ms` or `PreArm: DDS_HB_TIMEOUT is not 1 to 10000 ms` | No | [The companion cut-off check](#the-companion-cut-off-check) |
| A function is on, and its model value is not set | `PreArm: FENCE_BRK_WAIT is not set`, `PreArm: GRIP_MAV_COMPID is not 25 to 99` or `PreArm: AVOID_OBS_DELAY is not set` | No | [The values of the model setup](09-parameter-reference.md#values-that-the-setup-of-each-model-must-have) |
| Update install in progress (S-150) | `PreArm: Update in progress (<n> s)` | No. The RC arm is also refused | [Chapter 7](07-safety-and-operating-rules.md#priority-of-control) |
| The update is not complete (S-150; in this tree, gate pending) | `PreArm: Update not complete (DDS_UPD_LOCK)` | No. The RC arm is also refused | [Chapter 8](08-logs-and-troubleshooting.md#the-update-is-not-complete) |
| Script checksum pin | `PreArm: Scripting: loaded CRC incorrect want: 0x<value>` | Yes, but not from a restricted link | [The script checksum pin](#the-script-checksum-pin) |
| No script pin on an aircraft with a companion link (in this tree, gate pending) | `PreArm: Script pin not set (SCR_LD_CHECKSUM)` | No | [The script checksum pin](#the-script-checksum-pin) |
| Barometer without data at boot | `PreArm: Baro: not healthy` | Yes, but not from a restricted link | [Barometer late calibration](#barometer-late-calibration) |
| A mode button is high (S-93) | `PreArm: RC<n>: mode button is high` | Yes, but not from a restricted link | [The mode button check](#the-mode-button-check) |
| The companion selected GUIDED | `Arm: Companion selected GUIDED` | No. The sticks and switches cannot arm. The ground station can | [Arming from the companion](#arming-from-the-companion) |
| Remote ID data is missing (only with `DID_OPTIONS` bit 0) | `PreArm: OpenDroneID: <text>` | No | [The Remote ID check](#the-remote-id-check) |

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

## The companion cut-off check

The RC cut-off switch is the one control of the pilot that the companion
cannot go around. Thus an aircraft with companion control must have the
switch (owner ruling S-90).

### What the check does

The check fails when all these conditions are true:

- companion control is on: `DDS_ENABLE` is not 0;
- `DDS_RC_CUT_CH` is 0: no RC channel is set for the cut-off switch;
- bit 2 of `DDS_OPTIONS` is clear.

The message is `PreArm: Companion cut-off not set (DDS_RC_CUT_CH)`. For a number
above 16 it is `PreArm: DDS_RC_CUT_CH is not a channel (1 to 16)`.

The check is a mandatory check, as the signing exemption check. It applies
to each arm method: the sticks, the ground station and the companion. A
forced arm does not skip it. No `ARMING_SKIPCHK` value removes it.

The same check examines the two time limits of the companion watchdog. It
fails while `DDS_SP_TIMEOUT` is not 1 to 1000 ms, or `DDS_HB_TIMEOUT` is not 1 to
10000 ms, also with bit 2 of `DDS_OPTIONS`. Set the parameter to its default
(500 ms or 5000 ms). If you write a wrong value in flight, the default operates.
State: in this tree, gate pending.

### What to do when the check fails

1. Select a free RC channel for the cut-off switch on the transmitter.
2. Set `DDS_RC_CUT_CH` to that channel.
3. Set the switch to off (the channel at 1500 or less).
4. Make sure that the message does not show.
5. Set the switch to on (the channel at 1700 or more) and make sure that
   the control status of the companion shows the cut-off.

On an aircraft with no companion, set `DDS_ENABLE` to 0. The check then
does not apply.

### An airframe with no RC receiver

Some airframes have no RC receiver by design. They cannot have a cut-off
switch. For such an airframe, set bit 2 of `DDS_OPTIONS` (value 4, "No RC
by design"). The check then does not apply (owner ruling S-105).

WARNING: Do not set bit 2 of `DDS_OPTIONS` on an aircraft that has an RC
receiver. With this bit the pilot has no cut-off switch, and only a mode
change or the ground station takes the aircraft from the companion.

## The normal arm

Owner ruling of 2026-12-24: there is one normal arm, as in ArduPilot. A cloud
flight has no different arm. The cloud arming lock of earlier builds, its
parameters and its messages are gone.

### Who can arm

| Source | How |
|---|---|
| The pilot | The sticks ([below](#stick-arm-and-stick-disarm)) or an RC switch with the arm function |
| The ground station | `MAV_CMD_COMPONENT_ARM_DISARM` on its signed link, or over USB |
| The cloud | It sends a signed command to the ground station. The station checks the command and does the arm |
| The companion computer | Never ([below](#arming-from-the-companion)) |

The rules of this chapter apply to each of them. A forced arm skips only the
checks that the table above marks "Yes".

CAUTION: A signature on the link of the station needs a signing key. Without
a key, each program on that link can arm the aircraft. The text is
`No MAVLink signing key: links are not protected` on an aircraft with a
companion port.

### The answer to the station

| Answer | Description | What to do |
|---|---|---|
| ACCEPTED | The aircraft is armed | Continue |
| FAILED | A check refused the arm. Each failed check sends an `Arm: <text>` message | Read the message. Refer to the table above |
| DENIED | The link is a restricted link | Send the command on the signed link of the station |
| No answer | The aircraft dropped the command: the signature is not correct | Make sure that the station has the key of the aircraft |

## The script checksum pin

`SCR_LD_CHECKSUM` pins the set of Lua scripts. It is the sum of (CRC32 + 1)
of each script, masked to 23 bits. If a script on the microSD card is added,
changed or removed, these things occur:

- No script of the microSD card runs. The text is
  `Lua: SD scripts refused: <found> want <wanted>`.
- The aircraft does not arm: `PreArm: Scripting: loaded CRC incorrect want:
  0x<value>`.
- If you correct the pin while the scripts run, the message is
  `PreArm: Scripting: SD scripts refused, restart`. Reboot the autopilot.

To clear the failure, do these steps:

1. Make sure that the scripts on the card are the scripts of the admitted
   set.
2. If the set is correct and changed on purpose, approve it
   ([chapter 3](03-from-build-to-aircraft.md#how-to-approve-a-script)).

## Barometer late calibration

In upstream ArduPilot, a barometer that gives no data during the boot
calibration stays uncalibrated. It is then never healthy, and the aircraft
does not arm until a reboot. The message is `PreArm: Baro: not healthy`.

In this build, while the aircraft is disarmed, the autopilot calibrates such
a barometer from a steady window of healthy data. It then sends
`Baro<n>: late calibration`. It never calibrates while the aircraft is
armed. A barometer that is never healthy still stops arming.

The window must meet these rules (BARO-1, F-26):

- It has at least 2 seconds of data and at least 8 samples.
- The autopilot uses the mean pressure of the window, not one sample.
- The window starts again on a sample that is not good, or when the
  pressure changes by more than 50 Pa inside the window. 50 Pa is about 4 m
  of height. A vehicle at rest on the ground does not move this much.
- An arm starts the window again.

A barometer with much noise or a moving aircraft thus does not calibrate.
Keep the aircraft still until `Baro<n>: late calibration` comes.

If `Baro<n>: late calibration` comes, the aircraft can arm when the other
checks pass. If `PreArm: Baro: not healthy` stays, do not fly. Find the
cause.

## The mode button check

An `RCn_OPTION` function that selects a flight mode (for example LAND,
GUIDED or RTL) acts on an edge. When the button is high at the arm, the
first push does nothing.

The check fails while such a channel is in its HIGH position (more than
1800 us). The message names the channel:

```
PreArm: RC9: mode button is high
```

- The check is part of the RC group of the arming checks. It is not a
  mandatory check: a forced arm skips it, and the RC bit of
  `ARMING_SKIPCHK` also skips it.
- The check does not run when the RC input is not valid. The radio failsafe
  check reports that case.
- `FLTMODE_CH` is not a button. The mode switch has no check.
- A button in the middle position or in the low position does not fail.

To clear the failure, put the button in the low position.

## The Remote ID check

This check operates only if the aircraft has Remote ID with the refusal of the arm
(`DID_OPTIONS` bit 0). It is off by default. The setup is in
[chapter 3](03-from-build-to-aircraft.md#set-up-remote-id).

| Message | Cause | Remedy |
|---|---|---|
| `PreArm: OpenDroneID: UA_TYPE required in BasicID` | The ground station did not send the ID of the aircraft | Enter the ID in the ground station |
| `PreArm: OpenDroneID: operator location must be set` | The ground station did not send its position | Give the ground station a position |
| `PreArm: OpenDroneID: SYSTEM not available` | The position of the ground station is older than 3 s | Examine the ground station and its link |
| `PreArm: OpenDroneID: ARM_STATUS not available` | No status from the module | Examine the module and the CAN bus |
| `PreArm: OpenDroneID: DID_ENABLE must be 1` | The parameters do not agree | Set `DID_ENABLE` to 1, or clear bit 0 of `DID_OPTIONS` |
| `PreArm: OpenDroneID: DID_ENABLE changed, reboot` | The function starts only at a boot | Reboot |
| `PreArm: OpenDroneID: <other text>` | The module reports an error | Refer to the manual of the module |

- A forced arm does not skip this check.
- After a watchdog reset in flight the check does not refuse the arm, until the
  aircraft landed. The aircraft is more important than the message.
- Without bit 0 there is no refusal. The `ODID:` texts give the fault
  ([chapter 8](08-logs-and-troubleshooting.md#remote-id)).

## Arming from the companion

The companion computer never arms the aircraft (owner ruling S-125). Only
the pilot or the ground station arms. Refer to
[chapter 5](05-companion-control.md).

- The DDS arm service of the companion always fails.
- On its MAVLink link, the arm command and the forced disarm of the
  companion get DENIED.
- The companion can disarm only when the aircraft is on the ground, with
  the normal disarm checks.
- On the ground the companion can select GUIDED before the arm. Then only
  the ground station arms. The sticks and switches get
  `Arm: Companion selected GUIDED`
  ([chapter 5](05-companion-control.md#companion-selected-guided)).

## Stick arm and stick disarm

The stick arming of upstream ArduPilot applies. `ARMING_RUDDER` sets it:
0 disabled, 1 arm only, 2 arm and disarm. For a Copter, the default is 2.

- To arm: throttle stick fully down, yaw stick fully right, for 3 seconds.
- To disarm: throttle stick fully down, yaw stick fully left, for 3 seconds.

[Chapter 7](07-safety-and-operating-rules.md#stick-disarm) gives the
conditions for a stick disarm.
