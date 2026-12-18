# 3.2 MAVLink rules

[Back to chapter 3](03-architecture.md)

The Vortex MAVLink rules are in `libraries/GCS_MAVLink`. They apply these
decisions:

| Request or decision | Rule | Main commits |
|---|---|---|
| S-64 | The companion is never RC input | `2a583dac33`, `6b0b9ef11f` |
| F-5 | With a signing key, only declared ports may accept unsigned MAVLink. A pre-arm check enforces it | `c0e9e881da`, `7beb2b94c1` |
| F-7 | A restricted message cannot cross the companion boundary | `9bf05c7a28`, `147c2ba8f9` (D-49, removed by F-11), `47d807ec5b` |
| F-11 (D-97) | A restricted message cannot write the fence or a fence parameter, armed or disarmed | `b4ead01af3` |
| Owner ruling (F-7) | No developer failure creation on flight controllers | `5cf4cfcd49` |

## Refused RC input (S-64)

`GCS_MAVLINK::is_companion_rc_input()` in
`libraries/GCS_MAVLink/GCS_Companion.cpp` returns true for a message that:

- comes from an onboard-computer component id (191 to 194), on any link;
- arrives on a link with `MAVn_OPTIONS` bit 14 (the companion's link);
- arrives on a payload board's link (F-9, [section 3.5](03-5-payload-and-gripper.md)).

`GCS_Common.cpp` refuses RC_CHANNELS_OVERRIDE and MANUAL_CONTROL from such a
message. The reason, from the code comment: RC input from the companion
would mask the RC-loss failsafe and stand in for the pilot's sticks. The
DDS side does not build `/ap/joy` (`AP_DDS_JOY_SUB_ENABLED` 0).

## Signing exemptions (F-5)

ArduPilot signs MAVLink per channel. `MAVn_OPTIONS` bit 0 makes a channel
accept unsigned MAVLink 2 messages. Upstream permits that on any channel. A
Vortex aircraft with a signing key permits it only on declared ports:

| Parameter | Default | Description |
|---|---|---|
| `MAV_CC_PORT` | -1 | The companion's port. 1 to 9: `SERIALn`. 21 to 24: `NET_Pn` |
| `MAV_ADSB_PORT` | -1 | The port of a MAVLink 1 ADS-B receiver |
| `MAV_PAY_PORTS` | 0 | Bitmask of payload board ports. Bit n: `SERIALn`. Bit 20+n: `NET_Pn` |

The check is `GCS::signing_exemption_prearm_check()` in
`libraries/GCS_MAVLink/GCS_Signing.cpp`. `AP_Arming::signing_exemption_checks()`
calls it from the pre-arm checks and from `mandatory_checks()`, so it also
applies to a forced arm. It does this:

1. If no signing key is stored (`signing_key_provisioned()`), it passes.
2. It skips channel 0. Channel 0 (USB on a flight controller) always
   accepts unsigned messages, as upstream.
3. A channel is exempt if bit 0 is set now (effective at the next boot), or
   if no key is loaded for it now (bit 0 was set at boot).
4. An exempt channel must be on the port in `MAV_CC_PORT` or
   `MAV_ADSB_PORT`, or be a payload link. Otherwise the check fails with
   a text such as "MAV2 unsigned, SERIAL1 not exempt port".

The check compares the port, not the channel number. The reason, from the
code comment: when MAVLink is enabled on another port, the channel numbers
change, and an exemption could move onto the wrong link.

The check only gates arming. To clear it, connect over channel 0 (USB) and
correct the port parameter or bit 0, or remove the key.

## The companion boundary (F-7)

`GCS_MAVLINK::companion_restricted()` decides if a message is restricted.
A message is restricted if it is companion RC input (above), or if it
arrives on a link other than channel 0 that accepts unsigned messages. So a
MAVLink 1 ADS-B receiver link is restricted too.

| What a restricted message cannot do | Where it is refused | Function |
|---|---|---|
| Set up or change the signing key | `GCS_Signing.cpp` | `signing_setup_allowed()` |
| Change a protected parameter (PARAM_SET). The fence parameters are protected with no exception (F-11) | `GCS_Param.cpp` | `parameter_protected_from_companion()` |
| Write, create, rename or remove a file over MAVLink FTP (scripts and `@PARAM` files too). Reads are permitted | `GCS_FTP.cpp` | `GCS_FTP::handle_file_transfer_protocol()` with the restricted flag |
| Upload, change or clear the fence, armed or disarmed (F-11). It can read the fence | `MissionItemProtocol.cpp` | `restricted_fence_change()` |
| Put a refused command into a mission | `MissionItemProtocol.cpp` | `command_refused_from_companion()` |
| Send a refused command (COMMAND_LONG or COMMAND_INT) | `GCS_Common.cpp` | `command_refused_from_companion()` |

The refused commands are in `command_refused_from_companion()`:

| Command | Refused when |
|---|---|
| MAV_CMD_PREFLIGHT_STORAGE | Always (parameter reset or wipe) |
| MAV_CMD_FLASH_BOOTLOADER | Always |
| MAV_CMD_DO_SET_SAFETY_SWITCH_STATE | Always |
| MAV_CMD_SCRIPTING | Always. A stop of the scripts would stop the cloud arming lock |
| MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN | Unless it is a plain reboot (param1 1) while disarmed |
| MAV_CMD_COMPONENT_ARM_DISARM | With the force-arm or force-disarm magic value in param2 |
| MAV_CMD_DO_FLIGHTTERMINATION | param1 above 0.5 |
| MAV_CMD_DO_FENCE_ENABLE | Any param1 other than 1. The companion may enable the fence, not disable it |
| MAV_CMD_DO_AUX_FUNCTION | The fence auxiliary function in a position other than high |

### The station is the only fence writer (F-11, D-97)

Owner decision D-97 makes the station the only fence writer. In the step 1
candidate, a restricted message:

- cannot change a FENCE_ parameter, by PARAM_SET or by the DDS parameter
  service, armed or disarmed. The MAVLink text is "Param write denied
  (name): protected". The DDS reason is "Parameter is protected";
- cannot upload, partly write or clear the fence, armed or disarmed. The
  text is "Fence change refused on MAV" with the channel number;
- can still read the fence;
- can still enable the fence with MAV_CMD_DO_FENCE_ENABLE 1 or the DDS
  fence enable command. It cannot disable the fence.

The signed station is not restricted and writes the fence.

History: before F-11, a restricted message could make the fence tighter on
the ground (owner decision D-49, the fence mirror of the companion). The
rule was the function GCS_MAVLINK::companion_fence_change_allowed(). F-11
(`b4ead01af3`, head `26000a6071`) removed that function and that right
([chapter 8](08-open-work.md)). The fleet head `810072ac39` still has the
D-49 right. The step 1 candidate does not.

### Recovery

Channel 0 (USB) is the recovery path for every component id that is not an
onboard computer. The station's signed link may rotate the key. Each
refusal is announced on every link, so the operator sees the attempt (for
example "Signing setup refused on MAV2").

On a board whose SERIAL0 is not USB, channel 0 is an unsigned link with no
check ([VORTEX.md](../../../VORTEX.md#what-the-vortex-commits-change)).

## The companion's MAVLink link

The companion's MAVLink link (for example MAVLink over PPP) is configured
like this:

- `MAV_CC_PORT` names its port. For `NET_P1` the value is 21.
- Its `MAVn_OPTIONS` has bit 0 and bit 14 (16385).

Write `MAV_CC_PORT` before the key, or together with it. If not, the
pre-arm check fails, as designed.

## Bit 14 of `MAVn_OPTIONS`

The Vortex code adds `COMPANION_LINK = (1U << 14)` to the option enum in
`libraries/GCS_MAVLink/GCS.h`. The parameter metadata says "14:Companion
computer link (RC overrides and manual control refused)". A message on such
a link is companion RC input and is restricted, whatever its system id.

## No developer failure creation on flight controllers

`AP_MAVLINK_FAILURE_CREATION_ENABLED` in
`libraries/GCS_MAVLink/GCS_config.h` is 0 on ChibiOS boards. The magic
sequences of the reboot command let any ground station lock the main loop,
cause a panic, wipe the parameter storage or create long loops, also in
flight. SITL keeps them for fault tests.

`Tools/scripts/vortex_check_cube_image.sh` proves it. It looks for each
failure-creation text in the Cube image and fails if it finds one. It also
looks for "Signing setup refused on MAV", a text the image must contain, so
the check cannot pass when it is broken. Two builds call this script
(F-23): the `dds-cube` target in `Tools/scripts/build_ci.sh`, and the
workflow `vortex release image` ([chapter 4](04-tests.md)).

## Tests

| Test | Request |
|---|---|
| `VortexCompanionIsNeverRCInput` | S-64 |
| `VortexSigningExemption` | F-5 |
| `VortexCompanionLinkRestricted` | F-7, and F-11: each fence write from a restricted source is refused, disarmed and armed |
| `VortexSignedOverRadioBridge` | F-7: signed MAVLink through a simulated transparent radio at 57600 baud, with lost chunks |
| `VortexPayloadPortSigning` | F-9 with signing |

For a real telemetry radio, use the bench checklist
[radio_signing_bench.md](../../../Tools/ros2/companion_setup/radio_signing_bench.md).
