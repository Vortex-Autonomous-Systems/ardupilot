# 5. Companion computer control

[Contents](README.md) | Previous: [4. Arming](04-arming.md) |
Next: [6. Payload, gripper and Plane guided segments](06-payload-and-plane-guided.md)

A companion computer can fly the aircraft through DDS (ROS 2) or through its
own MAVLink link. This chapter tells the pilot and the operator what the
companion can do, what it cannot do, and how to get control from it. The
full interface is in
[COMPANION_CONTROL.md](../../../libraries/AP_DDS/COMPANION_CONTROL.md).

At the date of this book, only SENTINEL has a companion computer: a
Raspberry Pi 5 on TELEM2. Ranger has no companion (`DDS_ENABLE` 0).

## Who controls the aircraft

Three sources can command the aircraft. A higher source always takes the
aircraft from a lower source:

1. The pilot's RC transmitter. The physical sticks and switches always have
   priority.
2. The ground station, over signed MAVLink.
3. The companion computer, over DDS or over its own MAVLink link.

The ground station is the sender with the system ID `MAV_GCS_SYSID`.

## Control authority

The companion must hold control authority before the autopilot accepts a
command from it. It asks for authority with the DDS service
`/ap/control_authority`. The autopilot always publishes telemetry, with or
without authority.

Without authority, the autopilot does not accept these from the companion:
setpoints, arm and disarm, mode changes, take-off, vehicle commands and
parameter changes.

### What removes the authority

| Event | Result | Reason code |
|---|---|---|
| The companion releases the authority | The vehicle holds | 2 |
| The pilot changes the flight mode with the mode switch or an RC switch | Authority removed | 3 |
| The ground station changes the flight mode | Authority removed | 4 |
| A failsafe changes the flight mode | Authority removed | 5 |
| The pilot sets the RC cut-off switch (`DDS_RC_CUT_CH`) | Authority removed, the vehicle holds, the companion cannot get authority again until the switch is off | 6 |
| The ground station sends a guided target | Authority removed, the vehicle holds, then follows the ground station | 7 |
| The companion heartbeat stops for `DDS_HB_TIMEOUT` | Authority removed, `DDS_LOSS_ACT` occurs | 10 |
| The pilot disarms with the sticks or an RC switch | Authority removed | 11 |
| The ground station disarms | Authority removed | 12 |

When the autopilot changes the flight mode by itself, for example at the end
of a mission, the authority is also removed. A change into GUIDED does not
remove the authority. A mode change that the companion makes itself does not
remove it.

When the authority is removed, the autopilot sends
`ExtCtrl: companion authority released (<n>)`. The number is the reason code
from the table. The code is also in the DDS topic `/ap/control_status`.

The autopilot never gives the authority back by itself. The companion must
ask again. Only the RC cut-off switch stops the companion from a new request.

### Ground station commands that take the authority

A ground station guided target takes the authority from the companion. These
messages and commands from the ground station system ID do this:

- `SET_POSITION_TARGET_LOCAL_NED`, `SET_POSITION_TARGET_GLOBAL_INT` and
  `SET_ATTITUDE_TARGET`;
- `MAV_CMD_DO_REPOSITION`, `MAV_CMD_NAV_TAKEOFF`, `MAV_CMD_NAV_VTOL_TAKEOFF`,
  `MAV_CMD_CONDITION_YAW`, `MAV_CMD_DO_PAUSE_CONTINUE`;
- `MAV_CMD_GUIDED_CHANGE_SPEED`, `MAV_CMD_GUIDED_CHANGE_ALTITUDE` and
  `MAV_CMD_GUIDED_CHANGE_HEADING`;
- a "fly to here" or "change altitude" mission item in guided mode.

CAUTION: If the companion sends MAVLink guided commands with the ground
station system ID, it removes its own authority.

## How the pilot gets control

To get control from the companion, do one of these steps:

- Move the flight mode switch to a different position. On SENTINEL, each
  position selects LOITER. The mode changes from GUIDED to LOITER.
- Set the RC cut-off switch. On SENTINEL, this is the G20 button B1 on the
  back (`DDS_RC_CUT_CH` 9). The switch is on when the channel is above 1700.

When the cut-off switch removes the authority, the vehicle stays in GUIDED
and holds position. To fly the aircraft, also move the flight mode switch.

After the mode change, the companion can ask for authority again. It can
then select GUIDED again. To keep the companion out, keep the cut-off switch
on.

WARNING: The cut-off switch is the only control that the companion cannot
pass. Set `DDS_RC_CUT_CH` on each aircraft that has a companion.

## The watchdog

The watchdog protects the aircraft from a companion that stops. It runs in
the main loop of the autopilot. Thus it operates also when the DDS link
stops.

**Stage 1, setpoint timeout.** Velocity, acceleration, attitude and
body-rate setpoints must come again and again. If they stop for
`DDS_SP_TIMEOUT` while the aircraft is armed in GUIDED, the vehicle stops
and holds position. The companion keeps the authority. When setpoints come
again, the vehicle follows them. A position target is not a stream. The
vehicle flies to it.

**Stage 2, heartbeat timeout.** While it holds authority, the companion must
send its heartbeat. If the heartbeat stops for `DDS_HB_TIMEOUT`, the
authority is removed. If the aircraft is armed in GUIDED at that time,
`DDS_LOSS_ACT` occurs:

| `DDS_LOSS_ACT` | Action |
|---|---|
| 0 (default) | Hold position and wait for the pilot |
| 1 | Return to launch: SMART_RTL first, then RTL. If not possible, land. If not possible, hold |
| 2 | Land. If not possible, hold |

If the aircraft is not in GUIDED, for example in an AUTO mission that the
companion started, the authority is removed and the mission continues.

On SENTINEL, `DDS_LOSS_ACT` is 0 (hold).

### Watchdog messages

| Message | Description | Pilot action |
|---|---|---|
| `ExtCtrl: setpoint timeout, holding` | Stage 1. The vehicle holds position in GUIDED | Monitor. Take control if the hold continues |
| `ExtCtrl: setpoint timeout, hold failed` | Stage 1. The hold did not start | Take control at once |
| `ExtCtrl: companion lost, holding` | Stage 2. The vehicle holds position | Take control |
| `ExtCtrl: companion lost, returning` | Stage 2. The vehicle returns to launch | Monitor the return. Take control if necessary |
| `ExtCtrl: companion lost, landing` | Stage 2. The vehicle lands | Monitor the landing. Take control if necessary |
| `ExtCtrl: companion lost, hold failed` | Stage 2. No action started | Take control at once |
| `ExtCtrl: companion heartbeat lost` | The heartbeat stopped while the companion did not fly the vehicle | Nothing. Tell the companion operator |
| `ExtCtrl: hold failed` | The vehicle could not hold after a loss of authority | Take control at once |

## What the companion can do

With authority, the companion can:

- send position, velocity, acceleration and attitude setpoints;
- arm and disarm, change the flight mode, and take off;
- command a hold, a landing, a return to launch, a new home, or the start
  of the configured fences;
- drive a servo output in `DDS_SERVO_MASK`. It cannot drive a motor, a
  control surface or the steering;
- change a parameter, only if `DDS_OPTIONS` bit 1 is set and the parameter
  is not protected;
- start a companion segment of a mission. Refer to
  [chapter 6](06-payload-and-plane-guided.md).

The autopilot checks each setpoint before use. It does not accept a setpoint
with an infinite value, a very large value, a value that is not given, or an unknown
frame. It does not accept a position target outside an enabled fence.

## What the companion can never do

### Never RC input

The companion is never RC input (owner decision S-64). The RC-loss failsafe
and the pilot's sticks always see the real RC receiver.

- The DDS joystick topic `/ap/joy` is not in the build.
- The autopilot ignores `RC_CHANNELS_OVERRIDE` and `MANUAL_CONTROL` from an
  onboard-computer component ID (191 to 194).
- It ignores them also on a link marked as the companion's (bit 14 of
  `MAVn_OPTIONS`), and on a payload board's link.

### The restricted MAVLink link

A MAVLink message is restricted when one of these conditions is true:

- it comes from a component ID 191 to 194, on any link;
- it comes on a link with bit 14 of `MAVn_OPTIONS` set (the companion's
  link);
- it comes on a payload board's link (`MAV_PAY_PORTS`);
- it comes on a link other than USB that accepts unsigned messages (bit 0 of
  `MAVn_OPTIONS`).

A restricted message can fly the vehicle. It cannot do these things:

| Action | What the operator sees |
|---|---|
| Set or change the signing key | `Signing setup refused on MAV<n>` |
| Change a protected parameter | `Param write denied (<name>): protected` |
| Write, make, rename or delete a file over MAVLink FTP | The FTP request fails. Read access stays |
| Upload, change or clear the fence, armed or disarmed | `Fence change refused on MAV<n>` |
| Put a refused command into a mission | `Mission item <n> refused on MAV<n>` |
| Reset the parameters, flash the bootloader, set the safety switch, or stop or start the scripts | The command gets DENIED |
| Force an arm or a disarm | The command gets DENIED |
| Terminate the flight | The command gets DENIED |
| Disable the fence, also through the fence RC function | The command gets DENIED |
| Reboot while armed, into the bootloader, or with a special sequence | The command gets DENIED |

The autopilot sends each refusal message to all links. USB (channel 0)
stays the recovery path for each other component ID.

### Protected parameters

The companion can never change these parameters, over DDS or over MAVLink.
The names are not case sensitive.

- `DDS_` (the limits of the companion), `MAV` (signing and links), `SERIAL`
  and `NET_` (ports);
- `RC`, `FLTMODE` and `MODE_CH` (the pilot's controls);
- `FS_` and each name that contains `_FS_` or `FAILSAFE` (failsafes);
- `FENCE_`, `ARMING_`, `DISARM_`, `BRD_`, `BATT`, `SERVO`;
- `SCR_` (scripts and their checksums) and `VDCA_` (the cloud arming lock);
- `AHRS_`, `EK2_`, `EK3_` (the position estimate);
- `GRIP_` (the gripper setup). The companion can still command a release.

The full list is `parameter_protected_from_companion()` in
`libraries/GCS_MAVLink/GCS_Companion.cpp`.

### The fence

The fence is the operator's limit. The signed ground station is the only
fence writer (owner decision D-97, item F-11). The companion can enable the
configured fences. It can never disable a fence, and it can never write a
fence.

In this build, a restricted message cannot do these things, armed or
disarmed:

- change a fence parameter (each name that starts with `FENCE_`), over
  MAVLink or over DDS;
- upload, change or clear the fence.

A restricted message can read the fence. For a refused change, the
operator sees `Param write denied (<name>): protected` or
`Fence change refused on MAV<n>`.

CAUTION: A build without item F-11, for example fleet commit 810072ac39,
has one more right for the companion on the ground (owner decision D-49).
While the aircraft is disarmed, a restricted message can then tighten the
fence, and add the minimum altitude fence (`FENCE_TYPE` bit 3). The owner
rules that no fence floor is used. Refer to
[chapter 7](07-safety-and-operating-rules.md#the-fence-floor-rule).

## Companion events (F-13)

The autopilot tells the companion the fence state and each crash event.
Thus the companion does not have to read the text messages. The autopilot
sends two NAMED_VALUE_INT messages, with the names VX_FENCE and VX_CRASH.

### Which link gets the events

Only the companion link gets the events. The companion link is one of these:

- the link on the port in `MAV_CC_PORT`;
- a link with bit 14 of `MAVn_OPTIONS` set.

A payload board's link is never the companion link. The ground station, USB
and the other links do not get the events. Thus the ground station sees no
change.

### VX_FENCE

| Item | Description |
|---|---|
| Value, bits 0 to 7 | The fences that are enabled |
| Value, bits 8 to 15 | The fences that are present |
| Bit values | The `FENCE_TYPE` bits: 1 maximum altitude, 2 circle, 4 polygon, 8 minimum altitude |
| Value 0 | The aircraft has no fence |
| Rate | 1 Hz at all times. Also at once when the value changes, but the time between two messages is minimum 100 ms |

For example, the value 0x0707 tells the companion that the maximum altitude,
circle and polygon fences are present and enabled.

### VX_CRASH

| Item | Description |
|---|---|
| Value, bits 24 to 30 | The cause: 1 is a disarm by the crash check, 2 is a parachute release, 3 is reserved (no source sends it) |
| Value, bits 0 to 23 | The count of crash events since boot. The first event has the count 1 |
| `time_boot_ms` | The time of the event, not the time of the message |
| Rate | Three times at 1 Hz. Then the last event again every 10 seconds until the next boot |

- Each message of one event has the same value and the same `time_boot_ms`.
  Thus the companion can find a repeated event.
- A newer event replaces the older event.
- A companion that starts after the event still gets it from the 10-second
  messages.
- With `FS_CRASH_CHECK` 0, the crash check does not operate. Thus there is
  no crash-check event.
- The text `Crash: Disarming` to the ground station does not change.

## What the pilot sees

The autopilot sends these messages about the companion:

| Message | Description |
|---|---|
| `ExtCtrl: companion authority granted` | The companion has authority |
| `ExtCtrl: companion authority released (<n>)` | The companion lost the authority. Refer to the reason codes above |
| `DDS: Control authority request : HELD` | The companion asked for authority and has it |
| `DDS: Control authority request : NOT HELD` | The companion asked for authority. The autopilot did not give it |
| `DDS: Control authority release : NOT HELD` | The companion released the authority |
| `DDS: Command <n> : ACCEPTED (<r>)` or `DDS: Command <n> : REFUSED (<r>)` | The result of a DDS vehicle command |
| `DDS: service reply dropped` | A DDS service answer was lost. The companion can call the service again |

## DDS topic rates

The IMU, time and clock topics run at 10 Hz (owner decision D-50).
Upstream ArduPilot uses 200, 100 and 100 Hz. At the upstream rates, DDS
alone used 59 of the 92 KB/s of a 921600 baud PPP link. At 10 Hz, the full
link ran at 21 %. `DDS_IMU_MS`, `DDS_TIME_MS` and `DDS_CLK_MS` set the
periods. The autopilot never uses a period shorter than the upstream one.
The companion cannot change these parameters.

## The companion link

On SENTINEL, one serial cable on TELEM2 carries PPP at 921600 baud. DDS and
MAVLink both use it. The companion setup scripts are in
`Tools/ros2/companion_setup`. Read the
[companion setup README](../../../Tools/ros2/companion_setup/README.md).

To check the link, run `check_companion_link.sh` on the companion. It tests
the link one layer at a time and tells you what to examine when a layer
fails.
