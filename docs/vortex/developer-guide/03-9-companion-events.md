# 3.9 Companion events (F-13) and the status values (CR-0022)

[Back to chapter 3](03-architecture.md)

Request F-13 (device decisions D-183 and D-176) gives the companion two
events without a STATUSTEXT parser: the fence state and the crash events.
The vehicle sends them as NAMED_VALUE_INT messages with the names VX_FENCE
and VX_CRASH. The MAVLink pin (288b907c) already has this message, so the
pin does not move.

The commits:

- `0da10bf4e3`: the events;
- `fcbae0c11c`: the parachute test;
- `b95be4198e`: the limit of the crash test;
- `bf0aa7acae`: owner rulings R-3 and R-5;
- `3b6b2f05a0`: a test helper fix.

Change request CR-0022 (2026-12-24) adds VX_MODE, VX_FSAFE and VX_FWAIT for
the ground station and the companion. It also gives VX_FENCE to the signed
link of the station. VX_RETURN (2026-12-24) is the state of the Return around
obstacles. The sections about VX_MODE and the next ones tell the
rules. The contract is `autopilot-mavlink-profile` 0.8.0 in vortex-system.

VX_POS, VX_FSUM and VX_GRIP are in this tree, gate pending. The contract gets
them with a later version.

## Where the code is

| Part | Code |
|---|---|
| Which link is the companion's | `GCS_MAVLINK::is_companion_link()` in `libraries/GCS_MAVLink/GCS_Companion.cpp` |
| The companion's port | `GCS::companion_port()`: `MAV_CC_PORT` as a serial index. -1 in a build without MAVLink signing |
| Which link is a signed link of the station | `GCS_MAVLINK::is_signed_station_link()` in the same file |
| The send of the values | `GCS_MAVLINK::send_vortex_events()`, called for each link at the start of `GCS_MAVLINK::update_send()` in `libraries/GCS_MAVLink/GCS_Common.cpp` |
| The class, the priority, the bits and the rate | The class `AP_Vehicle_ModeStatus` in `libraries/AP_Vehicle/AP_Vehicle_ModeStatus.h`. It uses only its arguments |
| The state for that class | `AP_Vehicle::get_mode_status_input()`: the mode, its reason, the battery and the fence. `get_failsafe_status()` of `ArduCopter/events.cpp`, `ArduPlane/events.cpp` and `Rover/failsafe.cpp`: the other failsafes |
| The events | `AP_Vehicle::mode_status_update()`: from `GCS::update_send()`, and at the start of each `set_mode()`. `AP_Vehicle::mode_status_note()`: the same mode again (Plane and Rover), and AUTO_RTL (Copter) |
| The NUL fill of the name | `GCS_MAVLINK::send_vortex_named_int()` |
| The record of a crash event | `GCS::vortex_crash_event()` and `GCS::vortex_crash_last()`, under the semaphore `vortex_crash_sem` |
| The causes | `GCS::VortexCrashCause` in `libraries/GCS_MAVLink/GCS.h` |
| The per-link send state | The struct `vortex_events`, a member of the class GCS_MAVLINK in `GCS.h` |
| Crash-check source | `Copter::crash_check()` in `ArduCopter/crash_check.cpp`, before the "Crash: Disarming" text |
| Parachute source | `AP_Parachute::release()` in `libraries/AP_Parachute/AP_Parachute.cpp`, one time for each release: a call when `_release_time` is 0 starts a release (EV-1, F-26) |
| The state of the position | The class `AP_Vehicle_PositionWatch` in `libraries/AP_Vehicle/AP_Vehicle_PositionWatch.h`. `AP_Vehicle::position_watch_update()` gives it the state at 10 Hz and sends its texts |
| The steps of the position and its source | `AP_AHRS::get_position_step_sum()` and `AP_AHRS::get_position_source()`, from `NavEKF3::getPosNorthEastResetSum()` and `NavEKF3::isHorizPosMeasured()` |
| The checksum of the fence | The class `AC_Fence_Sum` in `libraries/AC_Fence/AC_Fence_Sum.h`. `AC_Fence::update_content_sum()` calculates it at a change |
| The record of the gripper | The class `AP_Gripper_Record` in `libraries/AP_Gripper/AP_Gripper_Record.h`. Each caller of `AP_Gripper::grab()`, `release()` and `command_from()` gives its source |
| Plane crash source | `Plane::crash_detection_update()` in `ArduPlane/is_flying.cpp`, when `crash_state.is_crashed` becomes true (EV-2, F-26) |

## Which link gets the values

| Link | VX_FENCE, VX_MODE, VX_FSAFE, VX_FWAIT, VX_RETURN, VX_POS, VX_FSUM, VX_GRIP | VX_CRASH |
|---|---|---|
| The link of the companion | Yes | Yes |
| A signed link of the station | Yes | No |
| Channel 0 (USB), a payload board, the ADS-B receiver, an unsigned link, a high latency link | No | No |

A board with 1 MB of flash sends none of the VX_ values
([the switches](03-architecture.md#compile-time-switches)).

`is_signed_station_link()` is true for a link when all of these are true:

- the class of the link is UNRESTRICTED ([section 3.2](03-2-mavlink-rules.md));
- it has a loaded signing key. Thus a vehicle with no key sends nothing to
  the station. A new key acts at once;
- it is not channel 0 and not a high latency link.

The station gets nothing in the time of `MAV_TELEM_DELAY`.

`is_companion_link()` is true for a link when one of these is true:

- its `MAVn_OPTIONS` has bit 14 (`Option::COMPANION_LINK`);
- its serial index is the port in `MAV_CC_PORT`.

A payload board's link (`is_payload_link()`) is never the companion's link.
Each link keeps its own send state.

## VX_FENCE

- Value: bits 0-7 are `AC_Fence::get_enabled_fences()`. Bits 8-15 are
  `AC_Fence::present()`. The bits are the AC_FENCE_TYPE bits of
  `libraries/AC_Fence/AC_Fence.h`: 1 maximum altitude, 2 circle, 4 polygon,
  8 minimum altitude.
- The value is 0 when the build has no fence or `AP::fence()` is null.
- `time_boot_ms` is the time of the send.
- Send rule: the link sends when the value changed and the last send is
  100 ms or more old. It also sends when the last send is 1000 ms old. Thus
  the rate is 1 Hz in each state. A burst of changes (a fence upload) gives one send each
  100 ms at most (owner ruling R-3). The link sends a change inside the
  100 ms when the 100 ms end.
- A send needs payload space on the link (the macro HAVE_PAYLOAD_SPACE). If
  there is no space, the send waits for a later call.

`AP_Vehicle_ModeStatus::Repeat` has this send rule. VX_MODE, VX_FSAFE,
VX_FWAIT, VX_RETURN and VX_POS use it too.

## VX_MODE

VX_MODE tells why the vehicle is in its mode.

| Bits | Content |
|---|---|
| 0-7 | The class of the reason |
| 8-15 | The number of the mode before |
| 16-23 | The number of the mode now, as in the HEARTBEAT |
| 24-30 | The last ModeReason (`libraries/AP_Vehicle/ModeReason.h`) |
| 31 | 0 |

`time_boot_ms` is the start of the reason, and not the time of the send. A new
start is a change for the send rule.

| Class | Name | Reasons |
|---|---|---|
| 0 | none | INITIALISED, STARTUP: the start of the autopilot. The mode before is then the mode now |
| 1 | battery_low | BATTERY_FAILSAFE |
| 2 | battery_critical | BATTERY_FAILSAFE, while a battery monitor is at the critical level |
| 3 | fence | FENCE_BREACHED |
| 4 | navigation | EKF_FAILSAFE, DEADRECKON_FAILSAFE, GPS_GLITCH |
| 5 | rc_lost | RADIO_FAILSAFE. Also FAILSAFE (Rover) and MODE_TAKEOFF_FAILSAFE (Plane) while the RC link is lost |
| 6 | station_link_lost | GCS_FAILSAFE. Also the two general reasons while the RC link is good |
| 7 | pilot_stick | THROTTLE_LAND_ESCAPE |
| 8 | pilot_switch | RC_COMMAND, AUX_FUNCTION, TOY_MODE, FRSKY_COMMAND |
| 9 | station_command | GCS_COMMAND |
| 10 | companion | DDS_COMMAND, COMPANION_COMMAND. Also FAILSAFE: the action after the loss of the companion |
| 11 | mission | MISSION_END, MISSION_CMD, AUTO_RTL_EXIT |
| 12 | script | SCRIPTING |
| 13 | terrain | TERRAIN_FAILSAFE |
| 14 | other | The autopilot itself: each other reason. A mode that comes back after a failsafe is here. Also FAILSAFE, if the RTL started after a lost landing target that moves (`Vehicle::landing_target_lost`) |
| 15 | avoidance | AVOIDANCE: the ADS-B avoidance |
| 255 | unknown | UNKNOWN, and a number with no row |

Seven reasons do not change the class, because the autopilot continues its
action: RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL,
RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND, QRTL_INSTEAD_OF_RTL,
QLAND_INSTEAD_OF_RTL, LOITER_ALT_REACHED_QLAND, LOITER_ALT_IN_VTOL and
FENCE_REENABLE.

The priority:

1. A reason that is not a failsafe replaces the class only with a real mode
   change. Thus a pilot who selects RTL in a low battery return does not
   change the class.
2. A failsafe replaces each class that is not a failsafe, also in the same
   mode.
3. Between two failsafes, the one that changes the mode is the reason. For
   example, a landing of the EKF failsafe in the wait at a fence has the
   class navigation, and not fence.
4. With no mode change, the more serious failsafe is the reason. The sequence
   is battery_critical, battery_low, fence, navigation, terrain, rc_lost,
   station_link_lost.
5. The same failsafe with a new mode is the same reason, with the same start.
   An example is the return after the wait at a fence.

Bits 8 to 30 always follow the vehicle. Thus a low battery return through a
fence has the class battery_low and the ModeReason FENCE_BREACHED.

In Plane and Rover, the vehicle keeps its older reason when a source selects
the present mode again. VX_MODE uses the new source, as for Copter.
The companion rules use the reason of the vehicle, and not VX_MODE.

AUTO_RTL of Copter is a part of AUTO. `ModeAuto::enter_auto_rtl()` gives its
reason to VX_MODE. When the mission leaves the landing sequence, the mode is
AUTO again and the class is mission.

To add a ModeReason, add its row to `AP_Vehicle_ModeStatus::classify()` and to
`test_mode_status.cpp`. The code does not compile without the row.

## VX_FSAFE

VX_FSAFE has one bit for each active failsafe. The bits come from the state of
the vehicle and not from its mode. `time_boot_ms` is the time of the send.

| Bit | Failsafe | Copter | Plane | Rover |
|---|---|---|---|---|
| 0 | battery_low | A battery monitor is at the low level | The same | The same |
| 1 | battery_critical | A battery monitor is at the critical level | The same | The same |
| 2 | fence | A fence that is on has a breach, also with `FENCE_ACTION` 0 | The same | The same |
| 3 | navigation | The EKF failsafe, or dead reckoning with `FS_DR_ENABLE` not 0 | The failsafe of `Plane::ekf_check()` | The EKF failsafe |
| 4 | rc_lost | The radio failsafe | The RC loss, also before the short action | The radio failsafe, also before `FS_TIMEOUT` |
| 5 | station_link_lost | The station failsafe | The station failsafe | The station failsafe, also before `FS_TIMEOUT` |
| 6 | terrain | The terrain failsafe | Always 0 | Always 0 |

Bits 7 to 31 are 0. More facts:

- A bit does not tell that the vehicle does an action. A failsafe can have the
  action "none" or "continue".
- One battery has the bit of its present level only. The levels have no end in
  flight: only a reset of the charge or a reboot clears them.
- The bit of an RC loss needs its failsafe to be on (`FS_THR_ENABLE`,
  `THR_FAILSAFE`). It is the same for the station and the EKF check.
- Plane keeps one link failsafe at a time. With the RC link and the station
  lost, bit 5 is 0 if the RC loss started its long action first.
- The EKF check of Plane stops in a mode that needs no position. Bit 3 then
  goes to 0, and the class of VX_MODE stays navigation.

## VX_FWAIT

VX_FWAIT is the time in seconds to the return after a fence stop
([section 3.7](03-7-other-changes.md#the-wait-in-brake-at-a-fence-copter)).
Only Copter sends it. The value goes down each second, so the rate is 1 Hz.
At the end of the wait the link gets the value 0 one time. With no wait there
is no VX_FWAIT. `time_boot_ms` is the time of the send.

The value 0 does not tell what comes next: a return, or the choice of a
person. VX_MODE tells it.

## VX_RETURN

VX_RETURN is the state of the Return around obstacles
([section 3.7](03-7-other-changes.md#the-return-around-obstacles-copter)). Only
Copter sends it, and only in the return leg of RTL with `RTL_OBS_ENABLE` 1. At
the end of the leg the link gets the value 0 one time.

| Bits | Content |
|---|---|
| 0-3 | The state, 1 to 11 |
| 4-7 | The cause: 0 none, 1 obstacle, 2 no data, 3 a direction with no data, 4 data that is not plausible, 5 the switch or "straight home", 6 the time limit, 7 the battery |
| 8-11 | The result of the last way of the companion, 0 to 7 |
| 12-19 | The number of tries, 255 at most |
| 20-28 | The seconds to the time limit, 0 for no limit |
| 29-31 | 0 |

`time_boot_ms` is the start of the state, and not the time of the send. A way of
the companion must be newer than this time. The state 3 can have the causes 1 to
4, and a new cause does not change its start.
`AC_Avoid_Return::value()` makes the value.

## VX_POS

VX_POS tells how good the horizontal position of the vehicle is. It is in this
tree, gate pending. Copter, Plane and Rover send it.

| Bit | Name | The bit is 1 when |
|---|---|---|
| 0 | estimated | The active estimator uses no measurement of the position |
| 1 | moved | The estimator moved the position by 10 m or more in the last 10 s |
| 2 | not_ekf3 | A different estimator than EKF3 is active |

Bits 3 to 31 are 0. `time_boot_ms` is the time of the send. The send rule is the
rule of VX_FENCE: 1 Hz, and at once at a change.

**estimated.** For EKF3 the bit is 1 when no GPS or beacon position passed its
check in the last second (`deadReckonDeclare_ms`). It is also 1 when EKF3 has no
absolute position, for example before the first fix or with only optical flow.
For DCM the bit is 1 with no GPS fix in the last second. EKF2, the simulator
estimator and an external AHRS do not tell it: the bit is then always 0.

**moved.** The estimator moves its position in one step at a reset. The
vehicle adds these steps as vectors:

- a reset of the active lane of EKF3, and a change of the lane;
- a change to a different estimator.

The sum starts again when no step comes for 10 s. So small steps in a short time
count together, and opposite steps remove each other. The limit is 10 m: the
error of a GPS receiver with no correction data is 8 m or less in 95 % of the
time. The usual steps (a different receiver, a different lane, the first
measurement after a short loss) are smaller. The first measurement after the
boot is the start of the position and not a step. A slow drift of the estimate
gives no step and no bit.

The texts come only while the vehicle is armed:

| Text | Severity | When |
|---|---|---|
| `Position moved <n> m` | WARNING | The sum is 10 m or more. One text in 10 s at most. The next text has the metres that came in this time |
| `Position only estimated` | WARNING | Bit 0 goes to 1, and the position was measured before in this flight. 30 s or more between two texts |
| `Position measured again` | INFO | The position is measured for 2 s after that warning |
| `Backup estimator active: <name>` | WARNING | The active estimator is not the one of `AHRS_EKF_TYPE`. 30 s or more between two texts |
| `<name> active again` | INFO | The selected estimator is active for 2 s after that warning |

Copter has no backup estimator while `AHRS_EKF_TYPE` 3 operates. Plane and
Rover change to DCM.

## VX_FSUM

VX_FSUM is a checksum of the fence that is on. A station calculates the same
number from its own fence. Equal numbers tell that the vehicle has this fence,
and not a different one with the same number of points. It is in this tree, gate
pending.

- Rate: 1 Hz. A change has no send of its own, so it comes in 1.2 s or less.
- `time_boot_ms` is the time of the send.
- 0: no fence type is on, an upload of a fence runs, or the vehicle did not load
  the stored fence. The first load after the boot needs the origin of the EKF. A
  load can also fail with no memory.
- A real checksum is never 0, and it is never negative.
- `FENCE_TOTAL` does not change: it is the number of the points plus 2.

The vehicle calculates the checksum in the scheduler task of the fence, and only
when a setting, a type or the stored fence changed. For 254 points these are
approximately 2060 bytes. The authors estimate 60 to 80 microseconds on an H7
processor. No measurement on a flight controller exists.

### The rule

The checksum is the CRC-32 of zlib and Ethernet: the polynomial 0x04C11DB7
(reflected 0xEDB88320), the start 0xFFFFFFFF and the result inverted. Python has
it as `zlib.crc32()`. The value is the CRC with bit 31 cleared
(`crc & 0x7FFFFFFF`). If that is 0, the value is 1. So the number is the same in
a signed and in an unsigned field.

Each number has its low byte first. A float is the 4 bytes of IEEE 754, as in
PARAM_VALUE and MISSION_ITEM_INT. Use the value that the vehicle gives back, and
not a rounded decimal number. A -0 counts as 0.

| Sequence | Bytes | Content |
|---|---|---|
| 1 | 1 | The format: 1 |
| 2 | 1 | The types that are on: bits 0 to 7 of VX_FENCE |
| 3 | 4 | `FENCE_MARGIN`, a float |
| 4 | 4 | `FENCE_MARGIN_XY`, a float |
| 5 | 4 and 1 | Only with type bit 0: `FENCE_ALT_MAX`, a float, and `FENCE_ALT_MAX_TP` |
| 6 | 4 | Only with type bit 1: `FENCE_RADIUS`, a float |
| 7 | 4 and 1 | Only with type bit 3: `FENCE_ALT_MIN`, a float, and `FENCE_ALT_MIN_TP` |
| 8 | 1 | Only with type bit 2: bit 1 of `FENCE_OPTIONS` (the union of the inclusion areas), 0 or 1 |
| 9 | | Only with type bit 2: each item of the fence, in the sequence of the upload |

| Item | Bytes |
|---|---|
| A polygon | The command (5001 inclusion, 5002 exclusion) in 2 bytes, the number of the points in 1 byte, then the latitude and the longitude of each point (4 bytes each, 1e-7 degrees) |
| A circle | The command (5003 inclusion, 5004 exclusion) in 2 bytes, the latitude, the longitude, and the radius as a float |
| A return point | The command 5000 in 2 bytes, the latitude and the longitude |

The circle of type bit 1 is around home. The place of home is not in the
checksum. The altitude of a fence item is not in it: the vehicle does not store
it.

### The examples

The three examples have `FENCE_MARGIN` 2, `FENCE_ALT_MAX` 120,
`FENCE_ALT_MAX_TP` 1 and `FENCE_OPTIONS` bit 1 clear. The test
`VortexFenceChecksum` compares the vehicle with them.

1. Only the maximum altitude, with `FENCE_MARGIN_XY` 0. 15 bytes, CRC
   0x6D115018, value 0x6D115018 (1829851160).

   ```text
   01 01 00 00 00 40 00 00 00 00 00 00 f0 42 01
   ```

2. The types 1 and 4, `FENCE_MARGIN_XY` 5 and an inclusion area with the points
   (-353650000, 1491630000), (-353650000, 1491670000), (-353610000, 1491670000)
   and (-353610000, 1491630000). 51 bytes, CRC 0xF58AFD7E, value 0x758AFD7E
   (1972043134).

   ```text
   01 05 00 00 00 40 00 00 a0 40 00 00 f0 42 01 00
   89 13 04 b0 ba eb ea b0 77 e8 58 b0 ba eb ea f0
   13 e9 58 f0 56 ec ea f0 13 e9 58 f0 56 ec ea b0
   77 e8 58
   ```

3. Each type, `FENCE_RADIUS` 300, `FENCE_ALT_MIN` -10 and `FENCE_ALT_MIN_TP` 1.
   The items are the area of example 2, an exclusion area with the points
   (-353640000, 1491640000), (-353640000, 1491645000) and (-353636000,
   1491642000), and an exclusion circle at (-353620000, 1491660000) with a
   radius of 25.5 m. 101 bytes, CRC 0x106D24A9, value 0x106D24A9 (275588265).

   ```text
   01 0f 00 00 00 40 00 00 a0 40 00 00 f0 42 01 00
   00 96 43 00 00 20 c1 01 00 89 13 04 b0 ba eb ea
   b0 77 e8 58 b0 ba eb ea f0 13 e9 58 f0 56 ec ea
   f0 13 e9 58 f0 56 ec ea b0 77 e8 58 8a 13 03 c0
   e1 eb ea c0 9e e8 58 c0 e1 eb ea 48 b2 e8 58 60
   f1 eb ea 90 a6 e8 58 8c 13 e0 2f ec ea e0 ec e8
   58 00 00 cc 41
   ```

The area of example 2 with its second point as the first one has the value
0x008C8C99. As an exclusion area it has the value 0x7E59C367.

## VX_GRIP

VX_GRIP is the last change of the gripper with the source of its command (change
request CR-0046, part C). It is in this tree, gate pending. The texts of the
gripper do not change.

| Bits | Content |
|---|---|
| 0-3 | The state: 0 not known, 1 grabbing, 2 grabbed, 3 releasing, 4 released |
| 4-7 | The source of the last command: 0 not known, 1 pilot, 2 station, 3 companion, 4 mission, 5 script, 6 the autopilot itself |
| 8-15 | The instance of the gripper: 1 |
| 16-30 | The number of the change since the boot. It starts at 1, and 1 comes after 32767 |
| 31 | 0 |

`time_boot_ms` is the time of the change, and not the time of the send. With no
change since the boot there is no VX_GRIP. A change is sent at once (100 ms or
more after the last send), 3 times at 1 Hz, and then each 10 s.

- The end of a movement and the answer of a payload board are changes too. They
  keep the source of the command.
- A payload board that refuses a command, or gives no answer in 3 s, gives the
  state 0 with the source of the command.
- A command that changes no state gives no change. Examples are a release of a
  servo gripper that is released, and a command with no link to the board.
- The source of an auxiliary function is the source of its trigger: an RC switch
  or a button is the pilot, MAV_CMD_DO_AUX_FUNCTION is the station.
- The source 6 is the autopilot itself: a release of a failsafe or of a
  thrust loss, and a grab by time (`GRIP_AUTOCLOSE`, `GRIP_REGRAB`).

## The bandwidth

A NAMED_VALUE_INT has 18 bytes, and MAVLink 2 removes the zero bytes at its
end. With the header, the checksum and the signature, VX_MODE has 40 bytes and
VX_FENCE, VX_FSAFE and VX_FWAIT have 41 bytes. VX_POS has 39 bytes, and VX_FSUM
and VX_GRIP have 40 bytes. The companion gets them with no signature: 13 bytes
less.

| Link | With no wait | In a wait | Part of 115200 baud | Part of 57600 baud |
|---|---|---|---|---|
| Signed station | 201 bytes/s | 242 bytes/s | 1.7 % and 2.1 % | 3.5 % and 4.2 % |
| Companion, with no crash event | 136 bytes/s | 164 bytes/s | 1.2 % and 1.4 % | 2.4 % and 2.8 % |

VX_RETURN has 42 bytes with the signature and 29 bytes without it. A Return
around obstacles has the rate of a wait: 243 bytes/s and 165 bytes/s. The two do
not come at the same time. After the first change of the gripper VX_GRIP adds 4
bytes/s.

The numbers are a calculation: 10 bits for each byte. The largest rate of the
values, with a change each 100 ms, is 2880 bytes/s on the station link.
The slowest station link of the fleet has 115200 baud at the autopilot. The
rate of the radio itself is not in this calculation.

## VX_CRASH

- Value: `(cause << 24) | count`. The code masks the cause to 7 bits and
  the count to 24 bits, so the value is positive.
- Cause 1 (CRASH_CHECK): the crash check disarmed the motors. Cause 2
  (PARACHUTE_RELEASE): the parachute was released. Cause 3 (OTHER):
  reserved. No source sends it.
- The count is 0 at boot. Each event adds 1, so the first event has
  count 1. `time_boot_ms` is the time of the event, from
  `vortex_crash_event()`.
- Send rule: a new count starts three sends at 1 Hz. The first send is at
  once. After the three sends, the link sends the last event again every
  10 s until the next boot (owner ruling R-5). Each send has the same value
  and the same `time_boot_ms`. A newer event replaces the older one.
- With `FS_CRASH_CHECK` 0, `Copter::crash_check()` returns at its start,
  so there is no crash-check event. The text "Crash: Disarming" does not
  change.
- Plane (EV-2, F-26): the crash detection gives one event with cause 1 each
  time `crash_state.is_crashed` becomes true. This includes the "Hard landing
  detected" case, because the detection and its disarm are the same. With
  `CRASH_DETECT` 0 the detection is off, so there is no event. The detection
  works only in AUTO. A QuadPlane in a VTOL stage has no crash detection, so
  it gives no event.
- One parachute release gives one event (EV-1, F-26). `_release_initiated`
  stays true after the first release until the next boot, so it cannot tell a
  new release. A call of `AP_Parachute::release()` starts a new release only
  when `_release_time` is 0: no release runs. A second call during the delay
  or the pulse is the same release. After a release ends (the delay and the
  pulse take 2.5 s) a new call gives a new event and the next count. With the
  option "hold open" (`CHUTE_OPTIONS` bit 0) the release does not end, so a
  later call gives no new event.

`vortex_crash_event()` takes a semaphore, because a thread other than the
main loop can call it. For example, a Lua script can release the parachute.

## Tests

| Test | What it proves |
|---|---|
| `VortexCompanionFenceMask` | VX_FENCE reaches only the companion's link, at 1 Hz in each state, and within 1 s of a change by each DO_FENCE_ENABLE type mask or the RC fence switch. 11 fence changes 20 ms apart give sends at least 100 ms apart that end at the final value. Both ways to mark the companion's link |
| `VortexCompanionCrashEvent` | A crash-check disarm gives one event (cause 1, count 1) three times at 1 Hz, only on the companion's link, then repeats about 10 s apart. No event with the crash check off |
| `VortexCompanionParachuteEvent` | A parachute release in flight gives cause 2, count 1. A crash-check disarm later in the same boot gives cause 1, count 2, and replaces the parachute event |
| `VortexCompanionParachuteTwoReleases` | F-26 D: two release calls at once give one event (count 1). A release after the first one ended gives cause 2, count 2. `CHUTE_OPTIONS` 2 keeps the vehicle armed in flight |
| `VortexStatusLinks` | CR-0022: with no key only the companion gets the values. With a key the station gets VX_FENCE, VX_MODE and VX_FSAFE with a signature, at 1 Hz. A link that accepts unsigned messages gets nothing |
| `VortexStatusOtherLinks` | CR-0022: a payload board, the ADS-B receiver and a high latency link get nothing, also when the port makes signatures. After a crash the companion gets VX_CRASH, and the signed station does not |
| `VortexStatusModes` | CR-0022: the class, the modes, the reason and the bits for the station, the pilot, the companion, the mission, an RC loss, a station loss, a low and a critical battery, on the two links |
| `VortexStatusFence` | CR-0022: a fence stop, VX_FWAIT from 20 s to 0 and the return; an RC loss with the action LAND in the wait; a low battery return across the zone |
| `VortexPositionJump`, `VortexPositionLoss`, `VortexPositionUsualFlight`, `VortexPositionPlane` | VX_POS and the texts about the position: a GPS position that jumps by 200 m, a short and a long loss, and a flight with a change of the lane and of the receiver and no text |
| `VortexFenceChecksum` | VX_FSUM: the three examples, different fences with the same number of points, a reboot, an upload that stops, and 0 with the fence off |
| `VortexStatusGripper`, `VortexStatusGripperBoard` | VX_GRIP: each source with the servo gripper, and with a payload board also a refused release and one with no answer |
| `VortexStatusPlane`, `VortexStatusQuadPlane`, `VortexStatusRover` | CR-0022: the vehicle parts of Plane and Rover |
| `VortexPlaneCrashEvent` | F-26 E: a Plane in AUTO without thrust glides to the ground and stops. With `CRASH_DETECT` 0 there is no text and no event. With `CRASH_DETECT` 1 there is "Crash detected" and one event (cause 1, count 1) three times |

The first three are Copter tests in `Tools/autotest/arducopter.py`, in the group
`tests2b`. `VortexCompanionParachuteTwoReleases` is also a Copter test in
`tests2b`. `VortexPlaneCrashEvent` is a Plane test in `arduplane.py`. It
does not prove the QuadPlane case. The tests of CR-0022 are in
`Tools/autotest/vortex_status_tests.py`. The GTest `test_mode_status.cpp` has
each ModeReason and each pair of failsafes. The GTests `test_position_watch.cpp`,
`test_fence_sum.cpp` and `test_gripper_record.cpp` have the rules of VX_POS,
VX_FSUM and VX_GRIP. Their mutants start with "position-", "fence-sum-",
"gripper-record-" and "gripper-repeat-".

> **CAUTION:** `VortexCompanionCrashEvent` proves the emission of VX_CRASH
> only. It uses `AHRS_EKF_TYPE` 10 (the simulator's attitude) and
> `SIM_GND_BEHAV` 3 (the vehicle on its tail). It is not a proof that the
> crash check detects a crash with the EKF (`b95be4198e`).
