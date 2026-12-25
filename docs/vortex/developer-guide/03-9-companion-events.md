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
| Plane crash source | `Plane::crash_detection_update()` in `ArduPlane/is_flying.cpp`, when `crash_state.is_crashed` becomes true (EV-2, F-26) |

## Which link gets the values

| Link | VX_FENCE, VX_MODE, VX_FSAFE, VX_FWAIT, VX_RETURN | VX_CRASH |
|---|---|---|
| The link of the companion | Yes | Yes |
| A signed link of the station | Yes | No |
| Channel 0 (USB), a payload board, the ADS-B receiver, an unsigned link, a high latency link | No | No |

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
VX_FWAIT and VX_RETURN use it too.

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

## The bandwidth

A NAMED_VALUE_INT has 18 bytes, and MAVLink 2 removes the zero bytes at its
end. With the header, the checksum and the signature, VX_MODE has 40 bytes and
each other value has 41 bytes. The companion gets them with no signature: 13
bytes less.

| Link | With no wait | In a wait | Part of 115200 baud | Part of 57600 baud |
|---|---|---|---|---|
| Signed station | 122 bytes/s | 163 bytes/s | 1.1 % and 1.4 % | 2.1 % and 2.8 % |
| Companion, with no crash event | 83 bytes/s | 111 bytes/s | 0.7 % and 1.0 % | 1.4 % and 1.9 % |

VX_RETURN has 42 bytes with the signature and 29 bytes without it. A Return
around obstacles has the rate of a wait: 164 bytes/s and 112 bytes/s. The two do
not come at the same time.

The numbers are a calculation: 10 bits for each byte. The largest rate of the
five values, with a change each 100 ms, is 2050 bytes/s on the station link.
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
| `VortexStatusPlane`, `VortexStatusQuadPlane`, `VortexStatusRover` | CR-0022: the vehicle parts of Plane and Rover |
| `VortexPlaneCrashEvent` | F-26 E: a Plane in AUTO without thrust glides to the ground and stops. With `CRASH_DETECT` 0 there is no text and no event. With `CRASH_DETECT` 1 there is "Crash detected" and one event (cause 1, count 1) three times |

The first three are Copter tests in `Tools/autotest/arducopter.py`, in the group
`tests2b`. `VortexCompanionParachuteTwoReleases` is also a Copter test in
`tests2b`. `VortexPlaneCrashEvent` is a Plane test in `arduplane.py`. It
does not prove the QuadPlane case. The tests of CR-0022 are in
`Tools/autotest/vortex_status_tests.py`. The GTest `test_mode_status.cpp` has
each ModeReason and each pair of failsafes.

> **CAUTION:** `VortexCompanionCrashEvent` proves the emission of VX_CRASH
> only. It uses `AHRS_EKF_TYPE` 10 (the simulator's attitude) and
> `SIM_GND_BEHAV` 3 (the vehicle on its tail). It is not a proof that the
> crash check detects a crash with the EKF (`b95be4198e`).
