# 3.9 Companion events (F-13)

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

## Where the code is

| Part | Code |
|---|---|
| Which link is the companion's | `GCS_MAVLINK::is_companion_link()` in `libraries/GCS_MAVLink/GCS_Companion.cpp` |
| The companion's port | `GCS::companion_port()`: `MAV_CC_PORT` as a serial index. -1 in a build without MAVLink signing |
| The send of both events | `GCS_MAVLINK::send_vortex_companion_events()`, called for each link at the start of `GCS_MAVLINK::update_send()` in `libraries/GCS_MAVLink/GCS_Common.cpp` |
| The NUL fill of the name | `GCS_MAVLINK::send_vortex_named_int()` |
| The record of a crash event | `GCS::vortex_crash_event()` and `GCS::vortex_crash_last()`, under the semaphore `vortex_crash_sem` |
| The causes | `GCS::VortexCrashCause` in `libraries/GCS_MAVLink/GCS.h` |
| The per-link send state | The struct `vortex_events`, a member of the class GCS_MAVLINK in `GCS.h` |
| Crash-check source | `Copter::crash_check()` in `ArduCopter/crash_check.cpp`, before the "Crash: Disarming" text |
| Parachute source | `AP_Parachute::release()` in `libraries/AP_Parachute/AP_Parachute.cpp`, one time for each release: a call when `_release_time` is 0 starts a release (EV-1, F-26) |
| Plane crash source | `Plane::crash_detection_update()` in `ArduPlane/is_flying.cpp`, when `crash_state.is_crashed` becomes true (EV-2, F-26) |

## Which link gets the events

`is_companion_link()` is true for a link when one of these is true:

- its `MAVn_OPTIONS` has bit 14 (`Option::COMPANION_LINK`);
- its serial index is the port in `MAV_CC_PORT`.

A payload board's link (`is_payload_link()`) is never the companion's link.
Each other link, also channel 0 and the station's link, gets nothing. Each
companion link keeps its own send state.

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
| `VortexPlaneCrashEvent` | F-26 E: a Plane in AUTO without thrust glides to the ground and stops. With `CRASH_DETECT` 0 there is no text and no event. With `CRASH_DETECT` 1 there is "Crash detected" and one event (cause 1, count 1) three times |

The first three are Copter tests in `Tools/autotest/arducopter.py`, in the group
`tests2b`. `VortexCompanionParachuteTwoReleases` is also a Copter test in
`tests2b`. `VortexPlaneCrashEvent` is a Plane test in `arduplane.py`. It
does not prove the QuadPlane case.

> **CAUTION:** `VortexCompanionCrashEvent` proves the emission of VX_CRASH
> only. It uses `AHRS_EKF_TYPE` 10 (the simulator's attitude) and
> `SIM_GND_BEHAV` 3 (the vehicle on its tail). It is not a proof that the
> crash check detects a crash with the EKF (`b95be4198e`).
