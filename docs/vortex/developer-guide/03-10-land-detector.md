# 3.10 Land detector ground contact (F-16, F-20)

[Back to chapter 3](03-architecture.md)

Request F-16 fixes a deadlock of the Copter land detector after a fast
touchdown. The fault is in upstream code. The commits found no upstream fix
(`fbeb532eed`). This change alters landing behaviour.

The commits:

- `b616fe8620`: the reproduction test;
- `fbeb532eed`: the fix;
- `dde29a3236`, `5efe590844` and `95079bcd35`: the log analysis script;
- `c83f6cd1a6`: the coordinator's conditions and more tests;
- `f1ce89340a` and `d0d56d27ba`: corrections from the log analysis;
- `1aa050a69a` and `4ae4de9682`: test fixes.

Item F-20 continues F-16. Its commits have "(F-20)" in the subject.

> **CAUTION:** The messages of `fbeb532eed` and `b616fe8620` say that the
> lean demand stays under the 30 degree limit of the crash check. That text
> is wrong. `f1ce89340a` corrects it: the crash check does not fire because
> the actual lean stays under 15 degrees. Use the corrected text and the
> code.

## The deadlock

These facts come from the code and from `f1ce89340a` and `d0d56d27ba`:

1. A vehicle can touch down with a lean demand over 15 degrees, for example
   after a fast descent while it moves.
2. On the ground the vehicle cannot move. The position error stays (the P
   term of the NE position and velocity controller), and the NE velocity
   I term winds up. The demand goes to the lean limit of the position
   controller, which is `ATC_ANGLE_MAX` (30 degrees by default).
   `LOIT_ANG_MAX` limits only the pilot acceleration.
3. `Copter::update_land_detector()` in `ArduCopter/land_detector.cpp` needs
   no large lean request (15 degrees) and no large angle error
   (30 degrees). So `land_complete` and `land_complete_maybe` stay false.
4. The modes soften the NE controller only when `land_complete_maybe` is
   true: a deadlock.
5. The crash check in `ArduCopter/crash_check.cpp` returns when the actual
   lean is 15 degrees or less, before its angle error check. The vehicle is
   level on the ground, so the crash check does not fire.
6. The stick disarm needs `land_complete` in a mode without manual
   throttle, and the automatic disarm needs `land_complete`. So the vehicle
   stays armed until a forced disarm.

## The fix

F-16 made the first fix: a relax in some modes. F-20 (owner ruling S-82)
moved the relax into the position controller and changed the descent guard.
This section describes the code with F-20.

### The ground-contact signal

`update_land_detector()` computes `ground_contact_signs` in the branch that
runs the full checks (armed, not landed, not in standby). The signs are the
land detector checks that do not use the lean demand:

- the motors at the lower limit (`motors->limit.throttle_lower`);
- the acceleration at or under 1 m/s/s (`accel_stationary`; 2 m/s/s with
  a weight-on-wheels sensor);
- the vertical speed under 1 m/s (`descent_rate_low`; 2 m/s with a
  weight-on-wheels sensor);
- the rangefinder check and the weight-on-wheels check;
- the horizontal and the vertical position controllers are active;
- a real descent demand (the next section).

When the signs stay true for 0.2 s (the define
LAND_DETECTOR_MAYBE_TRIGGER_SEC), the member `Copter::ground_contact_maybe`
becomes true. It is never true when the vehicle is disarmed or
`land_complete` is true. The land detector checks themselves do not change.

### The descent guard

In a strong updraft, a vehicle that holds its altitude can have the motors
at the lower limit, no acceleration and no vertical speed. These are the
signs of a ground contact. So the guard needs a descent demand:

- The desired descent speed must be over 0.05 m/s (the define
  GROUND_CONTACT_DESCENT_MIN_MS). The sign of the desired speed is not
  sufficient, because the speed decays to zero after a descent and keeps its
  sign for many seconds. The lowest real demand is 0.1 m/s, in precision
  landing.
- The guard is the same in a mode that lands. LAND can hold its altitude:
  the pause after a failsafe, and precision landing far from its target.
- A contact that started continues for at most 3 s after the demand ends
  (the define GROUND_CONTACT_HOLD_MS). The demand can end on the ground,
  when the shaped path gets to a position target below the ground. The
  detection needs approximately 2 s after the contact: the relax, the ramp
  of the throttle mix and the 1 s of the land detector.

### The relax

The land detector calls `AC_PosControl::NE_set_ground_contact()` in each
loop. This is the only caller. `AC_PosControl::NE_update_controller()` then
calls `AC_PosControl::NE_apply_ground_contact()`, after the lean limit and
before the conversion to lean angles. So the relax applies to each mode that
uses the NE position controller, and to each type of target:

- A scale of the acceleration demand moves from 1 to 0 with a time constant
  of 0.5 s (`TC` in `libraries/AC_AttitudeControl/AC_GroundContactRelax.h`). When the
  contact ends, it moves back to 1. So the demand has no step.
- A velocity damping replaces the part that the scale removes. Its limit is
  1.7 m/s/s (`DAMP_MAX_MSS`), a lean of 10 degrees.
  On the ground the velocity is zero, so the demand goes to zero. In the air
  the damping limits the drift.
- The NE velocity I term decays with the same time constant. The limit
  vector stops its growth, and it stops the movement of the shaped path away
  from the vehicle.
- `AC_PosControl::NE_init_controller()` puts the output demand into the I
  term and sets the scale to 1 again.

The position target does not move, because GUIDED, CIRCLE and the waypoint
paths write their target again in each loop.

The default state is no contact. Then the controller output is the output of
the upstream controller. Plane and Sub do not call the function. The
upstream soften on `land_complete_maybe` does not change.

The relax applies in LOITER, POSHOLD, BRAKE, ZIGZAG, SYSTEMID, CIRCLE,
FOLLOW, LAND, RTL, SMART_RTL, AUTO and GUIDED. It does not apply to an
attitude target in GUIDED, because that target does not use the NE
controller. The release of the payload place still needs
`land_complete_maybe`.

### The throttle mix

`Copter::update_throttle_mix()` selects the maximum mix for a large lean
demand and when no descent is demanded. The land detector needs the minimum
mix. So these two conditions do not apply while `ground_contact_maybe` is
true. A large angle error, a high acceleration and the option "force flying"
still select the maximum mix.

## The armed ground hold in GUIDED

The parameter `GUID_LAND_HOLD` (0 to 120 s, default 0) sets the time that the
vehicle stays armed after a landing in GUIDED. The code is in
`ArduCopter/motors.cpp`:

- `Copter::guided_ground_hold_start()`: the land detector calls it when it
  detects a landing. The vehicle sends "Landed in Guided: armed for N s".
- `Copter::guided_ground_hold_update()`: it disarms the vehicle at the end of
  the time, for each position of the throttle stick. It does not disarm
  while the motors are above ground idle, thus not in a takeoff.
- `Copter::auto_disarm_check()`: `DISARM_DELAY` does not disarm the vehicle
  in the hold. When the emergency stop is on or the motor interlock is off,
  `DISARM_DELAY` applies too.
- `Copter::set_land_complete()`: the disarm-on-land bit of `PILOT_THR_BHV`
  has no effect in the hold.

The hold ends when the mode changes, when the vehicle is in the air again,
when it is disarmed, or when `GUID_LAND_HOLD` becomes 0. Then the normal
rules apply. The other disarm paths do not change: the sticks, a disarm
command, the companion's disarm, a failsafe on the ground, the crash check.

On the ground the GUIDED controllers return before they use their target, so
an old target cannot lift the vehicle. A takeoff command can (MAVLink, DDS
or a script). An attitude target with a climb rate or a thrust above zero
can also, as in upstream. The DDS front door refuses attitude targets on the
ground. A takeoff command also clears a pause (`DO_PAUSE_CONTINUE`) from
before the landing.

Only the mode GUIDED has the hold: not a guided segment of AUTO, not
GUIDED_NOGPS, not a scripted mode, and not a traditional helicopter.

### The log flag

LDET `Flags` bit 11 is GROUND_CONTACT_MAYBE (`Copter::LandDetectorLoggingFlag`
in `ArduCopter/Copter.h`). In upstream 4.7, bit 8 has two names,
LARGE_ANGLE_ERROR and LARGE_ANGLE_REQUEST. F-16 does not change that.

## Tests

| Test | What it proves |
|---|---|
| `VortexLandDetectorGroundWindup` | A fast touchdown while the vehicle moves (`PILOT_SPD_DN` 3, `LOIT_ANG_MAX` 25, no rangefinder, as on Ranger before the interim rule), then LOITER, POSHOLD or LAND. The vehicle disarms by itself within 15 s, with no crash-check disarm. Two stop ways: the stick disarm after the landing is detected (`DISARM_DELAY` 0, `ARMING_RUDDER` 2), and the signed station's forced disarm right after the touchdown |
| `VortexLandDetectorNoFalseGroundContact` | In the air with the motors near the lower limit (an updraft while the vehicle holds, an updraft with wind while the pilot demands the full descent, a full-rate descent with a full forward lean, a hard brake near the ground) the land detector stays in the air. The onboard log has no GROUND_CONTACT_MAYBE above 2 m. In the updraft descent the horizontal drift must stay at 5 m or less |

| `VortexLandDetectorAllPositionModes` | F-20: a touchdown while the horizontal target moves away, in GUIDED (a velocity target, a position target below the ground), CIRCLE, RTL (the pilot moves the landing point) and AUTO (a waypoint below the ground). The land detector detects the landing and the vehicle disarms |
| `VortexLandDetectorUpdraftHold` | F-20: no GROUND_CONTACT_MAYBE above 2 m while the vehicle holds its altitude in an updraft that puts the motors at the lower limit: LOITER and GUIDED directly after a descent, and LAND in its pause. The log must show that the other signs were true in each of these modes |
| `VortexGuidedLandHold` | F-20: the vehicle stays armed for `GUID_LAND_HOLD` after a touchdown in GUIDED. A climb target does not lift it, a takeoff command does. It disarms at the end of the time with the stick at the centre. A mode change and a disarm command end the hold. With 0, `DISARM_DELAY` applies |

All are Copter tests in `Tools/autotest/arducopter.py`, in the group
`tests2b`. All set the EXTENDED_SYS_STATE rate first
([chapter 7](07-debug-lessons.md)).

The drag of the SITL quad equals its weight in an updraft of approximately
17 m/s (`libraries/SITL/SIM_Frame.cpp`: 45 degrees at 15.08 m/s with
momentum drag, and no momentum drag at zero thrust). A weaker updraft does
not put the motors at the lower limit. So `VortexLandDetectorUpdraftHold`
measures the climb rate at zero throttle and calculates the wind from it.

`b616fe8620` failed on the code before the fix with "Failed to DISARM within
15.000000s" (`f1ce89340a`).

## The log analysis script

`Tools/scripts/vortex_land_detector_windup.py` reads a `.BIN` log around an
impact. It prints LDET, ATT, PSCN and PSCE, PIDN and PIDE, CTUN, and the
events, then a summary of the lean demand and its cause. The option
`--descent-window` prints the mixer data of the descent before the impact
(`95079bcd35`).

## Limits

- The relax can act in the air when an updraft is as strong as the
  demanded descent. `VortexLandDetectorNoFalseGroundContact` bounds the
  drift in one such case, and the velocity damping limits it.
- The checks of the upstream land detector do not change. They can be true
  in the same conditions, with or without the relax.
- A position target must be sufficiently below the ground. The descent
  demand must continue until the motors are at the lower limit. A design
  calculation gives 0.5 m as the lowest value for the default gains. No
  test proves that value. Use 2 m or more, a velocity target, or LAND.
- An attitude target in GUIDED with a lean over 15 degrees still blocks the
  land detector, because that lean is the command.
- A lean demand that starts in the air can make a real aircraft tip at
  touchdown. The SITL ground model sets roll and pitch to zero at contact,
  so SITL cannot show a tip (`f1ce89340a`).
- The SITL results are generic-quad evidence (S-77). The throttle-floor
  margin of the real airframes needs a real flight log (`d0d56d27ba`).
