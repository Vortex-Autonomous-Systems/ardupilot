# 3.10 Land detector ground contact (F-16)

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
- a descent demand: `flightmode->is_landing()`, or
  `pos_control->get_vel_desired_U_ms()` less than 0.

The descent demand stops a relax in the air (`c83f6cd1a6`). In a strong
updraft, a vehicle that holds its altitude can have the motors at the lower
limit. It can also have no acceleration and no vertical speed.

When the signs stay true for 0.2 s (the define
LAND_DETECTOR_MAYBE_TRIGGER_SEC), the member `Copter::ground_contact_maybe`
becomes true. It is never true when the vehicle is disarmed or
`land_complete` is true. The land detector checks themselves do not change.

### The relax

`AC_PosControl::NE_relax_for_ground_contact()` in
`libraries/AC_AttitudeControl/AC_PosControl.cpp`:

- calls `NE_soften_for_landing()`, which moves the position target to the
  vehicle, so the P term goes;
- multiplies the NE velocity I term by `1 - dt / (dt + 0.5)` in each call,
  so it decays to zero with a time constant of 0.5 s (the constant
  POSCONTROL_GROUND_CONTACT_I_TC in `AC_PosControl.h`).

The I term has only its IMAX as a limit, so a soften of the position error
alone does not remove the demand. `AC_Loiter::relax_for_ground_contact()`
calls the same function.

### The callers

Each caller relaxes only when `land_complete_maybe` is false and
`ground_contact_maybe` is true. When `land_complete_maybe` is true, the
upstream soften runs as before.

| Mode | Function |
|---|---|
| LOITER | `ModeLoiter::run()` in `ArduCopter/mode_loiter.cpp` |
| POSHOLD | `ModePosHold::run()` in `ArduCopter/mode_poshold.cpp` |
| BRAKE | `ModeBrake::run()` in `ArduCopter/mode_brake.cpp` |
| ZIGZAG | `ModeZigZag::manual_control()` in `ArduCopter/mode_zigzag.cpp` |
| SYSTEMID | `ModeSystemId::run()` in `ArduCopter/mode_systemid.cpp` |
| LAND, RTL, AUTO landing | `Mode::land_run_horizontal_control()` in `ArduCopter/mode.cpp` |
| AUTO payload place | `PayloadPlace::run()` in `ArduCopter/mode_auto.cpp`. The release still needs `land_complete_maybe` |

GUIDED has no relax. It sets its position target from the external command
in each loop, so a soften is overwritten. A ground deadlock in GUIDED comes
from the commander's target. The commander lands with LAND, or the station
uses the forced disarm (`c83f6cd1a6`).

Item F-20 (step 3) continues this work. Owner ruling S-82 gives the target
rule: the relax applies in every position mode, in one common place, and
GUIDED gets a bounded ground hold with a parameter for each airframe,
default off. The step 1 candidate does not have that change
([chapter 8](08-open-work.md)).

### The log flag

LDET `Flags` bit 11 is GROUND_CONTACT_MAYBE (`Copter::LandDetectorLoggingFlag`
in `ArduCopter/Copter.h`). In upstream 4.7, bit 8 has two names,
LARGE_ANGLE_ERROR and LARGE_ANGLE_REQUEST. F-16 does not change that.

## Tests

| Test | What it proves |
|---|---|
| `VortexLandDetectorGroundWindup` | A fast touchdown while the vehicle moves (`PILOT_SPD_DN` 3, `LOIT_ANG_MAX` 25, no rangefinder, as on Ranger before the interim rule), then LOITER, POSHOLD or LAND. The vehicle disarms by itself within 15 s, with no crash-check disarm. Two stop ways: the stick disarm after the landing is detected (`DISARM_DELAY` 0, `ARMING_RUDDER` 2), and the signed station's forced disarm right after the touchdown |
| `VortexLandDetectorNoFalseGroundContact` | In the air with the motors near the lower limit (an updraft while the vehicle holds, an updraft with wind while the pilot demands the full descent, a full-rate descent with a full forward lean, a hard brake near the ground) the land detector stays in the air. The onboard log has no GROUND_CONTACT_MAYBE above 2 m. In the updraft descent the horizontal drift must stay at 5 m or less |

Both are Copter tests in `Tools/autotest/arducopter.py`, in the group
`tests2b`. Both set the EXTENDED_SYS_STATE rate first
([chapter 7](07-debug-lessons.md)).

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
  drift in one such case.
- A lean demand that starts in the air can make a real aircraft tip at
  touchdown. The SITL ground model sets roll and pitch to zero at contact,
  so SITL cannot show a tip (`f1ce89340a`).
- The SITL results are generic-quad evidence (S-77). The throttle-floor
  margin of the real airframes needs a real flight log (`d0d56d27ba`).
