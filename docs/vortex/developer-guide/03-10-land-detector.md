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
`land_complete` is true. The checks for `land_complete_maybe` do not change.
For `land_complete` refer to
[The demand for a landing](#the-demand-for-a-landing).

### The descent guard

In a strong updraft, a vehicle that holds its altitude can have the motors
at the lower limit, no acceleration and no vertical speed. These are the
signs of a ground contact. So the guard needs a descent demand:

- The desired descent speed must be over 0.05 m/s (`DESCENT_MIN_MS` in
  `libraries/AC_AttitudeControl/AC_LandingDemand.h`). The sign of the desired speed is not
  sufficient, because the speed decays to zero after a descent and keeps its
  sign for many seconds. The lowest real demand is 0.1 m/s, in precision
  landing.
- The guard is the same in a mode that lands. LAND can hold its altitude:
  the pause after a failsafe, and precision landing far from its target.
  Since the landing pad limits the pad stops a landing for 20 s at most
  ([section 3.7](03-7-other-changes.md#the-limits-of-the-landing-pad-copter)).
- A contact that started continues for at most 3 s after the demand ends
  (`HOLD_MS` in the same class). The demand can end on the ground,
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
  the damping limits the drift. The velocity is relative to the ground below
  the vehicle ([A deck that moves](#a-deck-that-moves)).
- The NE velocity I term decays with the same time constant. The limit
  vector stops its growth, and it stops the movement of the shaped path away
  from the vehicle.
- `AC_PosControl::NE_init_controller()` puts the output demand into the I
  term and sets the scale to 1 again.

The position target does not move, because GUIDED, CIRCLE and the waypoint
paths write their target again in each loop.

#### A deck that moves

On a deck with 5 m/s a damping over the earth leans the vehicle by 10 degrees
against the movement. So `NE_set_ground_contact()` also gets the velocity of the
ground. It is the velocity of the pad in the last part of a landing on a pad that
moves ([section 3.7](03-7-other-changes.md#a-pad-that-moves)). In all other cases
it is 0, and the result is bit by bit the same as before. A velocity that is not
finite counts as 0.

No target pulls the vehicle to a fixed place on the earth. Before the contact the
position target moves with the pad. `NE_soften_for_landing()` moves it to the
vehicle, and after the landing it starts at the vehicle in each loop.

The deck goes up and down with the amplitude A and the period T. The numbers come
from a calculation with a simple model of the vertical controller, and not from a
flight. Only the numbers with the word "Simulator" come from the simulator. The
demanded descent speed is 0.5 m/s, and the calculation starts 0.5 m above the deck. It
is for a constant demand: with a different speed the times are different. The vehicle
gets this demand in the last part. Before it, from 2 m, a landing with a pad has half
of it.

The test `VortexPrecLandDeckHeave` compares the calculation with the simulator, for
all rows but the row with the period 4 s. It flies only 2 or 3 phases of each row, so
it does not show the largest times.

"At most" is the largest time of the calculation, and not a limit for a flight. In
the row A 1 m, T 7 s the simulator landed later than the calculation in 3 of 3
flights. The landing came 1.4 s to 1.6 s after the touchdown, and the calculation
gave 1.1 s at most for these phases. The cause of this difference is not known. Thus
a landing can come later than the time in the table.

| Deck | Largest speed | Largest acceleration | Touchdown | Landing after the touchdown |
|---|---|---|---|---|
| Flat | 0 | 0 | 1.0 s | 1.6 s |
| A 0.5 m, T 10 s | 0.31 m/s | 0.20 m/s/s | 2.3 s at most | 2.5 s at most |
| A 0.5 m, T 6 s | 0.52 m/s | 0.55 m/s/s | 3.0 s at most | 3.3 s at most |
| A 0.5 m, T 4 s | 0.79 m/s | 1.23 m/s/s | 2.7 s at most | 4.9 s at most |
| A 1 m, T 7 s | 0.90 m/s | 0.81 m/s/s | 4.5 s at most | 5.1 s at most |
| A 1 m, T 6 s | 1.05 m/s | 1.10 m/s/s | 4.2 s at most | Not certain. Calculation: none. Simulator: 4 landings, after 3.7 s to 7.0 s |
| A 1 m, T 5 s | 1.26 m/s | 1.58 m/s/s | 3.7 s at most | Calculation: none. Simulator: none in 27 s and 28 s |

At about 1 m/s or 1 m/s/s the landing is not certain. It can come late or not at all.
With an amplitude of 1 m and a period of 6 s the signs stay true for 1.00 s at most,
and the land detector needs 1 s. So a small error decides. This is no permission: the
limits do not become wider.

- The signs that can fail are the acceleration (1 m/s/s) and the vertical speed
  (1 m/s). They must be true for 1 s with no interruption. The descent demand
  stays, because LAND demands `LAND_SPD_MS` all the time.
- If the signs never stay true for 1 s, the vehicle stays on the deck with the
  motors at the lower limit. After 20 s or more the pilot gets "PrecLand: no
  touchdown, take control".
- A steady speed of the ship gives no acceleration, so 5 m/s changes no sign.
- A deck that goes down faster than the vehicle only makes the touchdown later. In
  the air the motors carry the weight, so they are not at the lower limit. The
  calculation gave no landing in the air.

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

## The demand for a landing

### Why the signs are not sufficient

Before this change, `land_complete` needed only the signs for 1 s, with the
minimum throttle mix. In a strong updraft a vehicle that holds its altitude
can show all of them. The minimum mix comes in two ways:

- **Slow way.** The motors are at the lower limit, and the vehicle climbs
  slowly. The ratio of the vertical controller
  (`AC_PosControl::get_vel_D_control_ratio()`) then decreases.
  `Copter::update_throttle_mix()` gives this ratio to the maximum mix. When it
  is less than 0.0625, the maximum mix is the minimum mix.
- **Fast way.** After a descent the desired speed keeps its sign for many
  seconds. `Copter::update_throttle_mix()` then selects the minimum mix.

A CI log test showed the result in SITL. In 6 of 6 GUIDED flights with "force
flying", the land detector completed a landing in the air 20.2 s to 21.5 s
after the start of the updraft. With no "force flying" it was 5.8 s to 6.4 s in
3 of 6 flights. The other 3 stayed in balance at 1 % throttle, so the motors
were not at the lower limit. GUIDED then went to ground idle, and the vehicle fell when
the updraft stopped. LOITER had no landing in 22 s, but it had one in a hold
of up to 60 s. There the vehicle fell, and the check
"motor output while landed" gave the internal error `flow_of_control`.

Thus the land detector also needs the rules below.

### The rules

`AC_LandingDemand` has the rules, and `Copter::update_land_detector()` calls
it in each loop:

1. A landing needs the signs for 1 s while a real descent is demanded, or not
   later than 3 s after the end of the demand.
2. The class has its own count for this. `land_detector_count` counts the
   signs with no demand, and it gives only `land_complete_maybe`. So a descent
   that starts after a long hold also needs the full 1 s.
3. **Slow landing.** With no demand, the signs must stay true for 10 s, and
   the height must not change by more than 0.5 m in that time. The throttle
   mix is not a condition. This rule does not apply while a payload place
   releases its load. Short absences of one sign do not stop the time: refer
   to [The absences of the lower limit](#the-absences-of-the-lower-limit).
4. **Ground reading.** If the downward rangefinders show the ground, the signs
   for 1 s are sufficient with no demand. The throttle mix is not a condition.
   The rule for the short absences is the same.
   This rule does not apply while a payload place releases its load. Refer to
   [The ground reading of a rangefinder](#the-ground-reading-of-a-rangefinder).
5. **Statement of the mode.** A controller also demands a descent when it comes
   back to a height after an updraft. So the demand counts only if the flight mode
   states in the same loop that it goes down to land: `Copter::descends_to_land()`.
   A mode with no statement lands with rule 3 or rule 4. So a mode that does not
   call the function is safe in the air, and on the ground its motors stop later.
   The statement stays valid until the end of the same descent. A mode change
   ends it. Refer to [The statement of each mode](#the-statement-of-each-mode).
   **Height target.** A position target in GUIDED and a waypoint can be below the
   ground, so they are a statement with a height. It gives no demand for a landing
   after the vehicle was less than 0.3 m from this height. A target that moves by
   more than 0.1 m is a new target.
6. No mode that lands has an exception: LAND, RTL and precision landing can
   hold their altitude.
7. In a mode with no vertical controller (STABILIZE, ACRO, a thrust target in
   GUIDED) the signs are sufficient, as in upstream. A traditional helicopter
   does not change: its checks have a descent demand already.
8. **A landing that does not go down.** A landing on a pad that moves climbs,
   holds or searches when it has no pad (`AC_PrecLand_Lost::stays_up()`). Then
   there are no signs of a contact and of a landing. Each of these steps has a
   time limit.

The relax for the ground contact uses the demand of the controller. It does
not use rule 5.

### The statement of each mode

Call `copter.descends_to_land()` in each loop in which a new mode goes down and can
land there. Do not call it for a mode that holds a height or flies to one. The land
detector uses the statement one time, and it clears it at the end of each loop.

| Part of the code | Statement | Modes |
|---|---|---|
| `Copter::get_pilot_desired_climb_rate_ms()`, the stick below its dead zone | Yes | ALT_HOLD, LOITER, POSHOLD, SPORT, FLOWHOLD, CIRCLE, AUTOTUNE, ZIGZAG with the sticks |
| `Mode::land_run_vertical_control()`, a climb rate below zero | Yes, if the present mode still lands | LAND, the land state of RTL, SMART_RTL and AUTO. Not a wait, a climb or a new try of a precision landing. Not the loop in which a high stick changes the mode |
| `ModeAuto::wp_run()`, `ModeGuided::wp_control_run()` | With the height of the waypoint | AUTO waypoints, the way to a circle or to LOITER_TO_ALT, GUIDED with the waypoint controller |
| `ModeGuided::pos_control_run()`, `posvelaccel_control_run()` | With the height of the target. No height if the target has a descent speed | GUIDED, and the guided parts and scripts of AUTO |
| `ModeGuided::velaccel_control_run()`, `accel_control_run()` | Yes, if the target points down | The same |
| `ModeGuided::angle_control_run()` | Yes, if the climb rate that the controller uses points down. This is after the timeout of the target and after the avoidance | GUIDED and GUIDED_NOGPS |
| `PayloadPlace::run()` | Yes, in the descent and in the ground check of a failed release. Not in the short descent of [a payload place on the ground](#a-payload-place-on-the-ground) | The payload place of AUTO |
| All other parts | No | A completed takeoff, RTL at `RTL_ALT_FINAL_M` and on its way, the hold at an obstacle, SMART_RTL on its path, FOLLOW, AVOID_ADSB, BRAKE, THROW, SYSTEMID, a pause, LOITER, LOITER_TO_ALT, CIRCLE and the attitude item of AUTO, the climb and the holds of a payload place |

A waypoint needs its statement. The waypoint controller moves along its path also when
the vehicle is on the ground. At the end of the path the demand ends, and 3 s later the
relax ends. The horizontal error then gives a lean demand again, and rule 3 cannot
complete its 10 s. The other controllers keep the demand on the ground, so the relax
continues until the slow landing.

ModeAvoidADSB uses the code of ModeGuided, so it clears the statement of this code.

A mode change ends the statement. It does not clear the 3 s of rule 1. If it did, a
mode change directly after a touchdown would delay the landing from 1 s to 10 s.

The class `AC_LandingStatement` keeps the statement, and `AC_LandingSigns` combines the
signs of the land detector. Both are in `libraries/AC_AttitudeControl/AC_LandingSigns.h`.
They are pure functions, so a GTest and its mutants examine them. State: in this tree,
gate pending.

### A payload place on the ground

A payload place can wait on the ground: for the release, for the answer of the board
and for `PLDP_DELAY`. A vehicle that stands cannot move to its position target, so the
horizontal controller must not collect a demand there. The class `AP_Gripper_PlaceGround`
(`libraries/AP_Gripper/AP_Gripper_PlaceGround.h`) has three states:

| State | When | What the vehicle does |
|---|---|---|
| LOOKS | From the touchdown that the thrust shows, for 3 s at most | It continues its descent demand, so that the motors go to their lower limit. A vehicle in the air goes down 0.2 m, and then it holds |
| STANDS | The land detector has its first signs (`land_complete_maybe` or `ground_contact_maybe`) in this time | The land detector removes the lean demand as after a ground contact. The position target stays at the vehicle. The height target is 0.3 m below the vehicle |
| NOT_KNOWN | All other times | The place holds its position and its height |

STANDS ends with a takeoff thrust (more than half of the hover throttle), with a
horizontal speed of more than 0.5 m/s, and at the start of the climb. The vertical
controller then starts again at the height of the vehicle. The descent demand of LOOKS is
no statement, so it cannot complete a landing.

A load on a line gives no signs of the land detector: the motors hold the weight of the
vehicle. So the state is NOT_KNOWN there, and the place holds its position. State: in this
tree, gate pending.

### Why the numbers are the same for each airframe

| Number | Reason |
|---|---|
| 0.05 m/s | A value of the shaped path, not of the vehicle. It is half of 0.1 m/s, which is the lowest value of `WP_SPD_DN` and the lowest speed of precision landing. A pilot or a companion can demand less. Then rule 3 applies |
| 3 s | The sum of the times of the land detector: 0.2 s for the contact, 1.5 s for the relax and 1 s for the landing. A vehicle with a soft tune can need more time to put its motors at the lower limit. Then rule 3 applies, and the landing comes later |
| 10 s and 0.5 m | At zero throttle the steady vertical speed is the updraft less the speed at which the drag is equal to the weight. This is true for each mass and size. The two numbers permit 0.05 m/s, so the updraft must stay that near to this speed for 10 s. On the ground, a larger error of the height estimate only starts the time again |
| 0.3 m and 0.1 m | The height controller has an I term, so a vehicle that holds a height comes near it. 0.1 m separates a new target from the same target |

### The absences of the lower limit

On the ground the vertical controller moves the throttle to zero.
`AP_MotorsMatrix::output_armed_stabilizing()` sets `limit.throttle_lower` only
while the filtered throttle is exactly zero. The accelerometers have noise, so the
P term of the acceleration controller sometimes gives a throttle a little above
zero (0.000 in the log of SITL). The limit is then off for one loop or some loops. In
this time the I term can grow again, and it moves the throttle down by
approximately 0.0005 in each loop. So the absences become rare, but they do not stop.

The first form of this rule, in development, did not accept absences. One SITL log
of it has 7 absences between 2.8 s and 15.1 s after the contact. Each one started
the 10 s again, and there was no landing in 23.6 s. In the model
the slow landing had these times (50 % and 99 % of the touchdowns):

| Noise of the filtered acceleration | Each absence starts the time again | The present rule |
|---|---|---|
| 0.02 m/s/s | 13 s and 26 s | 10 s and 10 s |
| 0.1 m/s/s | 20 s and 39 s | 10 s and 10 s |
| 0.3 m/s/s | 36 s and more than 60 s | 10 s and 12 s |
| 0.6 m/s/s | more than 60 s | 12 s and 20 s |

The noise of the barometer acts on rule 3 also: the height must change by less than
0.5 m in 10 s, and a height estimate that moves away from the target moves the throttle. The
model of the height filter (EKF3 with its default noise values, white noise of the
barometer, 1500 touchdowns, a noise of the filtered acceleration of 0.3 m/s/s) gives:

| Noise of the barometer (standard deviation) | Landing, 50 % and 99 % | More than 20 s |
|---|---|---|
| 0.14 m (1.7 Pa) | 11 s and 13 s | 0.1 % |
| 0.29 m (3.5 Pa) | 11 s and 20 s | 0.9 % |

With 0.5 m the 99 % value is 24 s (200 touchdowns), and with 1 m many landings do not come in
30 s. Usual sensors have 0.2 Pa to 3.2 Pa, which is 0.02 m to 0.27 m. A landing
that needs more time is still a landing: the pilot can hold the stick down.

The present rule accepts an absence of 50 ms at most, and 5 % of the landing time
in total (0.5 s of 10 s, 0.05 s of 1 s). After a longer absence, or with more
absences, the full time starts again. Only this sign has the rule: each other sign
stops the time in one loop. The landing completes only in a loop with all signs.

Two other rules were not selected:

- **A small throttle as the sign.** A vehicle that holds its height in an
  updraft with a throttle of 0.5 % would have all signs. The range of the updraft
  that gives a landing in the air grows from 0.05 m/s to more than 0.1 m/s, and
  with 1 % to 0.25 m/s. With the present rule it is 0.0525 m/s.
- **A count that goes down.** 50 loops down for each loop of absence keep the
  range at 0.052 m/s, but the slow landing needs 16 s to 20 s with a noise of
  0.3 m/s/s, and a takeoff clears the count only after 0.2 s.

The landing with a demand (rule 1) accepts no absence, as in upstream. The demand
increases the error of the controller all the time. So in the model the
absences end by themselves: with 0.5 m/s the landing needs 1.62 s to 1.68 s for
a noise up to 0.3 m/s/s. The SITL logs give 1.6 s to 1.7 s.

The rules need no rangefinder. A healthy rangefinder stays one of the signs
(less than 2 m), as in upstream.

### The ground reading of a rangefinder

`AC_GroundReading` has the rules. `Copter::update_ground_reading()` gives it each
downward sensor. A sensor shows the ground when all of these are true:

- Its reading is valid (status Good, as for a healthy rangefinder).
- The reading is not more than its ground value plus 0.25 m. The ground value
  is the lower one of `RNGFND1_GNDCLR` (of this sensor) and the last reading
  before the takeoff.
- Before the takeoff, its reading agreed with `RNGFND1_GNDCLR`: not more than
  0.25 m higher.
- In this flight it showed more than 0.5 m above this limit, for 1 s with no
  interruption.
- After that, its reading had no step down of more than 0.5 m. After a step it
  must show the height again.

Each downward sensor with a valid reading must show the ground. A sensor above
its range (OutOfRangeHigh) prevents the detection.

The 0.25 m are 0.1 m for the noise and the resolution of usual sensors, and
0.15 m for an uneven ground. A false detection is then a fall of not more than
0.25 m above the usual reading.

**A reading below the range of the sensor (OutOfRangeLow) is not used.** On
many sensors it is the ground. But some drivers also give 0 m when they get no
echo at a large height, or with a cable fault. That could give a landing at
a large height. So the ground reading of the aircraft must be in the range of the
sensor (`RNGFND1_MIN` less than the reading on the ground). If it is not, the
10 s of the slow landing apply.

These settings are safe, but they give only the slow landing: a
`RNGFND1_GNDCLR` that is too low (the default is 0.1 m), a takeoff from a high
frame, a flight that stays below the height above, and a sensor with no data.
A `RNGFND1_GNDCLR` that is too high does not increase the limit.

A danger stays: a sensor that shows a correct height first, and whose reading then
decreases slowly to a constant low value, for example because of dirt that
collects in the flight. A landing in the air also needs an updraft that keeps the motors at the
lower limit at that time.

### A failsafe finishes a landing

Owner ruling of 2026-12-25: if the vehicle was in a descent to land and it has the first
signs of the ground, a failsafe continues the landing and does not climb. In the air
nothing changes. `AC_LandingFailsafe` (`libraries/AC_AttitudeControl/AC_LandingFailsafe.h`)
has the rules. State: in this tree, gate pending.

- **Which failures.** Radio, station, battery (each stage), dead reckoning, terrain data and
  a fence breach. Only an action that starts a return waits: RTL, SMART_RTL and the
  landing sequence of a mission. LAND, BRAKE and the termination do not climb, so they come at once.
- **A lost position.** The EKF failsafe with `FS_EKF_ACTION` 2 selects LAND at once in this
  state, with the text "No position: the landing continues here", and not ALT_HOLD. After ALT_HOLD a return can come
  ([section 3.7](03-7-other-changes.md#a-lost-position-in-a-flight-copter)), and it climbs.
- **The start.** The first signs (`land_complete_maybe`, `ground_contact_maybe` or a payload
  place that stands) came while the flight mode stated a landing, or not later than 3 s
  after it. The signs then continued. So a hold in an updraft does not start the wait.
- **The wait.** The station gets the text "Failsafe: landing first".
  `AC_PosControl::D_set_ground_descent_ms()` demands `LAND_SPD_MS` in each mode, and the
  lean demand is relaxed. This demand is no statement, so it gives no faster landing in
  the air. In a payload place the slow landing is permitted in the wait.
- **The landing is complete.** The vehicle selects LAND, and LAND disarms it. It does not
  select SMART_RTL: this mode takes off from the ground.
- **The end with the action.** The signs are away for more than 0.5 s, the pilot demands a
  climb with the stick, the horizontal speed is above 0.5 m/s for more than 0.5 s, or 13 s are over.
- **The end with no action.** The failure ended, or a person selected a mode. A mode of the
  companion does not end the wait.

The descent demand is necessary. In a model of the vertical controller with the noise of
the accelerometers, no landing came in 25 s with no demand (72 of 72 runs). With a demand of
0.3 m/s or 0.5 m/s it came after 10.0 s in each run (144 runs). The 13 s are the 10 s of the
slow landing, and 3 s for a mode that still demands a descent at the start.

The largest horizontal way of a vehicle in the air is approximately 7 m (0.5 m/s in 13 s, and 0.5 s to see
the movement). With dead reckoning the speed is not known, so only the signs end the wait.
A vehicle that goes down with the demanded speed has its motors above their lower limit, and
the wait ends after 0.5 s.

A traditional helicopter and a mode with no vertical controller have no wait.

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

The demand for a landing adds:

- bit 12, LANDING_PERMITTED: the demand permits a landing;
- bit 13, SLOW_LANDING: the 10 s of the slow landing run;
- bit 14, GROUND_READING: the downward rangefinders show the ground;
- bit 15, PLACE_STANDS: a payload place stands on the ground (in this tree, gate
  pending);
- the field `HChg` (m): the change of height since the start of the landing
  time, up is positive. Its last value stays in the record of the landing.

`HChg` gives the numbers for a later rule: refer to the first limit below.

## Tests

| Test | What it proves |
|---|---|
| `VortexLandDetectorGroundWindup` | A fast touchdown while the vehicle moves (`PILOT_SPD_DN` 3, `LOIT_ANG_MAX` 25, no rangefinder, as on Ranger before the interim rule), then LOITER, POSHOLD or LAND. The vehicle disarms by itself within 15 s, with no crash-check disarm. Two stop ways: the stick disarm after the landing is detected (`DISARM_DELAY` 0, `ARMING_RUDDER` 2), and the signed station's forced disarm right after the touchdown |
| `VortexLandDetectorNoFalseGroundContact` | In the air with the motors near the lower limit (an updraft while the vehicle holds, an updraft with wind while the pilot demands the full descent, a full-rate descent with a full forward lean, a hard brake near the ground) the land detector stays in the air. The onboard log has no GROUND_CONTACT_MAYBE above 2 m. In the updraft descent the horizontal drift must stay at 5 m or less |

| `VortexLandDetectorAllPositionModes` | F-20: a touchdown while the horizontal target moves away, in GUIDED (a velocity target, a position target below the ground), CIRCLE, RTL (the pilot moves the landing point) and AUTO (a waypoint below the ground). The land detector detects the landing and the vehicle disarms |
| `VortexLandDetectorUpdraftHold` | F-20: no GROUND_CONTACT_MAYBE above 2 m while the vehicle holds its altitude in an updraft that puts the motors at the lower limit: LOITER and GUIDED directly after a descent, and LAND in its pause. The log must show that the other signs were true in each of these modes |
| `VortexLandDetectorUpdraftLong` | Holds of 60 s in an updraft (40 s in RTL), each directly after a descent: GUIDED with and without "force flying", a GUIDED position target, LOITER, BRAKE, AUTO and RTL. The vehicle stays in flight, it does not hit the ground after the updraft, and the log has no landing above 2 m. A descent at the end of the updraft gives no landing in the air. The log must show the landing signs for 2 s or more in the two holds with a GUIDED velocity target and "force flying". For the other holds the test prints this time. These holds prove rule 2 and rule 3, not rule 5: one updraft gives no demanded descent. The climb is above the range of the slow landing (refer to "Limits") |
| `VortexLandDetectorSecondUpdraft` | Rule 5, one flight for each part: GUIDED directly after the takeoff, a GUIDED position target, a position target with a speed of zero, RTL at `RTL_ALT_FINAL_M`, and FOLLOW. An updraft lifts the vehicle 6 m, it goes down in a weaker updraft, and a second updraft stops it for 25 s with the motors at the lower limit. The vehicle stays in flight and comes back to its height. The log must show all signs together with the demanded descent for 2 s or more, or the test gives "test error" |
| `VortexLandDetectorUsualLanding` | The opposite: LAND, RTL, a LAND item and a waypoint below the ground in AUTO, a velocity target and a position target below the ground in GUIDED, and the stick down in LOITER and ALT_HOLD. Each landing comes less than 5 s after the touchdown, with a demand |
| `VortexLandDetectorEndOfDemand` | A touchdown in LOITER with the stick down gives a landing in 10 s. Then touchdowns at which the demand ends: LOITER with the stick at the centre after the touchdown, a GUIDED position target 1 m below the ground, and a GUIDED descent of 0.04 m/s, which must give a slow landing. The vehicle flies all without and with a rangefinder. With the rangefinder the last LDET record before the landing must have the ground reading. The test prints the heights, the throttle and the LDET flags of each touchdown |
| `VortexLandDetectorConstantRangefinder` | A rangefinder that always shows 0 m gives no landing in a hold of 60 s in an updraft. The log must show the landing signs, and no ground reading. A hold in the updraft that starts at 1.5 m with a correct rangefinder gives no ground reading. The test does not examine the landing signs of this hold. The LAND after it has the ground reading |
| `VortexLandDetectorGroundHeight` | A GUIDED position target 2 m below home lands the vehicle on higher ground. Above lower ground the vehicle holds such a target for 20 s. There is no updraft, so the motors are not at the lower limit, and this part does not prove rule 5. A velocity target then lands it |
| `VortexGuidedLandHold` | F-20: the vehicle stays armed for `GUID_LAND_HOLD` after a touchdown in GUIDED. A climb target does not lift it, a takeoff command does. It disarms at the end of the time with the stick at the centre. A mode change and a disarm command end the hold. With 0, `DISARM_DELAY` applies |

The next tests are in `Tools/autotest/vortex_landing_tests.py` (group `tests1l`). State: in
this tree, gate pending.

| Test | What it proves |
|---|---|
| `VortexLandDetectorSecondUpdraftModes` | Rule 5 in SMART_RTL at `RTL_ALT_FINAL_M` and in LOITER_TO_ALT: as in `VortexLandDetectorSecondUpdraft`. In CIRCLE and in GUIDED after the timeout of an attitude target the controller demands no descent. There the log must show the other signs for 2 s or more |
| `VortexLandDetectorRangefinderFault` | LAND with a wrong rangefinder below 1.5 m. A reading above the range and a constant 1.5 m: the landing comes less than 5 s after the touchdown, with a demand and with no ground reading. A constant 3 m: no landing. The motors stay at the lower limit for 15 s, the vehicle stays at its place, and the forced disarm stops it |
| `VortexPayloadPlaceGroundDrift` | The position estimate moves 0.5 m while a payload place waits on the ground. The lean demand is 5 degrees or less in the 2 s before the lift-off. |

The first flight counts. A test with an updraft flies one more time only if the simulated
updraft did not give the signs of a landing, and each check of the vehicle was good
(`UpdraftMissed`). The test prints "SECOND FLIGHT" then.

| Test of a failsafe | What it proves |
|---|---|
| `VortexFaultLandingFirst` | A lost radio, a lost station, a fence breach and a lost position after a touchdown in LOITER, a low battery after a touchdown in GUIDED and in the wait of a payload place. The landing is complete in 13 s, the true height does not change by more than 0.2 m, and there is no RTL |
| `VortexFaultLandingFirstInAir` | The control: in a hold in an updraft, with the signs of the ground, a low battery starts RTL at once |

No flight shows the end of the wait in the air. The simulator can give the signs in a descent
only with a landing in the air: refer to [Limits](#limits). The GTest has each end.

The simulator cannot show a vehicle that stands on a slope. `libraries/SITL/SIM_Aircraft.cpp`
sets the roll and the pitch to zero on the ground. The terrain can change the height
of the ground, but not the angle of the vehicle. So no test proves a touchdown on a slope
of 5 to 10 degrees. The GTest `test_landing_signs.cpp` has the limits of the angles.

The test `VortexPrecLandPlaceReturnUpdraft` proves the rule of the height target on
the way back of a payload place. It is in `Tools/autotest/vortex_precland_tests.py`
([section 4.2](04-tests.md)). The gripper of the simulator holds a load of
1 kg there, and the vehicle has 3 kg. So an updraft that lifts the vehicle with no load
(16 m/s to 18 m/s) does not lift it with the load: in 8 of 8 runs it held 15.0 m, with
no landing signs. In a calculation with the numbers of the simulator the loaded vehicle
needs 18.6 m/s.

One updraft alone does not prove the rule: without the protection of the way back
the test was green in 6 of 6 runs, with 30 s of
landing signs. While the motors are at the lower limit, `update_pos_vel_accel()` does not
move the desired height down, and `update_vel_accel()` does not increase the desired
speed down. So the controller demands no descent, and the climb of 0.3 m/s starts the
time of the landing with no demand again each 1.7 s.

The danger is a second updraft. The first one lifts the vehicle more than 1.6 m (the largest
error for a target below the vehicle with `WP_SPD_DN` 1.5 and `WP_ACC_Z` 1), then a weaker updraft lets it go down.
The throttle is above zero there, and the desired speed goes to 1.5 m/s down. The second updraft
stops the vehicle with the motors at the lower limit. The desired speed stays, and it also selects
the minimum mix. So all conditions of the landing with a demand are there, for the full
time of the updraft. In a model of the controller and of the simulator the vehicle then
lands 16 m to 23 m above the ground if we remove the rule, and never with it. The test flies this
sequence (`vortex_second_updraft()`), and it prints the time of each condition. It fails with
"test error" if all signs and the demanded descent were not there for 2 s.

`VortexLandDetectorSecondUpdraft` flies the same sequence with no load. The updrafts are
18 m/s, 8 m/s and 14 m/s to 18 m/s. In the model the vehicle holds 50 m. If we remove the rule, it lands at
52 m to 64 m in 54 of 54 variants. With the rule it does not land, and the condition stays for 16 s or more. The
variants change the thrust at zero throttle, the updrafts and the delay of a parameter. The test holds 30 m or
20 m: the height has no effect in the model.

`VortexLandDetectorEndOfDemand` and `VortexLandDetectorConstantRangefinder` set `SIM_TERRAIN` to 0,
and they examine the reading on the ground before the takeoff
([section 7.24](07-debug-lessons.md)).

All tests of the table are Copter tests in `Tools/autotest/arducopter.py`. The six tests of the
demand for a landing (UpdraftLong, SecondUpdraft, UsualLanding, EndOfDemand, ConstantRangefinder, GroundHeight) are in the group
`tests1d`, which had the shortest run time. The others are in the group
`tests2b`. All set the EXTENDED_SYS_STATE rate first
([chapter 7](07-debug-lessons.md)).

The drag of the SITL quad equals its weight in an updraft of approximately
17 m/s (`libraries/SITL/SIM_Frame.cpp`: 45 degrees at 15.08 m/s with
momentum drag, and no momentum drag at zero thrust). A weaker updraft does
not put the motors at the lower limit. So `VortexLandDetectorUpdraftHold`
measures the climb rate at zero throttle and calculates the wind from it. Then
it measures the climb in this wind and accepts 0.6 m/s to 0.8 m/s. Near
0.5 m/s the vehicle can also hold its altitude with 1 % throttle.

`b616fe8620` failed on the code before the fix with "Failed to DISARM within
15.000000s" (`f1ce89340a`).

The GTests in `libraries/AC_AttitudeControl/tests/test_landing_demand.cpp`
prove the numbers and the rules of `AC_LandingDemand`, and `test_ground_reading.cpp`
those of `AC_GroundReading`. The mutants with `landing-` and `ground-reading-` in
their id change one rule each. `test_landing_signs.cpp` proves `AC_LandingSigns` and
`AC_LandingStatement` (mutants with `signs-` and `statement-`).
`test_gripper_place_ground.cpp` proves `AP_Gripper_PlaceGround` (mutants with
`place-ground-`). `test_landing_failsafe.cpp` proves `AC_LandingFailsafe` (mutants with
`landing-failsafe-`). No GTest compiles `land_detector.cpp`: only the SITL tests prove that
code.

## The log analysis script

`Tools/scripts/vortex_land_detector_windup.py` reads a `.BIN` log around an
impact. It prints LDET, ATT, PSCN and PSCE, PIDN and PIDE, CTUN, and the
events, then a summary of the lean demand and its cause. The option
`--descent-window` prints the mixer data of the descent before the impact
(`95079bcd35`).

## Limits

- **A descent demand in the updraft can still give a landing.** LAND, the descent
  of RTL, a payload descent, a pilot with the stick down, or a companion with a
  descent target: if the updraft holds the vehicle with the motors at the
  lower limit for 1 s, the land detector completes a landing in the air. A
  design model gives this for updrafts of 15.4 m/s to 17.2 m/s with the SITL
  quad. A longer time with a limit of the height change would decrease this
  range. It needs numbers of real landings first: read `HChg` in the logs.
- A target of GUIDED or a waypoint that the vehicle did not reach has the same limit.
  A companion that moves its target by more than 0.1 m while an updraft holds the vehicle
  above it gives a new target, and so a demand.
- FOLLOW, RTL at its final height, LOITER_TO_ALT and the attitude item of AUTO have no
  statement. If they come to the ground, the landing needs the 10 s of the slow
  landing, or a ground reading.
- **A healthy rangefinder that shows 2 m or more stops each landing.** This is a rule of
  ArduPilot, and it did not change. If such a sensor is wrong on the ground, the
  land detector completes no landing. The vehicle stays armed with the motors at the lower
  limit, and only the forced disarm of the station or the emergency stop stops them. The
  vehicle also has no first signs of the ground. So a failsafe does not wait there, and a
  return climbs at once.
  `VortexLandDetectorRangefinderFault` shows this state.
- A slow landing in the air is possible if the updraft holds the vehicle at
  zero throttle in 0.5 m for 10 s. In the model this is a range of
  approximately 0.1 m/s. The rule for the absences makes it 0.0025 m/s larger.
- After a landing in the air, LAND disarms the vehicle, and GUIDED goes to
  ground idle. LOITER with the stick at the centre keeps the motors at full
  range. When the motor output is then more than half of the hover throttle,
  `Copter::update_land_detector()` clears the landing and reports an internal
  error. This check is also active on the ground, as before: a person who tilts
  an armed vehicle in LOITER can get motor power. Disarm the vehicle first.
- `land_complete_maybe` can now stay true during a long hold in an updraft. LOITER,
  BRAKE and POSHOLD then soften their position target, so the vehicle can drift
  with a horizontal wind. A payload place that descends releases its load on
  `land_complete_maybe`, also in the air. This did not change.
- With no demand at the touchdown, the vehicle stays armed for 10 s or more
  before the land detector completes the landing. In the SITL logs with the
  stick at the centre 0.5 s after the contact, the lower limit has its
  last frequent absences 2.5 s after the contact. So the landing comes after
  approximately 13 s, or earlier if the demand of the first seconds is
  sufficient. With the stick down it is 1.4 s to 1.6 s, with and without the
  rule. So the pilot must hold the stick down. With a ground reading the
  landing needs approximately 4 s.
- A vehicle with a larger noise needs more time. In the model with a noise of
  the filtered acceleration of 0.6 m/s/s, the slow landing comes after 11 s
  (50 %) to 20 s (99 %). With 1 m/s/s, or with 0.3 m/s/s and a target only
  0.1 m below the vehicle, it can stay away. The pilot then holds the stick
  down, or disarms.
- The relax can act in the air when an updraft is as strong as the
  demanded descent. `VortexLandDetectorNoFalseGroundContact` bounds the
  drift in one such case, and the velocity damping limits it.
- The signs of the upstream land detector do not change. They can be true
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
