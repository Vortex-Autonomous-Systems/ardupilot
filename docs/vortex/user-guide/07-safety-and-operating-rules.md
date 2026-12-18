# 7. Safety and operating rules

[Contents](README.md) | Previous: [6. Payload, gripper and Plane guided segments](06-payload-and-plane-guided.md) |
Next: [8. Logs and troubleshooting](08-logs-and-troubleshooting.md)

This chapter gives the safety facts and the owner rules that apply to the
fleet firmware on SENTINEL and Ranger. Each fact comes from the code, from
the commit messages or from the owner decisions in the project records.

## Priority of control

1. The pilot's RC transmitter. The physical sticks and switches always have
   priority. They also skip the cloud arming lock.
2. The ground station, over signed MAVLink.
3. The companion computer. It is never RC input.

[Chapter 5](05-companion-control.md#how-the-pilot-gets-control) tells the
pilot how to get control from the companion.

## The emergency stop

### Ranger

Ranger has no RC switch for the motor emergency stop and no RC switch for
disarm (owner decision, S-59 policy "none"). The reason: on the earlier
setup, one tap of such a button dropped the aircraft.

- On the ground, the emergency stop is the stick disarm. Refer to
  [Stick disarm](#stick-disarm).
- In flight, the forced disarm from the signed ground station stops the
  motors.

### SENTINEL

The SENTINEL parameter file sets no RC switch for the motor emergency stop
and no RC switch for disarm. Its buttons select Brake, Smart RTL, Land and
the lights. The setup records do not name an S-59 policy for SENTINEL.

### The forced disarm from the ground station

WARNING: A forced disarm in flight stops all motors at once. The aircraft
falls. Use it only when a crash is the smaller risk.

The forced disarm is the command `MAV_CMD_COMPONENT_ARM_DISARM` with param1
0 and param2 21196. It disarms also when the autopilot thinks that the
aircraft flies.

- The signed ground station and USB can send it.
- A restricted link cannot send it. The companion's forced disarm gets
  DENIED.
- The autotest `VortexAirframeParameters` tests it for the policy "none".

## Stick disarm

The stick disarm is an upstream ArduPilot function. All these conditions
must be true:

| Condition | Detail |
|---|---|
| `ARMING_RUDDER` is 2 | If not, the autopilot sends `Disarm: rudder disarm disabled` |
| Throttle stick fully down | The throttle input must be zero |
| Yaw stick fully left | For 3 seconds |
| Landing detected | Necessary in each mode without manual throttle, for example LOITER, POSHOLD, ALT_HOLD, AUTO, GUIDED, RTL, LAND and BRAKE |

In a mode with manual throttle (STABILIZE, ACRO), the stick disarm does not
need a detected landing. Neither SENTINEL nor Ranger has such a mode on its
mode switch.

Thus, on SENTINEL and Ranger, the stick disarm operates only after the
autopilot detects the landing. In flight, it does nothing.

Two other disarm methods also need a detected landing:

- A normal (not forced) disarm from the ground station.
- The automatic disarm after `DISARM_DELAY` seconds (default 10) on the
  ground with the throttle low.

## The land detector after a fast touchdown (F-16)

Upstream ArduPilot 4.7.3 has a problem in the land detector. This build has
the Vortex fix (item F-16).

### The upstream problem

After a fast descent to a touchdown in LOITER, the aircraft can sit level on
the ground with a large lean demand. The commit messages give the cause:

- On the ground, the aircraft cannot move. A position error, for example
  after a bounce, makes the horizontal controller demand a lean of up to
  approximately 30 degrees.
- The land detector needs a lean demand below 15 degrees. Thus the
  autopilot does not detect the landing.
- The modes reduce the demand only after a possible landing is detected.
  Thus the demand stays.
- A change to LAND does not clear it. LAND keeps the same controller state.
- The crash check does not operate, because the real lean of the aircraft
  stays below 15 degrees.

The result in upstream code: the aircraft stays armed on the ground, and
the motors turn. Only a forced disarm stops the motors. A simulated run with
SENTINEL parameters showed this problem. A test on the standard simulator
model also showed it.

### What this build does

The autopilot also monitors signs of ground contact that do not use the
lean demand. All these signs must be true for 0.2 seconds:

- The motors are at their lower limit.
- The acceleration is 1 m/s/s or less.
- The vertical speed is less than 1 m/s.
- The rangefinder check and the weight-on-wheels check pass, as for the
  land detector.
- The pilot or the mode demands a descent, or the mode lands the aircraft.

Then these modes relax the horizontal controller: LOITER, POSHOLD, BRAKE,
ZIGZAG, SYSTEMID, LAND, RTL and AUTO (landing and payload place). The
controller moves its position target to the aircraft, and its lean demand
decays. Then the normal land detector checks detect the landing.

### What the pilot sees after a fast touchdown

- The autopilot detects the landing. The test code estimates that the relax
  takes approximately 1.5 seconds, and that the land detector then needs
  1 second.
- The automatic disarm operates after `DISARM_DELAY` seconds.
- The stick disarm operates after the autopilot detects the landing.
- The disarm comes from the land detector, not from the crash check.
- The onboard log shows the ground contact in the `LDET` message. Refer to
  [chapter 8](08-logs-and-troubleshooting.md#vortex-log-messages).

The autotest `VortexLandDetectorGroundWindup` flies this touchdown in LOITER,
POSHOLD and LAND. The autotest `VortexLandDetectorNoFalseGroundContact`
flies cases in the air with the motors near their lower limit. In these
cases, the land detector must not detect a landing.

### Limits that stay

- In flight, the stick disarm does nothing. On SENTINEL and Ranger in
  flight, only the forced disarm from the signed ground station stops the
  motors. Refer to
  [The forced disarm from the ground station](#the-forced-disarm-from-the-ground-station).
- GUIDED does not relax the horizontal controller. GUIDED sets its position
  target from the external command in each loop. After a touchdown in
  GUIDED, the companion or the station must select LAND, or the station must
  send the forced disarm.
- A lean demand that starts in the air can make a real aircraft tip at
  touchdown. The fix does not change this. The simulator cannot show a tip.
- The simulator results are for a generic quad only (owner decision S-77).
  The records show that no aircraft flies this build.
- Item F-20 continues this work in a later build (owner ruling S-82). Refer
  to [Rules for later builds](#rules-for-later-builds).

### Interim rule (owner, 2026-12-09)

The owner ordered a lower descent speed until the fix is in a release:

- `PILOT_SPD_DN` is 1.5 m/s on Ranger (it was 3 m/s).
- SENTINEL has `PILOT_SPD_DN` 1.5 m/s. In profiles.lua, the Sport profile
  descent is 1.5 m/s (it was 2.5 m/s).

This build does not change these values. The parameter files set them. Do
not change these values without the approval of the owner.

### What the pilot does

For a safe touchdown, do these steps:

1. Descend slowly near the ground.
2. Stop the horizontal movement before the touchdown.

WARNING: Do not go near the aircraft while its motors turn. The aircraft is
armed.

If the aircraft does not disarm after a touchdown, do these steps:

1. Keep the throttle stick fully down.
2. Try the stick disarm one time. If the motors do not stop, the autopilot
   did not detect the landing.
3. Tell the ground station operator.
4. The operator sends the forced disarm from the signed ground station.
5. Make sure that the motors stop and that the ground station shows
   DISARMED.
6. Keep the log of the flight. Give it to the firmware team.

## The fence floor rule

The owner rules that the Cube fence floor is never used (S-75). The floor is
the minimum altitude fence: `FENCE_ALT_MIN` with `FENCE_TYPE` bit 3. The
owner decision is "rules only, no code": the stock fence code stays, and
flight rules prevent the hazard.

### Why the floor is not used

These facts come from the fence code of the fork:

- The autopilot enables the floor when the aircraft climbs to
  `FENCE_MARGIN` above it. It then sends `Min Alt fence enabled (auto enable)`.
- It disables the floor only in a landing mode, when the landing is detected
  or when the aircraft is disarmed.
- Thus a manual descent below the floor is a fence breach.
- With `FENCE_ACTION` Brake (4), the breach selects BRAKE in LOITER,
  ALT_HOLD or POSHOLD. The aircraft then stops its descent.
- In STABILIZE or ACRO with the throttle at zero, the breach disarms the
  aircraft at once, also in the air.

### The rules

- Do not set `FENCE_TYPE` bit 3. Do not use `FENCE_ALT_MIN`.
- Neither sentinel-cube.parm nor ranger-cube.parm sets them.
- By owner rule, the cloud, the ground station and the companion software
  never set them.
- If a floor is set by mistake, land with LAND or RTL. The fence code treats
  LAND, and RTL in its landing stage, as a landing.

In this build, the companion cannot write the fence or a fence parameter
(item F-11, owner decision D-97). Thus the companion cannot set a floor.

CAUTION: A build without item F-11, for example fleet commit 810072ac39,
lets the companion add fence types on the ground (the D-49 right), also
bit 3. Before each flight, make sure that `FENCE_TYPE` bit 3 is clear.

## Failsafes of the aircraft

The failsafes are upstream functions. The parameter files of the aircraft
set them as follows.

CAUTION: Earlier versions of this book said that `FS_OPTIONS` 16 continues
a landing after a failsafe. That was not correct. In this firmware, the
value 16 is bit 4: continue in pilot-controlled modes after a ground
station failsafe. The option "continue if landing on any failsafe" is bit 3
(value 8), and the files do not set it. Thus do not rely on a continued
landing after an RC loss. Item F-25 corrects the files in the drone-setup
repository (owner ruling S-94). This table shows the files before those
corrections.

| Event | SENTINEL | Ranger |
|---|---|---|
| RC link lost | RTL (lands if there is no GPS) | RTL |
| Already in a landing | Not set to continue (`FS_OPTIONS` 16, refer to the caution) | Not set to continue (`FS_OPTIONS` 16, refer to the caution) |
| Battery low | RTL when 3900 mAh (10 %) remain, voltage backstop 19.2 V | RTL at 20.0 V |
| Battery critical | Land when 1950 mAh (5 %) remain, voltage backstop 18.6 V | Land at 19.0 V |
| Position estimate lost | ALT_HOLD, the pilot flies the aircraft | ALT_HOLD, the pilot flies the aircraft |
| GPS lost, dead reckoning | SMART_RTL, else Land | SMART_RTL, else Land |
| Ground station link lost | Nothing (RC is the primary link) | Nothing (RC is the primary link) |
| Minimum battery voltage to arm | 24.0 V | 22.44 V |
| Fence | Off | Off |

On SENTINEL, button B2 (CH10) selects the maximum endurance mode of
endurance.lua. Then the 10 % RTL only gives a warning. The 5 % Land stays.

For the companion, `DDS_LOSS_ACT` gives the action when its heartbeat stops.
Refer to [chapter 5](05-companion-control.md#the-watchdog).

## What the Vortex functions never stop

- The cloud arming lock acts only on arming. It does not change disarm, the
  motor emergency stop, flight termination, failsafes, the fence or mode
  changes.
- The companion can never send RC input. The RC-loss failsafe always sees
  the real receiver.
- The build identity hash never runs in flight.
- The signing exemption check acts only on arming.

## Rules for later builds

The owner gave more operating rules on 2026-12-18 and 2026-12-19, after an
audit of the fleet firmware. They are target rules for later builds.

WARNING: This build does not have these rules. Do not rely on them in a
flight with this build. The rules of the other sections of this chapter
apply.

| Ruling | Rule for a later build |
|---|---|
| S-80 | The same authority rules apply on the two links of the companion, DDS and MAVLink |
| S-81 | A companion that fails is not trusted until the aircraft disarms. The events are: a loss of its heartbeat or its link, a failsafe action of the aircraft, a crash check or parachute event, and bad data again and again (10 refusals in 5 seconds). A mode change by the pilot does not start this lock. A stopped setpoint stream is normal |
| S-82 | The land detector fix of item F-16 applies in every position mode. In GUIDED, the aircraft holds on the ground for a limited time that a parameter sets for each airframe (default off). A takeoff command lifts the aircraft again |
| S-88 | The companion can arm (with all checks and the cloud lock, never forced), disarm when landed, take off when armed and landed, land, return, hold, select GUIDED and send each setpoint type. It can select no other mode |
| S-89 | A restricted source reads every parameter and writes none |
| S-90 | The aircraft does not arm when companion control is on and no RC cut-off channel is set. A protected option declares an airframe with no RC |
| S-91 | A payload "place" with no confirmed release after 5 seconds gives a warning, a climb, a mission stop and a hold |
| S-93 | The aircraft does not arm while a mode-change button is high |
| S-100 | The signed station can open a maintenance window for the companion link. It applies only while the aircraft is disarmed. It ends at an arm, a reboot or a time limit |
| S-101 | The gripper command of the companion is refused while the RC cut-off is on or the S-81 lock is set |
| S-102 | An altitude floor for companion targets, default 2 m above home |
| S-103 | After a crash disarm or a parachute event, the companion cannot arm. The lock ends when a person arms the next flight, or at a reboot |
| S-104 | A MAVLink authority protocol in addition to DDS, for an airframe with no DDS. It is a later item with its own gate. No airframe uses it yet. Before it, the MAVLink link of the companion accepts no flight command and no setpoint (step 2) |
| S-105 | The cut-off pre-arm check of S-90 applies to each arm method, the forced arm of the station included |
| S-106 | Each Plane companion segment has a time limit. The companion can end its own segment early, only to the next mission item |

[Chapter 10](10-limits-and-pending-changes.md) gives the items and the
steps that bring these rules.

## Before each flight

Do these checks before each flight, in addition to the normal ArduPilot
checks:

1. Make sure that the build identity is the admitted build. Refer to
   [chapter 2](02-versions-and-build-identity.md#how-to-identify-the-build-on-an-aircraft).
2. Make sure that no `PreArm:` message stays.
3. Make sure that `FENCE_TYPE` bit 3 is clear.
4. On SENTINEL, make sure that the channels of the Pause, H and L1 buttons
   are low (CH13, CH6 and CH11). Push a button one time if its channel is
   high.
5. On SENTINEL, make sure that the companion cut-off switch operates.
6. On Ranger, make sure that the LEDs of buttons A to D are off.
7. On Ranger, put the SA switch up (LOITER) for take-off.
8. On Ranger, put the SC switch at the LATCH end.
