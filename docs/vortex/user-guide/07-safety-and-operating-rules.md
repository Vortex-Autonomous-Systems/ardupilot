# 7. Safety and operating rules

[Contents](README.md) | Previous: [6. Payload, gripper and Plane guided segments](06-payload-and-plane-guided.md) |
Next: [8. Logs and troubleshooting](08-logs-and-troubleshooting.md)

This chapter gives the safety facts and the owner rules that apply to the
fleet firmware on SENTINEL and Ranger. Each fact comes from the code, from
the commit messages or from the owner decisions in the project records.

## Priority of control

1. The pilot's RC transmitter. The physical sticks and switches always have
   priority.
2. The ground station, over signed MAVLink.
3. The companion computer. It is never RC input.

[Chapter 5](05-companion-control.md#how-the-pilot-gets-control) tells the
pilot how to get control from the companion.

Rules for an aircraft with a companion (S-121 to S-129, and R1 to R7 of
2026-12-23, in the fleet since `0ecdbdd169`):

- The flight mode decides who flies. The companion flies only in GUIDED or
  in its mission segment, while armed, with the cut-off switch off. Refer
  to [chapter 5](05-companion-control.md#when-the-companion-flies-the-aircraft).
- Only the pilot or the ground station arms the aircraft. In flight, only
  a person selects GUIDED or AUTO. The companion can select a safety mode in
  flight only when it has control, or from its own safety mode.
- In a GUIDED that the companion selected on the ground, only the ground
  station arms.
- A mode change by the pilot or the ground station always takes the
  aircraft from the companion.
- A target, a take-off or a pause of the ground station also takes the aircraft
  from the companion. Select GUIDED again to give it back (in this tree, gate
  pending). Refer to [chapter 5](05-companion-control.md#the-operator-wins).
- The aircraft does not arm when companion control is on and no RC channel
  is set for the cut-off switch (`DDS_RC_CUT_CH`). Refer to
  [chapter 4](04-arming.md#the-companion-cut-off-check).
- The companion writes only the update lock `DDS_UPD_LOCK`, while disarmed.
  It cannot change a tuning parameter, the fence, the failsafes, the arming
  checks, the links, the DDS controls or the signing key. It can change the
  mission in flight.
- Write each tuning value from the ground station or over USB (owner ruling
  of 2026-12-24). A tool on the companion and an OTA update cannot write it.
- During an update install (OTA), the aircraft does not arm (S-150). No
  source can arm it, the RC included. The pre-arm message is
  `PreArm: Update in progress (<n> s)`. The lock ends when the companion
  writes 0 to `DDS_UPD_LOCK`, or at the end of its time. The lock stays
  after a reboot. The companion can start the lock only while the aircraft is
  disarmed. After a watchdog reset in flight, the lock is cleared, so that
  the station can arm again.
- The lock with the value 30000 has no end by time (in this tree, gate pending).
  The message is `PreArm: Update not complete (DDS_UPD_LOCK)`. The lock stays after
  a power loss. The companion ends it after a complete update. You can also end it.
  Refer to [chapter 8](08-logs-and-troubleshooting.md#the-update-is-not-complete).
- While the aircraft is armed, nobody can start the lock, also not the ground
  station (in this tree, gate pending).
- CAUTION: After a watchdog reset in flight, the motors of a copter stay off.
  Only the forced arm of the station starts them. The sticks and the normal
  arm are refused, because the reset is an internal error.

History: the maintenance window (S-100, S-111, S-118, S-119), the parameter
write ban (S-89) and the DDS authority protocol (S-81, S-112: request,
grant, session, waiting request, trust latch) were replaced by S-121..S-126
on 2026-12-21.

## How to change a mission in flight

The pilot, the ground station and the companion can change a mission while
the aircraft flies it (owner rulings R3 and R4, in the fleet since
`0ecdbdd169`). The
aircraft takes a new mission only when it has all the items. A stopped,
refused or late upload leaves the old mission. The text ends with
"mission not changed". A mission with a jump to a tag that does not exist is
refused. The rally points have the same rule (the last two points: in this tree,
gate pending).

When the companion changes the mission, the text is "Companion changed the
mission, <n> items" or "Companion cleared the mission" (in this tree, gate
pending). Read the mission from the aircraft again after this text.

- To change the path ahead, to add items or to cut items: keep the items up
  to the present item. Then upload the mission.
- For a different mission or a different order: upload it. Then select the
  start item with `MAV_CMD_DO_SET_MISSION_CURRENT`.
- If the mission was complete, set param2 of that command to 1 to start it
  again. This also resets the jump counters. The item starts only in a mode
  that flies the mission. In each other mode the mission waits at the item.
- An upload of the same mission does not restart the present item.
- The ground station has priority: its upload stops an upload of the
  companion that is not complete.
- If you insert or remove an item before a jump, the counter of the jump
  starts again.
- If you cut the present item, the aircraft flies to its target. Then a
  Copter holds and a Plane returns.

The companion cannot change the mission, clear it or select an item in these
cases:

- the RC cut-off switch is on;
- a failsafe flies the mission, or a safety action selected the mode;
- the aircraft is armed, on the ground and in its mission (in this tree, gate
  pending). The ground station can start the mission there.

WARNING: An aircraft that is armed on the ground in AUTO can take off when the
ground station starts the mission. Disarm it before you go near it.

The companion also cannot write dangerous items, for example a parachute, a
switch function, a servo or set home.

### A pause of the mission (Copter)

State: in this tree, gate pending.

If you stop the mission with a different flight mode and then select AUTO, the
mission continues at the same item. The speeds of the mission
(DO_CHANGE_SPEED) are active again: along the ground, up and down.

- To change the speed in the pause, send DO_CHANGE_SPEED from the ground
  station. This speed replaces the speed of the mission.
- After an upload, the selection of an item, a new arm or a restart of the
  mission, the aircraft flies with `WP_SPD`, `WP_SPD_UP` and `WP_SPD_DN`. The
  next DO_CHANGE_SPEED item changes the speed.
- A landing sequence stays a landing sequence after the pause.

CAUTION: If you select an item behind a DO_CHANGE_SPEED item, the aircraft does
not use the speed of that item. Set the speed again.

### The end of a mission with an RTL item (Copter)

State: in this tree, gate pending.

After the landing of an RTL item the aircraft disarms, as after a NAV_LAND item.
A takeoff item behind it does not start. For a delivery that takes off again, set
bit 2 of `MIS_OPTIONS`, and put the takeoff directly behind the landing.

WARNING: With bit 2 of `MIS_OPTIONS` the aircraft stays armed after the landing
and takes off again with no command. Keep all persons away from it.

### The storage of a new mission

CAUTION: The autopilot writes a new mission to its storage in the
background. A calculation gives about 1.3 s for 700 items and about 2.5 s for
the largest mission. If the power goes off in this time, the storage can hold
a mix of the old and the new mission. Then upload the mission again before the
next flight.

## A wind that is too strong (Copter)

State: in this tree, gate pending.

In a strong wind the aircraft can need more lean than its limit permits. It then
drifts with the wind. The text "Wind too strong, drifting at the lean limit"
tells you this. The autopilot does not change the mode.

1. Make sure that the drift does not go to persons or obstacles.
2. Fly lower. The wind is usually less there.
3. Land, or fly with the wind to a safe place.

The text "Drift ended, lean below its limit" tells you that the aircraft can
hold its place again. The first text comes after 5 s or more. In a gust that is
shorter there is no text.

CAUTION: No text is not a proof that the wind is safe. Obey the wind limit of the
aircraft.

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

CAUTION: Do not set `DISARM_DELAY` to 1 or 2. The motors start 2 s after the
arm command. With a delay of 2 s or less and the throttle stick low, the
aircraft disarms before a takeoff command can lift it.

## The land detector after a fast touchdown (F-16)

Upstream ArduPilot 4.7.3 has a problem in the land detector. This build has
the Vortex fix (items F-16 and F-20).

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
- The pilot or the mode demands a descent of more than 0.05 m/s. A mode that
  holds its altitude does not pass this check, also LAND.

Then the horizontal controller relaxes in each mode that holds or flies a
position, for example LOITER, POSHOLD, LAND, RTL, AUTO, CIRCLE and GUIDED.
Its lean demand decays. Then the normal land detector checks detect the
landing.

### After a touchdown in GUIDED

The parameter `GUID_LAND_HOLD` sets what the aircraft does after it detects a
landing in GUIDED:

| Value | Behaviour |
|---|---|
| 0 (default) | The normal rule: the aircraft disarms after `DISARM_DELAY` seconds with the throttle stick low |
| 1 to 120 | The aircraft goes to ground idle and stays armed for this number of seconds. Then it disarms, for each position of the throttle stick |

WARNING: In this time the motors turn, and a takeoff command lifts the
aircraft. Do not go near the aircraft before it is disarmed.

- The ground station shows `Landed in Guided: armed for` and the time.
- A takeoff command of the companion or the ground station lifts the aircraft
  again. A position or velocity target does not lift it.
- To stop the motors, disarm the aircraft with the sticks or from the ground
  station. The land detector detected the landing, so a normal disarm
  operates.
- If you select a different mode, the time ends and the normal rule applies.
- A failsafe on the ground disarms the aircraft at once, as before.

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
cases, the land detector must not detect a landing. The autotests
`VortexLandDetectorAllPositionModes`, `VortexLandDetectorUpdraftHold` and
`VortexGuidedLandHold` test the other modes, an updraft, and the time in
GUIDED.

### When the autopilot detects a landing

- While the pilot, the mode or the companion demands a descent, the autopilot
  detects the landing 1 second after all signs are true.
- With no descent demand, it needs 10 seconds with no change of height. The
  motors can also need some seconds to go to idle first. So hold the
  throttle stick down until the autopilot shows the landing. If the stick goes
  to the centre at the touchdown, the total can be more than 20 seconds.
- A downward rangefinder that shows the ground makes this faster: 1 second
  after the motors are at idle, also with no descent demand. An aircraft with
  no rangefinder, or with a wrong setup, needs the 10 seconds.
- In STABILIZE and ACRO, the autopilot does not use the demand.

> **WARNING:** After the touchdown, do not touch the aircraft before it is
> disarmed. An armed aircraft in LOITER can increase its motor power when a
> person tilts it.

**Setup of a downward rangefinder.** Do this at the factory setup of each
aircraft, and after each change of the sensor or of the landing gear:

1. Put the aircraft on a level floor with its landing gear and its load
   mechanism.
2. Read the distance of the sensor in the ground station.
3. Set `RNGFND1_GNDCLR` to this distance.
4. Make sure that `RNGFND1_MIN` is less than this distance. A sensor that is
   nearer to the ground than its minimum range cannot show the ground.
5. Make sure that no cable, load or part of the aircraft is in front of the
   sensor.

WARNING: The autopilot detects no landing while a rangefinder shows 2 m or more. If the
sensor shows this on the ground, the aircraft stays armed, and a failsafe with RTL makes it
climb. Do not go near it. Send the forced disarm from the signed ground station.

A wrong `RNGFND1_GNDCLR` does not give a landing in the air. The aircraft then
only stays armed longer after a touchdown.

> **CAUTION:** In a very strong updraft, do not demand a descent if the motors
> are at idle and the aircraft does not descend. The autopilot can detect a
> landing in the air. Fly out of the updraft first.

### Limits that stay

- In flight, the stick disarm does nothing. On SENTINEL and Ranger in
  flight, only the forced disarm from the signed ground station stops the
  motors. Refer to
  [The forced disarm from the ground station](#the-forced-disarm-from-the-ground-station).
- In GUIDED, a position target must be sufficiently below the ground (2 m or
  more) for a landing. A velocity target must demand a descent until the
  landing is detected. LAND is the best way to land.
- An attitude target in GUIDED does not use the horizontal controller. The
  fix has no effect on it.
- A lean demand that starts in the air can make a real aircraft tip at
  touchdown. The fix does not change this. The simulator cannot show a tip.
- The simulator results are for a generic quad only (owner decision S-77).
  The records show that no aircraft flies this build.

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

## A change of the fence type in flight

You can add a fence type to `FENCE_TYPE` from the ground station while the
fence is on. The new type is active in less than one second. The ground
station shows the text, for example "Max Alt fence now active".

CAUTION: If the aircraft is above `FENCE_ALT_MAX` or outside `FENCE_RADIUS`,
the new fence gives a breach at once. The aircraft then does
`FENCE_ACTION`, for example RTL. A change of `FENCE_ENABLE` from 0 to 1 has
the same effect.

1. Before you add the maximum altitude type, compare `FENCE_ALT_MAX` with
   the altitude of the aircraft.
2. Before you add the circle type, compare `FENCE_RADIUS` with the distance
   from home.
3. Write `FENCE_TYPE`.
4. Make sure that the text with the name of the new fence comes.

A new type never starts a fence that is off. If you, the RC switch or the
autopilot switched the fence off, it stays off. If `FENCE_ENABLE` is 1, the
ground station then shows "Fence is off, new FENCE_TYPE not active". To
start the fence, use the fence command or the RC switch.

A write of `FENCE_AUTOENABLE` does not start a fence that a person switched
off. The ground station then shows "Fence stays off, FENCE_AUTOENABLE
changed". A change of `FENCE_ENABLE` from 0 to 1 starts the fence. With
`FENCE_AUTOENABLE` 3, the next arm also starts it.

A type that you remove ends at once. If you remove the last active type, the
aircraft has no fence. A Plane that returns because of a fence breach can
then go back to its mode before the breach.

If a Plane was in GUIDED before a breach with `FENCE_ACTION` 6 or 7, it stays
in GUIDED at its return point when the fence goes off. The companion does not
fly it there. To give control to the companion, select GUIDED again.

Do not add bit 3 (the fence floor). See the fence floor rule.

While the companion flies, keep the circle or the inclusion polygon on. If
you remove the last outer limit, the companion loses control and the aircraft
holds ([chapter 5](05-companion-control.md#the-fence-that-the-companion-needs)).

## The wait in BRAKE at a fence

This rule is for Copter with `FENCE_ACTION` 4 (Brake). It is the owner ruling
of 2026-12-24: BRAKE gives the pilot time to select the next path. If the
pilot does nothing, the aircraft returns.

WARNING: The sticks do nothing in BRAKE. Select a flight mode to take
control.

After you select a mode, you have 10 seconds with no fence action to fly back. If the
aircraft enters a second fence area in this time and is still there after the 10
seconds, it stops again in BRAKE. Each further mode change starts the 10 seconds
again. This is in this tree, gate pending.

### What the aircraft does

1. At the fence the aircraft stops and hovers in BRAKE. The ground station
   shows "Fence: select a mode, else return in 300 s".
2. The aircraft waits 5 minutes (`FENCE_BRK_WAIT` 300 in the setup of the model). The ground station shows
   the text again 60 s and 10 s before the end.
3. If no person selects a mode, the aircraft returns on the same way
   (SMART_RTL) and lands.
4. If the same way is not possible, it returns on the straight line (RTL).
   If RTL is not possible, it lands at its place.

The wait has its full time, also when the RC link and the ground station are
lost. When a link comes back, nothing changes. You can then select a mode.

WARNING: With a low battery the aircraft does not wait. It flies the
straight line home (RTL) at once, also across an exclusion zone. Select a
different mode if the straight line is not safe.

The low level can come before the fence, in the wait or on the way back. The
result is the same. It is also the same with `FENCE_BRK_WAIT` 0 (in this tree,
gate pending).

WARNING: On this return the aircraft does not stop at a second fence, and it
does not wait again. It can fly through a zone that the way out crossed.

A return that a person, the companion or a lost link started is different. It
stops at its first fence and waits.

### A lost position in the wait

State: in this tree, gate pending. This applies to the wait at a fence, and to the
wait after a lost companion ([chapter 5](05-companion-control.md#the-watchdog)).

1. The aircraft changes to ALT_HOLD. The ground station shows "Fence: no position,
   the return waits for it", or the same text with "ExtCtrl".

WARNING: ALT_HOLD does not hold the place. The aircraft moves with the wind. If you
have the RC link, fly the aircraft.

The aircraft holds its height, also if the throttle stick is low. The ground station
then shows "Throttle ignored: move the stick to the middle". To fly the aircraft, move
the stick to the middle. This is an act of the pilot: no return comes after it.

2. When the position is good for 5 seconds, the aircraft stops in BRAKE and waits
   again, with the full time. The ground station shows "Fence: position good, home in
   300 s, select mode".
3. If no person acts, the aircraft returns. It also returns if it is not in the zone
   any more.
4. If the position is lost on this return, the aircraft changes to ALT_HOLD again. When
   the position is good for 5 seconds, the return continues with no new wait.

To stop this return, select a mode or move a stick for more than 0.5 seconds. A stick
that you do not move has no effect on this rule, also if it is low. In
ALT_HOLD you can select ALT_HOLD again. The ground station then shows "Fence: wait
ended, no return". In the new BRAKE at a fence the sticks do nothing: select a mode.

CAUTION: After your act the aircraft stays in ALT_HOLD, and no return comes for this
wait.

- With a low battery the aircraft does not wait again. It returns on the straight
  line when the position is good, or it lands if it has no position.
- If the RC link is lost too, or if `FS_EKF_ACTION` is 1 or 3, the aircraft lands.
- If no position comes for 60 seconds and no person acts, the aircraft lands
  ([below](#a-lost-position-in-a-flight)).

### A lost position in a flight

State: in this tree, gate pending. This applies with `FS_EKF_ACTION` 2, if no pilot flies
with the sticks: in AUTO, GUIDED and a return, and in LOITER if no stick moved in the last
10 seconds and each stick is in its middle.

1. The aircraft changes to ALT_HOLD. It holds its height and moves with the wind. The
   ground station shows "No position: holds height, drifts. Take the stick".
2. Each 10 seconds the ground station shows the time to the landing: "No position: lands
   in 50 s. Take the stick".
3. After 60 seconds (`FS_EKF_HOLD_S`) the aircraft lands where it is.

WARNING: The landing comes at each place, also above water, roads and persons. If you
have the RC link, take the aircraft before the end of the time.

To take the aircraft:

1. Move the throttle stick to the middle.
2. Move a stick for more than 0.5 seconds, or select ALT_HOLD.
3. Fly the aircraft to a safe place, and land it.

If the position is good again before the landing:

1. The aircraft stops in BRAKE after 5 seconds. The ground station shows "Nav: position
   good, home in 300 s, select mode".
2. Select a mode. To continue a mission, select AUTO.
3. If no person acts for 5 minutes (`FENCE_BRK_WAIT`), the aircraft returns.

CAUTION: After your act no landing and no return come by this rule. The other failsafes
stay active.

If the aircraft is in its last descent to the ground (RTL, SmartRTL or a land item of the
mission), it does not hold its height. It continues the landing at once and moves with the
wind. The ground station shows "No position: the landing continues here". To stop this
landing, select ALT_HOLD and fly the aircraft. The sticks also move the aircraft in the
landing.

If the position is good again in the landing, the landing continues. The aircraft then
holds its place while it goes down.

### What the pilot does

1. Look at the map and the battery.
2. Select LOITER to fly the aircraft, or RTL to go home now.
3. If the aircraft must hover longer, select BRAKE again. The ground station
   then shows "Fence: wait ended, stays in Brake, no return".

CAUTION: After you select a mode, the aircraft does not return by itself for
this breach. The other failsafes stay active.

After a mode change in a breach, the fence does not act for 10 s. Fly out of
the zone in this time.

CAUTION: With `FENCE_OPTIONS` bit 0, you cannot select a mode while the
breach stays. The return starts also with this bit. If the aircraft has no
position, you can select a mode. Keep this bit clear.

### Limits

- The breach must be less than 100 m deep. At more than 100 m the aircraft
  lands (ArduPilot).
- BRAKE needs a position. At a breach with no good position, the aircraft waits
  for the position, 2 s or less, and then it stops. If the position does not come
  back in this time, the aircraft lands.
- A fence that you switch off in the wait does not end the wait. The return
  comes.
- The aircraft does not arm with `FENCE_ACTION` 4 and a negative
  `FENCE_BRK_WAIT` ("not set"). If you write a negative value in flight, the
  aircraft waits 300 s and then returns.
- If you set `FENCE_BRK_WAIT` to 0 or change `FENCE_ACTION` in the wait, the
  wait ends. The aircraft stays in BRAKE.
- A critical battery or dead reckoning ends the wait. Their actions come.
- If `FS_THR_ENABLE` or `FS_GCS_ENABLE` selects Land, a lost link lands the
  aircraft at once, also in the wait.
- A battery monitor that gives no data has the effect of a low battery. The
  aircraft does not wait: it flies the straight line home.
- After a stop at the fence, each RTL that the aircraft starts by itself goes
  to home. It uses no rally point. This rule ends when a person or the
  companion selects a mode, at the landing and at the disarm.
- An RTL that you select in the wait can land at a rally point. The same
  applies to an RTL with no stop before it, for example when the battery is
  low before the fence. The rally point must be 300 m or less from the
  aircraft (`RALLY_LIMIT_KM`) and nearer than home.
- The same way back (SmartRTL) always goes to the start place.

## The stop at obstacles

The companion computer can send the distances of obstacles to the autopilot. In
LOITER the aircraft then slows, and stops about 2 m before an obstacle
(`AVOID_MARGIN`). It never moves back or to the side because of an obstacle.

> **CAUTION:** This function is new. No aircraft flew it. It is off by default:
> `PRX1_TYPE` is 0, and `AVOID_OBS_STOP` is 0. The setup of the model sets 1 for
> `AVOID_OBS_STOP`, after the sensor is tuned and the reaction time of the model
> is measured (`AVOID_OBS_DELAY`). The aircraft does not arm with this function on
> and `AVOID_OBS_DELAY` 0 or less.

WARNING: With a sensor and `AVOID_OBS_STOP` 0 the aircraft has the behaviour of
ArduPilot. It then slides along an obstacle and moves back from it. This section
is about the value 1.

WARNING: The aircraft has this stop only in LOITER and for a velocity target in
GUIDED. SMART_RTL, LAND, AUTO, BRAKE and POSHOLD fly through an obstacle. RTL
also does, if `RTL_OBS_ENABLE` is 0 (refer to
[the Return around obstacles](#the-return-around-obstacles)).
There is no stop for an obstacle below the aircraft. There is one above it only
if the aircraft has a sensor that looks up. It operates when the pilot controls
the climb (for example in LOITER, ALT_HOLD and POSHOLD), and for a velocity
target in GUIDED.

What the pilot does:

1. Before the flight, set the switch with the function 40 (Proximity Avoidance)
   to high.
2. Make sure that the cut-off switch of the companion is off.
3. Arm the aircraft, and read the texts. With no data the aircraft arms, but it
   does not stop at an obstacle.
4. If the arm is refused with "Proximity" and "want > 0.6m", look for an object
   near the aircraft. If there is no object, the data is false. Set the switch
   to low, or set the cut-off switch to on. Then arm again.
5. If the aircraft stops with no obstacle near it, set the switch to low. The
   aircraft then follows the sticks at once.
6. If the aircraft does not follow the sticks, select POSHOLD, RTL or LAND.

If the sensor is faulty, the ways out are:

- the switch with the function 40;
- the cut-off switch of the companion;
- the parameter `AVOID_ENABLE` from the signed station.

The command "straight home" of the station does not switch this stop off.

The texts:

| Text | Meaning |
|---|---|
| "No obstacle data: no stop at obstacles" | There is no data at the arm. The aircraft flies, and it does not stop at an obstacle |
| "Obstacle data stopped: no stop at obstacles" | The data stopped. The flight goes on, and the aircraft does not stop at an obstacle |
| "Obstacle data is back" | The stop operates again |
| "Obstacle range 2.5 m: slow" | The range of the sensor is too short for a stop at `AVOID_MARGIN`. The aircraft flies with 1 m/s or less, and it stops nearer to an obstacle. A return with `RTL_OBS_ENABLE` 1 is slow too: start it early |

The cut-off switch of the companion also stops the obstacle data. The text comes
then too.

A low battery starts its return and a critical battery starts its landing, also
when false data holds the aircraft. If `RTL_OBS_ENABLE` is 1, the return can stop
at an obstacle too.

The range of the sensor and the reaction time (`AVOID_OBS_DELAY`) limit the speed in
LOITER. With 1 s the limit is 4.5 m/s for 10 m, 7.8 m/s for 20 m and 10.3 m/s for
30 m. A longer reaction time gives a lower limit. Refer to the
[developer guide](../developer-guide/03-7-other-changes.md#the-limits). When the
data stops, this limit stays while you hold the stick. It ends when you move the
stick back one time.

## The Return around obstacles

With `RTL_OBS_ENABLE` 1 the aircraft stops before an obstacle on its way home in
RTL. The default is 0: RTL then flies straight home and does not stop.

> **CAUTION:** This function is new. No aircraft flew it.

WARNING: The aircraft climbs at an obstacle, and it cannot see an obstacle above
it. Do not use this function below a bridge, a roof, a line or trees.

What the aircraft does at an obstacle:

1. It stops and waits (`RTL_OBS_WAIT`, 5 s). The companion computer can give a
   way around the obstacle. The aircraft then examines the way and flies it.
2. With no way, it flies back (`RTL_OBS_BACK`, 5 m) and climbs (`RTL_OBS_STEP`,
   10 m). Then it tries again.
3. It climbs `RTL_OBS_CLIMB` at most (30 m). Then it holds its place. It flies over
   the obstacle only with `AVOID_MARGIN` (2 m) above it. If the largest height is too
   low for this, it holds its place, also when the way is free.
4. It lands at its place when the battery is critical. A low battery changes
   nothing.
5. If the obstacle data stops, the aircraft climbs to the largest height and
   flies straight home. If this climb is less than `RTL_OBS_STEP` (10 m), it
   holds its place.

A return that starts with a critical battery flies home if no obstacle is on its
way. At an obstacle it does not wait: it lands there.

WARNING: The landing at a critical battery also comes over water. It goes before
the parameter `BATT_FS_CRT_ACT`. If an obstacle holds the aircraft over water,
select "straight home" or an other mode before the battery is critical.

No lost link, no fence and no return of a second battery changes the landing of a
critical battery (in this tree, gate pending). To take over, select a different mode.

WARNING: A flight termination stops the motors, also in this landing. A second battery
with the action 5 (terminate) starts it.

When the text "Return: ceiling too low, select a mode" comes:

1. Look at the battery. The aircraft holds until you act, or until the battery is
   critical. Then it lands at its place.
2. If you see the obstacle and its top, select LOITER. Fly around it or above it.
   Then select RTL.
3. If you do not see it, and a higher flight is permitted, make `RTL_OBS_CLIMB` larger
   at the ground station. The aircraft then climbs and flies home. This has no effect
   if the altitude fence is the limit.

WARNING: "Straight home" flies at the present height, less than 2 m above the last
place of the obstacle. Select it only if you see that the obstacle is not there.

What the pilot does:

- To fly home with no stop, select "straight home" at the station, or set the
  switch with the function 40 to low. The aircraft then flies through the place
  of the obstacle.
- To stop the return, select a different mode. LOITER is the usual one.

Set a critical battery action if you switch the Return around obstacles on. Without it, the
wait ends after 5 minutes. The aircraft then climbs and flies straight home. The action needs
these parameters on one battery monitor:

- `BATTn_FS_CRT_ACT` is more than 0, and
- `BATTn_CRT_VOLT` and `BATTn_LOW_TIMER` are more than 0, or `BATTn_CRT_MAH` is more than 0 and
  the monitor has a current sensor.

The aircraft also arms without them.

"Straight home" of the station acts on the present return only. The station can
end it. The next return stops at obstacles again. In each other mode the station
gets the text "Straight home: only in a Return", and nothing changes.

| Text | Meaning |
|---|---|
| "Return: obstacle, wait. Way out: straight home" | The aircraft holds before an obstacle. The text comes again each 60 s |
| "Return: no data, wait. Way out: straight home" | An obstacle stopped the aircraft, and then the obstacle data stopped. The height for a climb is less than `RTL_OBS_STEP`, so the aircraft holds. Select "straight home" only if you see no obstacle. The text comes again each 60 s |
| "Return: wrong data, wait. Way out: straight home" | The same, but the data does not change while the aircraft moves to the obstacle or away from it |
| "Return: way not seen, wait. Way out: straight home" | The same, but the sensor does not see the direction to home |
| "Return: obstacle data is back, wait" | The aircraft continues the normal wait |
| "Return: way around the obstacle" | The aircraft flies a way of the companion computer |
| "Return: way around is not free, wait" | The aircraft found an obstacle on this way |
| "Return: fence off, all ways together max 200 m" | No fence limits the distance. All ways of the companion computer in this flight together have this length at most (`RTL_OBS_WAY`) |
| "Return: ways at limit. Way out: straight home" | The aircraft refused a way, because the ways together are too long. It continues to wait and to climb. You can select "straight home" |
| "Return: no way, climb and try again" | The aircraft climbs |
| "Return: no way, select a mode or straight home" | The aircraft cannot climb higher. It holds until you select something, or until the battery is critical |
| "Return: way is free, climb above the obstacle" | The aircraft is too near to the top of the obstacle. It climbs more and looks again |
| "Return: ceiling too low, select a mode" | The way is free, but the largest height is too low to fly 2 m (`AVOID_MARGIN`) above the obstacle. The aircraft holds. Refer to the procedure above. The text comes again each 60 s |
| "Return: no position, no check of obstacles" | The aircraft has no position. It does not stop at obstacles until the position is back |
| "Return: way is free" | The aircraft flies home |
| "Return: no obstacle data, straight home" | The data stopped. The aircraft flies straight home. From a stop at an obstacle it climbs first |
| "Return: no data of the way, straight home" | The sensor does not see the direction to home. The same action |
| "Return: wrong obstacle data, straight home" | The data does not change while the aircraft moves to an obstacle or away from it. The same action |
| "Return: obstacle data is back" | The aircraft stops at obstacles again |
| "Return: straight home, no avoidance" | You selected "straight home" |
| "Return: no battery limit, straight home in 300 s" | The critical battery has no action. After this time the aircraft climbs and flies straight home |
| "Return: wait ended, straight home" | The time limit of 5 minutes ended |
| "Return: battery critical, land here" | The aircraft lands at its place. If the battery becomes critical during the stop, only the battery texts come, and the mode is LAND |

False data can hold the aircraft until the battery is critical. If the aircraft
holds and you see no obstacle, select "straight home".

With a circle fence or an inclusion zone, each way of the companion computer has
a limit, but the number of ways has none. With false data the aircraft can then
fly many ways in the fence. Select "straight home" to end them.

CAUTION: When you set the switch to low, the limit ends at once. If you hold the
stick, the aircraft then flies faster.

## A failsafe in a landing

If `FS_OPTIONS` bit 3 (value 8) is set, a landing continues when one of
these failures comes:

- the RC link, the ground station or the battery;
- a fence breach, with each `FENCE_ACTION`;
- dead reckoning;
- missing terrain data.

The aircraft changes to LAND, if it is not in LAND. The ground station shows
the failure with "Continuing Landing", for example "Fence Failsafe -
Continuing Landing". This rule applies in LAND and in the landing part of
RTL, SMART_RTL and AUTO. It does not apply to a payload place.

WARNING: With this bit, a fence breach does not stop a landing. The aircraft
can land outside the fence or in an exclusion zone. If that place is not
safe, take control: move the sticks to change the landing point
(`LAND_REPOSITION` 1), or select a different mode.

WARNING: After dead reckoning in a landing, the aircraft can lose its
position. It then drifts with the wind while it lands. Take control at once.

CAUTION: With `FENCE_OPTIONS` bit 0, you cannot change the mode while the
breach stays. Keep this bit clear.

Without bit 3, a fence breach in a landing starts `FENCE_ACTION`, for
example RTL. The aircraft can then climb with a low battery.

### A failsafe at the touchdown

State: in this tree, gate pending. This rule applies in each mode with an automatic
height control, for example LOITER, GUIDED and a payload place. It does not depend on
`FS_OPTIONS`.

If the aircraft went down to land and it has the first signs of the ground, a failsafe
that starts a return finishes the landing first. The aircraft does not climb in this time.
The ground station shows "Failsafe: landing first". The rule applies to a lost RC link, a
lost ground station, a low battery, a fence breach, dead reckoning and missing terrain data.

CAUTION: The actions LAND, Brake (also `FENCE_ACTION` 4) and terminate do not wait. They
come at once.

- The landing is complete in 13 seconds at most. The aircraft changes to LAND and
  disarms.
- If the aircraft is not on the ground, the failsafe does its action, for example RTL. This
  is 13 seconds later at most.
- A mode that the pilot or the ground station selects ends the wait. The failsafe then does
  no action. The throttle stick up also ends the wait in LOITER, and the failsafe does its
  action.

WARNING: The motors turn in this time, and the aircraft can climb after it. Do not go near
the aircraft until it is disarmed.

## The landing pad

This function is off in the aircraft. The owner decides when it goes on.

The companion can see a landing pad with its camera. The aircraft then moves
to the pad while it lands. This applies in LAND, in the landing part of RTL,
SMART_RTL and AUTO, and in the descent of a payload place. The companion cannot
start a landing with it.

- The aircraft moves 5 m at most from the place where the landing starts, with
  1 m/s at most. These are the defaults: the setup of the model can have other
  values ([chapter 9](09-parameter-reference.md#landing-pad)). It never goes out
  of the fence for the pad.
- CAUTION: The movement to the pad (`PLND_LIM_DIST` at most) does not examine
  obstacles, also not in a landing after a stop at an obstacle.
- If the pad is far, the aircraft first moves sideways at its height, and then
  it goes down. It waits for the pad for 20 s at most by default.
- Near the ground the aircraft always goes straight down.
- With a critical battery the aircraft does not wait for the pad.
- The aircraft needs a downward rangefinder for the pad. Without it, the
  aircraft lands straight down, and each arm gives a message. Above the range
  of the rangefinder the aircraft goes straight down and does not use the pad.

If the aircraft cannot use the pad, it lands straight down where it is. With
`PLND_STRICT` 1 or 2 it first climbs or holds after a lost pad, in the same
limits. The ground station shows "PrecLand: <reason>, straight down"
([chapter 8](08-logs-and-troubleshooting.md#the-landing-pad)).

In a payload place the aircraft does not go straight down. It climbs straight
up to the height where the descent started, because a load can hang on a line.
Then it flies back to the planned drop point, goes down and releases there. The
planned drop point is the position of the mission item. If the item has no
position, it is the place where the descent started. If the aircraft does not
reach the height (20 s to 300 s) or the point (20 s to 60 s) in its time, it
does not release: it climbs, and the mission stops.

What the pilot does:

1. To stop the correction, set the cut-off switch, or move the stick, or
   select a different mode.
2. To stop the landing, select a different mode. The cut-off switch does not
   stop the landing.

WARNING: In a payload place the cut-off switch does not stop the drop. The
aircraft goes straight down where it is, and it releases the load there. To
stop the drop, select a different mode.

WARNING: The aircraft cannot know that a pad in `PLND_LIM_DIST` is false. For a
payload place, keep all persons farther than `PLND_LIM_DIST` (5 m by default)
from the point of the mission item, plus the size of the aircraft. It is not sufficient to keep them away from the pad.

### A landing pad that moves

This function is off (`PLND_OPTIONS` bit 0). It is not permitted in a real
flight. The simulator shows a deck that moves up and down only as one regular
movement, and the tests fly only some phases of it. A real sea is different.

CAUTION: In such a landing, do not touch the stick over water. The first
movement of the stick ends the use of the pad. With `PLND_OPTIONS` bit 1 the
aircraft uses the pad again when the stick is in its centre. If not, it goes straight
down at the place that you select with the stick, also into the water. This is
the rule of ArduPilot: the pilot has priority. The ground station shows
"PrecLand: stick moved, landing with no pad". To stop the landing, select a
different mode.

CAUTION: The movement to a pad that moves, and the climb after a lost pad, do
not examine obstacles.

CAUTION: The last part of the descent (below `PLND_LIM_ALT`) uses no new data.
It keeps the last speed of the pad. If the aircraft misses the deck, it goes
down beside the ship and does not stop.

CAUTION: Do not land on a deck that moves more than the limits below. At about
1 m/s or 1 m/s/s the landing is not certain: the aircraft can find it late or not
at all. The motors then do not stop.

| Movement of the deck | Limit |
|---|---|
| The acceleration up and down | Less than 1 m/s/s |
| The speed up and down | Less than 1 m/s |
| Examples of permitted movement | 0.5 m up and down in 5 s or more, 1 m in 7 s or more |

These limits are a calculation for the demanded descent speed (0.5 m/s). The
simulator tests examine some cases of it, and not the limits. A landing above the
limits in a test is no permission. The aircraft model can need smaller limits,
for example for the angle of the deck.

What the pilot does in the last part:

1. If the station shows "PrecLand: no deck below, take control", select a
   different mode at once and climb.
2. If it shows "PrecLand: no touchdown, take control", look at the aircraft. If
   it is on the deck, disarm it. If it flies, select a different mode.

With a critical battery the aircraft lands. `PLND_MOV_BATT` 1 gives a return
only if this landing used the pad and lost it.

## Failsafes of the aircraft

The failsafes are upstream functions. The parameter files of the aircraft
set them as follows.

CAUTION: Earlier versions of this book said that `FS_OPTIONS` 16 continues
a landing after a failsafe. That was not correct. In this firmware, the
value 16 is bit 4: continue in pilot-controlled modes after a ground
station failsafe. The option "continue if landing on any failsafe" is bit 3
(value 8). The parameter files now set 24: bit 3 and bit 4 (owner ruling
S-94). An aircraft with older parameters can still have 16. Read
`FS_OPTIONS` on the aircraft before you rely on a continued landing.

| Event | SENTINEL | Ranger |
|---|---|---|
| RC link lost | RTL (lands if there is no GPS) | RTL |
| Already in a landing | The landing continues (`FS_OPTIONS` 24, refer to the caution) | The landing continues (`FS_OPTIONS` 24, refer to the caution) |
| Battery low | RTL when 3900 mAh (10 %) remain, voltage backstop 19.2 V | RTL at 20.0 V |
| Battery critical | Land when 1950 mAh (5 %) remain, voltage backstop 18.6 V | Land at 19.0 V |
| Position estimate lost | ALT_HOLD, the pilot flies the aircraft. If no person acts: LAND after 60 s (in this tree, gate pending) | The same as SENTINEL |
| GPS lost | Refer to the caution below | Refer to the caution below |
| Ground station link lost | Nothing (RC is the primary link) | Nothing (RC is the primary link) |
| Minimum battery voltage to arm | 24.0 V | 22.44 V |
| Fence | Off | Off |

**Caution:** A low battery can start a return (RTL), and the GPS can then
be lost. The aircraft then holds in ALT_HOLD (`FS_EKF_ACTION` 2). It stays
there until the pilot acts or the critical battery stage comes, and for 60 seconds at
most if no person acts ([above](#a-lost-position-in-a-flight), in this tree, gate
pending). Take control at once.

If the aircraft was in AUTO, GUIDED or a return before, the throttle stick acts in
this ALT_HOLD after it was in the middle one time (in this tree, gate pending).
Until then the aircraft holds its height
([chapter 5](05-companion-control.md#the-throttle-stick-after-the-companion-selected-loiter)).

**Caution:** After a GPS loss, the pilot must be ready to fly the aircraft
at once. The action depends on the set-up of the aircraft. Before the flight,
read it in the setup document of the aircraft in the drone-setup repository.

On SENTINEL, button B2 (CH10) selects the maximum endurance mode of
endurance.lua. Then the 10 % RTL only gives a warning. The 5 % Land stays.

For the companion, `DDS_LOSS_ACT` gives the action when its heartbeat
stops or when its link stops. With the action "hold", `DDS_LOSS_WAIT` gives
the time before the aircraft returns. With 0 it does not return. This time also
applies when the fence goes off in a flight of the companion, and when the
companion stops in a hold that it selected itself (in this tree, gate pending).
Refer to [chapter 5](05-companion-control.md#the-watchdog).

Each failsafe action of this table that changes the flight mode also ends
the control of the companion. The companion flies again only when a
person selects GUIDED.

The companion cannot change these failsafes: `FS_*`, `BATT*_FS_*`,
`THR_FS*` and `THR_FAILSAFE` are not on its permitted list (R1).

## What the Vortex functions never stop

- The arming checks act only on arming. They do not change disarm, the motor
  emergency stop, flight termination, failsafes, the fence or mode changes.
- The companion can never send RC input. The RC-loss failsafe always sees
  the real receiver.
- The RC cut-off switch and the mode rule of the companion act only on the
  companion. They do not change what the pilot, the ground station or a
  failsafe can do.
- The altitude floor of the companion (`DDS_ALT_MIN`) acts only on the
  position targets of the companion. It is not a fence, and it does not
  use the fence floor.
- The companion cut-off check acts only on arming.
- The update lock (`DDS_UPD_LOCK`) acts only on arming. It does not
  disarm an armed aircraft.
- The build identity hash never runs in flight.
- The signing exemption check acts only on arming.

## Rules for later builds

The owner gave more rules after an audit of the fleet firmware.
The rules of the companion (S-90, S-101, S-102, S-105, S-106 and S-121 to
S-129) are in this build ([chapter 5](05-companion-control.md)). This build
also has these rules:

- S-91 and R6: a payload "place" with no confirmed release after 5 seconds
  gives a warning. In the air the aircraft climbs, stops the mission and
  holds. After a landing it stays on the ground
  ([chapter 6](06-payload-and-plane-guided.md)).
- S-93: the aircraft does not arm while a mode-change button is high
  ([chapter 4](04-arming.md#the-mode-button-check)).

The rule below is a target rule for a later build.

WARNING: This build does not have the rule in this table. Do not rely on it
in a flight with this build. The rules of the other sections of this chapter
apply.

| Ruling | Rule for a later build |
|---|---|
| S-104 | A MAVLink authority protocol in addition to DDS, for an airframe with no DDS. It is a later item with its own gate. No airframe uses it yet. In this build, the MAVLink link of the companion accepts no flight command and no setpoint |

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
5. On SENTINEL, make sure that the companion cut-off switch operates, and
   that it is off for the flight. If the message
   `PreArm: Companion cut-off not set (DDS_RC_CUT_CH)` shows, refer to
   [chapter 4](04-arming.md#the-companion-cut-off-check).
6. On SENTINEL, make sure that `SCR_LD_CHECKSUM` has the value of the
   admitted script set. The companion can copy a script while disarmed, and
   a script has full vehicle rights.
7. On Ranger, make sure that the LEDs of buttons A to D are off.
8. On Ranger, put the SA switch up (LOITER) for take-off.
9. On Ranger, put the SC switch at the LATCH end.
10. If the companion flies, make sure that the fence is on and has an outer
    limit ([chapter 5](05-companion-control.md#the-fence-that-the-companion-needs)).
