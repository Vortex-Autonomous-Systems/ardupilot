# 9. Parameter reference

[Contents](README.md) | Previous: [8. Logs and troubleshooting](08-logs-and-troubleshooting.md) |
Next: [10. Limits and pending changes](10-limits-and-pending-changes.md)

This chapter lists each parameter that the Vortex commits add or change. The
data comes from the `@Param` documentation in the code. All other parameters
are upstream ArduPilot 4.7: refer to the
[Copter parameter list](https://ardupilot.org/copter/docs/parameters.html).

## Values that the setup of each model must have

State: in this tree, gate pending. The image has no value of a drone model. The
setup file of the model must have these lines. Load the file after the flash,
start the autopilot again, and read each value back.

| Parameter | Default of the image | When the model needs a line | If the line is absent |
|---|---|---|---|
| `FENCE_BRK_WAIT` | -1, not set | `FENCE_ACTION` 4 | The aircraft does not arm |
| `GRIP_MAV_COMPID` | 0, not set | `GRIP_TYPE` 3 | The aircraft does not arm |
| `AVOID_OBS_DELAY` | 0, not measured | `AVOID_OBS_STOP` 1 or `RTL_OBS_ENABLE` 1 | The aircraft does not arm |
| `DDS_IMU_MS`, `DDS_TIME_MS`, `DDS_CLK_MS` | 5, 10 and 10 ms, as ArduPilot | A serial link to the companion | **No text comes.** DDS uses 64 % of a 921600 baud link |
| `NTF_BOOT_TUNE` | 0, as ArduPilot | The model has the Vortex tune | The ArduPilot tune at the boot |

CAUTION: The autopilot does not store a value that is equal to its default. After
an update of the firmware, load the setup file again. If not, a value that was the
old default is lost.

The Vortex commits do not change the default value of an upstream
parameter. They add values to `GRIP_TYPE` and a bit to `MAVn_OPTIONS`.

The companion writes only `DDS_UPD_LOCK`, and only while disarmed (owner
rulings of 2026-12-23 and 2026-12-24). Write each tuning value from the
ground station or over USB. An OTA update cannot write
`FFT_ENABLE` and `MOT_HOVER_LEARN`. Refer to
[chapter 5](05-companion-control.md#permitted-parameters).

## Companion control (DDS)

These parameters exist only in a build with DDS. The Cube Orange+ fleet
image has DDS. The watchdog parameters, the altitude floor and the topic
period parameters have an effect immediately, with no boot.

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `DDS_OPTIONS` | 0 | Bitmask. Bit 0: Reserved. Bit 1: Reserved. Bit 2: No RC by design. Bit 3: External odometry | Bits 0 and 1: reserved, no effect (bit 0 was the implicit authority, bit 1 the parameter write, before S-121). Bit 2: the airframe has no RC receiver by design, so the companion cut-off check does not apply (S-105). Bit 3: the autopilot uses external odometry from the DDS topic `/ap/tf`. Keep 0 on an aircraft that flies with an RC receiver |
| `DDS_SP_TIMEOUT` | 500 ms | 1 to 1000 ms, step 50 | The setpoint timeout. If a streamed setpoint stops for longer than this, the vehicle holds position. The companion stays in control. With a different value the aircraft does not arm. If a wrong value comes in flight, 500 ms operates |
| `DDS_HB_TIMEOUT` | 5000 ms | 1 to 10000 ms, step 100 | The heartbeat time limit. If the companion flies the aircraft and no new heartbeat comes for longer than this, `DDS_LOSS_ACT` occurs. The companion flies again after its next heartbeat, a disarm, or a new selection of GUIDED. If the companion does not fly the armed aircraft, only a warning comes (in this tree, gate pending). With a different value the aircraft does not arm. If a wrong value comes in flight, 5000 ms operates |
| `DDS_LOSS_ACT` | 0 | 0 Hold, 1 RTL, 2 Land | The action when the heartbeat or the DDS link stops while the companion flies the armed vehicle. RTL tries SMART_RTL first. If RTL is not possible, Land, then Hold |
| `DDS_LOSS_WAIT` | 0 s | 0, or 10 to 900 s | With `DDS_LOSS_ACT` 0, the time that the vehicle holds after a companion loss. It also applies when the fence ends a flight of the companion in GUIDED, and when the companion stops in a hold that it selected itself. If no person acts, it then returns as with `DDS_LOSS_ACT` 1. With a low battery it returns at once. 0: no return. Values from 1 to 9 give 10 s, and a negative value gives 900 s. A change also applies to a wait that runs ([chapter 5](05-companion-control.md#the-watchdog)) |
| `DDS_RC_CUT_CH` | 0 | 0 to 16 | The RC channel of the pilot's cut-off switch. At 1700 or more, the companion does not fly the aircraft, and the autopilot refuses its commands and mode changes over DDS and MAVLink. The switch goes off after 0.5 s at 1500 or less with valid RC input. With 0 and `DDS_ENABLE` 1 the aircraft does not arm, unless `DDS_OPTIONS` bit 2 is set |
| `DDS_UPD_LOCK` | 0 s | 0 to 1800 s, or 30000 | The update lock (S-150). The companion sets it before an update install and sets 0 after it. Above 0 the aircraft does not arm, the RC included. 30000 has no end by time (in this tree, gate pending). The aircraft counts each other value down each second. Each other value above 1800 is 1800. It stays after a reboot, but a watchdog reset in flight clears it. The companion writes a value above 0 only while disarmed. You can set 0 to end it. At the end of its time the aircraft sends "Update lock expired" |
| `DDS_ALT_MIN` | 2 m | -1 to 1000 m | The altitude floor of the companion, above home (S-102). The autopilot refuses a position target of the companion below it. It is not a fence, and it does not act on the pilot or on the ground station. It does not apply to Rover. A negative value disables it |
| `DDS_SERVO_MASK` | 0 | Bitmask, channels 1 to 16 | The servo outputs that the companion can drive. A channel with a flight control function is always refused |
| `DDS_IF_VER` | 6 | Read only | The companion interface version (S-120). 6: DDS control 0.6.x and MAVLink profile 0.8.x. The companion does not fly the aircraft with a value that it does not know |
| `DDS_IMU_MS` | 5 ms | 5 to 1000 ms | The period of the IMU topic. The default is the value of ArduPilot. A model with a serial link sets 100 ms. A shorter period than 5 ms is never used |
| `DDS_TIME_MS` | 10 ms | 10 to 1000 ms | The period of the topic `/ap/time`. The default is the value of ArduPilot. A model with a serial link sets 100 ms. A shorter period than 10 ms is never used |
| `DDS_CLK_MS` | 10 ms | 10 to 1000 ms | The period of the topic `/ap/clock`. The default is the value of ArduPilot. A model with a serial link sets 100 ms. A shorter period than 10 ms is never used |

## MAVLink signing and ports

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `MAV_CC_PORT` | -1 | -1 None, 1 to 9 SERIAL1 to SERIAL9, 21 to 24 NET_P1 to NET_P4 | The port of the companion computer's MAVLink link. With a signing key, this port can accept unsigned messages without a pre-arm failure |
| `MAV_ADSB_PORT` | -1 | Same as `MAV_CC_PORT` | The port of a MAVLink 1 ADS-B receiver, which cannot sign. Declare it only for a receiver installed in the airframe |
| `MAV_PAY_PORTS` | 0 | Bitmask: bits 1 to 9 SERIAL1 to SERIAL9, bits 21 to 24 NET_P1 to NET_P4 | The ports of the payload boards. Each such port can accept unsigned messages, with the strict payload rules. SERIAL0 is never a payload port |
| `MAVn_OPTIONS` | 0 | Upstream bitmask, plus bit 14 | Bit 14 (Vortex): this link is the companion computer's. It has the companion rules: only the permitted items. A link that had bit 0 since the boot is restricted also. RC overrides and manual control from a restricted link are refused. A change needs a boot |

The signing exemption parameters exist only in a build with MAVLink signing.
`MAV_PAY_PORTS` exists in each build.

For the companion link, set both bit 0 and bit 14 in `MAVn_OPTIONS`. The
value is 16385. Keep any other bits that the channel already has.

## Gripper

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `GRIP_TYPE` | 0 | 0 None, 1 Servo, 2 EPM, 3 MAVLink | Value 3 (Vortex) is a payload board that releases on `MAV_CMD_DO_GRIPPER` |
| `GRIP_MAV_COMPID` | 0 (not set) | 25 to 99 | With `GRIP_TYPE` 3, the component ID of the payload board. With a value that is not 25 to 99 the aircraft does not arm. The autopilot sends one command for each grab or release, and nothing at boot. Declare the port of the board in `MAV_PAY_PORTS` |

`GRIP_MAV_COMPID` exists only on boards with more than 1 MB of flash. The
Cube Orange+ has it.

## Landing in GUIDED

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `GUID_LAND_HOLD` | 0 s | 0 to 120 s | The time that the aircraft stays armed at ground idle after it detects a landing in GUIDED (F-20, S-82). In this time a takeoff command lifts it again. At the end it disarms, for each position of the throttle stick. 0: the normal rule with `DISARM_DELAY`. Refer to [chapter 7](07-safety-and-operating-rules.md#after-a-touchdown-in-guided) |

This parameter exists on Copter only. It has no effect on a traditional
helicopter.

## Lost position

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `FS_EKF_HOLD_S` | 60 s | 0, or 10 to 600 s | With `FS_EKF_ACTION` 2, the time that the aircraft holds its height with no position before it lands, if no person acts (owner ruling of 2026-12-25). 0: no landing, and the aircraft moves with the wind. In the last descent of a landing the aircraft continues to land with each value. The autopilot uses 10 for a value from 1 to 9, 600 for a value above 600, and 60 for a negative value. In this tree, gate pending. Refer to [chapter 7](07-safety-and-operating-rules.md#a-lost-position-in-a-flight) |

This parameter exists on Copter only. The companion cannot write it (R1).

## Fence

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `FENCE_BRK_WAIT` | -1 (not set) | 0, or 10 to 900 s | With `FENCE_ACTION` 4 (Brake), the time that the aircraft waits in BRAKE for a mode of the pilot (owner ruling of 2026-12-24). Then it returns. 0: no wait and no return with a good battery, as in ArduPilot. With a low battery the aircraft flies straight home (RTL) with each value, and it does not stop at a fence (in this tree, gate pending). The autopilot uses 10 for a value from 1 to 9, 900 for a value above 900, and 300 for a negative value in flight. With `FENCE_ACTION` 4 and a negative value the aircraft does not arm. Refer to [chapter 7](07-safety-and-operating-rules.md#the-wait-in-brake-at-a-fence). The wait after a lost position has this time too, with each `FENCE_ACTION`: with 0 the aircraft does not return after a lost position (in this tree, gate pending) |

This parameter exists on Copter only. Only the station writes it. The
companion cannot write it (R1).

The stop at obstacles has two new parameters. They exist on Copter only, and only
the station writes them. They have no effect while `PRX1_TYPE` is 0. Refer to
[chapter 7](07-safety-and-operating-rules.md#the-stop-at-obstacles).

| Parameter | Default | Values | Description |
|---|---|---|---|
| `AVOID_OBS_STOP` | 0 | 0 or 1 | The setup of a model sets 1. 1: an obstacle slows and stops the aircraft, and never pushes it. The range of the data limits the LOITER speed. 0: the aircraft slides along an obstacle and backs away from it, as in ArduPilot |
| `AVOID_OBS_DELAY` | 0 (not measured) | 0.3 to 5 s | The reaction time of the model and of its sensor. The factory setup measures it before `AVOID_OBS_STOP` is 1, and sets at least 25 % more. **A value that is too small is dangerous: the aircraft can hit the obstacle.** No other rule corrects this. With 0 or less and one of the obstacle functions on, the aircraft does not arm. Such a value in flight acts as 5 s. A larger value makes the aircraft slower |

The Return around obstacles has six parameters, on Copter only. Only the
station writes them. Refer to
[chapter 7](07-safety-and-operating-rules.md#the-return-around-obstacles).

| Parameter | Default | Range | Description |
|---|---|---|---|
| `RTL_OBS_ENABLE` | 0 | 0 or 1 | 1: RTL stops at an obstacle on its way home, waits, climbs and tries again. 0: RTL flies straight home. Read the warning below |
| `RTL_OBS_WAIT` | 5 s | 2 to 60 s | The wait at an obstacle before the climb. The companion computer has this time to propose a way |
| `RTL_OBS_CLIMB` | 30 m | 0 to 100 m | The largest climb because of obstacles, above the height at the start of the return leg. 0, or less than `AVOID_MARGIN`: no climb. The aircraft flies over an obstacle only with `AVOID_MARGIN` above it. If this limit is too low for that, it holds |
| `RTL_OBS_STEP` | 10 m | 1 to 100 m | The height of one climb. `RTL_OBS_CLIMB` stays the limit of all climbs. The speed is `WP_SPD_UP`. If the obstacle data stops in a stop and less than one step of height is left, the aircraft stays there |
| `RTL_OBS_BACK` | 5 m | 0 to 15 m | The flight back on its own track before the climb. The speed is `AVOID_BACKUP_SPD` |
| `RTL_OBS_WAY` | 200 m | 0 to 1000 m | The longest way of the companion computer. If no circle fence and no inclusion zone is on, or if `FENCE_ACTION` is 0, this is the limit of all ways together from the arm to the disarm. 0: each way is refused |

WARNING: While `RTL_OBS_ENABLE` is 1 and an obstacle holds the aircraft, a critical
battery always lands it at that place, also over water. This goes before
`BATT_FS_CRT_ACT`. Do not use this function on a flight over water or over
persons, or select "straight home" before the battery is critical.

- `PRX1_MAX` limits the speed of this return, if it is less than the range of the
  sensor. In the zones of `PRX1_IGN_ANG1` to `PRX1_IGN_WID4` the return has no
  data: use them for a part of the aircraft in the view. LOITER does not use these
  zones, thus the companion computer must also remove this part.
- In such a stop a low battery changes nothing. This goes before
  `BATT_FS_LOW_ACT`.
- If `BATT_FS_CRT_ACT` is 0, there is no landing at a critical battery. After 5
  minutes the aircraft climbs and flies straight home.
- The owner rule is: the aircraft flies back before it climbs. With
  `AVOID_BACKUP_SPD` 0 or `RTL_OBS_BACK` 0 there is no flight back, and the climb
  starts at the place of the stop. Only the setup of a model can do this.

The return after a fence stop needs these values:

| Parameter | Value | Why |
|---|---|---|
| `BATT_FS_LOW_ACT` | 2 (RTL) | The straight line home with a low battery. With 0 or 7, the fence rule selects RTL in the wait. With each other value, that action comes |
| `SRTL_POINTS` | Not 0 | With 0 there is no way back on the same way |
| `RTL_ALT_FINAL_M` | 0 | With a value above 0 the aircraft hovers at home and does not land |
| `FENCE_OPTIONS` | Bit 0 clear | With this bit the pilot cannot select a mode in the wait |

## Remote ID

These are upstream parameters. This firmware changes `DID_ENABLE` and
`DID_OPTIONS`. Only the station writes them.

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `DID_ENABLE` | 0 | 0 Off, 1 On | Remote ID. A change acts after a reboot |
| `DID_CANDRIVER` | 0 | 0 None, 1, 2 | The DroneCAN driver of the module |
| `DID_MAVPORT` | -1 | -1 None, 0 to 6 | The serial port of a MAVLink module. Keep -1: the aircraft refuses the messages of such a module |
| `DID_OPTIONS` | 0 | Bitmask | Bit 0: refuse the arm while the data is not complete. Bit 1: permit a position that does not come from the GPS. Bit 2: no effect in this firmware |

[Chapter 3](03-from-build-to-aircraft.md#set-up-remote-id) gives the setup.

## Landing pad

These parameters exist on Copter only. They have an effect only with
`PLND_ENABLED` 1. The default is 0, and the aircraft do not set it. Only the
station writes them. A value outside the range acts as the nearest limit, so
no value switches a limit off.
[Chapter 7](07-safety-and-operating-rules.md#the-landing-pad) gives the rule.

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `PLND_LIM_DIST` | 5 m | 1 to 10 m | The largest distance from the start of the landing to the pad. A pad that is farther away is not used |
| `PLND_LIM_TIME` | 20 s | 1 to 60 s | The total time in one landing in which the pad can stop or slow the descent |
| `PLND_LIM_JUMP` | 1 m | 0.3 to 5 m | The largest step of the position of the pad |
| `PLND_LIM_SPD` | 1 m/s | 0.3 to 2 m/s | The largest horizontal speed to the pad. A landing uses the pad only after the aircraft was at this speed or slower |
| `PLND_LIM_ALT` | 0.5 m | 0.3 to 30 m | Below this height the aircraft goes straight down. For a load that hangs below the aircraft, add the length of its line. The value must be lower than the range of the downward rangefinder. If not, the aircraft never uses the pad |
| `PLND_LIM_ERR` | 0.5 m | 0.3 to 2 m | The aircraft reached the pad, the start height or the planned drop point if its error is not larger than this |
| `FENCE_MARGIN_XY` | 0 | 0 to 50 m | The smallest distance from the pad to the edge of the fence. With 0, `FENCE_MARGIN` (2 m by default) applies |
| `RNGFND1_GNDCLR` | 0.1 m | 0.05 to 1.5 m | The distance that the downward rangefinder shows on the ground. Measure it on each model and set it. The aircraft subtracts it from the reading |

If you switch the function on, also set `PLND_TYPE`, and make sure that a
downward rangefinder operates. The setup of the model selects the other two
values. The table shows the values for an aircraft that never climbs or holds
after a lost pad:

| Parameter | Value | Why |
|---|---|---|
| `PLND_TYPE` | 1 | The pad data comes from the companion |
| `PLND_STRICT` | 0 | After a lost pad the aircraft lands straight down. The ArduPilot default is 1: the aircraft climbs and looks for the pad again, and it holds |
| `PLND_RET_MAX` | 0 | No climb after a lost pad. The ArduPilot default is 4 |

### A landing pad that moves

These parameters have an effect only with bit 0 of `PLND_OPTIONS`. Keep
`PLND_MOV_SPD` 0 on each aircraft until a real test of its model is complete.
[Chapter 7](07-safety-and-operating-rules.md#a-landing-pad-that-moves) gives the
rule.

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `PLND_MOV_SPD` | 0 | 0 to 10 m/s | The largest speed of the pad. With 0 the aircraft does not use a pad that moves |
| `PLND_MOV_DIST` | 0 | 0 to 300 m | The largest distance from the start of the landing to the pad. With 0, `PLND_LIM_DIST` applies |
| `PLND_MOV_ACC` | 0.5 m/s/s | 0.1 to 3 m/s/s | The largest change of the velocity of the pad. The estimator has a limit too: about 0.6 m/s/s with 10 measurements in each second, and 1.4 m/s/s with 50. A faster change counts as a jump, also with a larger value |
| `PLND_MOV_RSPD` | 0.3 m/s | 0.1 to 1 m/s | The largest speed relative to the pad at `PLND_LIM_ALT`. With a larger speed the aircraft waits at this height |
| `PLND_MOV_LOST` | 0 | 0 to 5 | The action after a lost pad. 0: not selected, and the aircraft does not use a pad that moves. 1: climb, hold, one new try, then return. 2: climb, hold, then return. 3: climb, new tries at the predicted place, then return. 4: land straight down. 5: return at once |
| `PLND_MOV_HOLD` | 20 s | 1 to 900 s | The time of the hold after a lost pad |
| `PLND_MOV_TRY` | 1 | 1 to 5 | The largest number of new tries in one flight, for `PLND_MOV_LOST` 3 |
| `PLND_MOV_BATT` | 0 | 0, 1 | The action with a critical battery after a lost pad. 0: land straight down. 1: return. If the landing never used a pad, there is no return: the aircraft lands |

Also set these parameters:

- `PLND_EST_TYPE` 1. Only this estimator gives the velocity of the pad.
- `WP_SPD` larger than the sum of `PLND_MOV_SPD` and `PLND_LIM_SPD`.
- A circle fence or an inclusion zone that is on, with a `FENCE_ACTION` that
  is not 0.
- `PLND_ALT_MAX` higher than the highest part of the ship. The aircraft waits
  at this height until it sees the pad.

## Notify

| Parameter | Default | Values | Description |
|---|---|---|---|
| `NTF_BOOT_TUNE` | 0 | -1 Silent, 0 ArduPilot, 1 Vortex, 2 File | The tune that the buzzer plays at boot. 1 is the Vortex tune `MFMLT200L32V60O4CEG>CEG>CEG8`. 2 plays the first line of `APM/boot_tune.txt` on the microSD card. If the file is missing or empty, it plays the ArduPilot tune. Without a microSD card, the no-card warning plays |

## Upstream parameters that the Vortex setup pins

These parameters are upstream. The Vortex setup and the airframe gate test
need specific values for them.

| Parameter | Value | Why |
|---|---|---|
| `MAV_GCS_SYSID` | 255 | The system ID of the Vortex ground station |
| `MAV_SYSID` | The value in the admission record (SENTINEL 1, Ranger 2) | Unique on one station |
| `SCR_ENABLE` | 1 | Runs the scripts on the microSD card |
| `SCR_LD_CHECKSUM` | The pin of the scripts on the microSD card ([chapter 3](03-from-build-to-aircraft.md#the-script-checksum-pin)) | A changed script stops the scripts of the microSD card and arming |
| `SCR_RUN_CHECKSUM` | -1 | A script that stops does not block arming |
| `ARMING_RUDDER` | 2 | The sticks arm and disarm. Necessary for the S-59 policy "none" |
| `GRIP_AUTOCLOSE` | 0 | With the servo or EPM type, any other value makes the Cube grab by itself. With `GRIP_TYPE` 3 it has no effect |
| `FS_OPTIONS` | Bit 3 set, bit 5 clear | Bit 3: no failsafe changes a landing into a return ([chapter 7](07-safety-and-operating-rules.md#a-failsafe-in-a-landing)). Bit 5 releases the gripper in a failsafe |
| `FLIGHT_OPTIONS` | Bit 2 clear | Bit 2 releases the gripper on thrust loss |
| `FENCE_TYPE` | Bit 3 clear | The fence floor is never used (S-75) |
| `PILOT_SPD_DN` | 1.5 m/s | Interim rule for the land detector problem (F-16) |
| `DDS_RC_CUT_CH` | The channel of the cut-off switch | On each aircraft with a companion. Without it the aircraft does not arm (S-90) |
| `DDS_OPTIONS` | 0 | The option for no RC receiver is not for SENTINEL |
| `DDS_ALT_MIN` | 2 m (the default) | The altitude floor of the companion (S-102) |
