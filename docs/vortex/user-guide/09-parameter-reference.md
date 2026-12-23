# 9. Parameter reference

[Contents](README.md) | Previous: [8. Logs and troubleshooting](08-logs-and-troubleshooting.md) |
Next: [10. Limits and pending changes](10-limits-and-pending-changes.md)

This chapter lists each parameter that the Vortex commits add or change. The
data comes from the `@Param` documentation in the code. All other parameters
are upstream ArduPilot 4.7: refer to the
[Copter parameter list](https://ardupilot.org/copter/docs/parameters.html).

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
| `DDS_SP_TIMEOUT` | 500 ms | 0 to 10000 ms, step 50 | The setpoint timeout. If a streamed setpoint stops for longer than this, the vehicle holds position. The companion stays in control. 0 disables |
| `DDS_HB_TIMEOUT` | 5000 ms | 0 to 30000 ms, step 100 | The heartbeat time limit. If the companion flies the aircraft and no new heartbeat comes for longer than this, `DDS_LOSS_ACT` occurs. The companion flies again after its next heartbeat, a disarm, or a new selection of GUIDED. 0 disables |
| `DDS_LOSS_ACT` | 0 | 0 Hold, 1 RTL, 2 Land | The action when the heartbeat or the DDS link stops while the companion flies the armed vehicle. RTL tries SMART_RTL first. If RTL is not possible, Land, then Hold |
| `DDS_RC_CUT_CH` | 0 | 0 to 16 | The RC channel of the pilot's cut-off switch. At 1700 or more, the companion does not fly the aircraft, and the autopilot refuses its commands and mode changes over DDS and MAVLink. The switch goes off after 0.5 s at 1500 or less with valid RC input. With 0 and `DDS_ENABLE` 1 the aircraft does not arm, unless `DDS_OPTIONS` bit 2 is set |
| `DDS_UPD_LOCK` | 0 s | 0 to 1800 s | The update lock (S-150). The companion sets it before an update install and sets 0 after it. Above 0 the aircraft does not arm, the RC included. The aircraft counts it down each second. It stays after a reboot, but a watchdog reset in flight clears it. The companion writes a value above 0 only while disarmed. You can set 0 to end it. At the end of its time the aircraft sends "Update lock expired" |
| `DDS_ALT_MIN` | 2 m | -1 to 1000 m | The altitude floor of the companion, above home (S-102). The autopilot refuses a position target of the companion below it. It is not a fence, and it does not act on the pilot or on the ground station. It does not apply to Rover. A negative value disables it |
| `DDS_SERVO_MASK` | 0 | Bitmask, channels 1 to 16 | The servo outputs that the companion can drive. A channel with a flight control function is always refused |
| `DDS_IF_VER` | 4 | Read only | The companion interface version (S-120). 4: DDS control 0.4.x and MAVLink profile 0.7.x. The companion does not fly the aircraft with a value that it does not know |
| `DDS_IMU_MS` | 100 ms | 5 to 1000 ms | The period of the IMU topic. Upstream uses 5 ms. A shorter period than 5 ms is never used |
| `DDS_TIME_MS` | 100 ms | 10 to 1000 ms | The period of the topic `/ap/time`. Upstream uses 10 ms. A shorter period than 10 ms is never used |
| `DDS_CLK_MS` | 100 ms | 10 to 1000 ms | The period of the topic `/ap/clock`. Upstream uses 10 ms. A shorter period than 10 ms is never used |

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
| `GRIP_MAV_COMPID` | 26 | 25 to 99 | With `GRIP_TYPE` 3, the component ID of the payload board. The autopilot sends one command for each grab or release, and nothing at boot. Declare the port of the board in `MAV_PAY_PORTS` |

`GRIP_MAV_COMPID` exists only on boards with more than 1 MB of flash. The
Cube Orange+ has it.

## Landing in GUIDED

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `GUID_LAND_HOLD` | 0 s | 0 to 120 s | The time that the aircraft stays armed at ground idle after it detects a landing in GUIDED (F-20, S-82). In this time a takeoff command lifts it again. At the end it disarms, for each position of the throttle stick. 0: the normal rule with `DISARM_DELAY`. Refer to [chapter 7](07-safety-and-operating-rules.md#after-a-touchdown-in-guided) |

This parameter exists on Copter only. It has no effect on a traditional
helicopter.

## Fence

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `FENCE_BRK_WAIT` | 300 s | 0, or 10 to 900 s | With `FENCE_ACTION` 4 (Brake), the time that the aircraft waits in BRAKE for a mode of the pilot (owner ruling of 2026-12-24). Then it returns. 0: no return, as in ArduPilot. The autopilot uses 10 for a value from 1 to 9, 900 for a value above 900, and 300 for a negative value. Refer to [chapter 7](07-safety-and-operating-rules.md#the-wait-in-brake-at-a-fence) |

This parameter exists on Copter only. Only the station writes it. The
companion cannot write it (R1).

The return needs these values:

| Parameter | Value | Why |
|---|---|---|
| `BATT_FS_LOW_ACT` | 2 (RTL) | The straight line home with a low battery. With 0 or 7, the fence rule selects RTL in the wait. With each other value, that action comes |
| `SRTL_POINTS` | Not 0 | With 0 there is no way back on the same way |
| `RTL_ALT_FINAL_M` | 0 | With a value above 0 the aircraft hovers at home and does not land |
| `FENCE_OPTIONS` | Bit 0 clear | With this bit the pilot cannot select a mode in the wait |

## Notify

| Parameter | Default | Values | Description |
|---|---|---|---|
| `NTF_BOOT_TUNE` | 1 | -1 Silent, 0 ArduPilot, 1 Vortex, 2 File | The tune that the buzzer plays at boot. 1 is the Vortex tune `MFMLT200L32V60O4CEG>CEG>CEG8`. 2 plays the first line of `APM/boot_tune.txt` on the microSD card. If the file is missing or empty, it plays the Vortex tune. Without a microSD card, the no-card warning plays |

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
