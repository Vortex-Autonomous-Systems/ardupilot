# 9. Parameter reference

[Contents](README.md) | Previous: [8. Logs and troubleshooting](08-logs-and-troubleshooting.md) |
Next: [10. Limits and pending changes](10-limits-and-pending-changes.md)

This chapter lists each parameter that the Vortex commits add or change. The
data comes from the `@Param` documentation in the code. All other parameters
are upstream ArduPilot 4.7: refer to the
[Copter parameter list](https://ardupilot.org/copter/docs/parameters.html).

The Vortex commits do not change the default value of an upstream
parameter. They add values to `GRIP_TYPE` and a bit to `MAVn_OPTIONS`.

The companion can never change a parameter in this chapter. Refer to
[chapter 5](05-companion-control.md#protected-parameters).

## Companion control (DDS)

These parameters exist only in a build with DDS. The Cube Orange+ fleet
image has DDS. The watchdog and topic period parameters take effect at once,
without a reboot.

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `DDS_OPTIONS` | 0 | Bitmask. Bit 0: Implicit authority. Bit 1: Allow parameter changes | Bit 0: a companion command takes the authority without a request, and the heartbeat is enforced only after the first one. For older clients only. Bit 1: a companion with authority can change parameters that are not protected. Keep 0 on an aircraft that flies |
| `DDS_SP_TIMEOUT` | 500 ms | 0 to 10000 ms, step 50 | Stage 1 of the watchdog. If a streamed setpoint stops for longer than this, the vehicle holds position. 0 disables |
| `DDS_HB_TIMEOUT` | 5000 ms | 0 to 30000 ms, step 100 | Stage 2 of the watchdog. If the companion heartbeat stops for longer than this, the authority is removed and `DDS_LOSS_ACT` occurs. 0 disables |
| `DDS_LOSS_ACT` | 0 | 0 Hold, 1 RTL, 2 Land | The action when the heartbeat stops while the companion flies the armed vehicle in GUIDED. RTL tries SMART_RTL first. If RTL is not possible, Land, then Hold |
| `DDS_RC_CUT_CH` | 0 | 0 to 16 | The RC channel of the pilot's cut-off switch. Above 1700, the companion loses its authority and the autopilot ignores its commands. 0 disables |
| `DDS_SERVO_MASK` | 0 | Bitmask, channels 1 to 16 | The servo outputs that the companion can drive. A channel with a flight control function is always refused |
| `DDS_IMU_MS` | 100 ms | 5 to 1000 ms | The period of the IMU topic. Upstream uses 5 ms. A shorter period than 5 ms is never used |
| `DDS_TIME_MS` | 100 ms | 10 to 1000 ms | The period of the topic `/ap/time`. Upstream uses 10 ms. A shorter period than 10 ms is never used |
| `DDS_CLK_MS` | 100 ms | 10 to 1000 ms | The period of the topic `/ap/clock`. Upstream uses 10 ms. A shorter period than 10 ms is never used |

## MAVLink signing and ports

| Parameter | Default | Range or values | Description |
|---|---|---|---|
| `MAV_CC_PORT` | -1 | -1 None, 1 to 9 SERIAL1 to SERIAL9, 21 to 24 NET_P1 to NET_P4 | The port of the companion computer's MAVLink link. With a signing key, this port can accept unsigned messages without a pre-arm failure |
| `MAV_ADSB_PORT` | -1 | Same as `MAV_CC_PORT` | The port of a MAVLink 1 ADS-B receiver, which cannot sign. Declare it only for a receiver installed in the airframe |
| `MAV_PAY_PORTS` | 0 | Bitmask: bits 1 to 9 SERIAL1 to SERIAL9, bits 21 to 24 NET_P1 to NET_P4 | The ports of the payload boards. Each such port can accept unsigned messages, with the strict payload rules. SERIAL0 is never a payload port |
| `MAVn_OPTIONS` | 0 | Upstream bitmask, plus bit 14 | Bit 14 (Vortex): this link is the companion computer's. RC overrides and manual control from it are refused, and its messages are restricted. A change needs a reboot |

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

## Cloud arming lock (Lua script)

These parameters exist only when `vortex_cloud_arm_auth.lua` runs. The
script makes them at boot (parameter table key 75).

| Parameter | Default | Values | Description |
|---|---|---|---|
| `VDCA_ENABLE` | 0 | 0 Off, 1 Enforce | 1 stops each arm until the station authorises it with `MAV_CMD_ARM_AUTHORIZATION_REQUEST` (3001) on a signed link. The sticks and physical RC switches always arm. The station writes it. The script clears it at each boot |
| `VDCA_STATE` | 0 | 0 Off, 1 Enforcing | Read only. The script writes it. 1 when the lock is in force |

## Notify

| Parameter | Default | Values | Description |
|---|---|---|---|
| `NTF_BOOT_TUNE` | 1 | -1 Silent, 0 ArduPilot, 1 Vortex, 2 File | The tune that the buzzer plays at boot. 1 is the Vortex tune `MFMLT200L32V60O4CEG>CEG>CEG8`. 2 plays the first line of `APM/boot_tune.txt` on the microSD card. If the file is missing or empty, it plays the Vortex tune. Without a microSD card, the no-card warning plays |

## Upstream parameters that the Vortex setup pins

These parameters are upstream. The Vortex setup and the airframe gate test
need specific values for them.

| Parameter | Value | Why |
|---|---|---|
| `MAV_GCS_SYSID` | 255 | The system ID of the Vortex ground station. The cloud arming lock accepts 3001 only from it |
| `MAV_SYSID` | The value in the admission record (SENTINEL 1, Ranger 2) | Unique on one station |
| `SCR_ENABLE` | 1 | Runs the scripts, also the cloud arming lock |
| `SCR_LD_CHECKSUM` | The pin of the script set | A changed script stops arming |
| `SCR_RUN_CHECKSUM` | -1 | A script that stops does not block arming |
| `ARMING_RUDDER` | 2 | The sticks arm and disarm. Necessary for the S-59 policy "none" |
| `GRIP_AUTOCLOSE` | 0 | Any other value makes the Cube grab by itself |
| `FS_OPTIONS` | Bit 5 clear | Bit 5 releases the gripper in a failsafe |
| `FLIGHT_OPTIONS` | Bit 2 clear | Bit 2 releases the gripper on thrust loss |
| `FENCE_TYPE` | Bit 3 clear | The fence floor is never used (S-75) |
| `PILOT_SPD_DN` | 1.5 m/s | Interim rule for the land detector problem (F-16) |
| `DDS_RC_CUT_CH` | The channel of the cut-off switch | On each aircraft with a companion |
