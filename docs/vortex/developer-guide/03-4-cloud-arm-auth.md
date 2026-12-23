# 3.4 Cloud arming lock

[Back to chapter 3](03-architecture.md)

The reference is
[libraries/AP_Scripting/applets/vortex_cloud_arm_auth.md](../../../libraries/AP_Scripting/applets/vortex_cloud_arm_auth.md).
This section gives the parts in C++ and the rules for a change.

## What it does and why

The Lua applet `vortex_cloud_arm_auth.lua` lets the Vortex ground station
authorise each arm of a cloud-commanded flight (vortex-contracts
`cloud-gcs-c2-relay` section 8.6.3). The station writes `VDCA_ENABLE` 1 when
it applies a cloud session. Then arming is refused ("Cloud: launch not
authorised") until a valid `MAV_CMD_ARM_AUTHORIZATION_REQUEST` (3001)
arrives on a signed channel. A 3001 opens a window of 5 seconds for one arm.

The owner set these limits on the lock (request F-4):

- It must never block an arm when `VDCA_ENABLE` is 0 and the script runs.
  (The companion never arms: S-125.)
- The script clears `VDCA_ENABLE` at every boot. A cloud session never
  survives a reboot.
- Start-up is fail-open: a script that cannot start leaves arming as it is.
- The pilot's physical sticks and switches always bypass the lock.

Each "passed" answer of the script is valid for 2 s
(`set_aux_auth_timeout()`). The script repeats it in each run. If the script
stops, the station cannot arm ("Waiting for auxiliary authorisation"), and
the sticks can. One run of the script reads at most 8 messages.

## Parts of the feature

| Part | File | Purpose |
|---|---|---|
| The applet | `libraries/AP_Scripting/applets/vortex_cloud_arm_auth.lua` | The lock logic. Parameter table key 75, prefix VDCA_ |
| `get_aux_auth_id_if_free()` | `libraries/AP_Arming/AP_Arming.cpp` | Returns false when no auxiliary authorisation id is free, instead of a refusal of every arm with "Too many auxiliary authorisers" |
| `set_aux_auth_pilot_exempt()` | `libraries/AP_Arming/AP_Arming.cpp` | Marks one auxiliary authorisation id that a pilot arm skips |
| `pilot_arming_in_progress()`, `aux_auth_skipped_for_pilot()` | `libraries/AP_Arming/AP_Arming.cpp` | True only for an arm by the physical receiver |
| `PhysicalSwitchArming` | `libraries/RC_Channel/RC_Channel.cpp` | Tells `AP_Arming` that a physical RC switch, not MAVLink, a script or a button, started an aux-switch arm |
| `gcs:channel_signing_active()` | `libraries/GCS_MAVLink/GCS.h` | True if a channel drops unsigned messages |
| Lua bindings | `libraries/AP_Scripting/generator/description/bindings.desc`, `libraries/AP_Scripting/docs/docs.lua` | The three Vortex bindings above |
| `set_aux_auth_timeout()` | `libraries/AP_Arming/AP_Arming.cpp` | A time limit for a "passed" state. A test: `libraries/AP_Arming/tests/test_aux_auth_timeout.cpp` |
| ROMFS embed | `libraries/AP_HAL_ChibiOS/hwdef/CubeOrangePlus/hwdef.dat` | The script and its three MAVLink modules are in the Cube Orange+ image, so they are part of the build identity |

### The pilot exemption

The pilot outranks the cloud. `AP_Arming::pilot_arming_in_progress()` is
true only when all of these are true:

- the arm runs in the main thread;
- no RC override is active (RC_CHANNELS_OVERRIDE and MANUAL_CONTROL drive
  the same channels);
- for a switch arm, a physical RC switch triggered it.

MAV_CMD_DO_AUX_FUNCTION, `rc:run_aux_function()` and buttons use the same
arming method, but they still need the authorisation.

The exemption covers only the cloud lock. Commit `55eeb4dc98` fixed a
regression that CI found in F-4: stick and switch arming skipped every
auxiliary authorisation, not only the cloud lock. The test
`VortexCloudArmAuthPilotScope` now proves that another script's arming
check still applies to the sticks.

## Parameters

| Parameter | Written by | Description |
|---|---|---|
| `VDCA_ENABLE` | The ground station | 0: arming is not affected. 1 (or any value that is not 0): arming needs a 3001. Cleared to 0 at every boot |
| `VDCA_STATE` | The script | 1 when the lock is in force, 0 when it is off. The station reads it back to confirm the lock |
| `SCR_ENABLE` | Setup | 1 runs the scripts, this one too |
| `SCR_LD_CHECKSUM` | Setup | Pinned to the airframe's script set (this script and the SD card scripts) |
| `SCR_RUN_CHECKSUM` | Setup | Stays -1 |

The companion cannot write a VDCA_ parameter or `SCR_LD_CHECKSUM` over
MAVLink or DDS, because they have no row in its parameter table (R1). It
cannot stop or restart the scripts (CR-0003)
([section 3.2](03-2-mavlink-rules.md)).

## Rules for a change to the script

The script bytes are part of the trust chain. A change to the script has
these effects:

1. The CRC changes, so every `SCR_LD_CHECKSUM` pin changes. Calculate each
   airframe pin again from the final script.
2. The Cube Orange+ image changes, because the script is in ROMFS. So the
   build identity changes.
3. The station and the cloud must know the new checksum before an aircraft
   flies with it.

Keep these properties in each change:

- The script must be the only script that reads MAVLink
  (`mavlink:receive_chan`). All scripts share one receive buffer.
- Everything that can fail at start-up happens before the script takes its
  auxiliary authorisation id.
- A Lua error does not stop the script. While `VDCA_ENABLE` is not 0 it
  refuses arming. When `VDCA_ENABLE` is 0 it permits arming again.
- Airframe scripts must not use parameter table key 75.

## Recorded residual risks

The applet document lists these. Do not remove them from the list unless a
change removes the risk.

- A MAVLink force-arm from the signed station or USB skips every pre-arm
  check, this one too.
- The script polls every 100 ms. An arm and a disarm in one poll can leave
  the window open for a second arm within its 5 s.
- An arm less than 100 ms after `VDCA_ENABLE` changes from 0 to 1 is not refused
  yet.
- If scripting is stopped, station arms are refused until scripting starts
  again or the vehicle reboots. The sticks still arm.

## Tests

| Test | Vehicles | What it proves |
|---|---|---|
| `VortexCloudArmAuth` | Copter, Plane, QuadPlane | A cloud launch arms only after a valid 3001 from a signed link |
| `VortexCloudArmAuthChecksum` | Copter, Plane | With the checksums pinned, an extra SD script that passes every aux auth fails the pre-arm checks |
| `VortexCloudArmAuthFailOpen` | Copter, Plane | A script that cannot start says so, and arming is not affected |
| `VortexCloudArmAuthPilotScope` | Copter, Plane | The sticks skip only the cloud lock, not other scripts' checks |
| `VortexCloudArmAuthCompanion` | Copter, Plane | The companion cannot write `VDCA_ENABLE` and cannot stop or restart the scripts. The lock stays |
| `VortexCloudArmAuthPilotOnly` | Copter, Plane | Only the physical receiver outranks the lock: DO_AUX_FUNCTION and RC overrides do not |
| `VortexCloudArmAuthRestartInFlight` | Copter | A restart of the script in flight clears `VDCA_ENABLE` and does not affect the flight |
| fw-e2e phase vdca | Copter | The companion flights with the script installed and `VDCA_ENABLE` 0 ([chapter 4](04-tests.md)) |

The test scripts `vdca_other_aux_auth.lua` and `vdca_rogue_aux_auth.lua` in
`libraries/AP_Scripting/tests` supply the other auxiliary authorisers.
