# Vortex cloud arming authorisation

`vortex_cloud_arm_auth.lua` lets the Vortex ground station authorise each
arm of a cloud-commanded flight (vortex-contracts `cloud-gcs-c2-relay`
section 8.6.3). Pilot-flown flights arm normally.

The Cube Orange+ build of the Vortex fork embeds the script and the MAVLink
modules it uses in ROMFS. It runs when `SCR_ENABLE` is 1.

## Parameters

- `VDCA_ENABLE`: 0 leaves arming unaffected. 1 refuses arming ("Cloud:
  launch not authorised") until the station authorises it. The station writes
  1 when it applies a cloud session and 0 at take-back.

## How it works

- At boot the script takes an auxiliary arming authorisation id, blocks the
  core's handling of `MAV_CMD_ARM_AUTHORIZATION_REQUEST` (3001), and listens
  for `COMMAND_LONG`.
- A 3001 authorises one arm within 5 seconds when all of these hold:
  `VDCA_ENABLE` is 1; it arrived on a channel that is not 0 (USB) and whose
  `MAV<n>_OPTIONS` bit 0 is clear (signing enforced); the sender is
  `MAV_GCS_SYSID`; `target_system` and `param1` are this vehicle's
  `MAV_SYSID`.
- The script answers every 3001 with a `COMMAND_ACK`: ACCEPTED with
  `result_param2` = 5 (the window in seconds), otherwise DENIED. The station
  arms only on ACCEPTED, so the answer also shows the script is running.
- The window closes at the first arm or after 5 seconds.
- A Lua error does not stop the script: it refuses arming while
  `VDCA_ENABLE` is 1 and carries on.

## What it never blocks

- With `VDCA_ENABLE` 0 every arming method works exactly as without the
  script: GCS (MAVLink) arm, DDS arm from the companion, stick (rudder) arm
  and switch arm.
- At boot the script clears `VDCA_ENABLE` to 0: a cloud session never
  survives a reboot, so a lock left on by a power loss cannot keep the pilot
  from arming. A cloud launch after a reboot needs the station to apply the
  session again; until then its 3001 is refused and the launch fails safe.
- Everything that can fail at start-up happens before the script takes its
  auxiliary authorisation id, and it marks the id passed straight away. A
  script that fails to start leaves arming untouched.
- The pilot outranks the cloud: arming with the sticks or an RC switch skips
  this script's authorisation even while `VDCA_ENABLE` is 1 (the script
  calls the Vortex fork's `arming:set_aux_auth_pilot_exempt()` on its id).
  Every other pre-arm check still applies, including other scripts'
  auxiliary authorisations, such as `arming-checks.lua`.
- It only takes part in the arming checks. Disarming, the motor emergency
  stop, flight termination, the parachute, failsafes, the fence, mode
  changes, RC control and all MAVLink and DDS traffic are not affected, and
  nothing changes once the vehicle is armed.

## Requirements and limits

- It must be the only script that reads MAVLink (`mavlink:receive_chan`):
  received messages go to one buffer that all scripts share.
- Parameter table key 75 (`VDCA_`). Airframe scripts must not use it.
- Pin `SCR_LD_CHECKSUM` and `SCR_RUN_CHECKSUM` to the airframe's script set
  (this script plus its SD-card scripts), so an added or changed script, or
  scripting stopping, fails the pre-arm checks.
- A MAVLink force-arm skips every pre-arm check, this one included; MAVLink
  signing is the guard. The signing-exempt companion channel can also write
  `VDCA_ENABLE` 0. Both are recorded residual risks.
