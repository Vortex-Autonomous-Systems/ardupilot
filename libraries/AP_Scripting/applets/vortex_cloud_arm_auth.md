# Vortex cloud arming authorisation

`vortex_cloud_arm_auth.lua` lets the Vortex ground station authorise each
arm of a cloud-commanded flight (vortex-contracts `cloud-gcs-c2-relay`
section 8.6.3). Pilot-flown flights arm normally.

The Cube Orange+ build of the Vortex fork embeds the script and the MAVLink
modules it uses in ROMFS. It runs when `SCR_ENABLE` is 1.

## Parameters

- `VDCA_ENABLE`: 0 leaves arming unaffected. 1 refuses arming ("Cloud:
  launch not authorised") until the station authorises it. The station writes
  1 when it applies a cloud session and 0 at take-back. Any other non-zero
  value also enforces.
- `VDCA_STATE` (written by the script): 1 once the lock is in force, 0 once
  it is off. The station reads it back to confirm a lock it applied.

## How it works

- At boot the script takes an auxiliary arming authorisation id, blocks the
  core's handling of `MAV_CMD_ARM_AUTHORIZATION_REQUEST` (3001), and listens
  for `COMMAND_LONG`.
- A 3001 authorises one arm within 5 seconds when all of these hold:
  `VDCA_ENABLE` is not 0; it arrived on a channel that is not 0 (USB) and
  that enforces signing, i.e. a signing key is loaded for it
  (`gcs:channel_signing_active()`, Vortex fork). Without a key, or with
  `MAV<n>_OPTIONS` bit 0 set at boot, the channel accepts unsigned messages
  and its 3001 is refused. The sender is `MAV_GCS_SYSID`; `target_system`
  and `param1` are this vehicle's `MAV_SYSID`.
- The script answers every 3001 with a `COMMAND_ACK`: ACCEPTED with
  `result_param2` = 5 (the window in seconds), otherwise DENIED. The station
  arms only on ACCEPTED, so the answer also shows the script is running.
- The window closes at the first arm or after 5 seconds.
- When `VDCA_ENABLE` changes, the script sets `VDCA_STATE` and sends
  "Cloud: arming lock on" or "Cloud: arming lock off" once, in the same tick
  and after the aux auth state for it is set. The station confirms the lock
  with `VDCA_STATE` 1 (it can read it again; a STATUSTEXT can be lost)
  before it treats a session as locked or sends a 3001.
- Each "passed" answer of the script is valid for 2 seconds, and the script
  repeats it every 100 ms (`arming:set_aux_auth_timeout()`, Vortex fork). If
  the script stops, arming is refused with "Waiting for auxiliary
  authorisation", also while `VDCA_ENABLE` is 0. The sticks and an RC switch
  still arm.
- One run of the script reads at most 8 messages.
- A Lua error does not stop the script: it refuses arming while
  `VDCA_ENABLE` is not 0, allows it again once `VDCA_ENABLE` is 0, and
  carries on.
- Messages other scripts registered for on the shared receive buffer are
  skipped without decoding.

## What it never blocks

- With `VDCA_ENABLE` 0, and while the script runs, every arming method works
  exactly as without the script: GCS (MAVLink) arm, stick (rudder) arm and
  switch arm. The companion never arms.
- At boot the script clears `VDCA_ENABLE` to 0: a cloud session never
  survives a reboot, so a lock left on by a power loss cannot keep the pilot
  from arming. A cloud launch after a reboot needs the station to apply the
  session again; until then its 3001 is refused and the launch fails safe.
- Everything that can fail at start-up happens before the script takes its
  auxiliary authorisation id, and it marks the id passed straight away. A
  script that fails to start leaves arming untouched. If all three aux auth
  ids are taken, it does not start (`arming:get_aux_auth_id_if_free()`)
  instead of refusing every arm with "Too many auxiliary authorisers".
- The pilot outranks the cloud: arming with the sticks or an RC switch skips
  this script's authorisation even while `VDCA_ENABLE` is 1 (the script
  calls the Vortex fork's `arming:set_aux_auth_pilot_exempt()` on its id).
  Every other pre-arm check still applies, including other scripts'
  auxiliary authorisations, such as `arming-checks.lua`.
- "The pilot" is the physical receiver only (`AP_Arming::pilot_arming_in_progress`):
  the arm runs in the main thread, no RC override is active
  (`RC_CHANNELS_OVERRIDE` and `MANUAL_CONTROL` from a ground station drive
  the same channels; the companion can send neither), and a switch arm came
  from a physical RC switch.
  `MAV_CMD_DO_AUX_FUNCTION`, `rc:run_aux_function()` and buttons use the
  same arming method but still need the authorisation.
- It only takes part in the arming checks. Disarming, the motor emergency
  stop, flight termination, the parachute, failsafes, the fence, mode
  changes, RC control and all MAVLink and DDS traffic are not affected, and
  nothing changes once the vehicle is armed.

## Requirements and limits

- It must be the only script that reads MAVLink (`mavlink:receive_chan`):
  received messages go to one buffer that all scripts share.
- Parameter table key 75 (`VDCA_`). Airframe scripts must not use it.
- Pin `SCR_LD_CHECKSUM` to the airframe's script set (this script plus its
  SD-card scripts). With an added, changed or missing script no script of the
  SD card runs, and the pre-arm check fails. This script is in ROMFS and
  runs. The value is the sum of (CRC32 + 1) of each script, masked to 23 bits
  (`AP_Scripting_checksum.h`). With a pin, a script can load a module only
  from ROMFS.
  `SCR_RUN_CHECKSUM` stays -1 (vortex-contracts `scripting_checksums.json`
  and the per-airframe pins).
- A MAVLink force-arm from the signed ground station (or USB) skips every
  pre-arm check, this one included. That is a recorded residual risk. The
  companion and any other unsigned link cannot force-arm, and cannot write
  `VDCA_ENABLE` (`VDCA_` is protected from the companion, over MAVLink and
  DDS).
- The script sees an arm by polling every 100 ms. An arm and disarm both
  inside one poll could leave the window open for a second arm within its
  5 s, and an arm within 100 ms of `VDCA_ENABLE` going 0 to 1 (before
  "Cloud: arming lock on") is not yet refused. Recorded residual risks.
- Only the signed ground station or USB can stop scripting: `MAV_CMD_SCRIPTING`
  from the companion or an unsigned link is refused. If scripting is
  stopped, GCS arming is refused until scripting restarts or the vehicle
  reboots, also if `VDCA_ENABLE` is then written 0. Sticks still arm. Restart
  scripting or reboot to clear it.
