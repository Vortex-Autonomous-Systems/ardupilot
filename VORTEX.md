# Vortex Autonomous Systems fork of ArduPilot

This repository is ArduPilot with the changes the Vortex fleet needs. This
file describes how the branches are laid out and how a firmware build gets
from here onto a drone.

## Branches

| Branch | What it is | How it moves |
|---|---|---|
| `vortex/fleet-4.7` (default) | The firmware for every Vortex drone (SENTINEL, Ranger and later models): ArduPilot `Copter-4.7.3` plus the Vortex commits | It takes a candidate head by fast-forward, only after the gate of that head is green and the owner approves. It is never rebased, squashed or force-pushed |
| `vortex/fleet-4.7-rc` | The integration branch: fleet plus one merge commit for each item of a step. Do not fly it | Topic branches merge into it with a merge commit. Its head is a candidate for fleet |
| `vortex/model/<name>` | Only for a specialised model that needs firmware changes (features added or removed). Branched from fleet | Takes fleet's changes by merging, never by rebasing |
| `vortex/<topic>` | Work in progress | Merged into fleet, then deleted. An `archive/<topic>` tag keeps any history that matters |
| `ArduPilot-4.7` | Unmodified upstream ArduPilot stable 4.7, kept for comparison and fallback | Fast-forwarded from upstream `ArduPilot-4.7` only |
| `master` | Unmodified upstream ArduPilot `master` | Reset to upstream `master` only |

The two upstream branches never take Vortex commits.

## Keeping fleet stable

Fleet is what flies, so it changes only like this:

- Every change starts on a topic branch (`vortex/<topic>`) and merges into
  fleet only after it has been reviewed and the full GitHub CI is green.
- A change that touches flight code (anything outside `Tools/`, docs and
  tests) also needs a passing end-to-end run on the vortex-sim AWS account
  (`Tools/ros2/companion_control_tests/aws/fw_e2e_job.sh`: companion and PPP
  phases) before it merges.
- Since 2026-12-18 the changes go into fleet in gated steps (owner ruling
  S-87). The items of one step merge into one candidate head. The gate runs
  on that head. Then fleet takes that head with a fast-forward, so the
  fleet tree is the tree that the gate tested.
- The gate rule since 2026-12-18:
  - Every GitHub Actions run on the candidate commit counts, on all
    branches and for all events.
  - Only attempt 1 of each run counts. One red or cancelled attempt 1
    blocks the commit for ever. A rerun does not repair it.
  - Each expected workflow must have a run on the candidate commit itself.
    A person starts a workflow that did not start, with workflow_dispatch.
  - The runs that the push to fleet starts on the same commit are a part
    of the gate. The gate record of a head is final only when these runs
    have ended. Until then the gate is pending. A red result after the
    move opens an item and blocks the next gate.
- A tool makes the gate record of a commit:
  `Tools/scripts/vortex_fleet_gate.py` (item F-23). The workflow "vortex
  fleet gate" runs it, posts the commit status `vortex fleet gate` and
  keeps the record as `<sha>.json` on the branch `gate-records`. The
  developer guide gives the procedure
  ([chapter 5](docs/vortex/developer-guide/05-change-workflow.md)).
- A green gate is not a release (owner ruling S-78). See [Tags](#tags).
- Merges fast-forward fleet or add a merge commit. Fleet is never rebased,
  squashed or force-pushed, and it is protected against force pushes.
- Fleet is pushed to GitHub and GitLab together, so both always show the
  same commit.
- Work for one drone model only goes on `vortex/model/<name>`, never on
  fleet.
- Before a branch is deleted, any commit cited as evidence (a test run, a
  flight, an admission) gets an `archive/` or `flown/` tag.

Most models fly the fleet build. Per-model setup (parameters, behaviours, RC
switches, scripts) is applied to the drone, not compiled into the firmware.

## Tags

- `flown/<drone>-<sha>`: a commit that has flown on a named aircraft.
- `vortex-fleet-<ardupilot version>-r<n>`: a fleet release, tagged on the
  commit that passed bench and flight tests.
- `archive/<topic>`: the head of a branch that has been deleted because its
  work was superseded or merged.

A merge into fleet is not a release, and a green gate is not a release. The
owner rulings S-74 and S-27a set the release rules. The autopilot firmware
is released only as a part of a system version, when every gate of that
system version is green and the system version is signed. Aircraft fly
only a signed system version. At this time no release tag exists, no
release signature exists, and the HIL, bench and flight gates do not exist
yet. The developer guide gives the full text
([section 2.8](docs/vortex/developer-guide/02-branches-and-releases.md#a-merge-is-not-a-release)).

## From build to drone

The firmware does not decide whether it is trusted; Vortex staff do, in the
Vortex staff console:

1. Build the firmware for the drone model (fleet, or the model's branch).
   The Cube Orange+ image for an aircraft comes from the CI workflow
   "vortex release image" (owner ruling S-83, item F-23). It builds the
   image two times in a pinned container and compares the two builds. Do
   not take an image from the `cube` job of the `test dds` workflow: that
   build has placeholder values for the git version.
2. Set the drone up: parameters, behaviours, RC switches and scripts.
3. Record what the cloud needs to recognise the build: the build identity
   (`@SYS/build.json`, see `libraries/AP_BuildIdentity/README.md`), script
   checksums (the scripts on the microSD card), keys, and the drone's
   identity.
4. Admit the firmware for that model in the staff console.

Release signing is deferred and will be added to this process later.

## What the Vortex commits change

- Companion computer control over DDS: the flight mode is the authority
  (S-122)
  (`libraries/AP_DDS/COMPANION_CONTROL.md`). The companion flies only through
  setpoints (position, velocity, acceleration, attitude) and guided
  commands. It is never RC input:
  `/ap/joy` is not built, and MAVLink RC overrides and manual control are
  refused from onboard-computer component ids and from each restricted
  link.
- Build identity: a SHA-256 of the flash image, worked out at low priority
  and only while disarmed (`libraries/AP_BuildIdentity/README.md`).
- MAVLink signing exemptions only on declared ports: with a signing key
  provisioned, a channel that accepts unsigned messages (`MAVn_OPTIONS` bit
  0) must be on the companion's port (`MAV_CC_PORT`), a MAVLink 1 ADS-B
  receiver's (`MAV_ADSB_PORT`) or a payload board's (`MAV_PAY_PORTS`), or
  arming is refused, forced arming included. The check only gates arming. To clear it, connect over channel
  0 (USB) and fix the port parameter or bit 0, or remove the key. Channel 0
  always accepts unsigned messages, as upstream: physical USB access means
  unsigned control, and on a board whose SERIAL0 is not USB, channel 0 is an
  unchecked unsigned link.
- The MAVLink rules for the sources that are not the station (F-18,
  owner rulings S-79, S-104, S-122 to S-129 and R1 to R7 of 2026-12-23
  (in the fleet since `0ecdbdd169`, gate GREEN, 2026-12-24);
  `libraries/GCS_MAVLink/GCS_Companion.cpp`,
  `docs/vortex/developer-guide/03-2-mavlink-rules.md`):
  - The companion (component ids 191 to 194, or the companion's link:
    `MAV_CC_PORT`, or `MAVn_OPTIONS` bit 14) has tables of permitted
    messages, commands, mission items, parameters and files
    (`libraries/GCS_MAVLink/GCS_Companion_Tables.h`). Each other item is
    refused. The parameter table is the same for DDS.
  - It changes missions in flight, but not while the RC cut-off is on or
    while a failsafe flies the mission. A mission upload of each source is
    all or nothing.
  - It copies a script only while disarmed. The station approves the script
    set with `SCR_LD_CHECKSUM`. With a wrong value no script of the microSD
    card runs.
  - It cannot arm or force a disarm (S-125). In flight it selects a safety
    mode only when it has control, or from its own safety mode. It never
    selects GUIDED or AUTO in flight (S-123). In a GUIDED that it selected,
    only the station arms. It gives no RC input and flies through DDS only
    (S-104).
  - A payload board's link, the ADS-B receiver's link and a link other
    than USB that accepts unsigned messages have an allow list.
  - The forward rules limit the frames that go from a restricted link to a
    different link (`libraries/GCS_MAVLink/MAVLink_routing.cpp`).
  - The operator gets one text for a link at most each 5 s:
    "MAV3: restricted source, 12 refused".
- Remote ID (O6) is in the aircraft image, off by default
  (`docs/vortex/developer-guide/03-11-remote-id.md`). A failure in flight gives
  texts only. The firmware never writes the ID into the bootloader sector.
- The maintenance window (S-100), the parameter write ban (S-89) and the DDS
  authority protocol (request, grant, session, trust latch) were removed on
  2026-12-21 (S-121 to S-126). The flight mode is the authority now.
- The gripper lock-out (F-18, owner ruling S-101): the vehicle refuses
  `MAV_CMD_DO_GRIPPER` from the companion while
  `AP_ExternalControl::companion_locked_out()` is true (the RC cut-off is
  on and the DDS client runs). `companion_cut_off()` stops the modes, the
  mission, the disarm and the landing target of the companion, also with no DDS
  client.
- Payload boards (F-9, owner decision D-135): a port in `MAV_PAY_PORTS` is
  a payload board's. Its frames must carry this vehicle's system id and a
  component id from 25 to 99, or they are dropped before a route is
  learned. The vehicle processes only HEARTBEAT, COMMAND_ACK and
  STATUSTEXT from it. It forwards only 7 messages of the board to the
  station and the companion, and never to a different system (F-18). It
  forwards to the board only heartbeats and frames addressed to a
  component on that link, and from the companion only the light, status
  and install commands and the file transfer of a board update
  (`GCS_Payload.cpp`, `MAVLink_routing.cpp`). `GRIP_TYPE` 3 (MAVLink) sends `MAV_CMD_DO_GRIPPER`
  to the board (`GRIP_MAV_COMPID`) once for each grab or release, and
  never by itself (`libraries/AP_Gripper/AP_Gripper_MAVLink.h`). A
  MAVLink requester gets `MAV_RESULT_IN_PROGRESS` at once and one final
  `COMMAND_ACK` with the board's answer, or `MAV_RESULT_FAILED` after 3 s
  with no answer (payload-mcu-mavlink SPEC 8.1). The vehicle signs the
  board's forwarded frames again for each out link that signs, so a signed
  station can read them; frames from any other link go out as received
  (`MAVLink_routing::resend`). Keep the automatic releases off:
  `FS_OPTIONS` "release gripper" and `FLIGHT_OPTIONS` "release gripper on
  thrust loss".
- Companion events (F-13, device decisions D-183 and D-176): the
  companion's link (`MAV_CC_PORT`, or `MAVn_OPTIONS` bit 14) gets
  `NAMED_VALUE_INT` messages (`GCS_Companion.cpp`). A signed link of the
  station gets them too (CR-0022), but not `VX_CRASH`. No other link gets one:
  - `VX_FENCE`: bits 0-7 are the enabled fences
    (`AC_Fence::get_enabled_fences()`), bits 8-15 the fences present
    (`AC_Fence::present()`), as `FENCE_TYPE` bits; 0 with no fence. It is
    sent at 1 Hz always, and at once when the value changes, with at least
    100 ms between two sends.
  - `VX_MODE`, `VX_FSAFE` and `VX_FWAIT` (CR-0022): the reason of the mode,
    the active failsafes, and the seconds to the return after a fence stop
    (`libraries/AP_Vehicle/AP_Vehicle_ModeStatus.h`).
  - `VX_CRASH`: `(cause << 24) | count`. Cause 1 is a crash-check disarm
    (Copter) or a crash that the Plane crash detection found, 2 a parachute
    release (one event for each release), 3 other (reserved). The count is 0 at boot and
    the first event has count 1. `time_boot_ms` is the time of the event.
    Each event is sent three times at 1 Hz, then every 10 s until the next
    boot, with the same value and `time_boot_ms`. With the crash check off
    (`FS_CRASH_CHECK` 0, or `CRASH_DETECT` 0 on a Plane) a crash gives no event. The `Crash: Disarming`
    text does not change.

  Each name is NUL-filled to the 10 bytes of the field.
- No developer failure creation on flight controllers (owner ruling):
  `AP_MAVLINK_FAILURE_CREATION_ENABLED` is 0 on ChibiOS boards, so no ground
  station can lock up, panic or wipe the parameters of a flown autopilot
  through the reboot command's magic sequences. SITL keeps them for fault
  tests. The `test dds` CI `cube` build and the "vortex release image"
  workflow check the image carries none of their code
  (`Tools/scripts/vortex_check_cube_image.sh`).
- The periods of the DDS IMU, time and clock topics are parameters:
  `DDS_IMU_MS`, `DDS_TIME_MS` and `DDS_CLK_MS`. The defaults are the rates of
  ArduPilot, 200/100/100 Hz. The setup of a model with a serial link sets
  100 ms (10 Hz, owner decision D-50). At upstream's rates DDS alone used 59
  of the 92 KB/s a 921600 baud PPP link carries; at 10 Hz the whole link ran
  at 21 %. The rate is never faster than upstream. These
  parameters are not on the permitted list of the companion (R1). The other
  topics keep upstream's rates.
  The Cube Orange+ Copter image with DDS, as flown, is built by the CI
  workflow "vortex release image", which keeps the images and their
  SHA-256 for 90 days. The `cube` job of the `test dds` workflow proves
  only that the image builds. It keeps no image.
- Companion segments in AUTO for Plane and QuadPlane (Vortex F-10, owner
  decision D-114): `MAV_CMD_NAV_GUIDED_ENABLE` and `MAV_CMD_DO_GUIDED_LIMITS`
  with the Copter meanings of the limits. A segment keeps the flight type of
  its start, and a VTOL transition inside it is refused
  (`libraries/AP_DDS/COMPANION_CONTROL.md`).
- One normal arm (owner ruling 2026-12-24): the station arms on its signed
  link, the pilot with the sticks or an RC switch, and the companion never.
  The cloud arming lock script of earlier builds and its Lua bindings are
  gone (`docs/vortex/developer-guide/03-4-arming.md`). The firmware image
  has no Lua script.
- End-to-end companion flight tests
  (`Tools/ros2/companion_control_tests/README.md`), plus the SITL autotests
  named `Vortex*`. The workflow "vortex companion flights" flies them on
  each push, and the fw-e2e job on AWS flies them at the gate.
- Gate tools (item F-23, owner rulings S-78, S-83 and S-87): the gate
  record tool `Tools/scripts/vortex_fleet_gate.py`, the workflows "vortex
  fleet gate" and "vortex release image", and the verdict of the fw-e2e
  job (`Tools/ros2/companion_control_tests/aws/fw_e2e_verdict.py`). They
  change no flight code.

For the full list, run `git log Copter-4.7.3..vortex/fleet-4.7`.
