# 3.4 Arming

[Back to chapter 3](03-architecture.md)

This section gives the arm of the vehicle: who can arm, and which rules can
refuse an arm. The user guide has the messages and the remedies
([chapter 4](../user-guide/04-arming.md)).

## One normal arm

Owner ruling of 2026-12-24: "One normal arm and remove the lock and make the
arming simple (not complicated, stays how the ardupilot default is)."

The arm is the arm of upstream ArduPilot. For a cloud flight these steps
occur:

1. The cloud sends a signed command to the station.
2. The station checks the signature of the command.
3. The station sends `MAV_CMD_COMPONENT_ARM_DISARM` (400) with param1 1 on
   its signed MAVLink link.
4. The vehicle does the arming checks. It arms, or it refuses with a text.

The vehicle has no different rule for a cloud flight. It does not know that
the cloud asked for the arm.

| Answer | Description |
|---|---|
| MAV_RESULT_ACCEPTED | The vehicle is armed. An armed vehicle also gives this answer |
| MAV_RESULT_FAILED | A check refused the arm. Each failed check sends the text "Arm: <reason>" |
| MAV_RESULT_DENIED | The source is a restricted source, for example the companion |
| No answer | The link drops the command: it has no correct signature |

## Who can arm

| Source | Can arm |
|---|---|
| The pilot, with the sticks (`ARMING_RUDDER`) or an RC switch | Yes, but not in a GUIDED that the companion selected |
| The station, on its signed link | Yes |
| USB (channel 0) | Yes. It accepts unsigned messages, as upstream |
| A script | Yes. A script runs inside the firmware. The pin of the script set is the control |
| The companion, over DDS or MAVLink | Never (S-125) |
| A payload board, the ADS-B receiver, an unsigned link | No |

CAUTION: Without a signing key, the link of the station accepts unsigned
messages. Each program on that link can then arm the vehicle. Set the key on
the vehicle and on the station.

## The rules that Vortex adds, and why

| Rule | Function | A forced arm skips it | Why |
|---|---|---|---|
| A port that accepts unsigned messages is a declared port (F-5) | `signing_exemption_checks()` | No | A port in the wrong place opens the vehicle to unsigned commands |
| No link parameter changed since the boot (S-114) | `port_settings_checks()` | No | The link has its old class until the reboot |
| Companion control has an RC cut-off channel (S-90, S-105) | `companion_cutoff_checks()` | No | The cut-off is the one control of the pilot that the companion cannot pass |
| The time limits of the companion watchdog are 1 to 1000 ms and 1 to 10000 ms. In this tree, gate pending | `companion_cutoff_checks()` | No | With a limit that is too long a velocity target continues with no stream, or the vehicle does not see soon that the companion is lost |
| A function that is on has the values of its model: `FENCE_BRK_WAIT`, `GRIP_MAV_COMPID`, `AVOID_OBS_DELAY`. In this tree, gate pending | `setup_checks()`, `AP_Arming_SetupRules` | No | The image has no value of a model. An absent setup must be visible on the ground |
| No update install is in progress (S-150, `DDS_UPD_LOCK`) | `companion_cutoff_checks()`, `update_lock_active()` | No | A motor must not start while the computers write firmware |
| In a GUIDED that the companion selected, the sticks, the RC switches and the aux functions do not arm (R2) | `companion_mode_checks()` | No | The pilot can think that he has the vehicle |
| No mode button is high (S-93) | `rc_mode_button_checks()` | Yes | The first push of such a button does nothing |
| The script set agrees with `SCR_LD_CHECKSUM` (R5) | `AP_Scripting::arming_checks()` | Yes | A changed script has full rights in the vehicle |
| With a link of the companion and with scripting on, `SCR_LD_CHECKSUM` is not -1 (R5). In this tree, gate pending | `script_pin_checks()` | No | The companion can copy a script and start the vehicle again. With no pin this script runs |
| With `DID_OPTIONS` bit 0, the Remote ID data is complete (O6) | `opendroneid_checks()` | No, but it is not necessary after a watchdog reset in flight ([section 3.11](03-11-remote-id.md#the-arm-after-a-restart-in-flight)) | The model or the country can need the signal. Off by default |

The first six functions and the last one are in `libraries/AP_Arming/AP_Arming.cpp`. The
decisions about the companion are in
`libraries/AP_ExternalControl/AP_ExternalControl.cpp`. The companion cannot
arm because the command has no row in its table
([section 3.2](03-2-mavlink-rules.md)), and because the DDS arm service
refuses each arm.

Do not add a rule that only a cloud flight has. Such a rule needs a new
ruling of the owner.

The auxiliary authorisation of ArduPilot (`arming:get_aux_auth_id()` in Lua)
is the upstream code. An arming check of a script applies to each source of
an arm, also to the sticks.

## Tests

| Test | Vehicles | What it proves |
|---|---|---|
| `VortexNormalArm` | Copter, Plane, QuadPlane | Directly after a boot the station arms on its signed link. A failed pre-arm check gives FAILED and its text. The sticks and an RC switch arm. An unsigned arm gets no answer, and the companion gets DENIED. No parameter of the old lock exists, and the command 3001 gets UNSUPPORTED |
| `VortexSigningExemption`, `VortexLinkClassAtBoot` | Copter | The two link rules. A forced arm does not pass the first one |
| `VortexUpdateLock`, `VortexAccessUpdateLockSources` | Copter, with DDS | With the update lock, no source starts a motor |
| `VortexAccessUpdateLockHold` | Copter, Plane, QuadPlane, Rover, with DDS | The lock with no end by time stops each arm and the motor test, also after a power loss |
| `VortexAccessModesGround` | Copter | The arm rule of a GUIDED that the companion selected |
| `VortexModeButtonPreArm` | Copter | The mode button |
| `VortexAccessCommands`, `VortexUnsignedLinkRestricted` | Copter | The companion and an unsigned link cannot arm |
| `VortexAccessScriptPin` | Copter | The pin of the script set |
| The companion scenarios `arming_needs_the_cutoff_switch`, `takeoff` and `arm_and_disarm_are_refused_in_flight` | Copter, also over serial and PPP | The cut-off rule, the arm of the station, and the companion that never arms |

## History: the cloud arming lock

Before 2026-12-24 a Lua script in the Cube Orange+ image locked the arm of
the station while a cloud session was on (request F-4). The station then
needed an authorisation (MAV_CMD_ARM_AUTHORIZATION_REQUEST, 3001) for each
arm. The parameters were VDCA_ENABLE and VDCA_STATE. The rule of 2026-12-22
(the companion cannot remove the lock) and the item F-27 (a signed arm
token, S-107) belonged to it. All of these were replaced on 2026-12-24.

The script, its MAVLink modules, its Lua bindings and its C++ parts are not
in this tree. At each of these places the code is the upstream code again.
