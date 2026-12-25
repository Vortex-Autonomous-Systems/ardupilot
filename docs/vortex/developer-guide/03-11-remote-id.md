# 3.11 Remote ID

[Back to chapter 3](03-architecture.md)

Remote ID sends the identity and the position of the aircraft by radio. A
separate module sends the radio signal. The autopilot gives the data to the
module and checks its state. The code is the ArduPilot library
`libraries/AP_OpenDroneID`, with the Vortex rules of this section.

State: in the fleet since `ede993e815` (gate GREEN, 2026-12-25). No aircraft has
a module.

Owner ruling of 2026-12-24 (O6): "seperate module for remote ID, configurable".
The model or variant decides if a missing signal refuses an arm. A failure in
flight gives a warning only.

> **CAUTION:** This book does not give the law of a country. The owner must name
> the countries. A person who knows the rules of each country must then select
> the setup.

## The three setups

The present parameters are sufficient. There is no new parameter.

| Setup | `DID_ENABLE` | `DID_OPTIONS` | Arm | In flight |
|---|---|---|---|---|
| Off (default) | 0 | 0 | No change | No message and no text |
| Warning only | 1 | 0 | Never refused by Remote ID. Each fault gives a text, and again at the arm | Texts only |
| Refusal of the arm | 1 | 1 | Refused while a part of the data is missing. A forced arm is refused also | Texts only |

- `DID_ENABLE` acts after a reboot. Before it the text is "ODID: reboot to
  start Remote ID", and with bit 0 the arm is refused.
- `DID_OPTIONS` bit 0 acts at once. With bit 0 and `DID_ENABLE` 0, the arm is
  refused.
- Bit 1 (value 2) permits a position that does not come from the GPS.
- Bit 2 (value 4) has no effect. See [below](#the-permanent-id-is-refused).
- With `DID_ENABLE` 1, `ARMING_REQUIRE` 0 has no effect (upstream).

## The module

| Module | Parameters | Agrees with the Vortex rules |
|---|---|---|
| DroneCAN | `DID_CANDRIVER` 1 and `DID_MAVPORT` -1 | Yes. It uses the CAN bus of the aircraft |
| MAVLink, on a serial port | `DID_MAVPORT` and an open port | No |

A MAVLink module does not sign its messages. With a signing key it needs a
declared port ([section 3.2](03-2-mavlink-rules.md#signing-exemptions-f-5)). Each
declared port has a restricted class, and each restricted class refuses the
status of the module. Thus only a DroneCAN module operates on the aircraft.

The autopilot sends these DroneCAN messages: BasicID, SelfID, System,
OperatorID (each 3 s) and Location (1 Hz). System also goes at 1 Hz with the
operator location. The module sends ArmStatus. The autopilot sends each
ArmStatus to the station as OPEN_DRONE_ID_ARM_STATUS.

## What the station sends

This table is the contract for the station software. The messages go on the
signed link, with the system id of the aircraft and the component id 1.

| Message | Before the arm | In flight | Content |
|---|---|---|---|
| OPEN_DRONE_ID_BASIC_ID | Each 5 s | Each 5 s | The ID and the type of the aircraft. An id_type of 0 is "no ID" |
| OPEN_DRONE_ID_SYSTEM | Each 5 s | Each 5 s | The operator location, and the area and the class fields |
| OPEN_DRONE_ID_SYSTEM_UPDATE | 1 Hz | 1 Hz | The operator location and its time. It has an effect only after one OPEN_DRONE_ID_SYSTEM |
| OPEN_DRONE_ID_SELF_ID | Each 5 s, if the setup needs it | The same | A text about the flight. The autopilot does not check it |
| OPEN_DRONE_ID_OPERATOR_ID | Each 5 s, if the setup needs it | The same | The ID of the operator. The autopilot does not check it |

- The autopilot keeps this data in the memory only. After each restart it
  needs all of it again. Thus the station repeats each message, also in flight.
- There is no answer to these messages. The station reads
  OPEN_DRONE_ID_ARM_STATUS and the texts that start with "ODID:".
- With bit 0, the operator location must not be older than 3 s at the arm. In
  flight the text comes after 5 s.
- A latitude and a longitude of 0 mean "no location". Do not send a position
  that the station does not know.
- If the station stops, the module continues to send the last operator location.

### Which source can send

| Message | Station (signed link), USB | Companion | Payload board | ADS-B receiver | Unsigned link |
|---|---|---|---|---|---|
| The five messages above | Yes | Refused | Refused | Refused | Refused |
| OPEN_DRONE_ID_ARM_STATUS on MAVLink | Only on the port of `DID_MAVPORT` | Refused | Refused | Refused | Refused |
| `DID_ENABLE`, `DID_OPTIONS` and each other parameter of the group | Yes | Refused | Refused | Refused | Refused |

MAVLink routing sends a status of the module on an unrestricted link to the
station, also with `DID_ENABLE` 0. It keeps the component id of the module. The
forward rules send no message of Remote ID from a restricted link.

There is no new row in the tables of [section 3.2](03-2-mavlink-rules.md). A
message with no row is refused. The DroneCAN bus has no such rule: each node on
the bus can send ArmStatus.

## The texts

`AP_OpenDroneID::send_text()` sends the texts. The rules are in the class
`AP_OpenDroneID_Rules` (`libraries/AP_OpenDroneID/AP_OpenDroneID_Rules.h`), which
uses only its arguments.

| Text | Cause |
|---|---|
| "ODID: reboot to start Remote ID" | `DID_ENABLE` changed after the boot |
| "ODID: lost transmitter" | No status from the module for 5 s |
| "ODID: transmitter: <text>" | The module reports an error. The text comes from the module |
| "ODID: lost operator location" | No operator location from the station for 5 s |
| "ODID: operator location is zero" | The station sends a location of zero |
| "ODID: no aircraft ID" | The station sends its location, but no ID |
| "ODID: no GPS position" | Only while armed |
| "ODID: DID_OPTIONS bit 2 has no effect" | Only while disarmed |
| "ODID: all data OK" | The end of all the faults |

- Two texts have 5 s or more between them. ArduPilot sent two texts each 5 s
  for the full flight, and they hid the other texts.
- A fault that stays gives its text again after 30 s. At the arm each fault
  gives its text again.
- A fault changes no mode and stops no flight. The library cannot do it.
- With no good GPS position in flight, the location message has the status
  "emergency" (upstream). It has the same status for the full time after a
  watchdog reset in flight.

## The arm after a restart in flight

Owner ruling S-150: after a watchdog reset in flight the station must be able to
start the motors again. The memory lost the data, and the check of bit 0 also
refuses a forced arm. The aircraft is more important than the message. Thus
`AP_OpenDroneID::pre_arm_check()` needs no data after such a reset.

| State | Bit 0 refuses the arm |
|---|---|
| Each usual boot | Yes |
| A watchdog reset of a disarmed vehicle | Yes |
| A watchdog reset of an armed vehicle | No, until the vehicle flew again and landed |
| The same boot, after that landing | Yes |

- A disarm in the air does not end the rule. Each next arm must also operate.
  After an arm the land detector starts with "landed", also in the air. Thus only
  a flight since the last arm can end with a landing.
- Limit: if the disarm comes at the moment of the landing (the disarm-on-land bit
  of `PILOT_THR_BHV`, off by default), the rule stays until the next boot.
- Limit: the autopilot cannot know if an armed vehicle was in the air at the
  reset. After a reset of an armed vehicle on the ground, the next arm also
  needs no data.
- The other rules of a forced arm stay ([section 3.4](03-4-arming.md)).

## The permanent ID is refused

In ArduPilot, `DID_OPTIONS` bit 2 writes the ID into the bootloader sector at
the first ID of the station. The write erases that sector first. It runs in the
main loop, and it has no check of the armed state. A power loss at that moment
can stop the board for ever.

This firmware has no such write. Bit 2 gives a text only. The code that adds
the ID to the bootloader sector is also removed from
`libraries/AP_HAL_ChibiOS/Util.cpp`. An ID that a different firmware wrote before
is read as before, and then the ID of the station has no effect.

## In the image

The aircraft image has the function, and it is off by default. There is one
image for the fleet.

- The option is `--enable-opendroneid` of `./waf configure`. It was selected and
  not a define in `libraries/AP_HAL_ChibiOS/hwdef/CubeOrangePlus/hwdef.dat`. The
  define changes each vehicle on that board, and each board that includes the
  file.
- `Tools/scripts/vortex_check_cube_image.sh` fails if the function is not in the
  image, or if the image can write the ID into the bootloader sector.
- A measured build with the option had 7,728 bytes more in the `.bin`. The
  image of `f22d5ac267` has 1,796,952 bytes, and the board has space for 1,966,080. The
  rules of this section change the size a little. The next release build gives
  the correct value.
- Do not use the board CubeOrangePlus-ODID. It has a different board id, and
  its bootloader refuses an image with no firmware descriptor.

The option also turns on `libraries/AP_CheckFirmware`. In the vehicle this is a
descriptor of 36 bytes and one line on the console at boot:

| Subject | Effect |
|---|---|
| The bootloader of the Cube Orange+ | None. It has no code that reads the descriptor |
| The load over USB and over the companion | None. The board id and the format of the `.apj` do not change |
| `Tools/scripts/vortex_fc_part.py` | None. It reads the files after the build is complete |
| `@SYS/build.json` | None. The build writes the descriptor into the `.bin` before it makes the `.apj` and the `.abin`. Thus the hash of the flash is the hash of the `.bin` |
| Two builds of one commit | The same bytes: the descriptor has a CRC, the size and the commit, and no date |

## Tests

| Test | What it proves |
|---|---|
| `libraries/AP_OpenDroneID/tests/test_remoteid_rules.cpp` | Each fault, the time between the texts, the arm after a restart. Mutants: "remoteid-" in `Tools/scripts/vortex_mutants.json` |
| `libraries/GCS_MAVLink/tests/test_access_model.cpp` | Each OPEN_DRONE_ID message from each restricted source is refused |
| `VortexRemoteIdOff` | The default changes nothing |
| `VortexRemoteIdArm` | The setups "warning only" and "refusal of the arm", and bit 2 |
| `VortexRemoteIdFlight` | The data for the module, and texts only in flight |
| `VortexRemoteIdWatchdog` | The arm after a restart in flight, and the refusal after the landing |
| `VortexRemoteIdSources` | The access table, also with a signing key |

SITL has no Remote ID module. The tests in
`Tools/autotest/vortex_remoteid_tests.py` play a MAVLink module on a serial port.
The file `libraries/AP_OpenDroneID/AP_OpenDroneID_DroneCAN.cpp` thus does not run in
a test.

Only a bench test with a real DroneCAN module proves these points:

1. The module gets each message, and its ArmStatus comes to the station.
2. The radio signal has the correct ID, position and operator location. Use a
   receiver that does not come from the maker of the module.
3. The module disconnects and connects again while the autopilot operates: the
   two texts come.
4. The load of the CAN bus with the ESCs, the GPS and the module.
5. The loop time on the Cube Orange+ with the function on.
6. The size of the image and the load over USB and over the companion.
