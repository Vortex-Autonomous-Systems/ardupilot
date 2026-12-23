# Signed MAVLink over off-the-shelf telemetry radios: bench checklist

Signing is end to end, between the Vortex ground station and the autopilot.
A SIYI (HM30, MK15) or Skydroid (H16, T12) link only has to carry the bytes
unchanged. In simulation, `VortexSignedOverRadioBridge` covers a transparent
radio at 57600 baud that splits and drops data, and `VortexCompanionLinkRestricted`
covers the companion's unsigned link. Neither proves that a particular radio
is transparent, so run this checklist once for each radio model and
firmware version. Propellers off.

## Setup

| Item | Setting |
|---|---|
| Radio air unit | on a telemetry port, `SERIALn_PROTOCOL 2`, `SERIALn_BAUD` matching the air unit (57600 or 115200) |
| Its channel | `MAVk_OPTIONS` bit 0 **clear** (signed only) |
| Companion over PPP | `MAV_CC_PORT 21`, `MAVk_OPTIONS 16385` on the `NET_P1` channel (see `cube_orange_plus_ppp.parm`) |
| Ground station | Vortex ground station on the radio's ground side (SIYI: UDP 192.168.144.12:19856; Skydroid H16: UDP 14551 for UART0) |
| Signing key | provisioned over USB from the staff console, then reboot |

The pre-arm check names any unsigned channel on an undeclared port, for
example "MAV2 unsigned, SERIAL1 not exempt port".

## Checks

Record the result of each check, with any packet loss the ground station
reports.

1. **Signed telemetry and commands over the radio.** Heartbeat, full
   parameter download, a 100-item mission uploaded and read back, a fence
   uploaded, mode changes and a guided target (disarmed). All succeed.
2. **Largest frames.** MAVLink FTP: list `@SYS`, download a log, write a
   small file and read it back. RTCM injection for 10 minutes if the
   aircraft has RTK. No stalls and no signature errors.
3. **An unsigned ground station is refused.** Connect a second ground
   station without the key (for example Mission Planner) over the radio.
   Telemetry is visible, because signing does not encrypt. Every parameter
   change, command and mission upload gets no answer, and nothing on the
   vehicle changes.
4. **The radio adds nothing that matters.** In the ground station's MAVLink
   inspector, list the system and component ids the vehicle hears. Any id
   other than the ground station's, the companion's and the vehicle's comes
   from the radio. Only `RADIO_STATUS` / `RADIO` from it is accepted unsigned,
   which is expected. The radio's own on-screen telemetry still works.
5. **Soak and power cycle.** Run for 30 minutes, then power-cycle the radio
   pair mid-session. Signed control resumes without re-pairing.
6. **The companion stays inside its limits.** From the companion through
   PPP (unsigned). The companion's link is trusted like a station, with a
   short list of refusals (S-121, F-18). Make sure of each result by the
   state of the vehicle, not by a text:
   - a parameter read gives the value;
   - `SETUP_SIGNING` has no effect: the signed station link continues to
     operate, and an unsigned message on that link gets no answer;
   - `ARMING_SKIPCHK -1` is refused: the answer has the value that did not
     change, and the station reads the same value. The result is the same
     for each other parameter that is not on the permitted list, a tuning
     parameter also (owner ruling 2026-12-24). `DDS_UPD_LOCK` is the
     positive control: disarmed, the companion writes 600 and the station
     reads the lease. Then the companion writes 0;
   - `MAV_CMD_DO_FENCE_ENABLE 0` gets the result DENIED;
   - the fence reads back, but a fence upload or clear gets the mission
     result "denied", on the ground and armed. The fence that the station
     reads back did not change. The station is the only fence writer
     (D-97, F-11);
   - `FENCE_ALT_MAX 80` is refused in the same way as each other
     operator-only parameter.

   The vehicle does not send one text for each refusal. For each link the
   ground station shows one text each 5 s at most, with the number of
   refusals: "MAV<n>: restricted source, <count> refused".
7. **ADS-B.** Prefer a receiver on UCP (`ADSB_TYPE 3`, `SERIALn_PROTOCOL 35`),
   which needs no signing exemption. A MAVLink 1 uAvionix receiver needs
   `MAV_ADSB_PORT` and bit 0 on its channel. Check that traffic appears at
   the ground station and that the pre-arm check passes.

## Record

Radio model, firmware versions (air and ground), baud, the ground station
version, the result of each check and who ran it. Report anything that
fails, so a radio that rewrites or adds MAVLink is known before it flies.
