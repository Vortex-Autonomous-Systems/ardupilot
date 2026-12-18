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
6. **The companion stays inside its limits.** From the companion over PPP
   (unsigned):
   - a parameter read works;
   - `SETUP_SIGNING` is refused ("Signing setup refused on MAVk");
   - `ARMING_SKIPCHK -1` is refused ("Param write denied (ARMING_SKIPCHK): protected");
   - `MAV_CMD_DO_FENCE_ENABLE 0` is denied;
   - the fence reads back, but a fence upload or clear is refused
     ("Fence change refused"), on the ground and armed: the station is
     the only fence writer (D-97, F-11);
   - `FENCE_ALT_MAX 80` is refused ("Param write denied (FENCE_ALT_MAX): protected").

   The ground station shows each refusal.
7. **ADS-B.** Prefer a receiver on UCP (`ADSB_TYPE 3`, `SERIALn_PROTOCOL 35`),
   which needs no signing exemption. A MAVLink 1 uAvionix receiver needs
   `MAV_ADSB_PORT` and bit 0 on its channel. Check that traffic appears at
   the ground station and that the pre-arm check passes.

## Record

Radio model, firmware versions (air and ground), baud, the ground station
version, the result of each check and who ran it. Report anything that
fails, so a radio that rewrites or adds MAVLink is known before it flies.
