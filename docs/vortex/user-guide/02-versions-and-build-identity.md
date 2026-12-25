# 2. Versions and build identity

[Contents](README.md) | Previous: [1. Introduction](01-introduction.md) |
Next: [3. From build to aircraft](03-from-build-to-aircraft.md)

## Branches

| Branch | What it is |
|---|---|
| `vortex/fleet-4.7` | The fleet firmware for every Vortex aircraft. It is protected. Nobody rebases it or force-pushes it |
| `vortex/model/<name>` | The firmware of one model that needs firmware changes. None exists at this time |
| `vortex/<topic>` | Work in progress. It merges into a candidate head. The fleet branch takes a candidate head only after the gate of that head is green |
| `vortex/fleet-4.7-rc` | The integration branch. Items merge into it before the fleet branch takes them. Do not fly it |
| `ArduPilot-4.7` | Upstream ArduPilot stable 4.7, with no Vortex change |
| `master` | Upstream ArduPilot `master`, with no Vortex change |

Fly only a fleet build or a model build. Never fly a topic branch.
[VORTEX.md](../../../VORTEX.md) gives the full branch rules.

## Tags

| Tag | Description |
|---|---|
| `vortex-fleet-<version>-r<n>` | A fleet release. Staff put it on the commit that passed the bench tests and the flight tests |
| `flown/<drone>-<sha>` | A commit that flew on the named aircraft |
| `archive/<topic>` | The last commit of a deleted branch |
| `Copter-4.7.3` | The upstream base of the fleet firmware |

At the date of this book, no `vortex-fleet-` release tag exists. Thus no
build of the fleet branch is a release.

## Release images

The image that goes on an aircraft is a controlled build (owner ruling
S-83). The CI workflow `vortex release image` makes it (item F-23). Each
push to a `vortex/**` branch starts this workflow. It builds Copter with
DDS and Remote ID for the Cube Orange+ two times from the same commit. Remote ID
is off until a person sets `DID_ENABLE`. This is the
configuration that flies. The workflow:

- uses a build container that is pinned by its digest, and a code generator
  that is pinned by its commit;
- uses no build cache;
- makes sure that the image carries the real commit hash and is not dirty;
- fails if the image contains the developer failure-creation code;
- fails if Remote ID is not in the image;
- compares the two builds byte for byte, and fails if they are different.

Each build keeps the `.apj`, `.abin` and `.bin` files with a `SHA256SUMS`
file and a `BUILD_INFO.txt` file for 90 days. The CI artifacts are
vortex-cube-orange-plus-release-a and vortex-cube-orange-plus-release-b.

CAUTION: Do not use an image from the `cube` job of the `test dds`
workflow. Earlier versions of this book told you to use its artifact
vortex-cube-orange-plus-copter-dds. That was not correct. That build has
placeholder values for the git version. Thus its image was never the image
of its commit. That job keeps no image now.

WARNING: An image from a green run is not a released image. No release
exists. Do not load an image on a real aircraft without the approval of the
owner.

To get and check an image, do these steps:

1. Find the run of `vortex release image` on the commit that you want. Make
   sure that the run is green and that its compare job passed.
2. Download one of the two artifacts of that run.
3. Check the files against `SHA256SUMS`.

```bash
gh run download <run id> -R Vortex-Autonomous-Systems/ardupilot -n vortex-cube-orange-plus-release-a
sha256sum -c SHA256SUMS
cat BUILD_INFO.txt
```

4. Read `BUILD_INFO.txt`. Make sure that its commit is the commit that you
   want.
5. Record the SHA-256 of the `.bin` file. The image hash that the aircraft
   reports must be the same value.

### The FC part descriptor

Each build of `vortex release image` also keeps the file
`firmware-part.json`. This is the FC part descriptor of the OTA update
system (decisions of 2026-12-21). The signed update manifest names it. The
GCS and the companion use it to find the firmware files and to check the
aircraft after an update.

The descriptor is one JSON object with the schema `"vortex.fc-part/1"`. It
gives the board (`CubeOrangePlus`, board id 1063), the vehicle, the
firmware version, the full commit (`source_sha`), the dirty flag (always
`false`), the companion interface version (`dds_if_ver`), the SHA-256 and
size of each file, and `image_sha256`. The value of `image_sha256` is the
SHA-256 of the `.bin` file.

After an FC update, the aircraft runs the released image only if
`@SYS/build.json` shows `image_hash_state` `"done"`, `dirty` `false`, and
the `source_sha` and `image_sha256` of the descriptor. The section
[How to identify the build on an aircraft](#how-to-identify-the-build-on-an-aircraft)
gives the procedure.

## The build identity

The build identity tells you which source made the firmware and which image
runs on the aircraft. The staff console uses it to match an aircraft to an
admitted build. It has three items:

| Item | Source |
|---|---|
| Full commit | The 40-character git commit at build time |
| Dirty flag | 1 if the work tree had a change that was not in the commit, at build time |
| Image SHA-256 | The autopilot calculates it after boot, from the image in its flash |

On the Cube Orange+, the image is the flash content that is the same as the
`.bin` file. The `.apj` file contains this `.bin` data. Thus the image
SHA-256 is the same as the `sha256sum` of the released `.bin` file.

The ground station value `AUTOPILOT_VERSION.flight_custom_version` is not
sufficient. It has only the first 8 characters of the commit. It does not
show a dirty build.

The staff console never admits a dirty build. If the dirty flag is 1, do not
use that build on an aircraft.

### When the autopilot calculates the hash

- The autopilot calculates the hash one time at each boot, at low priority.
- It calculates the hash only while the aircraft is disarmed. If you arm
  before the end, the calculation waits. It continues after you disarm.
- It does not calculate the hash while the aircraft is armed. After a reboot
  in flight, the aircraft is disarmed. Then the calculation runs in flight
  at low priority, until you arm again.
- On a Cube Orange+, the calculation takes approximately one second. This
  is an estimate. Nobody measured it on hardware at the date of this book.

### The boot message

When the hash is done, the autopilot sends one STATUSTEXT message to the
ground station:

```
Build <first 12 characters of the commit>[ dirty] img <first 12 characters of the image SHA-256>
```

The severity is INFO. A dirty build shows the word `dirty` after the commit.
If the calculation fails, the text is `Build <commit>[ dirty] img hash
failed`, with the severity WARNING. The autopilot sends the message within
one second after the end of the calculation.

This text is for people only. Do not use it in a tool or a script. For a
check, read `@SYS/build.json` or the `VBLD` log message.

### The file `@SYS/build.json`

The ground station can read this file with MAVLink FTP. It is one JSON
object:

| Field | Description |
|---|---|
| `schema` | Always `"vortex.build-identity/1"` |
| `source_sha` | The full commit, 40 lowercase hex characters |
| `dirty` | `true` if the work tree was different from the commit |
| `image_hash_state` | `"pending"`, `"done"` or `"failed"` |
| `image_sha256` | 64 lowercase hex characters when the state is `done`, else `null` |
| `image_size` | The number of bytes in the hash when the state is `done`, else `null` |
| `board` | The board name, for example `CubeOrangePlus` |
| `board_id` | The APJ board ID |
| `vehicle` | For example `ArduCopter` |
| `version` | `major.minor.patch`, for example `4.7.3` |
| `fw_string` | The firmware string, as in `AUTOPILOT_VERSION` and in the log |
| `vendor_line` | `"vortex"` |
| `boot_count` | The number of the boots, as `STAT_BOOTCNT` (in this tree, gate pending) |
| `time_since_boot_ms` | The time since the boot in ms (in this tree, gate pending) |

If the state is `pending`, read the file again after some seconds. A
firmware without the Vortex build identity has no `build.json`. Then the FTP
read fails with "file not found".

### The `VBLD` log message

The autopilot writes `VBLD` at the start of each log. It writes it again
when the hash is done, if a log is open.

| Field | Description |
|---|---|
| `TimeUS` | Time since boot |
| `Dirty` | 1 if the build is dirty |
| `HSt` | Hash state: 0 pending, 1 done, 2 failed |
| `Size` | The number of bytes in the hash, 0 until done |
| `Src` | The full commit, 40 hex characters |
| `Img` | The image SHA-256, 64 hex characters, empty until done |

A log that starts before the hash is done has a `VBLD` with `HSt` 0. To get
the hash in that log, the log must stay open until the hash is done. For
this, set `LOG_DISARMED` to 1.

## How to identify the build on an aircraft

To find which build runs on an aircraft, do these steps:

1. Connect the ground station to the aircraft. Keep the aircraft disarmed.
2. Wait for the `Build ... img ...` message.
3. Read `@SYS/build.json` with MAVLink FTP.
4. Make sure that `image_hash_state` is `"done"`.
5. Make sure that `dirty` is `false`.
6. Compare `source_sha` with the commit of the admitted build.
7. Compare `image_sha256` with the SHA-256 of the admitted `.bin` file.

If a value is different, the aircraft does not run the admitted build. Do
not fly. Tell the staff who admit builds.
