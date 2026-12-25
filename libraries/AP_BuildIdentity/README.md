# AP_BuildIdentity

Reports which source a firmware was built from and a SHA-256 of the image
that is actually running, so that a ground station and the cloud can match
the vehicle against a build manifest (vortex-contracts
`cloud-gcs-firmware-manifest`, document `vortex.build-identity/1`).

`AUTOPILOT_VERSION.flight_custom_version` is not enough for that: it holds
the first 8 characters of the commit (32 bits) and says nothing about a
dirty work tree, so builds of different code can report the same value.

## What is reported

| Item | Source |
|---|---|
| Full commit | `git rev-parse HEAD` at build time (`GIT_VERSION_FULL` in `ap_version.h`) |
| Dirty flag | `git status --porcelain` at build time: any modified, staged or untracked (not ignored) file, or a submodule moved or modified (`GIT_VERSION_DIRTY`). A `--consistent-builds` build always reports dirty. |
| Image SHA-256 | measured on the vehicle after boot, in a low priority thread |

The image is:

- **ChibiOS:** the flash between `__flash_image_start__` and
  `__flash_image_end__` (`hwdef/common/common.ld`). That is exactly the
  `.bin` (the payload of the `.apj`): the build fails if the two lengths
  differ. The digest therefore equals `sha256sum` of the released `.bin`.
- **SITL:** the running executable (`/proc/self/exe`), so it equals
  `sha256sum` of the SITL binary. Not available where `/proc` is missing.

It is enabled on SITL and on ChibiOS boards with more than 1 MB of flash
and no external flash (`AP_BUILD_IDENTITY_ENABLED`).

## Cost on the flight controller

- One SHA-256 pass over the image per boot, nothing after that. About 2 MB
  on a Cube Orange+: estimated (not yet measured) at roughly 0.1 s of CPU at 480 MHz (the SHA-256 is
  unrolled and built at `-O2`, about 25 to 30 cycles per byte on a
  Cortex-M7).
- It runs at the lowest thread priority (the scripting priority), in 4 KB
  slices (about 0.15 ms each) with a 1 ms sleep between them, so it only
  uses time no other thread wants and finishes in about a second.
- It hashes straight from flash, with no copy and no heap buffer.
- It waits while the vehicle is armed. A reboot in flight leaves the vehicle
  disarmed (Copter does not restore the armed state). Then the thread runs
  in flight, at the lowest priority, until the next arm. It finishes after
  landing if the vehicle is armed again.
- The thread only hashes (1280 byte stack; ChibiOS does not return it
  after the thread ends). The STATUSTEXT and log message are sent from the
  main thread's 1 Hz update once the result is known.
- `@SYS/build.json` and `VBLD` copy out the stored result; nothing is
  recomputed when they are read.

## Where it is reported

### `@SYS/build.json` (MAVLink FTP)

One JSON object:

| Field | Type | Meaning |
|---|---|---|
| `schema` | string | `"vortex.build-identity/1"` |
| `source_sha` | string | full commit, 40 lowercase hex characters |
| `dirty` | bool | the work tree differed from the commit |
| `image_hash_state` | string | `"pending"`, `"done"` or `"failed"` |
| `image_sha256` | string or null | 64 lowercase hex characters when `done`, otherwise null |
| `image_size` | integer or null | bytes hashed when `done`, otherwise null |
| `board` | string | board name (`CubeOrangePlus`, `SITL`) |
| `board_id` | integer or null | APJ board id; null on SITL |
| `vehicle` | string | `ArduCopter`, `Heli`, `ArduPlane`, `Rover`, `ArduSub`, `AntennaTracker`, `Blimp` |
| `version` | string | `major.minor.patch` |
| `fw_string` | string | the firmware string, as in `AUTOPILOT_VERSION` and the log |
| `vendor_line` | string | `AP_BUILD_IDENTITY_VENDOR_LINE`, `"vortex"` in this fork |
| `boot_count` | integer or null | the number of the boots (`STAT_BOOTCNT`); null in a build with no statistics |
| `time_since_boot_ms` | integer | the time since the boot at the read, ms (32 bits) |

The last two fields are not a part of the identity: they are different at each
read or each boot. A reader compares them with the values of its last read. A
different `boot_count` or a smaller `time_since_boot_ms` shows that the
autopilot started again. `boot_count` starts again when the parameters are
erased.

A firmware without this library has no `build.json` (the FTP open fails
with "file not found").

### `VBLD` log message

Written at the start of every log, and again when the hash finishes:

| Field | Format | Meaning |
|---|---|---|
| `TimeUS` | Q | time since boot |
| `Dirty` | B | 1 if the work tree differed from the commit |
| `HSt` | B | image hash state: 0 pending, 1 done, 2 failed |
| `Size` | I | bytes hashed, 0 until done |
| `Src` | Z | full commit, 40 hex characters |
| `Img` | Z | image SHA-256, 64 hex characters, empty until done |

### STATUSTEXT

Once, within a second of the hash finishing (the `VBLD` is written then
too, if a log is open): `Build <12 hex>[ dirty] img <12 hex>`. For
people reading the messages only; never match on it.

## Release pipeline

Release signing is planned, not yet in place (see `VORTEX.md`). Until then,
Vortex staff admit builds by hand in the staff console. The signing steps
will be:


- Build from a clean checkout: a dirty build must never be signed, and the
  cloud never admits one.
- Sign the build manifest with `build.digest` = `sha256sum` of the released
  `.bin` (or of the SITL binary).
- Refuse to sign when the `image_sha256` the build reports differs from that
  digest (on SITL: read `@SYS/build.json` as the `BuildIdentity` autotest
  does).

## Tests

- `tests/test_sha256.cpp`: the SHA-256 against FIPS 180-2 vectors and
  independently computed digests, including every split of the input.
- `tests/test_sha256_differential.cpp`: the optimised SHA-256 against a
  plain textbook reference over every length 0..1024 at eight alignments,
  random splits, and multi-MB inputs (random content in random and 4 KB
  slices, and erased flash). Runs with the unit tests on every CI run.
- `tests/test_build_identity_state.cpp`: while the calculation runs, the
  file and `VBLD` have no sum.
- Not yet measured on hardware: the CPU figures above are estimates until
  the first props-off bench run records `@SYS/threads.txt` and the
  boot-to-hash-done time from `VBLD` on a Cube.
- `Tools/autotest/arducopter.py` `BuildIdentity`: reads `@SYS/build.json`
  over MAVLink FTP from SITL and compares it with the SHA-256 and size of the
  binary under test, `git rev-parse HEAD`, and the `VBLD` log message. It
  compares `boot_count` with `STAT_BOOTCNT` before and after a reboot, and
  `time_since_boot_ms` with the time of the vehicle.
- The ChibiOS build checks the image bounds against the `.bin`
  (`Tools/ardupilotwaf/chibios.py`).
