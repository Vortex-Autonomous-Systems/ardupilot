# 3.3 Build identity

[Back to chapter 3](03-architecture.md)

The reference is
[libraries/AP_BuildIdentity/README.md](../../../libraries/AP_BuildIdentity/README.md).
This section gives the code path and the history.

## What it does and why

The vehicle reports which commit it was built from, whether the work tree
was dirty, and a SHA-256 of the image that runs. A ground station and the
cloud compare these values with the build manifest (vortex-contracts
`cloud-gcs-firmware-manifest`, document `vortex.build-identity/1`).

The upstream value `AUTOPILOT_VERSION.flight_custom_version` is not
sufficient. It holds only 8 characters (32 bits) of the commit and says
nothing about a dirty tree. So builds of different code can report the same
value. Request F-3 added this library. Vortex staff never admit a dirty build.

## Data flow

```text
build time (waf)                          run time (vehicle)
----------------                          ------------------
git rev-parse HEAD  -> GIT_VERSION_FULL   AP_Vehicle::setup()
git status          -> GIT_VERSION_DIRTY    -> AP_BuildIdentity::init()
   (ap_version.h)                              -> thread "buildid", PRIORITY_SCRIPTING
linker script marks                              -> hash_image(): SHA-256 of the image
__flash_image_start__/__flash_image_end__        -> state DONE or FAILED
                                          AP_Vehicle 1 Hz task
                                            -> AP_BuildIdentity::update()
                                               -> report(): STATUSTEXT and VBLD (once)
                                          @SYS/build.json (MAVLink FTP)
                                            -> AP_BuildIdentity::write_json()
                                          start of every log
                                            -> LoggerMessageWriter: VBLD
```

## Code map

| Part | File | Function or item |
|---|---|---|
| Commit and dirty flag | `Tools/ardupilotwaf/git_submodule.py`, `Tools/ardupilotwaf/boards.py` (ap_version.h, commit `c614805ca0`) | `GIT_VERSION_FULL`, `GIT_VERSION_DIRTY` |
| Image bounds on ChibiOS | `libraries/AP_HAL_ChibiOS/hwdef/common/common.ld`, `Tools/ardupilotwaf/chibios.py` | The build fails if the bounds and the `.bin` length differ |
| The library | `libraries/AP_BuildIdentity/AP_BuildIdentity.cpp` | `init()`, `hash_thread()`, `hash_image()`, `update()`, `report()`, `fill_log()`, `write_json()` |
| SHA-256 | `libraries/AP_BuildIdentity/AP_SHA256.cpp` | Unrolled, built at -O2 on all boards |
| Start of the thread | `libraries/AP_Vehicle/AP_Vehicle.cpp` | `build_identity.init()` in `setup()` |
| The 1 Hz report | `libraries/AP_Vehicle/AP_Vehicle.cpp` | `build_identity.update()` |
| `@SYS/build.json` | `libraries/AP_Filesystem/AP_Filesystem_Sys.cpp` | |
| VBLD log message | `libraries/AP_Logger/LogStructure.h`, `libraries/AP_Logger/LoggerMessageWriter.cpp` | Written as a critical block at the start of each log |
| Build for vehicles | `Tools/ardupilotwaf/ardupilotwaf.py` | Commit `f8cb347a9e` |

## The hash thread

The owner asked that the hash is cheap on the flight controller. The design
(commit `ce8b6c1824`) is:

- The thread "buildid" has the scripting priority, the lowest.
- On ChibiOS it reads the image straight from flash, with no copy. It
  hashes 4 KB slices with a 1 ms sleep between them.
- Before each slice it waits while the vehicle is armed. A reboot in flight
  leaves the vehicle disarmed: the soft armed flag is false at boot, and
  Copter does not restore the armed state after a watchdog reset. So after
  a reboot in flight the hash runs in flight, at the lowest priority, until
  the next arm (BI-2, F-26).
- On SITL it hashes `/proc/self/exe` and sets the thread to nice 19
  (`4d3d415d71`).
- The thread only hashes. The STATUSTEXT and the VBLD message come from the
  main thread at 1 Hz, after the result is known.

The CPU cost on a Cube Orange+ (about 0.1 s for each boot) is an estimate. It
is not measured yet. The first props-off bench run must record
`@SYS/threads.txt` and the boot-to-hash-done time from VBLD.

### Why SITL hashes at nice 19

With the build identity, the Copter test DynamicNotches failed on every
branch, and it passed on every branch without it. The SITL image is tens of
MB, and the hash took CPU time from the simulation. Commit `4d3d415d71` sets
nice 19 on the hash thread only. After that, DynamicNotches and GyroFFT
passed. Keep this in mind when you change any thread that runs in SITL.

## Outputs

The fields of `@SYS/build.json`, the VBLD fields and the STATUSTEXT format
are in the library README. The file also has `boot_count` and
`time_since_boot_ms` (in this tree, gate pending). They show a restart of the
autopilot. They are not a part of the identity. Two rules for code that reads the
outputs:

- Never match on the STATUSTEXT "Build ... img ...". It is for people.
- Read `@SYS/build.json` or the VBLD message. VBLD `HSt` is 0 (pending),
  1 (done) or 2 (failed).

## The release record

A `--consistent-builds` build always reports dirty. A release image must come
from a clean checkout in CI. The workflow `vortex release image` (F-23)
makes it and checks that the image has the full commit and the dirty flag 0
([chapter 2](02-branches-and-releases.md), [chapter 4](04-tests.md)). An
image from the `cube` job of `test dds` has placeholder values for the git
version, so it is not a release image.
The image SHA-256 that the vehicle reports must be equal to `sha256sum` of
the released `.bin`. Release signing is not in place yet.

## Tests

| Test | Where | What it proves |
|---|---|---|
| `test_sha256.cpp` | `libraries/AP_BuildIdentity/tests` | FIPS 180-2 vectors and every split of the input |
| `test_sha256_differential.cpp` | `libraries/AP_BuildIdentity/tests` | The fast SHA-256 against a plain reference: every length from 0 to 1024 at eight alignments, random splits, inputs of several MB |
| `test_build_identity_state.cpp` | `libraries/AP_BuildIdentity/tests` | While the calculation runs, the file and VBLD have no sum |
| BuildIdentity | `Tools/autotest/arducopter.py` | `@SYS/build.json` from SITL against the binary SHA-256 and size, `git rev-parse HEAD` and VBLD |
| Image bounds | `Tools/ardupilotwaf/chibios.py` | The image bounds against the `.bin`, in every ChibiOS build |
