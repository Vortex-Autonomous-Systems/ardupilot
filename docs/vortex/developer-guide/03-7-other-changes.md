# 3.7 Other changes

[Back to chapter 3](03-architecture.md)

This section covers the smaller Vortex changes: the boot tune, the
simulation, the F-14 flight code fixes, the F-12 Aeron frame checks and the
build system.

## Boot tune (`AP_Notify`)

Commit `ccd5ffe268` adds the parameter `NTF_BOOT_TUNE`:

| Value | Tune at boot |
|---|---|
| -1 | None |
| 0 | The ArduPilot start-up tune |
| 1 (default) | The Vortex tune: a spiral up three octaves at about 25 % volume, which ends on a held G6 |
| 2 | The first line of `APM/boot_tune.txt` on the SD card. If the file is not there or is empty, the Vortex tune |

The code is `AP_ToneAlarm::play_boot_tune()` and `play_boot_tune_file()` in
`libraries/AP_Notify/ToneAlarm.cpp`. The tune text is MML, as for the other
ArduPilot tunes.

## Simulation (F-6)

Request F-6 (decision S-22) added simulation fidelity for vortex-sim. All
changes are in the SITL code. The flown firmware does not change, and CI
proves it ([chapter 4](04-tests.md), `vortex sim-only check`).

| Addition | Where | Interface |
|---|---|---|
| Motor rpm from a JSON physics backend | `libraries/SITL/SIM_JSON.cpp` | JSON key "rpm" with "rpm_1" to "rpm_12" (rev/min, by motor number). Each drives the rpm-locked vibration and the ESC telemetry of its output channel |
| An added external magnetic field | `libraries/SITL/SIM_JSON.cpp`, `libraries/SITL/SIM_Aircraft.cpp` | JSON key "mag_ef_add": [N, E, D] in milligauss, earth frame |
| IMU saturation per instance | `libraries/SITL/SITL.cpp`, `libraries/AP_InertialSensor/AP_InertialSensor_SITL.cpp` | `SIM_ACCn_SAT` (m/s/s) and `SIM_GYRn_SAT` (deg/s), n from 1 to 3 |
| GPS fix type | `libraries/SITL/SIM_GPS.cpp`, `SIM_GPS_UBLOX.cpp`, `SIM_GPS_NMEA.cpp` | `SIM_GPSn_FIXTYPE`, and JSON "gps1_fix_type" and "gps2_fix_type" per frame |

The JSON key names are agreed with vortex-sim and frozen. Do not change them
without a decision. The JSON readme
[libraries/SITL/examples/JSON/readme.md](../../../libraries/SITL/examples/JSON/readme.md)
describes them.

Later SITL additions for tests:

| Change | Commit | Why |
|---|---|---|
| VectorNav simulator bad-data option | `2e0a27cd5d` | Test VectorNavEAHRSInvalidData sends invalid frames on every run |
| InertialLabs simulator sends on a fixed 200 Hz grid | `0c3d6ae769` | CI determinism (F-14) |
| Aeron simulator bad-data option | `7146345126`, `fb5a76f999` | Test AeronEAHRSInvalidData sends invalid frames on every run (F-12) |

## SITL HAL fixes (F-14)

These change only `libraries/AP_HAL_SITL`. A flight controller build does
not contain them.

| Commit | Fix | Effect in CI |
|---|---|---|
| `17353ecedd` | Threads check the loop time more rapidly (upstream ec488ac50e) | The logger thread no longer drops log blocks at a high speedup |
| `6203daa328` | `CANIface::_pollRead()` takes the CAN lock across the socket read | Multi-frame DroneCAN transfers no longer arrive out of order. CANGPSCopterMission no longer fails "GPS 2: not healthy" |
| `3e2f16f5a2` | The watchdog persistent data is written atomically | WatchdogHome no longer reads a short file after a reset |
| `4fdfe576a3` | No printf from the watchdog signal handler | |

## F-14 flight code fixes

F-14 (CI determinism) found real faults in flight code. The F-14 rule says
that the merge request names each flight code change and that each has its
own test.

| Library | Commit | Change | Test |
|---|---|---|---|
| `AC_AutoTune` | `d028d6cd85`, `fc48860ea3`, `755f3c54d3` | Upstream fixes: the level check uses the rate magnitude, no level timeout while the yaw target slews, the vehicle settles after the slew | QAUTOTUNEYawRepoint |
| `AP_Logger` (file backend) | `ca69108f76` | `AP_Logger_File::get_num_logs()` counts from the oldest log that exists. Before, the log list had entries for removed logs | TestLogDownloadOldestRemoved |
| `AP_Logger` (block backend) | `c281920d78` | Upstream a602d9a75c: the block backend uses the configured buffer size, not 64 kB at most | DataFlashErase |
| `AP_Baro` | `8181d6806b`, `4e849226ff` | A baro that gave no data at boot is calibrated after 1 s of healthy data, only while disarmed. The text "Baro<n>: late calibration" comes one time. A baro that is never healthy still blocks arming | `VortexBaroLateCalibration` |
| `AP_ExternalAHRS` (VectorNav) | `eebb7e6dc8`, `c530d1e6bf`, `2e0a27cd5d` | A position that is not finite or is out of range is not published (no undefined int32 conversion) | VectorNavEAHRSInvalidData |

The Vortex aircraft use a Cube Orange+. It has no dataflash chip and logs to
the microSD card through the file backend. So `c281920d78` does not change
their logs (from its commit message).

## F-12 Aeron frame value checks

The Aeron external AHRS driver checks each frame with an 8-bit XOR
checksum. That checksum accepts about 1 in 256 corrupted frames. Before
F-12, the driver published the values of such a frame with no check. A
NAV_PARA1 frame with a large or NaN position caused a floating point
exception at the int32_t conversion. This stopped arduplane in the AHRSTrim
test (`d0d7d54c29`).

| Part | Code |
|---|---|
| The dispatch of a frame with a correct checksum | `AP_ExternalAHRS_Aeron_plx::handle_chunk_buf_packet()` in `libraries/AP_ExternalAHRS/AP_ExternalAHRS_Aeron_plx.cpp` |
| The value checks, one for each frame type | `nav_para1_valid()`, `nav_para2_valid()`, `sens_para_valid()`, `gps_para_valid()`, `extd_gnss_valid()` |
| The finite test | `bits_finite()` reads the raw bits, so a signalling NaN cannot raise a trap. `in_limits()` compares only a finite value |
| The limits | The constants at the top of the file, for example a latitude limit of 90 degrees and a speed limit of 1000 m/s |
| The text | "Aeron: invalid data rejected", at most one time in 5 s (the constant WARN_THROTTLE_MS) |

Rules of the change:

- A value that the driver uses, converts or logs must be finite. A value
  that the driver uses or converts must also be inside a wide physical
  limit.
- A frame that fails is dropped as a whole. No value of it is published.
- The quaternion of NAV_PARA2 must have a length from 0.9 to 1.1.
- The limits keep each int32_t and float conversion in range. They reject
  corrupted data. They do not judge the sensor quality.
- The change acts only with `EAHRS_TYPE` 10 (Aeron). No Vortex airframe
  uses this driver.

The SITL Aeron simulator has a bad-data option (`7146345126`,
`fb5a76f999`). With it, the simulator sends one more frame every 200 ms,
with a correct checksum and one bad value. The test AeronEAHRSInvalidData
(`arduplane.py`, group `tests1b`) uses it. The test waits for the text,
flies a mission, and checks the published position against the simulator
(`d5925194e1`).

## Build system

| Commit | File | Change |
|---|---|---|
| `c614805ca0` | `Tools/ardupilotwaf/git_submodule.py`, `Tools/ardupilotwaf/boards.py` | The full commit and a dirty flag in `ap_version.h` (build identity) |
| `b8ca767627` | `Tools/ardupilotwaf/chibios.py` | The image bounds are checked against the `.bin` |
| `f8cb347a9e` | `Tools/ardupilotwaf/ardupilotwaf.py` | `AP_BuildIdentity` is built for vehicles |
| `2fdd8988a7` | `Tools/ardupilotwaf/ardupilotwaf.py` | `ap_find_tests` can build a subset of a tests directory |
| `b718ee9850` | `wscript`, `Tools/ardupilotwaf/ap_library.py`, `Tools/ardupilotwaf/ardupilotwaf.py` | The DroneCAN generated sources compile once, into a shared target. Before, many libraries wrote the same object paths (upstream fix, F-14) |
| `01742a4ea2` | `Tools/scripts/build_ci.sh`, `.github/workflows/test_dds.yml` | The `dds-cube` target: Cube Orange+ Copter with DDS. It proves that the image builds. It is not the image for an aircraft ([chapter 4](04-tests.md)) |
| `a6ecf8a997` | `Tools/scripts/vortex_check_cube_image.sh`, `Tools/scripts/build_ci.sh` | F-23: the image checks of the Cube Orange+ are in one script |
| `95f7c284d5` | `.github/workflows/vortex_release_image.yml` | F-23, S-83: the release image is built two times in a pinned container and compared |
| `317fbf13b8` | `.github/workflows/test_dds.yml`, `.github/workflows/vortex_docs.yml` | F-23: the `cube` job keeps no image. The docs workflow runs the self test of the gate tool |
| `71a35b77b0` | `Tools/scripts/vortex_check_sim_only.sh` | The byte-identical check of the flown image |

`Tools/scripts/build_options.py` and `Tools/scripts/extract_features.py`
know the feature `AP_GRIPPER_MAVLINK_ENABLED`.
