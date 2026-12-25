/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "AP_BuildIdentity.h"

#if AP_BUILD_IDENTITY_ENABLED

#include <AP_Common/AP_FWVersion.h>
#include <AP_Common/ExpandingString.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_Stats/AP_Stats.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <GCS_MAVLink/GCS.h>

#define FORCE_VERSION_H_INCLUDE
#include "ap_version.h"
#undef FORCE_VERSION_H_INCLUDE

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <fcntl.h>
#include <unistd.h>
#if defined(__linux__)
#include <sys/resource.h>
#endif
#endif

#ifndef GIT_VERSION_FULL
#define GIT_VERSION_FULL ""
#endif
#ifndef GIT_VERSION_DIRTY
#define GIT_VERSION_DIRTY 1
#endif

extern const AP_HAL::HAL& hal;

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
// common.ld; weak so that a linker script without them reports FAILED
extern "C" {
extern const uint8_t __flash_image_start__[] __attribute__((weak));
extern const uint8_t __flash_image_end__[] __attribute__((weak));
}
#endif

// bytes hashed between pauses, so that the IO thread keeps running
/*
  Cost on the flight controller: one pass of SHA-256 over the image
  (about 2 MB on a Cube Orange+, roughly 0.1 s of CPU at 480 MHz), done
  once per boot in small slices by a lowest-priority thread, so it only
  ever uses time nothing else wants. It waits while the vehicle is armed,
  so it costs nothing in flight while the vehicle is armed.
  A reboot in flight leaves the vehicle disarmed: the soft armed flag is
  false at boot, and Copter does not restore the armed state after a
  watchdog reset. So after a reboot in flight the thread runs in flight
  until the next arm (BI-2). It has the lowest priority, so it takes only
  the time that no other thread wants.
 */
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
// bytes hashed between yields on the flight controller (~0.15 ms at 480 MHz)
static constexpr uint32_t FLASH_SLICE = 4096;
#elif CONFIG_HAL_BOARD == HAL_BOARD_SITL
// SITL reads its executable file in blocks of this size
static constexpr uint32_t FILE_CHUNK = 16384;
#endif
// the hash thread only hashes; reporting is done by update() in the main thread
static constexpr uint32_t HASH_THREAD_STACK = 1280;  // the smallest stack ArduPilot already uses (OSD)

// sleep while the vehicle is armed: the image is measured on the ground
static void wait_until_disarmed()
{
    while (hal.util->get_soft_armed()) {
        hal.scheduler->delay(100);
    }
}

AP_BuildIdentity *AP_BuildIdentity::_singleton;

AP_BuildIdentity::AP_BuildIdentity()
{
    _singleton = this;
    image_hex[0] = 0;
    image_size = 0;
    reported = false;
}

void AP_BuildIdentity::init()
{
    if (hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_BuildIdentity::hash_thread, void),
                                     "buildid", HASH_THREAD_STACK, AP_HAL::Scheduler::PRIORITY_SCRIPTING, 0)) {
        return;
    }
    WITH_SEMAPHORE(sem);
    state = HashState::FAILED;
}

// report the result once it is known.  Main thread, called at 1 Hz.
void AP_BuildIdentity::update()
{
    if (reported) {
        return;
    }
    {
        WITH_SEMAPHORE(sem);
        if (state == HashState::PENDING) {
            return;
        }
    }
    reported = true;
    report();
}

const char *AP_BuildIdentity::source_sha()
{
    return GIT_VERSION_FULL;
}

bool AP_BuildIdentity::dirty()
{
    return GIT_VERSION_DIRTY != 0;
}

AP_BuildIdentity::HashState AP_BuildIdentity::get_image(char digest_hex[2*AP_SHA256::DIGEST_LEN+1], uint32_t &size) const
{
    WITH_SEMAPHORE(sem);
    if (state == HashState::DONE) {
        memcpy(digest_hex, image_hex, sizeof(image_hex));
        size = image_size;
    } else {
        digest_hex[0] = 0;
        size = 0;
    }
    return state;
}

// runs once, in its own thread
void AP_BuildIdentity::hash_thread()
{
    uint32_t size = 0;
    const bool ok = hash_image(size);

    {
        WITH_SEMAPHORE(sem);
        if (ok) {
            uint8_t digest[AP_SHA256::DIGEST_LEN];
            hasher.finish(digest);
            AP_SHA256::to_hex(digest, image_hex);
            image_size = size;
            state = HashState::DONE;
        } else {
            state = HashState::FAILED;
        }
    }
}

bool AP_BuildIdentity::hash_image(uint32_t &size)
{
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    const uintptr_t start = uintptr_t(__flash_image_start__);
    const uintptr_t end = uintptr_t(__flash_image_end__);
    if (start == 0 || end <= start) {
        return false;
    }
    const uint8_t *p = (const uint8_t *)start;
    size = end - start;
    uint32_t remaining = size;
    while (remaining > 0) {
        wait_until_disarmed();
        const uint32_t n = MIN(remaining, FLASH_SLICE);
        // straight from flash: no copy
        hasher.update(p, n);
        p += n;
        remaining -= n;
        hal.scheduler->delay(1);
    }
    return true;
#elif CONFIG_HAL_BOARD == HAL_BOARD_SITL
    const int fd = ::open("/proc/self/exe", O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }
#if defined(__linux__)
    // the SITL image is tens of MB: hash it only with CPU time nothing else
    // wants, so it never slows the simulation or the test harness. On Linux
    // a nice value applies to the calling thread only.
    UNUSED_RESULT(setpriority(PRIO_PROCESS, 0, 19));
#endif
    uint8_t *buf = NEW_NOTHROW uint8_t[FILE_CHUNK];
    if (buf == nullptr) {
        ::close(fd);
        return false;
    }
    bool ok = true;
    size = 0;
    while (true) {
        wait_until_disarmed();
        const ssize_t n = ::read(fd, buf, FILE_CHUNK);
        if (n < 0) {
            ok = false;
            break;
        }
        if (n == 0) {
            break;
        }
        hasher.update(buf, n);
        size += n;
    }
    delete[] buf;
    ::close(fd);
    return ok;
#else
    return false;
#endif
}

// tell the ground station and the log once the hash is finished
void AP_BuildIdentity::report() const
{
    char digest_hex[2*AP_SHA256::DIGEST_LEN+1];
    uint32_t size;
    const HashState hash_state = get_image(digest_hex, size);
    if (hash_state == HashState::DONE) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Build %.12s%s img %.12s",
                      source_sha(), dirty() ? " dirty" : "", digest_hex);
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Build %.12s%s img hash failed",
                      source_sha(), dirty() ? " dirty" : "");
    }
#if HAL_LOGGING_ENABLED
    // only into a log that is already open: every new log gets a VBLD at
    // its start anyway, and this must not open a log file of its own
    AP_Logger &logger = AP::logger();
    if (logger.logging_started()) {
        struct log_VBLD pkt;
        fill_log(pkt);
        logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    }
#endif
}

#if HAL_LOGGING_ENABLED
void AP_BuildIdentity::fill_log(struct log_VBLD &pkt) const
{
    char digest_hex[2*AP_SHA256::DIGEST_LEN+1];
    uint32_t size;
    const HashState hash_state = get_image(digest_hex, size);

    memset(&pkt, 0, sizeof(pkt));
    pkt.head1 = HEAD_BYTE1;
    pkt.head2 = HEAD_BYTE2;
    pkt.msgid = LOG_VBLD_MSG;
    pkt.time_us = AP_HAL::micros64();
    pkt.dirty = dirty() ? 1 : 0;
    pkt.hash_state = uint8_t(hash_state);
    pkt.image_size = size;
    strncpy_noterm(pkt.source_sha, source_sha(), sizeof(pkt.source_sha));
    // exactly 64 characters when done, empty otherwise
    strncpy_noterm(pkt.image_sha256, digest_hex, sizeof(pkt.image_sha256));
}
#endif

// write a JSON string value, escaping what JSON requires
static void json_string(ExpandingString &str, const char *s)
{
    str.printf("\"");
    for (; *s; s++) {
        const char c = *s;
        if (c == '"' || c == '\\') {
            str.printf("\\%c", c);
        } else if ((uint8_t)c < 0x20) {
            str.printf("\\u%04x", unsigned((uint8_t)c));
        } else {
            str.printf("%c", c);
        }
    }
    str.printf("\"");
}

static const char *vehicle_name()
{
#if APM_BUILD_TYPE(APM_BUILD_ArduCopter)
    return "ArduCopter";
#elif APM_BUILD_TYPE(APM_BUILD_Heli)
    return "Heli";
#elif APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    return "ArduPlane";
#elif APM_BUILD_TYPE(APM_BUILD_Rover)
    return "Rover";
#elif APM_BUILD_TYPE(APM_BUILD_ArduSub)
    return "ArduSub";
#elif APM_BUILD_TYPE(APM_BUILD_AntennaTracker)
    return "AntennaTracker";
#elif APM_BUILD_TYPE(APM_BUILD_Blimp)
    return "Blimp";
#else
    return "unknown";
#endif
}

static const char *board_name()
{
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    return CHIBIOS_BOARD_NAME;
#elif CONFIG_HAL_BOARD == HAL_BOARD_SITL
    return "SITL";
#else
    return HAL_BOARD_NAME;
#endif
}

void AP_BuildIdentity::write_json(ExpandingString &str) const
{
    char digest_hex[2*AP_SHA256::DIGEST_LEN+1];
    uint32_t size;
    const HashState hash_state = get_image(digest_hex, size);
    const AP_FWVersion &fwver = AP::fwversion();

    const char *state_name = "pending";
    switch (hash_state) {
    case HashState::PENDING:
        state_name = "pending";
        break;
    case HashState::DONE:
        state_name = "done";
        break;
    case HashState::FAILED:
        state_name = "failed";
        break;
    }

    str.printf("{\"schema\":\"vortex.build-identity/1\"");
    str.printf(",\"source_sha\":");
    json_string(str, source_sha());
    str.printf(",\"dirty\":%s", dirty() ? "true" : "false");
    str.printf(",\"image_hash_state\":\"%s\"", state_name);
    if (hash_state == HashState::DONE) {
        str.printf(",\"image_sha256\":\"%s\",\"image_size\":%lu", digest_hex, (unsigned long)size);
    } else {
        str.printf(",\"image_sha256\":null,\"image_size\":null");
    }
    str.printf(",\"board\":");
    json_string(str, board_name());
#ifdef APJ_BOARD_ID
    str.printf(",\"board_id\":%u", unsigned(APJ_BOARD_ID));
#else
    str.printf(",\"board_id\":null");
#endif
    str.printf(",\"vehicle\":\"%s\"", vehicle_name());
    str.printf(",\"version\":\"%u.%u.%u\"", unsigned(fwver.major), unsigned(fwver.minor), unsigned(fwver.patch));
    str.printf(",\"fw_string\":");
    json_string(str, fwver.fw_string);
    str.printf(",\"vendor_line\":");
    json_string(str, AP_BUILD_IDENTITY_VENDOR_LINE);
    // the two values show if the autopilot started again since the last read
#if AP_STATS_ENABLED
    const AP_Stats *stats = AP::stats();
    if (stats != nullptr) {
        str.printf(",\"boot_count\":%u", unsigned(stats->get_boot_count()));
    } else
#endif
    {
        str.printf(",\"boot_count\":null");
    }
    str.printf(",\"time_since_boot_ms\":%lu", (unsigned long)AP_HAL::millis());
    str.printf("}\n");
}

namespace AP {
AP_BuildIdentity *build_identity()
{
    return AP_BuildIdentity::get_singleton();
}
};

#endif  // AP_BUILD_IDENTITY_ENABLED
