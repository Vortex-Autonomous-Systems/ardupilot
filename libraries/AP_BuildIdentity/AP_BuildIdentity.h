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
#pragma once

/*
  Build identity: the full source commit, whether the build was made from
  a dirty work tree, and the SHA-256 of the firmware image, measured on
  the running vehicle (not written in by the build).

  - ChibiOS: the flash image between __flash_image_start__ and
    __flash_image_end__ (common.ld), which is exactly the .bin (the build
    checks this), so the digest equals the SHA-256 of the released .bin.
  - SITL: the running executable file.

  It is reported as @SYS/build.json (read over MAVLink FTP), in the VBLD
  log message and once as a STATUSTEXT. The document format is
  "vortex.build-identity/1" (vortex-contracts cloud-gcs-firmware-manifest).
 */

#include "AP_BuildIdentity_config.h"

#if AP_BUILD_IDENTITY_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_HAL/Semaphores.h>
#include <AP_Logger/LogStructure.h>
#include "AP_SHA256.h"

class ExpandingString;

class AP_BuildIdentity
{
public:
    AP_BuildIdentity();

    CLASS_NO_COPY(AP_BuildIdentity);

    static AP_BuildIdentity *get_singleton() { return _singleton; }

    enum class HashState : uint8_t {
        PENDING = 0,  // not finished yet
        DONE = 1,
        FAILED = 2,   // the image could not be read
    };

    // start measuring the image in a low priority thread
    void init();

    // report the result once it is known; main thread, 1 Hz
    void update();

    // the full source commit, 40 lowercase hex characters
    static const char *source_sha();

    // true if the work tree differed from the commit at build time
    static bool dirty();

    // the measured image; digest_hex and size are set only when DONE
    HashState get_image(char digest_hex[2*AP_SHA256::DIGEST_LEN+1], uint32_t &size) const;

    // the identity document served as @SYS/build.json
    void write_json(ExpandingString &str) const;

    // the VBLD log message
    void fill_log(struct log_VBLD &pkt) const;

private:
    static AP_BuildIdentity *_singleton;

    void hash_thread();
    bool hash_image(uint32_t &size);
    void report() const;

    AP_SHA256 hasher;       // only used by the hash thread
    bool reported;          // only used by the main thread

    mutable HAL_Semaphore sem;
    HashState state = HashState::PENDING;
    char image_hex[2*AP_SHA256::DIGEST_LEN+1];
    uint32_t image_size;
};

namespace AP {
AP_BuildIdentity *build_identity();
};

#endif  // AP_BUILD_IDENTITY_ENABLED
