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
  SHA-256 (FIPS 180-4), incremental. Used to report a digest of the
  firmware image; not used for anything secret, so it makes no attempt to
  run in constant time.
 */

#include <stdint.h>
#include <stddef.h>

class AP_SHA256
{
public:
    static constexpr uint8_t DIGEST_LEN = 32;

    AP_SHA256() { reset(); }

    // start a new digest
    void reset();

    // add len bytes
    void update(const uint8_t *data, size_t len);

    // finish and write the 32 byte digest; reset() before reusing
    void finish(uint8_t digest[DIGEST_LEN]);

    // write a digest as 64 lowercase hex characters and a terminating nul
    static void to_hex(const uint8_t digest[DIGEST_LEN], char hex[2*DIGEST_LEN+1]);

private:
    void transform(const uint8_t block[64]);

    uint32_t state[8];
    uint64_t total_len;   // bytes added so far
    uint8_t buffer[64] {};
    uint8_t buffer_len;
};
