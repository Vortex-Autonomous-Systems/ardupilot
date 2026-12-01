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

// hashing the image is the one heavy computation here: -O2 makes it about
// twice as fast on the flight controller (whose default is -Os) and keeps
// it cheap in -O0 SITL builds
#pragma GCC optimize("O2")

#include "AP_SHA256.h"

#include <string.h>

// FIPS 180-4 section 4.2.2
static const uint32_t K[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
};

static inline uint32_t rotr(uint32_t x, uint8_t n)
{
    return (x >> n) | (x << (32 - n));
}

// big-endian 32 bit load from any alignment (one LDR + REV on Cortex-M7)
static inline uint32_t load_be32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v, p, sizeof(v));
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    v = __builtin_bswap32(v);
#endif
    return v;
}

void AP_SHA256::reset()
{
    // FIPS 180-4 section 5.3.3
    state[0] = 0x6a09e667;
    state[1] = 0xbb67ae85;
    state[2] = 0x3c6ef372;
    state[3] = 0xa54ff53a;
    state[4] = 0x510e527f;
    state[5] = 0x9b05688c;
    state[6] = 0x1f83d9ab;
    state[7] = 0x5be0cd19;
    total_len = 0;
    buffer_len = 0;
}

/*
  FIPS 180-4 section 6.2.2. The message schedule is kept as a 16 word
  ring (64 bytes of stack instead of 256) and the rounds are unrolled by
  eight with the working variables renamed instead of shifted, so a
  block costs roughly 25 to 30 cycles per byte on a Cortex-M7.
 */
#define SHA_S0(x) (rotr(x, 2) ^ rotr(x, 13) ^ rotr(x, 22))
#define SHA_S1(x) (rotr(x, 6) ^ rotr(x, 11) ^ rotr(x, 25))
#define SHA_s0(x) (rotr(x, 7) ^ rotr(x, 18) ^ ((x) >> 3))
#define SHA_s1(x) (rotr(x, 17) ^ rotr(x, 19) ^ ((x) >> 10))
#define SHA_CH(x, y, z) ((z) ^ ((x) & ((y) ^ (z))))
#define SHA_MAJ(x, y, z) (((x) & (y)) | ((z) & ((x) | (y))))
// schedule word i (i >= 16) in place in the ring
#define SHA_W(i) (w[(i) & 15] += SHA_s1(w[((i) - 2) & 15]) + w[((i) - 7) & 15] + SHA_s0(w[((i) - 15) & 15]))
#define SHA_ROUND(a, b, c, d, e, f, g, h, i, wi) do {                            const uint32_t t1 = h + SHA_S1(e) + SHA_CH(e, f, g) + K[i] + (wi);         d += t1;                                                                h = t1 + SHA_S0(a) + SHA_MAJ(a, b, c);                              } while (0)

void AP_SHA256::transform(const uint8_t block[64])
{
    uint32_t w[16];
    uint32_t a = state[0];
    uint32_t b = state[1];
    uint32_t c = state[2];
    uint32_t d = state[3];
    uint32_t e = state[4];
    uint32_t f = state[5];
    uint32_t g = state[6];
    uint32_t h = state[7];

    for (uint8_t i = 0; i < 16; i += 8) {
        for (uint8_t j = 0; j < 8; j++) {
            w[i + j] = load_be32(&block[4 * (i + j)]);
        }
        SHA_ROUND(a, b, c, d, e, f, g, h, i + 0, w[i + 0]);
        SHA_ROUND(h, a, b, c, d, e, f, g, i + 1, w[i + 1]);
        SHA_ROUND(g, h, a, b, c, d, e, f, i + 2, w[i + 2]);
        SHA_ROUND(f, g, h, a, b, c, d, e, i + 3, w[i + 3]);
        SHA_ROUND(e, f, g, h, a, b, c, d, i + 4, w[i + 4]);
        SHA_ROUND(d, e, f, g, h, a, b, c, i + 5, w[i + 5]);
        SHA_ROUND(c, d, e, f, g, h, a, b, i + 6, w[i + 6]);
        SHA_ROUND(b, c, d, e, f, g, h, a, i + 7, w[i + 7]);
    }
    for (uint8_t i = 16; i < 64; i += 8) {
        SHA_ROUND(a, b, c, d, e, f, g, h, i + 0, SHA_W(i + 0));
        SHA_ROUND(h, a, b, c, d, e, f, g, i + 1, SHA_W(i + 1));
        SHA_ROUND(g, h, a, b, c, d, e, f, i + 2, SHA_W(i + 2));
        SHA_ROUND(f, g, h, a, b, c, d, e, i + 3, SHA_W(i + 3));
        SHA_ROUND(e, f, g, h, a, b, c, d, i + 4, SHA_W(i + 4));
        SHA_ROUND(d, e, f, g, h, a, b, c, i + 5, SHA_W(i + 5));
        SHA_ROUND(c, d, e, f, g, h, a, b, i + 6, SHA_W(i + 6));
        SHA_ROUND(b, c, d, e, f, g, h, a, i + 7, SHA_W(i + 7));
    }

    state[0] += a;
    state[1] += b;
    state[2] += c;
    state[3] += d;
    state[4] += e;
    state[5] += f;
    state[6] += g;
    state[7] += h;
}

#undef SHA_S0
#undef SHA_S1
#undef SHA_s0
#undef SHA_s1
#undef SHA_CH
#undef SHA_MAJ
#undef SHA_W
#undef SHA_ROUND

void AP_SHA256::update(const uint8_t *data, size_t len)
{
    total_len += len;
    if (buffer_len > 0) {
        const size_t n = (len < size_t(64 - buffer_len)) ? len : size_t(64 - buffer_len);
        memcpy(&buffer[buffer_len], data, n);
        buffer_len += n;
        data += n;
        len -= n;
        if (buffer_len < 64) {
            return;
        }
        transform(buffer);
        buffer_len = 0;
    }
    while (len >= 64) {
        transform(data);
        data += 64;
        len -= 64;
    }
    if (len > 0) {
        memcpy(buffer, data, len);
        buffer_len = len;
    }
}

void AP_SHA256::finish(uint8_t digest[DIGEST_LEN])
{
    // FIPS 180-4 section 5.1.1: a 1 bit, zeros, then the length in bits
    const uint64_t total_bits = total_len * 8;
    buffer[buffer_len++] = 0x80;
    if (buffer_len > 56) {
        memset(&buffer[buffer_len], 0, 64 - buffer_len);
        transform(buffer);
        buffer_len = 0;
    }
    memset(&buffer[buffer_len], 0, 56 - buffer_len);
    for (uint8_t i = 0; i < 8; i++) {
        buffer[56 + i] = uint8_t(total_bits >> (56 - 8*i));
    }
    transform(buffer);

    for (uint8_t i = 0; i < 8; i++) {
        digest[4*i] = uint8_t(state[i] >> 24);
        digest[4*i+1] = uint8_t(state[i] >> 16);
        digest[4*i+2] = uint8_t(state[i] >> 8);
        digest[4*i+3] = uint8_t(state[i]);
    }
}

void AP_SHA256::to_hex(const uint8_t digest[DIGEST_LEN], char hex[2*DIGEST_LEN+1])
{
    static const char digits[] = "0123456789abcdef";
    for (uint8_t i = 0; i < DIGEST_LEN; i++) {
        hex[2*i] = digits[digest[i] >> 4];
        hex[2*i+1] = digits[digest[i] & 0x0f];
    }
    hex[2*DIGEST_LEN] = 0;
}
