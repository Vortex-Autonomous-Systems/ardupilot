/*
  Differential test of AP_SHA256 against a plain reference SHA-256.

  AP_SHA256 is written for speed (unrolled rounds, a 16 word schedule
  ring, word loads from any alignment). The reference below is the
  textbook FIPS 180-4 algorithm: a 64 word schedule, one round per loop
  iteration, input taken a byte at a time. The reference itself is checked
  against FIPS 180-2 vectors first, then both are compared over:
  - every length 0..1024, at eight alignments, with pseudo-random content,
    in one update and in random splits;
  - multi-MB inputs: random content in random and 4 KB slices (as the
    flash is hashed), and erased flash (0xFF, the .bin gap fill).
 */
#include <AP_gtest.h>

#include <AP_BuildIdentity/AP_SHA256.h>
#include <AP_HAL/AP_HAL.h>

#include <stdlib.h>
#include <string.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

namespace {

class RefSHA256
{
public:
    RefSHA256()
    {
        static const uint32_t init[8] = {
            0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
            0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
        };
        memcpy(h, init, sizeof(h));
    }

    void update(const uint8_t *data, size_t len)
    {
        for (size_t i = 0; i < len; i++) {
            add_byte(data[i]);
            total_bytes++;
        }
    }

    void finish(uint8_t digest[32])
    {
        const uint64_t bits = total_bytes * 8;
        add_byte(0x80);
        while (block_len != 56) {
            add_byte(0);
        }
        for (int i = 7; i >= 0; i--) {
            add_byte(uint8_t(bits >> (8 * i)));
        }
        for (int i = 0; i < 8; i++) {
            for (int j = 0; j < 4; j++) {
                digest[4 * i + j] = uint8_t(h[i] >> (24 - 8 * j));
            }
        }
    }

private:
    static uint32_t rotr(uint32_t x, int n)
    {
        return (x >> n) | (x << (32 - n));
    }

    void add_byte(uint8_t b)
    {
        block[block_len++] = b;
        if (block_len == 64) {
            compress();
            block_len = 0;
        }
    }

    void compress()
    {
        static const uint32_t k[64] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
            0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
            0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
            0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
            0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
            0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
        };
        uint32_t w[64];
        for (int t = 0; t < 16; t++) {
            w[t] = (uint32_t(block[4 * t]) << 24) | (uint32_t(block[4 * t + 1]) << 16) |
                   (uint32_t(block[4 * t + 2]) << 8) | uint32_t(block[4 * t + 3]);
        }
        for (int t = 16; t < 64; t++) {
            const uint32_t s0 = rotr(w[t - 15], 7) ^ rotr(w[t - 15], 18) ^ (w[t - 15] >> 3);
            const uint32_t s1 = rotr(w[t - 2], 17) ^ rotr(w[t - 2], 19) ^ (w[t - 2] >> 10);
            w[t] = s1 + w[t - 7] + s0 + w[t - 16];
        }
        uint32_t v[8];
        memcpy(v, h, sizeof(v));
        for (int t = 0; t < 64; t++) {
            const uint32_t e = v[4];
            const uint32_t a = v[0];
            const uint32_t t1 = v[7] + (rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25)) + ((e & v[5]) ^ (~e & v[6])) + k[t] + w[t];
            const uint32_t t2 = (rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22)) + ((a & v[1]) ^ (a & v[2]) ^ (v[1] & v[2]));
            for (int i = 7; i > 0; i--) {
                v[i] = v[i - 1];
            }
            v[4] += t1;
            v[0] = t1 + t2;
        }
        for (int i = 0; i < 8; i++) {
            h[i] += v[i];
        }
    }

    uint32_t h[8];
    uint8_t block[64];
    uint8_t block_len = 0;
    uint64_t total_bytes = 0;
};

// deterministic content, so a failure can be reproduced
class XorShift
{
public:
    explicit XorShift(uint32_t seed) : s(seed) {}
    uint32_t next()
    {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
    void fill(uint8_t *p, size_t len)
    {
        for (size_t i = 0; i < len; i++) {
            p[i] = uint8_t(next() >> 24);
        }
    }
private:
    uint32_t s;
};

void ref_digest(const uint8_t *data, size_t len, uint8_t digest[32])
{
    RefSHA256 ref;
    ref.update(data, len);
    ref.finish(digest);
}

void ref_hex(const char *msg, char hex[65])
{
    uint8_t d[32];
    ref_digest((const uint8_t *)msg, strlen(msg), d);
    AP_SHA256::to_hex(d, hex);
}

}  // namespace

// the reference is right before anything is compared with it
TEST(AP_SHA256_Differential, reference_known_answers)
{
    char hex[65];
    ref_hex("", hex);
    EXPECT_STREQ(hex, "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    ref_hex("abc", hex);
    EXPECT_STREQ(hex, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    ref_hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq", hex);
    EXPECT_STREQ(hex, "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
}

// every length 0..1024 at eight alignments, in one update
TEST(AP_SHA256_Differential, every_length_and_alignment)
{
    static uint8_t buf[1024 + 8];
    XorShift rng(0x2545F491);
    for (uint16_t len = 0; len <= 1024; len++) {
        for (uint8_t align = 0; align < 8; align++) {
            rng.fill(&buf[align], len);
            uint8_t want[32];
            ref_digest(&buf[align], len, want);
            AP_SHA256 sha;
            sha.update(&buf[align], len);
            uint8_t got[32];
            sha.finish(got);
            ASSERT_EQ(0, memcmp(want, got, 32)) << "len " << len << " align " << unsigned(align);
        }
    }
}

// every length 0..1024 fed in random pieces from odd addresses
TEST(AP_SHA256_Differential, every_length_random_splits)
{
    static uint8_t buf[1024 + 8];
    XorShift rng(0x9E3779B9);
    for (uint16_t len = 0; len <= 1024; len++) {
        const uint8_t align = rng.next() % 8;
        rng.fill(&buf[align], len);
        uint8_t want[32];
        ref_digest(&buf[align], len, want);
        AP_SHA256 sha;
        size_t done = 0;
        while (done < len) {
            size_t n = 1 + rng.next() % 150;
            if (n > len - done) {
                n = len - done;
            }
            sha.update(&buf[align + done], n);
            done += n;
        }
        uint8_t got[32];
        sha.finish(got);
        ASSERT_EQ(0, memcmp(want, got, 32)) << "len " << len;
    }
}

// a multi-MB image hashed in random slices and in 4 KB slices from an odd address
TEST(AP_SHA256_Differential, multi_megabyte_random)
{
    const size_t len = 3 * 1024 * 1024 + 17;
    uint8_t *mem = (uint8_t *)malloc(len + 3);
    ASSERT_NE(mem, nullptr);
    uint8_t *data = mem + 3;
    XorShift rng(0x1234567);
    rng.fill(data, len);

    uint8_t want[32];
    ref_digest(data, len, want);

    AP_SHA256 random_slices;
    size_t done = 0;
    while (done < len) {
        size_t n = 1 + rng.next() % 20000;
        if (n > len - done) {
            n = len - done;
        }
        random_slices.update(&data[done], n);
        done += n;
    }
    uint8_t got[32];
    random_slices.finish(got);
    EXPECT_EQ(0, memcmp(want, got, 32));

    AP_SHA256 flash_slices;
    for (done = 0; done < len; done += 4096) {
        flash_slices.update(&data[done], (len - done < 4096) ? len - done : 4096);
    }
    flash_slices.finish(got);
    EXPECT_EQ(0, memcmp(want, got, 32));

    free(mem);
}

// erased flash: the .bin is gap-filled with 0xFF
TEST(AP_SHA256_Differential, multi_megabyte_erased_flash)
{
    const size_t len = 2 * 1024 * 1024;
    uint8_t *data = (uint8_t *)malloc(len);
    ASSERT_NE(data, nullptr);
    memset(data, 0xFF, len);
    uint8_t want[32];
    ref_digest(data, len, want);
    AP_SHA256 sha;
    sha.update(data, len);
    uint8_t got[32];
    sha.finish(got);
    EXPECT_EQ(0, memcmp(want, got, 32));
    free(data);
}

AP_GTEST_MAIN()
