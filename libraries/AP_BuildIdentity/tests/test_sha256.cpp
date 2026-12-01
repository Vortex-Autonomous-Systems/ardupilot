/*
  Tests for AP_SHA256 against the known-answer vectors of FIPS 180-2
  (appendix B) and digests of other inputs from an independent SHA-256
  (Python hashlib), including input split across block boundaries.
 */
#include <AP_gtest.h>

#include <AP_BuildIdentity/AP_SHA256.h>
#include <AP_HAL/AP_HAL.h>

#include <string.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static void digest_hex(const uint8_t *data, size_t len, char hex[2*AP_SHA256::DIGEST_LEN+1])
{
    AP_SHA256 sha;
    sha.update(data, len);
    uint8_t digest[AP_SHA256::DIGEST_LEN];
    sha.finish(digest);
    AP_SHA256::to_hex(digest, hex);
}

static void expect_digest(const char *msg, const char *expected)
{
    char hex[2*AP_SHA256::DIGEST_LEN+1];
    digest_hex((const uint8_t *)msg, strlen(msg), hex);
    EXPECT_STREQ(hex, expected);
}

TEST(AP_SHA256, empty)
{
    expect_digest("", "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
}

TEST(AP_SHA256, abc)
{
    // FIPS 180-2 B.1
    expect_digest("abc", "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}

TEST(AP_SHA256, two_blocks)
{
    // FIPS 180-2 B.2: 56 bytes, so the padding needs a second block
    expect_digest("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq",
                  "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
}

TEST(AP_SHA256, million_a)
{
    // FIPS 180-2 B.3, fed in uneven pieces
    AP_SHA256 sha;
    uint8_t a[997];
    memset(a, 'a', sizeof(a));
    size_t remaining = 1000000;
    while (remaining > 0) {
        const size_t n = remaining < sizeof(a) ? remaining : sizeof(a);
        sha.update(a, n);
        remaining -= n;
    }
    uint8_t digest[AP_SHA256::DIGEST_LEN];
    sha.finish(digest);
    char hex[2*AP_SHA256::DIGEST_LEN+1];
    AP_SHA256::to_hex(digest, hex);
    EXPECT_STREQ(hex, "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

TEST(AP_SHA256, any_split_gives_the_same_digest)
{
    // bytes 0..255 five times (1280 bytes)
    uint8_t data[1280];
    for (uint16_t i = 0; i < sizeof(data); i++) {
        data[i] = uint8_t(i);
    }
    const char *expected = "d414b085826eb06778483ba35564dc849e643359f69ed9747878ba6e54985bed";

    char hex[2*AP_SHA256::DIGEST_LEN+1];
    digest_hex(data, sizeof(data), hex);
    EXPECT_STREQ(hex, expected);

    // every split point, including around the 55/56/64 byte padding edges
    for (uint16_t split = 0; split <= sizeof(data); split++) {
        AP_SHA256 sha;
        sha.update(data, split);
        sha.update(&data[split], sizeof(data) - split);
        uint8_t digest[AP_SHA256::DIGEST_LEN];
        sha.finish(digest);
        AP_SHA256::to_hex(digest, hex);
        EXPECT_STREQ(hex, expected) << "split at " << split;
    }
}

TEST(AP_SHA256, padding_boundaries)
{
    // lengths either side of the 56 byte padding limit and the 64 byte block
    static const struct {
        uint8_t len;
        const char *digest;
    } cases[] = {
        { 55, "9f4390f8d30c2dd92ec9f095b65e2b9ae9b0a925a5258e241c9f1e910f734318" },
        { 56, "b35439a4ac6f0948b6d6f9e3c6af0f5f590ce20f1bde7090ef7970686ec6738a" },
        { 57, "f13b2d724659eb3bf47f2dd6af1accc87b81f09f59f2b75e5c0bed6589dfe8c6" },
        { 63, "7d3e74a05d7db15bce4ad9ec0658ea98e3f06eeecf16b4c6fff2da457ddc2f34" },
        { 64, "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb" },
        { 65, "635361c48bb9eab14198e76ea8ab7f1a41685d6ad62aa9146d301d4f17eb0ae0" },
    };
    uint8_t data[65];
    memset(data, 'a', sizeof(data));
    for (const auto &c : cases) {
        char hex[2*AP_SHA256::DIGEST_LEN+1];
        digest_hex(data, c.len, hex);
        EXPECT_STREQ(hex, c.digest) << "length " << unsigned(c.len);
    }
}

TEST(AP_SHA256, reset_starts_again)
{
    AP_SHA256 sha;
    sha.update((const uint8_t *)"something else", 14);
    sha.reset();
    sha.update((const uint8_t *)"abc", 3);
    uint8_t digest[AP_SHA256::DIGEST_LEN];
    sha.finish(digest);
    char hex[2*AP_SHA256::DIGEST_LEN+1];
    AP_SHA256::to_hex(digest, hex);
    EXPECT_STREQ(hex, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}

// input that does not start on a word boundary, as flash slices and file
// reads need not
TEST(AP_SHA256, unaligned_input)
{
    uint8_t data[300];
    for (uint16_t i = 0; i < sizeof(data); i++) {
        data[i] = uint8_t(i * 7 + 3);
    }
    uint8_t want[AP_SHA256::DIGEST_LEN];
    {
        AP_SHA256 sha;
        sha.update(data, sizeof(data) - 3);
        sha.finish(want);
    }
    for (uint8_t offset = 1; offset < 4; offset++) {
        uint8_t shifted[sizeof(data) + 4];
        memcpy(&shifted[offset], data, sizeof(data) - 3);
        AP_SHA256 sha;
        sha.update(&shifted[offset], sizeof(data) - 3);
        uint8_t got[AP_SHA256::DIGEST_LEN];
        sha.finish(got);
        EXPECT_EQ(0, memcmp(want, got, sizeof(got)));
    }
}

AP_GTEST_MAIN()
