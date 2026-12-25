/*
  The checksum of a set of scripts (SCR_LD_CHECKSUM, SCR_RUN_CHECKSUM).
  The drone-setup tool calculates the same value, so the test pins the
  algorithm with numbers from a second implementation (Python, zlib).
 */
#include <AP_gtest.h>

#include <string.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/crc.h>
#include <AP_Scripting/AP_Scripting_checksum.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static uint32_t crc_of(const char *text)
{
    return crc_crc32(0, (const uint8_t *)text, strlen(text));
}

static uint32_t sum_of(const uint32_t *crcs, uint8_t n)
{
    AP_Scripting_Checksum c;
    for (uint8_t i = 0; i < n; i++) {
        c.add(crcs[i]);
    }
    return c.param_value();
}

TEST(ScriptChecksum, ValuesOfASecondImplementation)
{
    // zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF
    const uint32_t a = crc_of("return 1\n");
    const uint32_t b = crc_of("return 2\n");
    const uint32_t digits = crc_of("123456789");
    EXPECT_EQ(1136178709U, a);
    EXPECT_EQ(1754654166U, b);
    EXPECT_EQ(771566984U, digits);

    const uint32_t set[] { a, b, digits };
    EXPECT_EQ(3716630U, sum_of(set, 1));
    EXPECT_EQ(5151725U, sum_of(set, 2));
    EXPECT_EQ(4966774U, sum_of(set, 3));
}

TEST(ScriptChecksum, NoDependencyOnTheSequence)
{
    const uint32_t set[] { 0x2fb3262e, 0x98c6b641, 0x3b0068a1, 0x14cf0717 };
    const uint32_t want = sum_of(set, 4);
    // each of the 24 sequences
    for (uint8_t i = 0; i < 4; i++) {
        for (uint8_t j = 0; j < 4; j++) {
            for (uint8_t k = 0; k < 4; k++) {
                if (i == j || i == k || j == k) {
                    continue;
                }
                const uint8_t l = 6 - i - j - k;
                const uint32_t other[] { set[i], set[j], set[k], set[l] };
                EXPECT_EQ(want, sum_of(other, 4));
            }
        }
    }
}

TEST(ScriptChecksum, EqualFilesDoNotCancel)
{
    const uint32_t good = 0x2fb3262e;
    for (const uint32_t extra : {0x98c6b641U, 0x3b0068a1U, 0x14cf0717U, 0x00000000U, 0x00000001U}) {
        const uint32_t set[] { good, extra, extra, extra };
        // the third equal file is the first one of an XOR again
        EXPECT_NE(sum_of(set, 1), sum_of(set, 2)) << extra;
        EXPECT_NE(sum_of(set, 1), sum_of(set, 3)) << extra;
        EXPECT_NE(sum_of(set, 2), sum_of(set, 3)) << extra;
        EXPECT_NE(sum_of(set, 2), sum_of(set, 4)) << extra;
    }
}

TEST(ScriptChecksum, AnEmptyFileCounts)
{
    EXPECT_EQ(0U, crc_of(""));
    const uint32_t set[] { 0x2fb3262e, crc_of("") };
    EXPECT_NE(sum_of(set, 1), sum_of(set, 2));
}

TEST(ScriptChecksum, RemoveIsTheInverseOfAdd)
{
    AP_Scripting_Checksum c;
    EXPECT_EQ(0U, c.param_value());
    c.add(0xFFFFFFFF);
    c.add(0x98c6b641);
    c.add(0x3b0068a1);
    const uint32_t want = c.param_value();
    c.add(0x14cf0717);
    EXPECT_NE(want, c.param_value());
    c.remove(0x14cf0717);
    EXPECT_EQ(want, c.param_value());
    // the scripts end in a different sequence than they started
    c.remove(0xFFFFFFFF);
    c.remove(0x3b0068a1);
    c.remove(0x98c6b641);
    EXPECT_EQ(0U, c.param_value());
}

TEST(ScriptChecksum, ASecondStartOfTheEngineGivesTheSameValue)
{
    AP_Scripting_Checksum c;
    c.add(0x98c6b641);
    c.add(0x3b0068a1);
    const uint32_t first = c.param_value();
    c.clear();
    EXPECT_EQ(0U, c.param_value());
    c.add(0x3b0068a1);
    c.add(0x98c6b641);
    EXPECT_EQ(first, c.param_value());
}

// only -1 is no pin. The pin 0 is the pin of a set with no script
TEST(ScriptChecksum, ACompanionNeedsAPin)
{
    for (const int32_t pin : { -1, -2, 0, 5, 0x007FFFFF }) {
        EXPECT_EQ(AP_Scripting_Checksum::pin_absent(true, true, pin), pin == -1) << pin;
        EXPECT_FALSE(AP_Scripting_Checksum::pin_absent(false, true, pin)) << pin;
        EXPECT_FALSE(AP_Scripting_Checksum::pin_absent(true, false, pin)) << pin;
        EXPECT_FALSE(AP_Scripting_Checksum::pin_absent(false, false, pin)) << pin;
    }
}

TEST(ScriptChecksum, ThePin)
{
    // no pin: each value is correct
    EXPECT_TRUE(AP_Scripting_Checksum::agrees(-1, 0));
    EXPECT_TRUE(AP_Scripting_Checksum::agrees(-1, 0x007FFFFF));

    EXPECT_TRUE(AP_Scripting_Checksum::agrees(3866585, 3866585));
    EXPECT_FALSE(AP_Scripting_Checksum::agrees(3866585, 3866584));
    EXPECT_FALSE(AP_Scripting_Checksum::agrees(3866585, 0));
    // zero is a pin: no script at all
    EXPECT_TRUE(AP_Scripting_Checksum::agrees(0, 0));
    EXPECT_FALSE(AP_Scripting_Checksum::agrees(0, 1));
    // only -1 switches the check off
    EXPECT_FALSE(AP_Scripting_Checksum::agrees(-2, 0));

    // only the lowest 23 bits count, on each side
    EXPECT_TRUE(AP_Scripting_Checksum::agrees(0x00800005, 5));
    EXPECT_FALSE(AP_Scripting_Checksum::agrees(0x00800005, 6));
    EXPECT_TRUE(AP_Scripting_Checksum::agrees(5, 0xFF800005U));
    EXPECT_FALSE(AP_Scripting_Checksum::agrees(6, 0xFF800005U));
    // each value of the parameter goes through a float with no change
    for (uint32_t v : {0U, 1U, 837031U, 0x007FFFFEU, 0x007FFFFFU}) {
        EXPECT_EQ(v, uint32_t(float(v)));
        EXPECT_TRUE(AP_Scripting_Checksum::agrees(int32_t(float(v)), v));
    }
}

AP_GTEST_MAIN()
