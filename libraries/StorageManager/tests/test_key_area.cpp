/*
  The MAVLink signing key does not leave the vehicle in a copy of the
  storage. The tests prove:
  - find_key_area() finds the key area at each place of a table, and
    changes nothing for a table with no key area;
  - zero_overlap() writes zeros on each byte of the key area that a copy
    holds, and on no other byte, for each offset and length;
  - zero_key_area() uses the layout of this build.
 */
#include <AP_gtest.h>

#include <vector>
#include <string.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using Area = StorageManager::StorageArea;

static constexpr uint16_t KEY_OFFSET = 8064;
static constexpr uint16_t KEY_LENGTH = 64;

TEST(StorageKeyArea, FindTheAreaInATable)
{
    const Area with_key[] = {
        { StorageManager::StorageParam,   0,    8064 },
        { StorageManager::StorageKeys,    8064, 64 },
        { StorageManager::StorageMission, 8128, 100 },
    };
    // the key area at each place of the table
    for (uint8_t place = 0; place < ARRAY_SIZE(with_key); place++) {
        Area areas[ARRAY_SIZE(with_key)];
        for (uint8_t i = 0; i < ARRAY_SIZE(with_key); i++) {
            areas[i] = with_key[(i + ARRAY_SIZE(with_key) + 1 - place) % ARRAY_SIZE(with_key)];
        }
        ASSERT_EQ(StorageManager::StorageKeys, areas[place].type);
        uint16_t offset = 1, length = 2;
        EXPECT_TRUE(StorageManager::find_key_area(areas, ARRAY_SIZE(areas), offset, length));
        EXPECT_EQ(KEY_OFFSET, offset);
        EXPECT_EQ(KEY_LENGTH, length);
        // a table that ends before the key area has none, and nothing changes
        offset = 1;
        length = 2;
        EXPECT_FALSE(StorageManager::find_key_area(areas, place, offset, length));
        EXPECT_EQ(1, offset);
        EXPECT_EQ(2, length);
    }
}

TEST(StorageKeyArea, NoAreas)
{
    uint16_t offset, length;
    EXPECT_FALSE(StorageManager::find_key_area(nullptr, 0, offset, length));
}

// read len bytes at offset from a storage that has no zero, remove the
// area, and compare each byte. The byte after the copy must not change
static void check_overlap(uint16_t area_offset, uint16_t area_length, uint32_t offset, uint32_t len)
{
    std::vector<uint8_t> buf(len + 1, 0xA5);
    StorageManager::zero_overlap(area_offset, area_length, offset, buf.data(), len);
    for (uint32_t i = 0; i < len; i++) {
        const uint32_t at = offset + i;
        const bool secret = at >= area_offset && at < uint32_t(area_offset) + area_length;
        ASSERT_EQ(secret ? 0 : 0xA5, buf[i]) << "offset " << offset << " len " << len << " byte " << i;
    }
    ASSERT_EQ(0xA5, buf[len]) << "offset " << offset << " len " << len;
}

TEST(StorageKeyArea, EachOffsetAndLengthNearASmallArea)
{
    // each read near an area of 5 bytes at 20
    for (uint32_t offset = 0; offset < 40; offset++) {
        for (uint32_t len = 0; len < 40; len++) {
            check_overlap(20, 5, offset, len);
        }
    }
}

TEST(StorageKeyArea, EachOffsetWithTheLengthsOfTheReaders)
{
    // 1: a byte read, 47 and 80: MAVLink FTP, 64: the FILE message of the
    // log and the CRC, 4096: the boot backup, 32768: the complete storage
    const uint32_t lengths[] { 0, 1, 47, 63, 64, 65, 80, 128, 239, 4096, 32768 };
    for (const uint32_t len : lengths) {
        const uint32_t first = (len + 2 > KEY_OFFSET) ? 0 : KEY_OFFSET - len - 2;
        const uint32_t step = (len > 1000) ? 97 : 1;
        for (uint32_t offset = first; offset < KEY_OFFSET + KEY_LENGTH + 2U; offset += step) {
            check_overlap(KEY_OFFSET, KEY_LENGTH, offset, len);
        }
    }
}

TEST(StorageKeyArea, SequentialReadsRemoveTheCompleteKey)
{
    // the reader decides the length of each read. No length may leave a
    // byte of the key at a border between two reads
    for (uint32_t step = 1; step < 200; step++) {
        std::vector<uint8_t> copy(9000, 0xA5);
        for (uint32_t offset = 0; offset < copy.size(); offset += step) {
            const uint32_t n = MIN(step, uint32_t(copy.size()) - offset);
            StorageManager::zero_overlap(KEY_OFFSET, KEY_LENGTH, offset, &copy[offset], n);
        }
        for (uint32_t i = 0; i < copy.size(); i++) {
            const bool secret = i >= KEY_OFFSET && i < KEY_OFFSET + KEY_LENGTH;
            ASSERT_EQ(secret ? 0 : 0xA5, copy[i]) << "step " << step << " byte " << i;
        }
    }
}

TEST(StorageKeyArea, NoOverflow)
{
    uint8_t buf[16];
    memset(buf, 0xA5, sizeof(buf));
    // the sum of this offset and length does not go into 32 bits
    StorageManager::zero_overlap(0, 64, UINT32_MAX - 7, buf, sizeof(buf));
    for (const uint8_t b : buf) {
        EXPECT_EQ(0xA5, b);
    }
    // an area at the end of the 16 bit range
    StorageManager::zero_overlap(65530, 10, 65532, buf, 12);
    for (uint8_t i = 0; i < sizeof(buf); i++) {
        EXPECT_EQ(i < 8 ? 0 : 0xA5, buf[i]) << unsigned(i);
    }
}

TEST(StorageKeyArea, TheLayoutOfThisBuild)
{
    // SITL has 18 areas and Linux has 15. Each layout from 10 areas has the
    // key area at the same place
    ASSERT_GE(STORAGE_NUM_AREAS, 10);
    std::vector<uint8_t> copy(HAL_STORAGE_SIZE, 0xA5);
    StorageManager::zero_key_area(0, copy.data(), copy.size());
    for (uint32_t i = 0; i < copy.size(); i++) {
        const bool secret = i >= KEY_OFFSET && i < KEY_OFFSET + KEY_LENGTH;
        ASSERT_EQ(secret ? 0 : 0xA5, copy[i]) << i;
    }
}

AP_GTEST_MAIN()
