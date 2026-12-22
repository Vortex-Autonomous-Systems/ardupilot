/*
  The MAVLink signing key does not leave the vehicle in a copy of the
  storage. The tests prove:
  - each layout of StorageManager has one key area, or none, and the area
    is where the code expects it;
  - zero_overlap() writes zeros on each byte of the key area that a copy
    holds, and on no other byte, for each offset and length;
  - zero_key_area() uses the layout of this build.
 */
#include <AP_gtest.h>

#include <vector>
#include <string.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using Area = StorageManager::StorageArea;

// the rows of the layout file use these names
static constexpr StorageManager::StorageType StorageParam = StorageManager::StorageParam;
static constexpr StorageManager::StorageType StorageFence = StorageManager::StorageFence;
static constexpr StorageManager::StorageType StorageRally = StorageManager::StorageRally;
static constexpr StorageManager::StorageType StorageMission = StorageManager::StorageMission;
static constexpr StorageManager::StorageType StorageKeys = StorageManager::StorageKeys;
static constexpr StorageManager::StorageType StorageBindInfo = StorageManager::StorageBindInfo;
static constexpr StorageManager::StorageType StorageCANDNA = StorageManager::StorageCANDNA;
static constexpr StorageManager::StorageType StorageParamBak = StorageManager::StorageParamBak;

static constexpr uint16_t KEY_OFFSET = 8064;
static constexpr uint16_t KEY_LENGTH = 64;

// each layout, for the number of areas of StorageManager.h. The test
// binary has one storage size, so it makes the other tables here
static constexpr uint8_t BUILD_NUM_AREAS = STORAGE_NUM_AREAS;
#undef STORAGE_NUM_AREAS
#undef APM_BUILD_COPTER_OR_HELI

#define APM_BUILD_COPTER_OR_HELI 1
#define STORAGE_NUM_AREAS 1
static const Area layout_1[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 4
static const Area copter_4[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 10
static const Area copter_10[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 11
static const Area copter_11[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 12
static const Area copter_12[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 15
static const Area copter_15[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 18
static const Area copter_18[] = {
#include <StorageManager/StorageManager_layout.h>
};

#undef APM_BUILD_COPTER_OR_HELI
#define APM_BUILD_COPTER_OR_HELI 0
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 4
static const Area plane_4[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 10
static const Area plane_10[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 11
static const Area plane_11[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 12
static const Area plane_12[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 15
static const Area plane_15[] = {
#include <StorageManager/StorageManager_layout.h>
};
#undef STORAGE_NUM_AREAS
#define STORAGE_NUM_AREAS 18
static const Area plane_18[] = {
#include <StorageManager/StorageManager_layout.h>
};

struct Layout {
    const char *name;
    const Area *areas;
    uint8_t num_areas;      // the number that STORAGE_NUM_AREAS must have
    size_t rows;            // the number of rows in the table
    uint32_t storage_size;  // the smallest storage with this layout
    bool has_key;
};

#define LAYOUT(table, num, size, key) { #table, table, num, ARRAY_SIZE(table), size, key }

static const Layout layouts[] = {
    LAYOUT(layout_1, 1, HAL_STORAGE_SIZE, false),
    LAYOUT(copter_4, 4, 4096, false),
    LAYOUT(copter_10, 10, 8192, true),
    LAYOUT(copter_11, 11, 15360, true),
    LAYOUT(copter_12, 12, 15360, true),
    LAYOUT(copter_15, 15, 16384, true),
    LAYOUT(copter_18, 18, 32768, true),
    LAYOUT(plane_4, 4, 4096, false),
    LAYOUT(plane_10, 10, 8192, true),
    LAYOUT(plane_11, 11, 15360, true),
    LAYOUT(plane_12, 12, 15360, true),
    LAYOUT(plane_15, 15, 16384, true),
    LAYOUT(plane_18, 18, 32768, true),
};

TEST(StorageKeyArea, EachLayoutHasOneKeyAreaOrNone)
{
    for (const Layout &l : layouts) {
        SCOPED_TRACE(l.name);
        EXPECT_EQ(size_t(l.num_areas), l.rows);

        uint8_t keys = 0;
        for (size_t i = 0; i < l.rows; i++) {
            EXPECT_LE(uint32_t(l.areas[i].offset) + l.areas[i].length, l.storage_size);
            if (l.areas[i].type == StorageKeys) {
                keys++;
                continue;
            }
            // no other area holds a byte of the key area
            if (l.has_key) {
                const bool before = uint32_t(l.areas[i].offset) + l.areas[i].length <= KEY_OFFSET;
                const bool after = l.areas[i].offset >= KEY_OFFSET + KEY_LENGTH;
                EXPECT_TRUE(before || after) << "area " << i;
            }
        }
        // zero_key_area() removes one area. A second key area would stay
        EXPECT_EQ(l.has_key ? 1 : 0, keys);

        uint16_t offset = 1, length = 2;
        EXPECT_EQ(l.has_key, StorageManager::find_key_area(l.areas, l.num_areas, offset, length));
        if (l.has_key) {
            EXPECT_EQ(KEY_OFFSET, offset);
            EXPECT_EQ(KEY_LENGTH, length);
        } else {
            // not changed
            EXPECT_EQ(1, offset);
            EXPECT_EQ(2, length);
        }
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
    // SITL has 32768 bytes of storage
    ASSERT_EQ(18, BUILD_NUM_AREAS);
    std::vector<uint8_t> copy(HAL_STORAGE_SIZE, 0xA5);
    StorageManager::zero_key_area(0, copy.data(), copy.size());
    for (uint32_t i = 0; i < copy.size(); i++) {
        const bool secret = i >= KEY_OFFSET && i < KEY_OFFSET + KEY_LENGTH;
        ASSERT_EQ(secret ? 0 : 0xA5, copy[i]) << i;
    }
}

AP_GTEST_MAIN()
