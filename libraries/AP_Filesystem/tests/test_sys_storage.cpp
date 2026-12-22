/*
  @SYS/storage.bin has zeros in the area of the MAVLink signing key, for
  each reader: the test uses the same AP_Filesystem calls as the logger,
  MAVLink FTP and Lua. All other bytes are the bytes of the storage.
 */
#include <AP_gtest.h>

#include <fcntl.h>
#include <vector>

#include <AP_HAL/AP_HAL.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Math/AP_Math.h>
#include <AP_Math/crc.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_FILESYSTEM_SYS_ENABLED

static const char *const STORAGE_BIN = "@SYS/storage.bin";
static constexpr uint32_t KEY_OFFSET = 8064;
static constexpr uint32_t KEY_LENGTH = 64;

static uint8_t pattern(uint32_t i)
{
    // never zero
    return uint8_t(1 + (i * 7) % 255);
}

static uint8_t expected(uint32_t i)
{
    return (i >= KEY_OFFSET && i < KEY_OFFSET + KEY_LENGTH) ? 0 : pattern(i);
}

class SysStorage : public ::testing::Test
{
protected:
    void SetUp() override
    {
        // fill the storage. No scheduler runs, so nothing writes these
        // bytes to the storage file of SITL
        for (uint32_t i = 0; i < HAL_STORAGE_SIZE; i++) {
            const uint8_t b = pattern(i);
            hal.storage->write_block(i, &b, 1);
        }
        void *ptr = nullptr;
        size_t size = 0;
        ASSERT_TRUE(hal.storage->get_storage_ptr(ptr, size));
        ASSERT_EQ(size_t(HAL_STORAGE_SIZE), size);
        // the key is really in the storage
        ASSERT_EQ(pattern(KEY_OFFSET), ((const uint8_t *)ptr)[KEY_OFFSET]);
    }
};

TEST_F(SysStorage, SequentialRead)
{
    for (const uint32_t step : {1U, 47U, 64U, 80U, 4096U}) {
        const int fd = AP::FS().open(STORAGE_BIN, O_RDONLY);
        ASSERT_NE(-1, fd);
        std::vector<uint8_t> buf(step);
        uint32_t at = 0;
        while (true) {
            const int32_t n = AP::FS().read(fd, buf.data(), step);
            ASSERT_GE(n, 0);
            if (n == 0) {
                break;
            }
            for (int32_t i = 0; i < n; i++) {
                ASSERT_EQ(expected(at + i), buf[i]) << "step " << step << " byte " << at + i;
            }
            at += n;
        }
        EXPECT_EQ(uint32_t(HAL_STORAGE_SIZE), at);
        EXPECT_EQ(0, AP::FS().close(fd));
    }
}

TEST_F(SysStorage, ReadAfterSeekIntoTheKey)
{
    const int fd = AP::FS().open(STORAGE_BIN, O_RDONLY);
    ASSERT_NE(-1, fd);
    for (uint32_t offset = KEY_OFFSET - 10; offset < KEY_OFFSET + KEY_LENGTH + 10; offset++) {
        uint8_t buf[16] {};
        ASSERT_EQ(int32_t(offset), AP::FS().lseek(fd, offset, SEEK_SET));
        ASSERT_EQ(int32_t(sizeof(buf)), AP::FS().read(fd, buf, sizeof(buf)));
        for (uint32_t i = 0; i < sizeof(buf); i++) {
            ASSERT_EQ(expected(offset + i), buf[i]) << "offset " << offset << " byte " << i;
        }
    }
    EXPECT_EQ(0, AP::FS().close(fd));
}

TEST_F(SysStorage, LoadFileAndCrc)
{
    uint32_t want = 0;
    for (uint32_t i = 0; i < HAL_STORAGE_SIZE; i++) {
        const uint8_t b = expected(i);
        want = crc_crc32(want, &b, 1);
    }
    uint32_t got = 0;
    ASSERT_TRUE(AP::FS().crc32(STORAGE_BIN, got));
    EXPECT_EQ(want, got);

    FileData *data = AP::FS().load_file(STORAGE_BIN);
    ASSERT_TRUE(data != nullptr);
    ASSERT_EQ(uint32_t(HAL_STORAGE_SIZE), data->length);
    for (uint32_t i = 0; i < data->length; i++) {
        ASSERT_EQ(expected(i), data->data[i]) << i;
    }
    delete data;
}

TEST_F(SysStorage, TheStorageKeepsItsKey)
{
    uint32_t crc = 0;
    ASSERT_TRUE(AP::FS().crc32(STORAGE_BIN, crc));

    void *ptr = nullptr;
    size_t size = 0;
    ASSERT_TRUE(hal.storage->get_storage_ptr(ptr, size));
    for (uint32_t i = 0; i < HAL_STORAGE_SIZE; i++) {
        ASSERT_EQ(pattern(i), ((const uint8_t *)ptr)[i]) << i;
    }
}

#endif  // AP_FILESYSTEM_SYS_ENABLED

AP_GTEST_MAIN()
