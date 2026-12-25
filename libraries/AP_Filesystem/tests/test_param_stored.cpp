/*
  @PARAM/param.pck?stored=1 gives the saved values of the parameters. Also:
  the answer of a save when the parameter storage is full.

  The test has its own parameter table and its own reader of the packed
  format, from the description in libraries/AP_Filesystem/README.md.
 */
#define AP_PARAM_VEHICLE_NAME testvehicle

#include <AP_gtest.h>

#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <fcntl.h>
#include <map>
#include <string>
#include <vector>

#include <AP_HAL/AP_HAL.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_FILESYSTEM_PARAM_ENABLED && AP_PARAM_DEFAULTS_ENABLED

GCS_Dummy _gcs;

// a function with an ENABLE, a part and a vector
class TestPart
{
public:
    AP_Int16 gain;
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo TestPart::var_info[] = {
    AP_GROUPINFO("GAIN", 1, TestPart, gain, 30),
    AP_GROUPEND
};

class TestFunction
{
public:
    AP_Int8 before;
    AP_Int8 enable;
    AP_Float dist;
    AP_Int16 num;
    AP_Vector3f ofs;
    TestPart part;
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo TestFunction::var_info[] = {
    AP_GROUPINFO("BEF", 1, TestFunction, before, 1),
    AP_GROUPINFO_FLAGS("ENABLE", 2, TestFunction, enable, 0, AP_PARAM_FLAG_ENABLE),
    AP_GROUPINFO("DIST", 3, TestFunction, dist, 5.5f),
    AP_GROUPINFO("NUM", 4, TestFunction, num, 100),
    AP_GROUPINFO("OFS", 5, TestFunction, ofs, 0),
    AP_SUBGROUPINFO(part, "P_", 6, TestFunction, TestPart),
    AP_GROUPEND
};

class Parameters
{
public:
    enum {
        k_param_format = 0,
        k_param_on,
        k_param_off,
        k_param_speed = 200,
        k_param_big = 400,      // a key of more than 8 bits
        k_param_level,
        k_param_last,
    };
    AP_Int16 format;
    AP_Float speed;
    AP_Int32 big;
    AP_Vector3f level;
    AP_Int8 last;
};

class TestVehicle
{
public:
    static const AP_Param::Info var_info[];
    Parameters g;
    TestFunction on;
    TestFunction off;
    AP_Param param_loader{var_info};
};

static TestVehicle testvehicle;

const AP_Param::Info TestVehicle::var_info[] {
    GSCALAR(format, "FORMAT", 120),
    GOBJECT(on,     "ON_",  TestFunction),
    GOBJECT(off,    "OFF_", TestFunction),
    GSCALAR(speed,  "SPEED", 5),
    GSCALAR(big,    "BIG", 100000),
    GSCALAR(level,  "LEVEL", 0),
    GSCALAR(last,   "LAST", 3),
    AP_VAREND
};

static const char *const USUAL = "@PARAM/param.pck";
static const char *const STORED = "@PARAM/param.pck?stored=1";

struct Item {
    uint8_t type;
    double value;
    bool has_default;
    double default_value;
};

struct Packed {
    uint16_t magic = 0;
    uint16_t num_params = 0;
    uint16_t total_params = 0;
    std::vector<std::string> names;
    std::map<std::string, Item> items;

    bool has(const std::string &name) const
    {
        return items.count(name) == 1;
    }
    double value(const std::string &name) const
    {
        const auto it = items.find(name);
        return it == items.end() ? double(NAN) : it->second.value;
    }
};

static uint8_t value_length(uint8_t type)
{
    switch (type) {
    case AP_PARAM_INT8:
        return 1;
    case AP_PARAM_INT16:
        return 2;
    case AP_PARAM_INT32:
    case AP_PARAM_FLOAT:
        return 4;
    }
    return 0;
}

static double unpack_value(uint8_t type, const uint8_t *b)
{
    int8_t v8;
    int16_t v16;
    int32_t v32;
    float f;
    switch (type) {
    case AP_PARAM_INT8:
        memcpy(&v8, b, sizeof(v8));
        return v8;
    case AP_PARAM_INT16:
        memcpy(&v16, b, sizeof(v16));
        return v16;
    case AP_PARAM_INT32:
        memcpy(&v32, b, sizeof(v32));
        return v32;
    default:
        memcpy(&f, b, sizeof(f));
        return double(f);
    }
}

// read an open file to its end
static std::vector<uint8_t> read_all(int fd, uint32_t step)
{
    std::vector<uint8_t> ret;
    std::vector<uint8_t> buf(step);
    while (true) {
        const int32_t n = AP::FS().read(fd, buf.data(), step);
        EXPECT_GE(n, 0);
        if (n <= 0) {
            return ret;
        }
        ret.insert(ret.end(), buf.begin(), buf.begin() + n);
    }
}

static std::vector<uint8_t> read_file(const char *path, uint32_t step)
{
    const int fd = AP::FS().open(path, O_RDONLY);
    EXPECT_NE(-1, fd) << path;
    if (fd == -1) {
        return {};
    }
    const std::vector<uint8_t> ret = read_all(fd, step);
    EXPECT_EQ(0, AP::FS().close(fd));
    return ret;
}

// the reader of the format. Each fault of the format is a test failure
static Packed unpack(const std::vector<uint8_t> &data)
{
    Packed ret;
    EXPECT_GE(data.size(), 6U);
    if (data.size() < 6) {
        return ret;
    }
    memcpy(&ret.magic, &data[0], 2);
    memcpy(&ret.num_params, &data[2], 2);
    memcpy(&ret.total_params, &data[4], 2);
    size_t at = 6;
    std::string last;
    while (true) {
        while (at < data.size() && data[at] == 0) {
            at++;
        }
        if (at >= data.size()) {
            break;
        }
        if (at + 2 > data.size()) {
            ADD_FAILURE() << "a short block";
            break;
        }
        const uint8_t type = data[at] & 0x0F;
        const uint8_t flags = data[at] >> 4;
        const uint8_t common = data[at+1] & 0x0F;
        const uint8_t name_len = (data[at+1] >> 4) + 1;
        const uint8_t len = value_length(type);
        const bool has_default = (flags & 1) != 0;
        if (len == 0 || flags > 1 || at + 2 + name_len + len * (has_default ? 2 : 1) > data.size()) {
            ADD_FAILURE() << "a wrong block at " << at;
            break;
        }
        const std::string name = last.substr(0, common) + std::string((const char *)&data[at+2], name_len);
        at += 2 + name_len;
        Item item {type, unpack_value(type, &data[at]), has_default, 0};
        at += len;
        if (has_default) {
            item.default_value = unpack_value(type, &data[at]);
            at += len;
        }
        EXPECT_FALSE(ret.has(name)) << name << " is there two times";
        ret.names.push_back(name);
        ret.items[name] = item;
        last = name;
    }
    EXPECT_EQ(ret.num_params, ret.names.size());
    EXPECT_LE(ret.num_params, ret.total_params);
    return ret;
}

static Packed read_packed(const char *path, uint32_t step = 80)
{
    return unpack(read_file(path, step));
}

static std::vector<uint8_t> storage_copy()
{
    void *ptr = nullptr;
    size_t size = 0;
    EXPECT_TRUE(hal.storage->get_storage_ptr(ptr, size));
    const uint8_t *b = (const uint8_t *)ptr;
    return std::vector<uint8_t>(b, b + size);
}

class ParamStored : public ::testing::Test
{
protected:
    StorageAccess storage{StorageManager::StorageParam};

    void SetUp() override
    {
        AP_Param::erase_all();
        // each value is its default
        testvehicle.g.format.set(120);
        testvehicle.g.speed.set(5);
        testvehicle.g.big.set(100000);
        testvehicle.g.level.set(Vector3f());
        testvehicle.g.last.set(3);
        for (TestFunction *f : {&testvehicle.on, &testvehicle.off}) {
            f->before.set(1);
            f->enable.set(0);
            f->dist.set(5.5f);
            f->num.set(100);
            f->ofs.set(Vector3f());
            f->part.gain.set(30);
        }
        testvehicle.on.enable.set(1);
        ASSERT_TRUE(testvehicle.on.enable.save_sync(false, false));
        AP_Param::invalidate_count();
    }

    // the end of the used storage: the place of the end mark
    uint16_t used()
    {
        uint16_t ofs = 4;
        while (ofs + 4 <= storage.size()) {
            const uint32_t header = storage.read_uint32(ofs);
            const uint8_t type = (header >> 8) & 0x1F;
            if (type == 0x1F || header == 0 || header == 0xFFFFFFFF) {
                return ofs;
            }
            ofs += 4 + AP_Param::type_size((enum ap_var_type)type);
        }
        ADD_FAILURE() << "the storage has no end mark";
        return ofs;
    }

    // fill the storage with names that this firmware does not have, up to
    // free bytes before its end
    void fill(uint16_t free)
    {
        static const uint32_t KEY = 509;
        const uint16_t end = storage.size() - free;
        uint16_t ofs = used();
        uint32_t element = 1;
        while (ofs < end) {
            // INT8 has 5 bytes, INT16 has 6 bytes, FLOAT has 8 bytes. Each
            // rest of 20 bytes or more has a sum of these numbers
            const uint16_t rest = end - ofs;
            uint8_t type = AP_PARAM_FLOAT;
            if (rest < 28) {
                static const uint8_t types[] { AP_PARAM_FLOAT, AP_PARAM_INT16, AP_PARAM_INT8 };
                type = AP_PARAM_NONE;
                for (const uint8_t t : types) {
                    const int after = int(rest) - (4 + AP_Param::type_size((enum ap_var_type)t));
                    if (sum_possible(after)) {
                        type = t;
                        break;
                    }
                }
                ASSERT_NE(AP_PARAM_NONE, type) << rest;
            }
            const uint32_t header = (KEY & 0xFF) | (uint32_t(type) << 8) | ((KEY >> 8) << 13) | (element << 14);
            element++;
            const uint8_t value[4] { 1, 2, 3, 4 };
            const uint8_t len = AP_Param::type_size((enum ap_var_type)type);
            ASSERT_TRUE(storage.write_block(ofs, &header, sizeof(header)));
            ASSERT_TRUE(storage.write_block(ofs + 4, value, len));
            ofs += 4 + len;
        }
        ASSERT_EQ(end, ofs);
        const uint32_t end_mark = 0xFFFFFFFF;
        ASSERT_TRUE(storage.write_block(ofs, &end_mark, sizeof(end_mark)));
        // the vehicle finds the new end in the search for a name that no
        // test saves
        EXPECT_FALSE(testvehicle.g.format.configured());
        ASSERT_EQ(end, AP_Param::storage_used());
    }

    static bool sum_possible(int rest)
    {
        if (rest == 0) {
            return true;
        }
        if (rest < 0) {
            return false;
        }
        return sum_possible(rest - 8) || sum_possible(rest - 6) || sum_possible(rest - 5);
    }
};

TEST_F(ParamStored, TheSavedValueAndNotTheRamValue)
{
    testvehicle.g.speed.set(7.25f);
    ASSERT_TRUE(testvehicle.g.speed.save_sync(false, false));
    testvehicle.on.num.set(-1234);
    ASSERT_TRUE(testvehicle.on.num.save_sync(false, false));
    testvehicle.g.last.set(-5);
    ASSERT_TRUE(testvehicle.g.last.save_sync(false, false));

    // a write in RAM only
    testvehicle.g.speed.set(1);
    testvehicle.on.num.set(4);
    testvehicle.g.last.set(9);

    for (const uint32_t step : {16U, 47U, 80U, 239U, 4096U}) {
        const Packed usual = read_packed(USUAL, step);
        const Packed stored = read_packed(STORED, step);
        EXPECT_EQ(1, usual.value("SPEED"));
        EXPECT_EQ(4, usual.value("ON_NUM"));
        EXPECT_EQ(9, usual.value("LAST"));
        EXPECT_EQ(7.25, stored.value("SPEED")) << step;
        EXPECT_EQ(-1234, stored.value("ON_NUM")) << step;
        EXPECT_EQ(-5, stored.value("LAST")) << step;
        // not saved: a different name with the same type and the same key
        // is in the storage
        EXPECT_EQ(30, stored.value("ON_P_GAIN")) << step;
        // the same format, and the same names: each saved name is in the
        // usual list
        EXPECT_EQ(0x671b, stored.magic);
        EXPECT_EQ(usual.names, stored.names);
        EXPECT_EQ(usual.total_params, stored.total_params);
        for (const auto &it : usual.items) {
            EXPECT_EQ(it.second.type, stored.items.at(it.first).type) << it.first;
        }
    }
}

TEST_F(ParamStored, TheDefaultWithNoSavedValue)
{
    testvehicle.g.speed.set(1);
    testvehicle.on.num.set(4);
    testvehicle.on.dist.set(2);
    testvehicle.on.part.gain.set(77);
    testvehicle.g.big.set(1);
    testvehicle.g.level.set(Vector3f(1, 2, 3));

    const Packed stored = read_packed(STORED);
    EXPECT_EQ(5, stored.value("SPEED"));
    EXPECT_EQ(100, stored.value("ON_NUM"));
    EXPECT_EQ(5.5, stored.value("ON_DIST"));
    EXPECT_EQ(30, stored.value("ON_P_GAIN"));
    EXPECT_EQ(100000, stored.value("BIG"));
    EXPECT_EQ(0, stored.value("LEVEL_Y"));
    EXPECT_EQ(120, stored.value("FORMAT"));
    EXPECT_EQ(3, stored.value("LAST"));
}

TEST_F(ParamStored, WithDefaults)
{
    testvehicle.g.speed.set(7.25f);
    ASSERT_TRUE(testvehicle.g.speed.save_sync(false, false));
    testvehicle.g.speed.set(5);     // the default in RAM
    testvehicle.on.num.set(4);      // not saved

    for (const char *path : {"@PARAM/param.pck?stored=1&withdefaults=1", "@PARAM/param.pck?withdefaults=1&stored=1"}) {
        const Packed stored = read_packed(path);
        EXPECT_EQ(0x671c, stored.magic);
        EXPECT_EQ(7.25, stored.value("SPEED"));
        EXPECT_TRUE(stored.items.at("SPEED").has_default);
        EXPECT_EQ(5, stored.items.at("SPEED").default_value);
        EXPECT_EQ(100, stored.value("ON_NUM"));
        EXPECT_FALSE(stored.items.at("ON_NUM").has_default);
    }
}

TEST_F(ParamStored, Vectors)
{
    testvehicle.g.level.set(Vector3f(1, 2, 3));
    ASSERT_TRUE(testvehicle.g.level.save_sync(false, false));
    testvehicle.on.ofs.set(Vector3f(-4, 5, -6));
    ASSERT_TRUE(testvehicle.on.ofs.save_sync(false, false));
    testvehicle.g.level.set(Vector3f(9, 9, 9));
    testvehicle.on.ofs.set(Vector3f(9, 9, 9));

    const Packed stored = read_packed(STORED);
    EXPECT_EQ(1, stored.value("LEVEL_X"));
    EXPECT_EQ(2, stored.value("LEVEL_Y"));
    EXPECT_EQ(3, stored.value("LEVEL_Z"));
    EXPECT_EQ(-4, stored.value("ON_OFS_X"));
    EXPECT_EQ(5, stored.value("ON_OFS_Y"));
    EXPECT_EQ(-6, stored.value("ON_OFS_Z"));
    EXPECT_EQ(9, read_packed(USUAL).value("ON_OFS_Z"));
}

TEST_F(ParamStored, AllBitsOfAnInteger)
{
    // a float of 32 bits does not have this number
    testvehicle.g.big.set(16777217);
    ASSERT_TRUE(testvehicle.g.big.save_sync(false, false));
    testvehicle.g.big.set(0);
    EXPECT_EQ(16777217, read_packed(STORED).value("BIG"));
}

TEST_F(ParamStored, SavedNamesOfAFunctionThatIsOff)
{
    // the operator sets the function, and then sets it off
    testvehicle.off.dist.set(4);
    ASSERT_TRUE(testvehicle.off.dist.save_sync(false, false));
    testvehicle.off.ofs.set(Vector3f(1, 2, 3));
    ASSERT_TRUE(testvehicle.off.ofs.save_sync(false, false));
    testvehicle.off.part.gain.set(8);
    ASSERT_TRUE(testvehicle.off.part.gain.save_sync(false, false));
    testvehicle.off.part.gain.set(9);
    testvehicle.off.num.set(1);     // not saved

    const Packed usual = read_packed(USUAL);
    const std::vector<std::string> usual_names {
        "FORMAT",
        "ON_BEF", "ON_ENABLE", "ON_DIST", "ON_NUM", "ON_OFS_X", "ON_OFS_Y", "ON_OFS_Z", "ON_P_GAIN",
        "OFF_BEF", "OFF_ENABLE",
        "SPEED", "BIG", "LEVEL_X", "LEVEL_Y", "LEVEL_Z", "LAST"
    };
    EXPECT_EQ(usual_names, usual.names);

    const Packed stored = read_packed(STORED);
    const std::vector<std::string> stored_names {
        "FORMAT",
        "ON_BEF", "ON_ENABLE", "ON_DIST", "ON_NUM", "ON_OFS_X", "ON_OFS_Y", "ON_OFS_Z", "ON_P_GAIN",
        "OFF_BEF", "OFF_ENABLE", "OFF_DIST", "OFF_OFS_X", "OFF_OFS_Y", "OFF_OFS_Z", "OFF_P_GAIN",
        "SPEED", "BIG", "LEVEL_X", "LEVEL_Y", "LEVEL_Z", "LAST"
    };
    EXPECT_EQ(stored_names, stored.names);
    EXPECT_EQ(stored_names.size(), stored.total_params);
    EXPECT_EQ(4, stored.value("OFF_DIST"));
    EXPECT_EQ(2, stored.value("OFF_OFS_Y"));
    EXPECT_EQ(8, stored.value("OFF_P_GAIN"));
    EXPECT_EQ(0, stored.value("OFF_ENABLE"));
    // the other object with the same table keeps its own values
    EXPECT_EQ(5.5, stored.value("ON_DIST"));
    EXPECT_EQ(30, stored.value("ON_P_GAIN"));
}

TEST_F(ParamStored, StartAndCount)
{
    testvehicle.off.dist.set(4);
    ASSERT_TRUE(testvehicle.off.dist.save_sync(false, false));
    testvehicle.off.part.gain.set(8);
    ASSERT_TRUE(testvehicle.off.part.gain.save_sync(false, false));

    const Packed all = read_packed(STORED);
    for (uint16_t start = 0; start < all.total_params; start++) {
        for (uint16_t count = 1; count <= 4; count++) {
            char path[64];
            hal.util->snprintf(path, sizeof(path), "@PARAM/param.pck?start=%u&count=%u&stored=1", unsigned(start), unsigned(count));
            const Packed part = read_packed(path);
            EXPECT_EQ(all.total_params, part.total_params);
            ASSERT_EQ(MIN(count, uint16_t(all.total_params - start)), part.names.size()) << path;
            for (uint16_t i = 0; i < part.names.size(); i++) {
                EXPECT_EQ(all.names[start + i], part.names[i]) << path;
                EXPECT_EQ(all.value(part.names[i]), part.value(part.names[i])) << path;
            }
        }
    }
}

TEST_F(ParamStored, ABlockIsTheSameWhenItIsReadAgain)
{
    testvehicle.off.dist.set(4);
    ASSERT_TRUE(testvehicle.off.dist.save_sync(false, false));
    static const uint32_t STEP = 24;
    const std::vector<uint8_t> all = read_file(STORED, STEP);
    const int fd = AP::FS().open(STORED, O_RDONLY);
    ASSERT_NE(-1, fd);
    EXPECT_EQ(all, read_all(fd, STEP));
    // the blocks in the opposite sequence, as after a lost packet
    for (int32_t block = (all.size() - 1) / STEP; block >= 0; block--) {
        const uint32_t ofs = block * STEP;
        uint8_t buf[STEP] {};
        ASSERT_EQ(int32_t(ofs), AP::FS().lseek(fd, ofs, SEEK_SET));
        const int32_t n = AP::FS().read(fd, buf, STEP);
        ASSERT_EQ(int32_t(MIN(STEP, all.size() - ofs)), n) << block;
        EXPECT_EQ(0, memcmp(buf, &all[ofs], n)) << block;
    }
    EXPECT_EQ(0, AP::FS().close(fd));
}

TEST_F(ParamStored, TheOptionValues)
{
    testvehicle.g.speed.set(7.25f);
    ASSERT_TRUE(testvehicle.g.speed.save_sync(false, false));
    testvehicle.g.speed.set(1);

    // 0 is the usual file
    EXPECT_EQ(read_file(USUAL, 80), read_file("@PARAM/param.pck?stored=0", 80));

    // each other value is an error, and it holds no file open: there are 4
    // places for open files
    for (uint8_t i = 0; i < 10; i++) {
        for (const char *path : {"@PARAM/param.pck?stored=2", "@PARAM/param.pck?stored=1&stored=2"}) {
            errno = 0;
            EXPECT_EQ(-1, AP::FS().open(path, O_RDONLY)) << path;
            EXPECT_EQ(EINVAL, errno) << path;
        }
        // the option is only for a read
        errno = 0;
        EXPECT_EQ(-1, AP::FS().open(STORED, O_WRONLY|O_CREAT|O_TRUNC));
        EXPECT_EQ(EINVAL, errno);
    }
    int fds[4];
    for (int &fd : fds) {
        fd = AP::FS().open(STORED, O_RDONLY);
        EXPECT_NE(-1, fd);
    }
    for (const int fd : fds) {
        EXPECT_EQ(7.25, unpack(read_all(fd, 80)).value("SPEED"));
        EXPECT_EQ(0, AP::FS().close(fd));
    }
}

TEST_F(ParamStored, AReadWritesNothing)
{
    testvehicle.g.speed.set(7.25f);
    ASSERT_TRUE(testvehicle.g.speed.save_sync(false, false));
    testvehicle.g.speed.set(1);
    testvehicle.on.num.set(4);
    const std::vector<uint8_t> before = storage_copy();
    read_packed(STORED);
    read_packed("@PARAM/param.pck?stored=1&withdefaults=1");
    EXPECT_EQ(before, storage_copy());
    EXPECT_EQ(1, testvehicle.g.speed.get());
    EXPECT_EQ(4, testvehicle.on.num.get());
}

TEST_F(ParamStored, ASaveWhileTheFileIsOpen)
{
    testvehicle.g.speed.set(7.25f);
    ASSERT_TRUE(testvehicle.g.speed.save_sync(false, false));

    const int fd = AP::FS().open(STORED, O_RDONLY);
    ASSERT_NE(-1, fd);
    // a new value of a saved name, and two new names
    testvehicle.g.speed.set(8.5f);
    ASSERT_TRUE(testvehicle.g.speed.save_sync(false, false));
    testvehicle.on.num.set(4);
    ASSERT_TRUE(testvehicle.on.num.save_sync(false, false));
    testvehicle.off.dist.set(4);
    ASSERT_TRUE(testvehicle.off.dist.save_sync(false, false));

    const Packed stored = unpack(read_all(fd, 80));
    EXPECT_EQ(0, AP::FS().close(fd));
    EXPECT_EQ(8.5, stored.value("SPEED"));
    // the list of the names is from the time of the open
    EXPECT_EQ(100, stored.value("ON_NUM"));
    EXPECT_FALSE(stored.has("OFF_DIST"));

    const Packed next = read_packed(STORED);
    EXPECT_EQ(4, next.value("ON_NUM"));
    EXPECT_EQ(4, next.value("OFF_DIST"));
}

/*
  the parameter storage is full
 */

TEST_F(ParamStored, CanSaveGivesTheResultOfTheSave)
{
    // for each count of free bytes and each type: the question before the
    // save has the answer of the save, and a save that fails writes nothing
    uint16_t saved = 0;
    uint16_t failed = 0;
    for (uint16_t free = 4; free <= 24; free++) {
        for (uint8_t type = 0; type < 5; type++) {
            SetUp();
            testvehicle.g.speed.set(7.25f);
            ASSERT_TRUE(testvehicle.g.speed.save_sync(false, false));
            fill(free);
            AP_Param *param[] { &testvehicle.g.last, &testvehicle.on.num, &testvehicle.g.big, &testvehicle.on.dist, &testvehicle.on.ofs };
            static const uint8_t length[] { 1, 2, 4, 4, 12 };
            testvehicle.g.last.set(50);
            testvehicle.on.num.set(50);
            testvehicle.g.big.set(50);
            testvehicle.on.dist.set(50);
            testvehicle.on.ofs.set(Vector3f(1, 2, 3));

            // the value, its header and a new end mark
            const bool fits = free > length[type] + 8;
            const std::vector<uint8_t> before = storage_copy();
            EXPECT_EQ(fits, param[type]->can_save(false)) << free << " " << unsigned(type);
            EXPECT_EQ(fits, param[type]->can_save(true)) << free << " " << unsigned(type);
            EXPECT_EQ(before, storage_copy());
            EXPECT_EQ(fits, param[type]->save_sync(false, false)) << free << " " << unsigned(type);
            EXPECT_EQ(fits, before != storage_copy());
            EXPECT_EQ(fits, param[type]->configured());
            (fits ? saved : failed)++;

            // a name that the storage has always has its place
            testvehicle.g.speed.set(free);
            EXPECT_TRUE(testvehicle.g.speed.can_save(false));
            EXPECT_TRUE(testvehicle.g.speed.save_sync(false, false));
            EXPECT_EQ(free, read_packed(STORED).value("SPEED"));
        }
    }
    EXPECT_GT(saved, 0);
    EXPECT_GT(failed, 0);
}

TEST_F(ParamStored, TheDefaultNeedsNoPlace)
{
    fill(4);
    // no force: the default is not in the storage, and that is correct
    EXPECT_TRUE(testvehicle.g.last.can_save(false));
    EXPECT_TRUE(testvehicle.g.last.save_sync(false, false));
    EXPECT_FALSE(testvehicle.g.last.can_save(true));
    EXPECT_FALSE(testvehicle.g.last.save_sync(true, false));
    // a float almost at its default is the default
    testvehicle.on.dist.set(5.5001f);
    EXPECT_TRUE(testvehicle.on.dist.can_save(false));
    EXPECT_TRUE(testvehicle.on.dist.save_sync(false, false));
    // an integer of 32 bits almost at its default is not
    testvehicle.g.big.set(100001);
    EXPECT_FALSE(testvehicle.g.big.can_save(false));
    EXPECT_FALSE(testvehicle.g.big.save_sync(false, false));
}

TEST_F(ParamStored, FullStorageGivesTheDefaultInTheStoredFile)
{
    fill(4);
    testvehicle.on.num.set(4);
    EXPECT_FALSE(testvehicle.on.num.save_sync(true, false));
    EXPECT_EQ(4, read_packed(USUAL).value("ON_NUM"));
    EXPECT_EQ(100, read_packed(STORED).value("ON_NUM"));
}

// write a file with these two parameters to @PARAM/param.pck:
// ON_NUM (INT16) = 258 and LAST (INT8) = 11. Returns the result of the close
static int upload(int wrong_length = 0)
{
    static const uint8_t blocks[] {
        AP_PARAM_INT16, (6-1) << 4, 'O', 'N', '_', 'N', 'U', 'M', 2, 1,
        AP_PARAM_INT8, (4-1) << 4, 'L', 'A', 'S', 'T', 11
    };
    const uint16_t header[3] { 0x671b, 2, uint16_t(sizeof(header) + sizeof(blocks) + wrong_length) };
    uint8_t data[sizeof(header) + sizeof(blocks)];
    memcpy(data, header, sizeof(header));
    memcpy(&data[sizeof(header)], blocks, sizeof(blocks));
    const int fd = AP::FS().open(USUAL, O_WRONLY|O_CREAT|O_TRUNC);
    EXPECT_NE(-1, fd);
    EXPECT_EQ(int32_t(sizeof(data)), AP::FS().write(fd, data, sizeof(data)));
    errno = 0;
    return AP::FS().close(fd);
}

TEST_F(ParamStored, AnUploadToAFullStorageGivesAnError)
{
    testvehicle.g.last.set(6);
    ASSERT_TRUE(testvehicle.g.last.save_sync(false, false));
    fill(4);

    EXPECT_EQ(-1, upload());
    EXPECT_EQ(ENOSPC, errno);
    // the name that has a place is saved, also after the name with no place
    EXPECT_EQ(11, read_packed(STORED).value("LAST"));
    EXPECT_EQ(100, read_packed(STORED).value("ON_NUM"));
    EXPECT_EQ(258, read_packed(USUAL).value("ON_NUM"));
}

TEST_F(ParamStored, AnUploadWithRoom)
{
    EXPECT_EQ(0, upload());
    EXPECT_EQ(11, read_packed(STORED).value("LAST"));
    EXPECT_EQ(258, read_packed(STORED).value("ON_NUM"));

    // a file with a wrong length is a different error
    EXPECT_EQ(-1, upload(-1));
    EXPECT_EQ(EINVAL, errno);
}

// With no insert(): GCC gives a warning for the insert of an empty range
static void append(std::vector<uint8_t> &to, const std::vector<uint8_t> &bytes)
{
    to.reserve(to.size() + bytes.size());
    for (const uint8_t byte : bytes) {
        to.push_back(byte);
    }
}

// write a file with a correct total length, and num_params in the header
static int upload_items(uint16_t num_params, const std::vector<uint8_t> &items)
{
    const uint16_t header[3] { 0x671b, num_params, uint16_t(sizeof(header) + items.size()) };
    std::vector<uint8_t> data(sizeof(header));
    memcpy(data.data(), header, sizeof(header));
    append(data, items);
    const int fd = AP::FS().open(USUAL, O_WRONLY|O_CREAT|O_TRUNC);
    EXPECT_NE(-1, fd);
    EXPECT_EQ(int32_t(data.size()), AP::FS().write(fd, data.data(), data.size()));
    errno = 0;
    return AP::FS().close(fd);
}

// the number of parameters in the header does not agree with the file, or an
// item is not complete: an error, and no parameter changes
TEST_F(ParamStored, AnUploadThatIsNotComplete)
{
    const std::vector<uint8_t> last { AP_PARAM_INT8, (4-1) << 4, 'L', 'A', 'S', 'T', 12 };
    // positive control
    ASSERT_EQ(0, upload_items(1, last));
    ASSERT_EQ(12, testvehicle.g.last.get());
    testvehicle.g.last.set(6);

    struct {
        const char *what;
        uint16_t num_params;
        std::vector<uint8_t> tail;      // the bytes after LAST
    } const files[] {
        { "one item too few", 2, {} },
        { "many items too few", 0xFFFF, {} },
        { "only a type", 2, { AP_PARAM_INT8 } },
        { "no name", 2, { AP_PARAM_INT8, (4-1) << 4 } },
        { "a part of the name", 2, { AP_PARAM_INT8, (5-1) << 4, 'S', 'P' } },
        { "no value", 2, { AP_PARAM_FLOAT, (5-1) << 4, 'S', 'P', 'E', 'E', 'D' } },
        { "a part of a float", 2, { AP_PARAM_FLOAT, (5-1) << 4, 'S', 'P', 'E', 'E', 'D', 1, 2, 3 } },
        { "a part of an int32", 2, { AP_PARAM_INT32, (3-1) << 4, 'B', 'I', 'G', 1, 2, 3 } },
        { "a part of an int16", 2, { AP_PARAM_INT16, (6-1) << 4, 'F', 'O', 'R', 'M', 'A', 'T', 1 } },
        { "a part of an int8", 2, { AP_PARAM_INT8, (4-1) << 4, 'L', 'A', 'S', 'T' } },
        { "the type 0", 2, { AP_PARAM_NONE, 0, 'X', 1, 2, 3, 4 } },
        { "a vector", 2, { AP_PARAM_VECTOR3F, (5-1) << 4, 'L', 'E', 'V', 'E', 'L', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 } },
        { "a flag", 2, { AP_PARAM_INT8 | 0x10, (4-1) << 4, 'L', 'A', 'S', 'T', 9, 0, 0, 0, 0 } },
        { "a name of 17 characters", 2, { AP_PARAM_INT8, ((14-1) << 4) | 3, 'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J', 'K', 'L', 'M', 'N', 1 } },
    };
    for (const auto &file : files) {
        std::vector<uint8_t> items = last;
        append(items, file.tail);
        EXPECT_EQ(-1, upload_items(file.num_params, items)) << file.what;
        EXPECT_EQ(EINVAL, errno) << file.what;
        EXPECT_EQ(6, testvehicle.g.last.get()) << file.what;
    }

    // no item at all is a correct file
    EXPECT_EQ(0, upload_items(0, {}));
    // two items, the second with a part of the name before it: LAS + T
    std::vector<uint8_t> items = last;
    const uint8_t again[] { AP_PARAM_INT8, 3, 'T', 13 };
    items.insert(items.end(), again, again + sizeof(again));
    EXPECT_EQ(0, upload_items(2, items));
    EXPECT_EQ(13, testvehicle.g.last.get());
}

#endif  // AP_FILESYSTEM_PARAM_ENABLED && AP_PARAM_DEFAULTS_ENABLED

AP_GTEST_MAIN()
