/*
  Vortex: the checksum of the active fence (VX_FSUM). The numbers come from
  zlib.crc32() of Python, and not from this code. They are the contract with the
  station (autopilot-mavlink-profile): do not change them. The examples 1 to 3 are
  in docs/vortex, section 3.9, with their bytes.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include <AC_Fence/AC_Fence_Sum.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_Fence_Sum::Item Item;

// 120 m above home, the margins 2 m and 5 m
static AC_Fence_Sum::Settings settings(uint8_t types)
{
    AC_Fence_Sum::Settings s {};
    s.types = types;
    s.margin_m = 2;
    s.margin_xy_m = 5;
    s.alt_max_m = 120;
    s.alt_max_frame = 1;
    s.radius_m = 300;
    s.alt_min_m = -10;
    s.alt_min_frame = 1;
    return s;
}

static AC_Fence_Sum start(const AC_Fence_Sum::Settings &s)
{
    AC_Fence_Sum sum;
    sum.settings(s);
    return sum;
}

static const int32_t square[4][2] {
    { -353650000, 1491630000 },
    { -353650000, 1491670000 },
    { -353610000, 1491670000 },
    { -353610000, 1491630000 },
};

// first: the number of the first point
static void add_square(AC_Fence_Sum &sum, Item item, uint8_t first = 0)
{
    sum.polygon(item, 4);
    for (uint8_t i = 0; i < 4; i++) {
        const int32_t *point = square[(first + i) % 4];
        sum.vertex(point[0], point[1]);
    }
}

TEST(FenceSum, Example1)
{
    AC_Fence_Sum::Settings s = settings(1);
    s.margin_xy_m = 0;
    EXPECT_EQ(start(s).value(), 0x6D115018);
}

// the CRC is 0xF58AFD7E: the value has no bit 31
TEST(FenceSum, Example2)
{
    AC_Fence_Sum sum = start(settings(1 | 4));
    add_square(sum, Item::POLYGON_INCLUSION);
    EXPECT_EQ(sum.value(), 0x758AFD7E);
}

TEST(FenceSum, Example3)
{
    AC_Fence_Sum sum = start(settings(1 | 2 | 4 | 8));
    add_square(sum, Item::POLYGON_INCLUSION);
    sum.polygon(Item::POLYGON_EXCLUSION, 3);
    sum.vertex(-353640000, 1491640000);
    sum.vertex(-353640000, 1491645000);
    sum.vertex(-353636000, 1491642000);
    sum.circle(Item::CIRCLE_EXCLUSION, -353620000, 1491660000, 25.5f);
    EXPECT_EQ(sum.value(), 0x106D24A9);
}

// the union of the areas, an inclusion circle and a return point in the north
TEST(FenceSum, CircleAndReturnPoint)
{
    AC_Fence_Sum::Settings s = settings(4);
    s.margin_m = 0.5f;
    s.margin_xy_m = 0;
    s.inclusion_union = true;
    AC_Fence_Sum sum = start(s);
    sum.circle(Item::CIRCLE_INCLUSION, 286000000, 772000000, 30);
    sum.return_point(286010000, 772010000);
    EXPECT_EQ(sum.value(), 0x7B238C85);
}

// the same number of points, but a different fence
TEST(FenceSum, SamePointsInADifferentFence)
{
    AC_Fence_Sum other_start = start(settings(5));
    add_square(other_start, Item::POLYGON_INCLUSION, 1);
    EXPECT_EQ(other_start.value(), 0x008C8C99);

    AC_Fence_Sum exclusion = start(settings(5));
    add_square(exclusion, Item::POLYGON_EXCLUSION);
    EXPECT_EQ(exclusion.value(), 0x7E59C367);

    // each point, 1e-7 degrees
    for (uint8_t moved = 0; moved < 8; moved++) {
        AC_Fence_Sum sum = start(settings(5));
        sum.polygon(Item::POLYGON_INCLUSION, 4);
        for (uint8_t i = 0; i < 4; i++) {
            sum.vertex(square[i][0] + (moved == 2 * i ? 1 : 0), square[i][1] + (moved == 2 * i + 1 ? 1 : 0));
        }
        EXPECT_NE(sum.value(), 0x758AFD7E) << "number " << moved;
    }
}

// a real checksum is not 0. The two inputs have the CRC 0 and 0x80000000
TEST(FenceSum, NeverZero)
{
    const int32_t lng[] { 997971823, 1615747260 };
    for (const int32_t l : lng) {
        AC_Fence_Sum::Settings s = settings(4);
        s.margin_xy_m = 0;
        AC_Fence_Sum sum = start(s);
        sum.return_point(286000000, l);
        EXPECT_EQ(sum.state() | 0x80000000U, 0xFFFFFFFFU);
        EXPECT_EQ(sum.value(), 1);
    }
}

// Each setting changes the checksum, if its type is on. Else it has no effect
TEST(FenceSum, EachSetting)
{
    for (uint8_t types = 1; types < 16; types++) {
        const uint32_t before = start(settings(types)).state();
        AC_Fence_Sum::Settings s;

        s = settings(types);
        s.margin_m = 3;
        EXPECT_NE(start(s).state(), before);
        s = settings(types);
        s.margin_xy_m = 6;
        EXPECT_NE(start(s).state(), before);

        s = settings(types);
        s.alt_max_m = 120.5f;
        EXPECT_EQ(start(s).state() != before, (types & 1) != 0) << "types " << types;
        s = settings(types);
        s.alt_max_frame = 3;
        EXPECT_EQ(start(s).state() != before, (types & 1) != 0) << "types " << types;

        s = settings(types);
        s.radius_m = 301;
        EXPECT_EQ(start(s).state() != before, (types & 2) != 0) << "types " << types;

        s = settings(types);
        s.alt_min_m = -11;
        EXPECT_EQ(start(s).state() != before, (types & 8) != 0) << "types " << types;
        s = settings(types);
        s.alt_min_frame = 0;
        EXPECT_EQ(start(s).state() != before, (types & 8) != 0) << "types " << types;

        s = settings(types);
        s.inclusion_union = true;
        EXPECT_EQ(start(s).state() != before, (types & 4) != 0) << "types " << types;

        for (uint8_t other = 1; other < 16; other++) {
            EXPECT_EQ(start(settings(other)).state() == before, other == types);
        }
    }
}

// a parameter with the value -0 is the same limit as 0
TEST(FenceSum, NegativeZero)
{
    AC_Fence_Sum::Settings s = settings(9);
    s.alt_min_m = 0.0f;
    const uint32_t want = start(s).state();
    s.alt_min_m = -0.0f;
    EXPECT_EQ(start(s).state(), want);
}

AP_GTEST_MAIN()
