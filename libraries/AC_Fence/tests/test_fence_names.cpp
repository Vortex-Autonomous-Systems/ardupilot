/*
  The names of the fences in a text to the operator.
 */
#include <AP_gtest.h>

#include <string>

#include <AP_HAL/AP_HAL.h>
#include <AC_Fence/AC_Fence_Names.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static std::string names_of(uint8_t fences)
{
    char text[100];
    ExpandingString msg(text, sizeof(text));
    AC_Fence_Names::add(fences, msg);
    return std::string(msg.get_string());
}

TEST(FenceNames, EachFence)
{
    EXPECT_EQ("", names_of(0));
    EXPECT_EQ("Max Alt fence", names_of(1));
    EXPECT_EQ("Circle fence", names_of(2));
    EXPECT_EQ("Polygon fence", names_of(4));
    EXPECT_EQ("Min Alt fence", names_of(8));
}

TEST(FenceNames, MoreThanOneFence)
{
    EXPECT_EQ("Max Alt and Circle fences", names_of(3));
    EXPECT_EQ("Circle and Min Alt fences", names_of(10));
    EXPECT_EQ("Max Alt, Circle and Polygon fences", names_of(7));
    EXPECT_EQ("Max Alt, Circle, Polygon and Min Alt fences", names_of(15));
}

TEST(FenceNames, ABitWithNoNameAddsNothing)
{
    for (uint16_t fences = 0; fences < 256; fences++) {
        SCOPED_TRACE(fences);
        EXPECT_EQ(names_of(fences & 15), names_of(uint8_t(fences)));
    }
}

AP_GTEST_MAIN()
