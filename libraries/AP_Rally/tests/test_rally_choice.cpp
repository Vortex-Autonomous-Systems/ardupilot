/*
  The rally point of a return, and the rally point that the vehicle refuses.
  The tests use the storage of the SITL HAL.
 */
#include <AP_gtest.h>

#include <stdlib.h>
#include <unistd.h>
#include <vector>

#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Common/Location.h>
#include <AP_Rally/AP_Rally.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && HAL_RALLY_ENABLED

GCS_Dummy _gcs;                                     // AP_Param sends texts
AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};         // home, at latitude 0 and longitude 0

// 1e-7 deg of latitude for 1 m
static constexpr float LAT_FOR_1_M = 89.83f;

static Location north(float distance_m)
{
    Location loc;
    loc.lat = distance_m * LAT_FOR_1_M;
    loc.lng = 0;
    return loc;
}

// the vehicle permits the rally points at a distance from home of less than fence_m
class Rally : public AP_Rally
{
public:
    float fence_m = 1000;

    void setup(const std::vector<float> &points_m, float limit_km, bool include_home)
    {
        StorageAccess storage(StorageManager::StorageRally);
        ASSERT_TRUE(AP_Param::set_object_value(this, var_info, "TOTAL", points_m.size()));
        ASSERT_TRUE(AP_Param::set_object_value(this, var_info, "LIMIT_KM", limit_km));
        ASSERT_TRUE(AP_Param::set_object_value(this, var_info, "INCL_HOME", include_home));
        for (uint8_t i = 0; i < points_m.size(); i++) {
            RallyLocation point {};
            point.lat = north(points_m[i]).lat;
            point.lng = 0;
            point.alt = 20;
            // set_rally_point_with_index() needs a logger
            ASSERT_TRUE(storage.write_block(i * sizeof(point), &point, sizeof(point)));
        }
    }

    // the distance from home to the place of the return
    float place_m(float vehicle_m) const
    {
        return calc_best_rally_or_home_location(north(vehicle_m), 0).lat / LAT_FOR_1_M;
    }

private:
    bool is_valid(const Location &rally_point) const override
    {
        return rally_point.lat / LAT_FOR_1_M < fence_m;
    }
};

static Rally rally;

static void expect_return(float vehicle_m, float want_m, bool want_refused)
{
    EXPECT_NEAR(rally.place_m(vehicle_m), want_m, 0.1f);
    EXPECT_EQ(rally.best_rally_refused(north(vehicle_m)), want_refused);
}

class RallyChoice : public ::testing::Test
{
protected:
    // the SITL HAL makes its storage file in the present directory
    static void SetUpTestCase()
    {
        ASSERT_TRUE(mkdtemp(directory) != nullptr);
        ASSERT_EQ(chdir(directory), 0);
    }
    static void TearDownTestCase()
    {
        unlink("eeprom.bin");
        EXPECT_EQ(chdir("/"), 0);
        rmdir(directory);
    }

private:
    static char directory[];
};
char RallyChoice::directory[] = "/tmp/test_rally_choice.XXXXXX";

TEST_F(RallyChoice, APointInTheFence)
{
    rally.setup({ 200 }, 0.3f, true);
    rally.fence_m = 1000;
    expect_return(180, 200, false);
}

TEST_F(RallyChoice, ThePointIsOutsideTheFence)
{
    rally.setup({ 200 }, 0.3f, true);
    rally.fence_m = 190;
    expect_return(180, 0, true);
    // also if home is no choice
    rally.setup({ 200 }, 0.3f, false);
    expect_return(180, 0, true);
}

TEST_F(RallyChoice, TheNextPointIsInTheFence)
{
    rally.setup({ 200, 150 }, 0.3f, true);
    rally.fence_m = 190;
    expect_return(180, 150, true);
    // the sequence of the points has no effect
    rally.setup({ 150, 200 }, 0.3f, true);
    expect_return(180, 150, true);
}

TEST_F(RallyChoice, ARefusedPointThatIsNoChoice)
{
    rally.fence_m = 190;
    // home is nearer
    rally.setup({ 200 }, 0.3f, true);
    expect_return(50, 0, false);
    // the point is after the limit of 0.3 km
    rally.setup({ 600 }, 0.3f, true);
    expect_return(180, 0, false);
    // a different point is nearer
    rally.setup({ 200, 170 }, 0.3f, true);
    expect_return(180, 170, false);
}

TEST_F(RallyChoice, NoPoint)
{
    rally.setup({}, 0.3f, true);
    expect_return(180, 0, false);
}

TEST_F(RallyChoice, TheNearestValidPointHasNoChange)
{
    rally.setup({ 200, 150 }, 0.3f, true);
    rally.fence_m = 190;
    RallyLocation point;
    ASSERT_TRUE(rally.find_nearest_rally_point(north(180), point));
    EXPECT_NEAR(point.lat / LAT_FOR_1_M, 150, 0.1f);
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL && HAL_RALLY_ENABLED

AP_GTEST_MAIN()
