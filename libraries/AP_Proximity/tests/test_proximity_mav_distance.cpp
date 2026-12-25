/*
  Vortex: a very near obstacle must not switch the protection off (owner ruling
  of 2026-12-24). The rule for one distance of an OBSTACLE_DISTANCE message.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Proximity/AP_Proximity_MAV_Distance.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_Proximity_MAV_Distance Distance;

// the distance of the obstacle, -1 for no obstacle
static float result(uint16_t distance_cm, uint16_t min_cm, uint16_t max_cm, float param_min_m = 0)
{
    float distance_m = -5;
    return Distance::obstacle(distance_cm, min_cm, max_cm, param_min_m, true, distance_m) ? distance_m : -1;
}

// with the obstacle functions off, each distance has the result of ArduPilot
TEST(ProximityMavDistance, OffIsArduPilot)
{
    const uint16_t values[] = { 0, 1, 19, 20, 21, 59, 60, 500, 1999, 2000, 2001, 65534, 65535 };
    for (const uint16_t cm : values) {
        for (const uint16_t min_cm : { 0, 1, 20, 60 }) {
            for (const uint16_t max_cm : { 500, 2000, 65535 }) {
                // the condition of ArduPilot 4.7
                const bool ignored = cm == 0 || cm == 65535 || cm < min_cm || cm > max_cm;
                float distance_m = -5;
                ASSERT_EQ(!ignored, Distance::obstacle(cm, min_cm, max_cm, 0.6f, false, distance_m)) << cm << " " << min_cm << " " << max_cm;
                if (!ignored) {
                    ASSERT_FLOAT_EQ(cm * 0.01f, distance_m);
                }
            }
        }
    }
}

TEST(ProximityMavDistance, NearIsAnObstacleAtTheSmallestDistance)
{
    for (uint16_t cm = 0; cm <= 20; cm++) {
        EXPECT_FLOAT_EQ(result(cm, 20, 2000), 0.2f) << cm;
    }
    EXPECT_FLOAT_EQ(result(21, 20, 2000), 0.21f);
    // the smallest value that the companion can send: an obstacle that touches the sensor is at 1 cm
    EXPECT_FLOAT_EQ(result(0, 1, 2000), 0.01f);
    EXPECT_FLOAT_EQ(result(2000, 20, 2000), 20.0f);
}

TEST(ProximityMavDistance, FreeAndNotKnown)
{
    EXPECT_FLOAT_EQ(result(2001, 20, 2000), -1);
    EXPECT_FLOAT_EQ(result(65534, 20, 2000), -1);
    EXPECT_FLOAT_EQ(result(65535, 20, 2000), -1);
    EXPECT_FLOAT_EQ(result(65535, 20, 65535), -1);
}

// PRX1_MIN does not remove the obstacle
TEST(ProximityMavDistance, SmallestDistanceOfTheParameter)
{
    for (const uint16_t cm : { 0, 10, 20, 40, 59, 60 }) {
        EXPECT_FLOAT_EQ(result(cm, 20, 2000, 0.6f), 0.6f) << cm;
    }
    EXPECT_FLOAT_EQ(result(61, 20, 2000, 0.6f), 0.61f);
    EXPECT_FLOAT_EQ(result(10, 20, 2000, 0.1f), 0.2f);
    EXPECT_FLOAT_EQ(result(2001, 20, 2000, 0.6f), -1);
}

// other senders of the message: no smallest distance, and 0 for "no data"
TEST(ProximityMavDistance, NoSmallestDistance)
{
    EXPECT_FLOAT_EQ(result(0, 0, 1000), -1);
    EXPECT_FLOAT_EQ(result(0, 0, 1000, 0.6f), -1);
    EXPECT_FLOAT_EQ(result(1, 0, 1000), 0.01f);
    EXPECT_FLOAT_EQ(result(234, 0, 1000), 2.34f);
}

AP_GTEST_MAIN()
