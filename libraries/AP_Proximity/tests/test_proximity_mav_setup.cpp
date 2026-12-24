/*
  Vortex: the ignore zones and the range of the sensor that sends
  OBSTACLE_DISTANCE. test_return_view.cpp has their use in the Return.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Proximity/AP_Proximity_MAV_Setup.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_Proximity_MAV_Setup Sensor;

// the zones of PRXn_IGN_ANG and PRXn_IGN_WID
TEST(ProximityMAVSetup, Zones)
{
    Sensor sensor_setup;
    for (int16_t a = -360; a <= 360; a += 15) {
        EXPECT_FALSE(sensor_setup.ignores(a)) << a;
    }
    // each of the four zones
    for (uint8_t i = 0; i < Sensor::ZONES; i++) {
        sensor_setup = Sensor();
        sensor_setup.ignore_angle_deg[i] = 90;
        sensor_setup.ignore_width_deg[i] = 20;
        EXPECT_TRUE(sensor_setup.ignores(90)) << int(i);
        EXPECT_TRUE(sensor_setup.ignores(80.1f)) << int(i);
        EXPECT_TRUE(sensor_setup.ignores(99.9f)) << int(i);
        EXPECT_FALSE(sensor_setup.ignores(79.9f)) << int(i);
        EXPECT_FALSE(sensor_setup.ignores(100.1f)) << int(i);
        EXPECT_FALSE(sensor_setup.ignores(270)) << int(i);
        EXPECT_TRUE(sensor_setup.ignores(-270)) << int(i);
        EXPECT_FALSE(sensor_setup.ignores(0)) << int(i);
    }
    // a zone at the nose has two sides
    sensor_setup = Sensor();
    sensor_setup.ignore_width_deg[0] = 20;
    EXPECT_TRUE(sensor_setup.ignores(5));
    EXPECT_TRUE(sensor_setup.ignores(355));
    EXPECT_TRUE(sensor_setup.ignores(-5));
    EXPECT_FALSE(sensor_setup.ignores(345));
    // a wrong width is no zone
    sensor_setup.ignore_width_deg[0] = -20;
    EXPECT_FALSE(sensor_setup.ignores(0));
}

// PRXn_MAX, 0 for no limit
TEST(ProximityMAVSetup, Range)
{
    Sensor sensor_setup;
    EXPECT_FLOAT_EQ(sensor_setup.range_m(30), 30);
    sensor_setup.max_m = 12;
    EXPECT_FLOAT_EQ(sensor_setup.range_m(30), 12);
    EXPECT_FLOAT_EQ(sensor_setup.range_m(8), 8);
    sensor_setup.max_m = -1;
    EXPECT_FLOAT_EQ(sensor_setup.range_m(30), 30);
}

AP_GTEST_MAIN()
