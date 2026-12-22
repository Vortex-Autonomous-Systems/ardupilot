/*
  The window of samples of the late calibration of a baro (BARO-1).
 */
#include <AP_gtest.h>

#include <math.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Baro/AP_Baro_LateCal.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

static constexpr float P0 = 101325.0f;

// start times: the window also crosses the overflow of millis()
static const uint32_t starts[] { 0, 1, 5000, UINT32_MAX - 1999, UINT32_MAX - 1000, UINT32_MAX };

// n samples with the same pressure, from start to start + time_ms. Returns
// the number of the sample that completed the window, 0 for none
static uint32_t steady(AP_Baro_LateCal &cal, uint32_t start, uint32_t n, uint32_t time_ms, float pressure = P0)
{
    float mean = 0;
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t dt = (n == 1) ? 0 : (time_ms * i) / (n - 1);
        if (cal.sample(true, start + dt, pressure, mean)) {
            EXPECT_FLOAT_EQ(pressure, mean);
            return i + 1;
        }
    }
    return 0;
}

TEST(BaroLateCal, TimeLimit)
{
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        AP_Baro_LateCal a;
        EXPECT_EQ(0U, steady(a, start, 11, 1999));
        AP_Baro_LateCal b;
        EXPECT_EQ(11U, steady(b, start, 11, 2000));
    }
}

TEST(BaroLateCal, SampleLimit)
{
    for (const uint32_t start : starts) {
        SCOPED_TRACE(start);
        // 7 samples in 3 s are not sufficient, the next one is
        AP_Baro_LateCal cal;
        EXPECT_EQ(0U, steady(cal, start, 7, 3000));
        float mean = 0;
        EXPECT_TRUE(cal.sample(true, start + 3500, P0, mean));
        EXPECT_FLOAT_EQ(P0, mean);
        // the window starts again after the result
        EXPECT_FALSE(cal.sample(true, start + 4000, P0, mean));
    }
}

TEST(BaroLateCal, TheSameTimeStampIsNotANewSample)
{
    AP_Baro_LateCal cal;
    float mean = 0;
    // 2 samples, but 100 calls for each one
    for (uint8_t i = 0; i < 100; i++) {
        EXPECT_FALSE(cal.sample(true, 1000, P0, mean));
    }
    for (uint8_t i = 0; i < 100; i++) {
        EXPECT_FALSE(cal.sample(true, 4000, P0, mean));
    }
    // 5 more samples: 7
    for (uint8_t i = 0; i < 5; i++) {
        EXPECT_FALSE(cal.sample(true, 4100 + i, P0, mean));
    }
    EXPECT_TRUE(cal.sample(true, 4200, P0, mean));
}

TEST(BaroLateCal, ABadSampleStartsAgain)
{
    struct Bad {
        bool good;
        float pressure;
    };
    const Bad bad[] {
        { false, P0 },
        { true, NAN },
        { true, INFINITY },
        { true, -INFINITY },
        { true, 0.0f },
        { true, -1.0f },
    };
    for (const Bad &b : bad) {
        SCOPED_TRACE(b.pressure);
        AP_Baro_LateCal cal;
        float mean = 0;
        // a window that needs only one more sample
        EXPECT_EQ(0U, steady(cal, 1000, 20, 1999));
        EXPECT_FALSE(cal.sample(b.good, 3000, b.pressure, mean));
        EXPECT_FALSE(cal.sample(true, 3100, P0, mean));
        // the new window needs its complete time
        EXPECT_EQ(0U, steady(cal, 3200, 20, 1899));
        EXPECT_TRUE(cal.sample(true, 5100, P0, mean));
        EXPECT_FLOAT_EQ(P0, mean);
    }
}

TEST(BaroLateCal, OnlyBadSamplesNeverCalibrate)
{
    AP_Baro_LateCal cal;
    float mean = 0;
    for (uint32_t t = 0; t < 60000; t += 100) {
        EXPECT_FALSE(cal.sample(true, t, NAN, mean));
        EXPECT_FALSE(cal.sample(true, t, 0.0f, mean));
    }
}

TEST(BaroLateCal, AConstantBadPressureNeverCalibrates)
{
    // no spread stops these: only the test of the pressure itself
    for (const float bad : { 0.0f, -1.0f, INFINITY, -INFINITY, NAN }) {
        AP_Baro_LateCal cal;
        float mean = 0;
        for (uint32_t t = 0; t < 10000; t += 100) {
            ASSERT_FALSE(cal.sample(true, 1000 + t, bad, mean)) << bad;
        }
    }
}

TEST(BaroLateCal, Spread)
{
    // 49.9 Pa is noise, 50.1 Pa is a movement
    for (const float sign : {1.0f, -1.0f}) {
        AP_Baro_LateCal cal;
        float mean = 0;
        EXPECT_EQ(0U, steady(cal, 1000, 10, 1000));
        EXPECT_FALSE(cal.sample(true, 2500, P0 + sign * 49.9f, mean));
        EXPECT_TRUE(cal.sample(true, 3000, P0, mean));
        // the mean of 12 samples, one of them 49.9 Pa away
        EXPECT_NEAR(P0 + sign * 49.9f / 12, mean, 0.05f);

        AP_Baro_LateCal moving;
        EXPECT_EQ(0U, steady(moving, 1000, 10, 1000));
        EXPECT_FALSE(moving.sample(true, 2500, P0 + sign * 50.1f, mean));
        EXPECT_FALSE(moving.sample(true, 3000, P0, mean));
        EXPECT_EQ(0U, steady(moving, 3100, 10, 1899));
        EXPECT_TRUE(moving.sample(true, 5000, P0, mean));
    }
}

TEST(BaroLateCal, TheSpreadIsHighestMinusLowest)
{
    // 30 Pa up and 30 Pa down: each one is less than 50 Pa
    AP_Baro_LateCal cal;
    float mean = 0;
    EXPECT_FALSE(cal.sample(true, 1000, P0, mean));
    EXPECT_FALSE(cal.sample(true, 1500, P0 + 30, mean));
    EXPECT_FALSE(cal.sample(true, 2000, P0 - 30, mean));
    // the window started again: 2000 ms after the first sample is too early
    EXPECT_EQ(0U, steady(cal, 2100, 10, 1999));
}

TEST(BaroLateCal, AVehicleThatClimbsIsNotCalibrated)
{
    // 1 m/s is 12 Pa/s: 24 Pa in 2 s are permitted. 3 m/s is not
    AP_Baro_LateCal cal;
    float mean = 0;
    for (uint32_t t = 0; t < 60000; t += 100) {
        ASSERT_FALSE(cal.sample(true, 1000 + t, P0 - 36.0f * t * 0.001f, mean)) << t;
    }
}

TEST(BaroLateCal, TheOwnerStartsAgainWhenArmed)
{
    // AP_Baro calls restart() in each update while the vehicle is armed
    AP_Baro_LateCal cal;
    float mean = 0;
    EXPECT_EQ(0U, steady(cal, 1000, 20, 1999));
    cal.restart();
    EXPECT_FALSE(cal.sample(true, 9000, P0, mean));
    EXPECT_EQ(0U, steady(cal, 9100, 20, 1899));
    EXPECT_TRUE(cal.sample(true, 11000, P0, mean));
}

TEST(BaroLateCal, TheMeanOfALongWindow)
{
    // noise of 10 Pa at 50 Hz: the mean is the middle
    AP_Baro_LateCal cal;
    float mean = 0;
    uint32_t n = 0;
    for (uint32_t t = 0; t <= 2000; t += 20) {
        n++;
        const float noise = (n % 2 == 0) ? 10 : -10;
        if (cal.sample(true, 1000 + t, P0 + noise, mean)) {
            break;
        }
    }
    EXPECT_EQ(101U, n);
    EXPECT_NEAR(P0, mean, 0.2f);
}

AP_GTEST_MAIN()
