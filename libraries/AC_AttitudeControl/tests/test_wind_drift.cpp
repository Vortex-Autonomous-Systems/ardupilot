/*
  The text when the wind is too strong for the lean limit.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AC_AttitudeControl/AC_WindDrift.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_WindDrift::Text Text;

static constexpr uint32_t DT_MS = 100;
// the acceleration at a lean limit of 30 degrees
static constexpr float LEAN_MSS = 5.66f;

/*
  The vehicle holds its place with a lean to the north. The wind comes from the
  north, so a drift goes to the south (a negative velocity)
 */
class WindDrift : public ::testing::Test
{
protected:
    AC_WindDrift rule {};
    AC_WindDrift::Input in {};
    uint32_t drift_texts = 0;
    uint32_t end_texts = 0;
    uint32_t text_ms = 0;       // the time of the last text

    void SetUp() override
    {
        start(50000);
    }

    void start(uint32_t time_ms)
    {
        rule = {};
        in = {};
        in.now_ms = time_ms;
        in.active = true;
        in.lean_accel_ne_mss = Vector2f{LEAN_MSS, 0};
        in.pos_ne_m = Vector2p{1000, -1000};
        in.radius_m = 2;
        drift_texts = 0;
        end_texts = 0;
    }

    // one call each 0.1 s. accel_ms: the change of the velocity to the north
    void run(uint32_t time_ms, float accel_mss = 0)
    {
        for (uint32_t t = 0; t < time_ms; t += DT_MS) {
            const Text text = rule.update(in);
            if (text != Text::NONE) {
                text_ms = in.now_ms;
            }
            drift_texts += text == Text::DRIFT;
            end_texts += text == Text::ENDED;
            in.now_ms += DT_MS;
            in.vel_ne_ms += in.lean_accel_ne_mss.normalized() * (accel_mss * DT_MS * 0.001f);
            in.pos_ne_m += (in.vel_ne_ms * (DT_MS * 0.001f)).topostype();
        }
    }

    // a drift with 3 m/s that has its warning
    void drift_to_the_warning()
    {
        in.limited = true;
        in.vel_ne_ms = Vector2f{-3, 0};
        run(6000);
        ASSERT_EQ(drift_texts, 1U);
        ASSERT_EQ(end_texts, 0U);
    }
};

TEST_F(WindDrift, OneWarningAfterTheTime)
{
    in.limited = true;
    in.vel_ne_ms = Vector2f{-3, 0};
    run(AC_WindDrift::TIME_MS);
    EXPECT_EQ(drift_texts, 0U);
    run(DT_MS);
    EXPECT_EQ(drift_texts, 1U);
    // the drift continues for 5 minutes: no more text
    run(300000);
    EXPECT_EQ(drift_texts, 1U);
    EXPECT_EQ(end_texts, 0U);
}

TEST_F(WindDrift, NoTextBelowTheLeanLimit)
{
    in.vel_ne_ms = Vector2f{-3, 0};
    in.pos_error_m = 100;
    run(60000);
    EXPECT_EQ(drift_texts, 0U);
    EXPECT_EQ(end_texts, 0U);
}

TEST_F(WindDrift, NoTextWithNoPositionControl)
{
    in.active = false;
    in.limited = true;
    in.vel_ne_ms = Vector2f{-3, 0};
    in.pos_error_m = 100;
    run(60000);
    EXPECT_EQ(drift_texts, 0U);
}

// a gust is shorter than the time. Each interruption starts the time again
TEST_F(WindDrift, Gusts)
{
    in.vel_ne_ms = Vector2f{-3, 0};
    in.pos_error_m = 100;
    for (uint8_t i = 0; i < 20; i++) {
        in.limited = true;
        run(AC_WindDrift::TIME_MS);
        in.limited = false;
        run(DT_MS);
    }
    EXPECT_EQ(drift_texts, 0U);
}

// a brake with no wind, for each lean limit. A small lean limit needs more than the time
TEST_F(WindDrift, Brake)
{
    for (const float lean_deg : { 10.0f, 15.0f, 20.0f, 30.0f, 45.0f }) {
        for (const float speed_ms : { 5.0f, 10.0f, 20.0f, 30.0f }) {
            start(50000);
            const float lean_mss = GRAVITY_MSS * tanf(radians(lean_deg));
            in.limited = true;
            in.lean_accel_ne_mss = Vector2f{lean_mss, 0};
            in.vel_ne_ms = Vector2f{-speed_ms, 0};
            in.pos_error_m = 50;
            // the wind from behind takes a half of the lean
            run(uint32_t(speed_ms / (0.5f * lean_mss) * 1000), 0.5f * lean_mss);
            EXPECT_EQ(drift_texts, 0U) << lean_deg << " degrees, " << speed_ms << " m/s";
        }
    }
}

// a very long brake that the wind takes away
TEST_F(WindDrift, BrakeWithNoEffect)
{
    in.limited = true;
    in.vel_ne_ms = Vector2f{-40, 0};
    run(6000, 0.6f * LEAN_MSS);
    EXPECT_EQ(drift_texts, 0U);
    // the next time starts. In it the wind gets stronger
    run(6000, 0.1f * LEAN_MSS);
    EXPECT_EQ(drift_texts, 1U);
}

// the full lean at the maximum speed is no drift, and a slow flight against the wind is none
TEST_F(WindDrift, FlightInTheDirectionOfTheLean)
{
    for (const float speed_ms : { 0.5f, 1.0f, 12.0f }) {
        start(50000);
        in.limited = true;
        in.vel_ne_ms = Vector2f{speed_ms, 0};
        in.pos_error_m = 50;
        run(60000);
        EXPECT_EQ(drift_texts, 0U) << speed_ms;
    }
    // it needs more than the time for the waypoint radius: it does not come to its place
    start(50000);
    in.limited = true;
    in.vel_ne_ms = Vector2f{0.3, 0};
    in.pos_error_m = 50;
    run(6000);
    EXPECT_EQ(drift_texts, 1U);
}

// the two distances. LOITER and BRAKE move the target with the vehicle, so the error alone is not sufficient
TEST_F(WindDrift, Distance)
{
    const struct {
        float radius_m;
        float error_m;
        float vel_ms;
        uint32_t texts;
    } tests[] {
        { 2.0f, 1.9f, 0.0f, 0 },    // the error alone
        { 2.0f, 2.1f, 0.0f, 1 },
        { 2.0f, 0.1f, -0.3f, 0 },   // the way alone: 1.8 m in 6 s
        { 2.0f, 0.1f, -0.5f, 1 },   // 3 m
        { 5.0f, 2.1f, -0.5f, 0 },   // a different radius
        { 5.0f, 2.1f, -1.0f, 1 },
        { 0.1f, 0.9f, 0.0f, 0 },    // the lowest distance
        { 0.1f, 1.1f, 0.0f, 1 },
    };
    for (const auto &t : tests) {
        start(50000);
        in.limited = true;
        in.radius_m = t.radius_m;
        in.pos_error_m = t.error_m;
        in.vel_ne_ms = Vector2f{t.vel_ms, 0};
        run(6000);
        EXPECT_EQ(drift_texts, t.texts) << t.radius_m << " " << t.error_m << " " << t.vel_ms;
    }
}

// a small drift that continues gets its warning later
TEST_F(WindDrift, SlowDrift)
{
    in.limited = true;
    in.vel_ne_ms = Vector2f{-0.1, 0};
    run(19000);
    EXPECT_EQ(drift_texts, 0U);
    run(2000);
    EXPECT_EQ(drift_texts, 1U);
}

// each direction, with a wind that is not parallel to an axis
TEST_F(WindDrift, EachDirection)
{
    for (uint16_t deg = 0; deg < 360; deg += 30) {
        start(50000);
        const Vector2f dir { cosf(radians(deg)), sinf(radians(deg)) };
        in.limited = true;
        in.lean_accel_ne_mss = dir * LEAN_MSS;
        in.vel_ne_ms = dir * -3.0f;
        run(6000);
        EXPECT_EQ(drift_texts, 1U) << deg;

        // a flight in the direction of the lean
        start(50000);
        in.limited = true;
        in.pos_error_m = 50;
        in.lean_accel_ne_mss = dir * LEAN_MSS;
        in.vel_ne_ms = dir * 3.0f;
        run(6000);
        EXPECT_EQ(drift_texts, 0U) << deg;
    }
}

TEST_F(WindDrift, EndAfterTheTime)
{
    drift_to_the_warning();
    in.limited = false;
    in.vel_ne_ms.zero();
    run(AC_WindDrift::TIME_MS);
    EXPECT_EQ(end_texts, 0U);
    // the limit again for a moment: the time starts again
    in.limited = true;
    run(DT_MS);
    in.limited = false;
    run(AC_WindDrift::TIME_MS);
    EXPECT_EQ(end_texts, 0U);
    run(DT_MS);
    EXPECT_EQ(end_texts, 1U);
    run(60000);
    EXPECT_EQ(end_texts, 1U);
    EXPECT_EQ(drift_texts, 1U);
}

TEST_F(WindDrift, SpacingBetweenTwoWarnings)
{
    drift_to_the_warning();
    const uint32_t first_ms = text_ms;
    in.limited = false;
    run(6000);
    ASSERT_EQ(end_texts, 1U);
    // the drift comes back and continues: the warning is late, and not lost
    in.limited = true;
    run(60000);
    EXPECT_EQ(drift_texts, 2U);
    EXPECT_EQ(text_ms, first_ms + AC_WindDrift::SPACING_MS);
}

// a landing or a mode with no position control ends the state with no text
TEST_F(WindDrift, EndOfThePositionControl)
{
    drift_to_the_warning();
    in.active = false;
    run(DT_MS);
    in.active = true;
    in.limited = false;
    run(60000);
    EXPECT_EQ(end_texts, 0U);

    // the time before does not count
    in.limited = true;
    run(3000);
    in.active = false;
    run(DT_MS);
    in.active = true;
    run(AC_WindDrift::TIME_MS);
    EXPECT_EQ(drift_texts, 1U);
    run(DT_MS);
    EXPECT_EQ(drift_texts, 2U);
}

// the counter of the milliseconds starts again after 49 days
TEST_F(WindDrift, CounterWrap)
{
    start(UINT32_MAX - 2000);
    in.limited = true;
    in.vel_ne_ms = Vector2f{-3, 0};
    run(AC_WindDrift::TIME_MS);
    EXPECT_EQ(drift_texts, 0U);
    run(DT_MS);
    EXPECT_EQ(drift_texts, 1U);
    in.limited = false;
    run(6000);
    EXPECT_EQ(end_texts, 1U);
}

AP_GTEST_MAIN()
