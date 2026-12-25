/*
  Tests for the value of a parameter write over DDS (Vortex F-19), for the
  limit of the texts of a service (M-5), for the messages from before a
  loss of the link, for an output stream with no acknowledge, for the
  counters of the log record DDSL, for the stamp of a setpoint, for the number
  of the boot, and for the estimates that the companion gets. They do not need
  DDS, so this test runs on every board.
 */
#include <AP_gtest.h>

#include <math.h>
#include <float.h>

#include <AP_DDS/AP_DDS_Boot_Id.h>
#include <AP_DDS/AP_DDS_Entity_Gate.h>
#include <AP_DDS/AP_DDS_Estimate.h>
#include <AP_DDS/AP_DDS_Link_Count.h>
#include <AP_DDS/AP_DDS_Param_Value.h>
#include <AP_DDS/AP_DDS_Stamp_Check.h>
#include <AP_DDS/AP_DDS_Stream_Watch.h>
#include <AP_DDS/AP_DDS_Text_Limit.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// AP_Param sends texts to the ground station
GCS_Dummy _gcs;

// the value that a write gives to a parameter of type T with the value 5
template <typename T>
static float written(const enum ap_var_type type, const double value)
{
    T param;
    param.set(5);
    float narrow;
    if (AP_DDS_Param_Value::to_float(value, narrow)) {
        AP_DDS_Param_Value::set(param, type, narrow);
    }
    return float(param.get());
}

// 10 to the power of exponent. A constant such as 1e300 is not possible
// here: the compiler makes each constant a float
static double power_of_ten(uint16_t exponent)
{
    double value = 1;
    while (exponent-- > 0) {
        value *= 10;
    }
    return value;
}

TEST(AP_DDS_PARAM_VALUE, narrow)
{
    float value = -7;
    EXPECT_TRUE(AP_DDS_Param_Value::to_float(double(1.5f), value));
    EXPECT_EQ(value, 1.5f);
    EXPECT_TRUE(AP_DDS_Param_Value::to_float(double(FLT_MAX), value));
    EXPECT_EQ(value, FLT_MAX);
    EXPECT_TRUE(AP_DDS_Param_Value::to_float(-double(FLT_MAX), value));
    EXPECT_EQ(value, -FLT_MAX);
    // too small for a float: 0
    EXPECT_TRUE(AP_DDS_Param_Value::to_float(1 / power_of_ten(300), value));
    EXPECT_EQ(value, 0.0f);
    // the largest 64 bit integer fits
    EXPECT_TRUE(AP_DDS_Param_Value::to_float(double(INT64_MAX), value));
    EXPECT_EQ(value, 9223372036854775808.0f);

    // finite as a double, not finite as a float
    value = -7;
    for (const double bad : { power_of_ten(300), -power_of_ten(300), power_of_ten(39), -power_of_ten(39),
                              double(INFINITY), -double(INFINITY), double(NAN) }) {
        EXPECT_FALSE(AP_DDS_Param_Value::to_float(bad, value)) << bad;
        EXPECT_EQ(value, -7.0f) << bad;
    }
}

TEST(AP_DDS_PARAM_VALUE, set_int8)
{
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, 7), 7.0f);
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, -7), -7.0f);
    // a part of a number is cut, as in MAVLink
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, double(2.9f)), 2.0f);
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, double(-2.9f)), -2.0f);
    // outside the type: the limit
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, 127), 127.0f);
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, 128), 127.0f);
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, 300), 127.0f);
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, -128), -128.0f);
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, -129), -128.0f);
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, power_of_ten(30)), 127.0f);
    // refused: the value stays
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, power_of_ten(300)), 5.0f);
    EXPECT_EQ(written<AP_Int8>(AP_PARAM_INT8, double(NAN)), 5.0f);
}

TEST(AP_DDS_PARAM_VALUE, set_int16)
{
    EXPECT_EQ(written<AP_Int16>(AP_PARAM_INT16, 1800), 1800.0f);
    EXPECT_EQ(written<AP_Int16>(AP_PARAM_INT16, 32767), 32767.0f);
    EXPECT_EQ(written<AP_Int16>(AP_PARAM_INT16, 32768), 32767.0f);
    EXPECT_EQ(written<AP_Int16>(AP_PARAM_INT16, 65536 + 3), 32767.0f);
    EXPECT_EQ(written<AP_Int16>(AP_PARAM_INT16, -32768), -32768.0f);
    EXPECT_EQ(written<AP_Int16>(AP_PARAM_INT16, -32769), -32768.0f);
    EXPECT_EQ(written<AP_Int16>(AP_PARAM_INT16, -power_of_ten(30)), -32768.0f);
    EXPECT_EQ(written<AP_Int16>(AP_PARAM_INT16, -double(INFINITY)), 5.0f);
}

TEST(AP_DDS_PARAM_VALUE, set_int32)
{
    EXPECT_EQ(written<AP_Int32>(AP_PARAM_INT32, 1000000), 1000000.0f);
    EXPECT_EQ(written<AP_Int32>(AP_PARAM_INT32, -1000000), -1000000.0f);
    // the largest float below 2^31. Never a negative number
    EXPECT_EQ(written<AP_Int32>(AP_PARAM_INT32, double(INT32_MAX)), 2147483520.0f);
    EXPECT_EQ(written<AP_Int32>(AP_PARAM_INT32, double(UINT32_MAX)), 2147483520.0f);
    EXPECT_EQ(written<AP_Int32>(AP_PARAM_INT32, double(INT64_MAX)), 2147483520.0f);
    EXPECT_EQ(written<AP_Int32>(AP_PARAM_INT32, double(INT32_MIN)), -2147483648.0f);
    EXPECT_EQ(written<AP_Int32>(AP_PARAM_INT32, double(INT64_MIN)), -2147483648.0f);
    EXPECT_EQ(written<AP_Int32>(AP_PARAM_INT32, double(NAN)), 5.0f);
}

TEST(AP_DDS_PARAM_VALUE, set_float)
{
    EXPECT_EQ(written<AP_Float>(AP_PARAM_FLOAT, double(0.25f)), 0.25f);
    EXPECT_EQ(written<AP_Float>(AP_PARAM_FLOAT, double(-FLT_MAX)), -FLT_MAX);
    EXPECT_EQ(written<AP_Float>(AP_PARAM_FLOAT, power_of_ten(300)), 5.0f);
    EXPECT_EQ(written<AP_Float>(AP_PARAM_FLOAT, double(INFINITY)), 5.0f);
    EXPECT_EQ(written<AP_Float>(AP_PARAM_FLOAT, double(NAN)), 5.0f);
}

TEST(AP_DDS_PARAM_VALUE, types)
{
    EXPECT_TRUE(AP_DDS_Param_Value::type_supported(AP_PARAM_INT8));
    EXPECT_TRUE(AP_DDS_Param_Value::type_supported(AP_PARAM_INT16));
    EXPECT_TRUE(AP_DDS_Param_Value::type_supported(AP_PARAM_INT32));
    EXPECT_TRUE(AP_DDS_Param_Value::type_supported(AP_PARAM_FLOAT));
    EXPECT_FALSE(AP_DDS_Param_Value::type_supported(AP_PARAM_NONE));
    EXPECT_FALSE(AP_DDS_Param_Value::type_supported(AP_PARAM_VECTOR3F));
    EXPECT_FALSE(AP_DDS_Param_Value::type_supported(AP_PARAM_GROUP));
}

TEST(AP_DDS_TEXT_LIMIT, one_text_in_the_interval)
{
    AP_DDS_Text_Limit limit;
    uint16_t not_sent = 99;
    // the first text goes out at once, also at the time 0
    EXPECT_TRUE(limit.allow(0, 5000, not_sent));
    EXPECT_EQ(not_sent, 0);
    for (uint32_t ms = 1; ms < 5000; ms += 100) {
        EXPECT_FALSE(limit.allow(ms, 5000, not_sent)) << ms;
    }
    EXPECT_FALSE(limit.allow(4999, 5000, not_sent));
    EXPECT_TRUE(limit.allow(5000, 5000, not_sent));
    EXPECT_EQ(not_sent, 51);
    // the count starts again
    EXPECT_TRUE(limit.allow(10000, 5000, not_sent));
    EXPECT_EQ(not_sent, 0);
}

TEST(AP_DDS_TEXT_LIMIT, counter_wrap_and_large_count)
{
    AP_DDS_Text_Limit limit;
    uint16_t not_sent = 99;
    const uint32_t start_ms = UINT32_MAX - 300;
    EXPECT_TRUE(limit.allow(start_ms, 5000, not_sent));
    // more texts than the count can hold
    for (uint32_t i = 0; i < 70000; i++) {
        EXPECT_FALSE(limit.allow(start_ms + 1 + i % 4999, 5000, not_sent));
    }
    EXPECT_TRUE(limit.allow(start_ms + 5000, 5000, not_sent));
    EXPECT_EQ(not_sent, UINT16_MAX);
}

// a message for an entity that the session did not make does not count
TEST(AP_DDS_ENTITY_GATE, only_the_entities_of_the_session)
{
    AP_DDS_Entity_Gate gate;
    for (uint16_t id = 0; id < AP_DDS_Entity_Gate::MAX_ENTITIES; id++) {
        EXPECT_FALSE(gate.is_open(id)) << id;
    }
    // the client makes its entities one after the other
    for (uint16_t made = 0; made < AP_DDS_Entity_Gate::MAX_ENTITIES; made++) {
        gate.open(made);
        for (uint16_t id = 0; id < AP_DDS_Entity_Gate::MAX_ENTITIES; id++) {
            EXPECT_EQ(gate.is_open(id), id <= made) << made << " " << id;
        }
    }
}

// the link was lost: the setpoints for the readers of the last session do
// not count in the new session until it makes the reader again
TEST(AP_DDS_ENTITY_GATE, a_new_session_has_no_entity)
{
    AP_DDS_Entity_Gate gate;
    gate.open(3);
    gate.open(17);
    gate.close_all();
    EXPECT_FALSE(gate.is_open(3));
    EXPECT_FALSE(gate.is_open(17));
    gate.open(17);
    EXPECT_FALSE(gate.is_open(3));
    EXPECT_TRUE(gate.is_open(17));
}

// an id that is not possible is never open, and it opens no other id
TEST(AP_DDS_ENTITY_GATE, impossible_id)
{
    AP_DDS_Entity_Gate gate;
    for (const uint16_t id : { uint16_t(AP_DDS_Entity_Gate::MAX_ENTITIES), uint16_t(AP_DDS_Entity_Gate::MAX_ENTITIES + 1), uint16_t(UINT16_MAX) }) {
        gate.open(id);
        EXPECT_FALSE(gate.is_open(id)) << id;
    }
    for (uint16_t id = 0; id < AP_DDS_Entity_Gate::MAX_ENTITIES; id++) {
        EXPECT_FALSE(gate.is_open(id)) << id;
    }
    for (uint16_t id = 0; id < AP_DDS_Entity_Gate::MAX_ENTITIES; id++) {
        gate.open(id);
    }
    EXPECT_FALSE(gate.is_open(AP_DDS_Entity_Gate::MAX_ENTITIES));
    EXPECT_FALSE(gate.is_open(UINT16_MAX));
}

// the time from the last progress to the loss of the stream
static constexpr uint32_t STREAM_LOST_MS = AP_DDS_Stream_Watch::ASK_MS * (AP_DDS_Stream_Watch::ASKS_MAX + 1);

// All messages of the window are lost. The DDS thread runs each 1 ms, and
// the request must still go out each 200 ms: the library never sends it
TEST(AP_DDS_STREAM_WATCH, asks_when_the_stream_stops)
{
    AP_DDS_Stream_Watch watch;
    uint16_t asks = 0;
    for (uint32_t ms = 0; ms < STREAM_LOST_MS; ms++) {
        const bool ask = watch.ask(1000 + ms, 8, 0);
        EXPECT_EQ(ask, ms > 0 && ms % AP_DDS_Stream_Watch::ASK_MS == 0) << ms;
        asks += ask ? 1 : 0;
        EXPECT_FALSE(watch.lost()) << ms;
    }
    EXPECT_EQ(asks, uint16_t(AP_DDS_Stream_Watch::ASKS_MAX));
    // the last request had no answer: the stream is lost, and it stays lost
    EXPECT_TRUE(watch.ask(1000 + STREAM_LOST_MS, 8, 0));
    EXPECT_TRUE(watch.lost());
    for (uint32_t ms = 1; ms < 100000; ms++) {
        UNUSED_RESULT(watch.ask(1000 + STREAM_LOST_MS + ms, 8, 0));
        EXPECT_TRUE(watch.lost());
    }
    // a new session starts from the beginning
    watch.reset();
    EXPECT_FALSE(watch.lost());
    EXPECT_FALSE(watch.ask(200000, 8, 0));
    EXPECT_FALSE(watch.ask(200199, 8, 0));
    EXPECT_TRUE(watch.ask(200200, 8, 0));
}

// a slow link: each acknowledge is progress, also when messages wait all the time
TEST(AP_DDS_STREAM_WATCH, progress_starts_the_time_again)
{
    AP_DDS_Stream_Watch watch;
    uint16_t acknowledged = 65500;
    // the sequence numbers go through 0
    for (uint32_t ms = 0; ms < 60000; ms++) {
        if (ms % 199 == 0) {
            acknowledged++;
        }
        EXPECT_FALSE(watch.ask(ms, uint16_t(acknowledged + 8), acknowledged)) << ms;
        EXPECT_FALSE(watch.lost()) << ms;
    }
    // one acknowledge just before the limit: the count starts again
    watch.reset();
    for (uint32_t ms = 0; ms < STREAM_LOST_MS; ms++) {
        UNUSED_RESULT(watch.ask(ms, 8, 0));
    }
    EXPECT_FALSE(watch.ask(STREAM_LOST_MS, 8, 1));
    for (uint32_t ms = 1; ms < STREAM_LOST_MS; ms++) {
        UNUSED_RESULT(watch.ask(STREAM_LOST_MS + ms, 8, 1));
        EXPECT_FALSE(watch.lost()) << ms;
    }
}

// with no message that waits there is nothing to ask, for any time
TEST(AP_DDS_STREAM_WATCH, an_idle_stream_is_not_lost)
{
    AP_DDS_Stream_Watch watch;
    for (uint32_t ms = 0; ms < 60000; ms += 10) {
        EXPECT_FALSE(watch.ask(ms, 7, 7)) << ms;
        EXPECT_FALSE(watch.lost()) << ms;
    }
    // the time starts at the first message that waits
    EXPECT_FALSE(watch.ask(60000, 8, 7));
    EXPECT_FALSE(watch.ask(60199, 8, 7));
    EXPECT_TRUE(watch.ask(60200, 8, 7));
    // the stream is idle again, then a message waits with the same number
    EXPECT_FALSE(watch.ask(60201, 7, 7));
    EXPECT_FALSE(watch.ask(70000, 8, 7));
    EXPECT_FALSE(watch.ask(70199, 8, 7));
}

// a DDS thread that stops for a moment did not ask, so the stream is not lost
TEST(AP_DDS_STREAM_WATCH, a_stop_of_the_thread_is_not_a_loss)
{
    AP_DDS_Stream_Watch watch;
    // through the wrap of the millisecond counter
    const uint32_t start_ms = UINT32_MAX - 100;
    EXPECT_FALSE(watch.ask(start_ms, 8, 0));
    EXPECT_FALSE(watch.ask(start_ms + 199, 8, 0));
    EXPECT_TRUE(watch.ask(start_ms + 10000, 8, 0));
    EXPECT_FALSE(watch.lost());
    EXPECT_FALSE(watch.ask(start_ms + 10001, 8, 1));
}

using StampCheck = AP_DDS_Stamp_Check;
using Verdict = AP_DDS_Stamp_Check::Verdict;

// a vehicle that started 1000 s ago, on 2026-12-24
static constexpr uint64_t BOOT_US = 1000ULL * 1000000ULL;
static constexpr uint64_t UTC_US = 1798070400ULL * 1000000ULL;

// the verdict for a stamp with this time in microseconds
static Verdict stamp_verdict(const uint64_t stamp_us, const uint64_t boot_us, const uint64_t utc_us)
{
    return StampCheck::check(int32_t(uint32_t(stamp_us / 1000000ULL)), uint32_t(stamp_us % 1000000ULL) * 1000U,
                             boot_us, utc_us);
}

// how old a stamp is in microseconds (negative: ahead of the vehicle), and its verdict
static const struct {
    int64_t age_us;
    Verdict verdict;
} STAMP_TABLE[] {
    { 0, Verdict::FRESH },
    { 1, Verdict::FRESH },
    { 20000, Verdict::FRESH },
    { 499999, Verdict::FRESH },
    { 500000, Verdict::FRESH },
    { 500001, Verdict::LATE },
    { 2400000, Verdict::LATE },
    { 9999999, Verdict::LATE },
    { 10000000, Verdict::LATE },
    { 10000001, Verdict::WRONG },
    { 900000000, Verdict::WRONG },
    { -1, Verdict::FRESH },
    { -499999, Verdict::FRESH },
    { -500000, Verdict::FRESH },
    { -500001, Verdict::WRONG },
    { -900000000, Verdict::WRONG },
};

// each age, on each clock that /ap/time can have
TEST(AP_DDS_STAMP_CHECK, each_age_on_each_clock)
{
    for (const auto &row : STAMP_TABLE) {
        // before the first GPS time, /ap/time is the time since the boot
        EXPECT_EQ(stamp_verdict(BOOT_US - row.age_us, BOOT_US, 0), row.verdict) << row.age_us;
        // after it, /ap/time is the UTC time
        EXPECT_EQ(stamp_verdict(UTC_US - row.age_us, BOOT_US, UTC_US), row.verdict) << row.age_us;
        // The clock stepped, and the companion did not see it. Its targets
        // must fly the vehicle, and its late targets must not
        EXPECT_EQ(stamp_verdict(BOOT_US - row.age_us, BOOT_US, UTC_US), row.verdict) << row.age_us;
        // the companion has the UTC time and the vehicle does not
        EXPECT_EQ(stamp_verdict(UTC_US - row.age_us, BOOT_US, 0), Verdict::WRONG) << row.age_us;
    }
}

// a stamp of 0 has no check, at each time of the vehicle. Only the full 0
TEST(AP_DDS_STAMP_CHECK, zero_is_no_check)
{
    for (const uint64_t boot_us : { uint64_t(0), uint64_t(1), uint64_t(300000), BOOT_US }) {
        EXPECT_EQ(StampCheck::check(0, 0, boot_us, 0), Verdict::NO_CHECK) << boot_us;
        EXPECT_EQ(StampCheck::check(0, 0, boot_us, UTC_US), Verdict::NO_CHECK) << boot_us;
    }
    EXPECT_EQ(StampCheck::check(0, 1, BOOT_US, UTC_US), Verdict::WRONG);
    EXPECT_EQ(StampCheck::check(1, 0, BOOT_US, UTC_US), Verdict::WRONG);
    // a UTC time that is not known is not a clock with the time 0
    EXPECT_EQ(StampCheck::check(0, 1000, BOOT_US, 0), Verdict::WRONG);
    // the first second after the boot
    EXPECT_EQ(StampCheck::check(0, 1000, 300000, 0), Verdict::FRESH);
    EXPECT_EQ(StampCheck::check(0, 100000000, 700000, 0), Verdict::LATE);
}

// the nanoseconds are less than 1 s. The largest values do not overflow
TEST(AP_DDS_STAMP_CHECK, malformed_nanoseconds)
{
    EXPECT_EQ(StampCheck::check(999, 999999999U, BOOT_US, 0), Verdict::FRESH);
    // 1000 s, but not as a correct stamp has it
    EXPECT_EQ(StampCheck::check(999, 1000000000U, BOOT_US, 0), Verdict::WRONG);
    EXPECT_EQ(StampCheck::check(996, 4000000000U, BOOT_US, 0), Verdict::WRONG);
    EXPECT_EQ(StampCheck::check(0, 1000000000U, 1000000, 0), Verdict::WRONG);
    EXPECT_EQ(StampCheck::check(INT32_MAX, UINT32_MAX, BOOT_US, UTC_US), Verdict::WRONG);
    EXPECT_EQ(StampCheck::check(INT32_MIN, UINT32_MAX, BOOT_US, UTC_US), Verdict::WRONG);
}

// The seconds of ROS are signed and wrap on 2038-01-19. /ap/time wraps in the
// same way, so the check continues through the wrap
TEST(AP_DDS_STAMP_CHECK, the_wrap_of_the_seconds)
{
    const uint64_t wrap_us = 2147483648ULL * 1000000ULL;
    for (const int64_t offset_us : { -2000000, -1, 0, 1, 250000, 2000000 }) {
        const uint64_t utc_us = wrap_us + offset_us;
        for (const auto &row : STAMP_TABLE) {
            EXPECT_EQ(stamp_verdict(utc_us - row.age_us, BOOT_US, utc_us), row.verdict) << offset_us << " " << row.age_us;
        }
    }
    // before 2038 a negative time is wrong
    EXPECT_EQ(StampCheck::check(-1, 0, BOOT_US, UTC_US), Verdict::WRONG);
    EXPECT_EQ(StampCheck::check(INT32_MIN, 0, BOOT_US, UTC_US), Verdict::WRONG);
    EXPECT_EQ(StampCheck::check(INT32_MAX, 0, BOOT_US, UTC_US), Verdict::WRONG);
}

// the time since the boot for a stamp with this time in microseconds, -1 if there is none
static int64_t boot_time_ms(const uint64_t stamp_us, const uint64_t boot_us, const uint64_t utc_us)
{
    uint32_t time_ms = 0;
    if (!StampCheck::boot_time_ms(int32_t(uint32_t(stamp_us / 1000000ULL)), uint32_t(stamp_us % 1000000ULL) * 1000U,
                                  boot_us, utc_us, time_ms)) {
        return -1;
    }
    return time_ms;
}

// a measurement has its time since the boot, on each clock of the stamp. A stamp that is not fresh gives no time
TEST(AP_DDS_STAMP_CHECK, the_boot_time_on_each_clock)
{
    for (const auto &row : STAMP_TABLE) {
        const int64_t age_us = row.age_us > 0 ? row.age_us : 0;
        const int64_t wanted = row.verdict == Verdict::FRESH ? (int64_t(BOOT_US) - age_us) / 1000 : -1;
        EXPECT_EQ(boot_time_ms(BOOT_US - row.age_us, BOOT_US, 0), wanted) << row.age_us;
        EXPECT_EQ(boot_time_ms(UTC_US - row.age_us, BOOT_US, UTC_US), wanted) << row.age_us;
        EXPECT_EQ(boot_time_ms(BOOT_US - row.age_us, BOOT_US, UTC_US), wanted) << row.age_us;
        EXPECT_EQ(boot_time_ms(UTC_US - row.age_us, BOOT_US, 0), -1) << row.age_us;
    }
}

// /ap/time steps to the UTC time in flight. The measurements come at 50 Hz and are 30 ms old, and the companion sees the
// step 200 ms later. The time since the boot continues with steps of 20 ms
TEST(AP_DDS_STAMP_CHECK, the_boot_time_through_a_step_of_the_clock)
{
    int64_t last_ms = -1;
    for (int32_t i = -50; i < 50; i++) {
        const uint64_t boot_us = BOOT_US + int64_t(i) * 20000;
        const uint64_t utc_us = i >= 0 ? UTC_US + int64_t(i) * 20000 : 0;
        const uint64_t companion_us = i >= 10 ? utc_us : boot_us;
        const int64_t time_ms = boot_time_ms(companion_us - 30000, boot_us, utc_us);
        ASSERT_EQ(time_ms, int64_t(boot_us) / 1000 - 30) << i;
        if (last_ms >= 0) {
            ASSERT_EQ(time_ms - last_ms, 20) << i;
        }
        last_ms = time_ms;
    }
}

// no stamp, a wrong stamp, a time before the boot, and the wrap of the milliseconds after 49.7 days
TEST(AP_DDS_STAMP_CHECK, the_limits_of_the_boot_time)
{
    uint32_t time_ms = 12345;
    EXPECT_FALSE(StampCheck::boot_time_ms(0, 0, BOOT_US, UTC_US, time_ms));
    EXPECT_FALSE(StampCheck::boot_time_ms(999, 1000000000U, BOOT_US, UTC_US, time_ms));
    // a refused stamp does not change the value
    EXPECT_EQ(time_ms, 12345U);
    // 300 ms after the boot, a UTC stamp that is 400 ms old
    EXPECT_EQ(boot_time_ms(UTC_US - 400000, 300000, UTC_US), -1);
    EXPECT_EQ(boot_time_ms(UTC_US - 300000, 300000, UTC_US), 0);
    const uint64_t wrap_us = 4294967296ULL * 1000ULL;
    EXPECT_EQ(boot_time_ms(wrap_us + 5000, wrap_us + 5000, 0), 5);
    EXPECT_EQ(boot_time_ms(wrap_us - 1000, wrap_us + 5000, 0), int64_t(UINT32_MAX));
}

// DDS does not run: no record. Only a loop of the thread starts the record
TEST(AP_DDS_LINK_COUNT, no_record_before_the_first_loop)
{
    AP_DDS_Link_Count count;
    AP_DDS_Link_Count::Values values;
    EXPECT_FALSE(count.get(values));
    count.prepared(false);
    count.send_failed();
    count.stream(3, 2);
    EXPECT_FALSE(count.get(values));
    count.loop();
    EXPECT_TRUE(count.get(values));
    EXPECT_EQ(values.loops, 1U);
}

// each value has its own number, so a wrong place shows
TEST(AP_DDS_LINK_COUNT, each_counter)
{
    AP_DDS_Link_Count count;
    for (uint8_t i = 0; i < 5; i++) {
        count.loop();
    }
    for (uint8_t i = 0; i < 3; i++) {
        count.prepared(false);
        count.prepared(true);
        count.prepared(true);
    }
    for (uint8_t i = 0; i < 2; i++) {
        count.send_failed();
    }
    count.stream(1234, 1230);
    AP_DDS_Link_Count::Values values;
    ASSERT_TRUE(count.get(values));
    EXPECT_EQ(values.loops, 5U);
    EXPECT_EQ(values.failed_prepares, 3U);
    EXPECT_EQ(values.failed_sends, 2U);
    EXPECT_EQ(values.sent, 1234);
    EXPECT_EQ(values.acknowledged, 1230);
}

TEST(AP_DDS_LINK_COUNT, a_good_link_has_no_failure)
{
    AP_DDS_Link_Count count;
    count.loop();
    count.prepared(true);
    AP_DDS_Link_Count::Values values;
    ASSERT_TRUE(count.get(values));
    EXPECT_EQ(values.failed_prepares, 0U);
    EXPECT_EQ(values.failed_sends, 0U);
}

// a session starts with 65535, and the numbers wrap. The pair keeps all bits
TEST(AP_DDS_LINK_COUNT, the_limits_of_the_sequence)
{
    const struct {
        uint16_t sent;
        uint16_t acknowledged;
    } rows[] = { { 65535, 65535 }, { 0, 65535 }, { 65535, 0 }, { 32768, 32767 }, { 0, 0 } };
    for (const auto &row : rows) {
        AP_DDS_Link_Count count;
        count.loop();
        count.stream(row.sent, row.acknowledged);
        AP_DDS_Link_Count::Values values;
        ASSERT_TRUE(count.get(values));
        EXPECT_EQ(values.sent, row.sent);
        EXPECT_EQ(values.acknowledged, row.acknowledged);
    }
}

// two boots with a count that increases never have the same number, also when
// the random generator and the time give the same values. The count wraps
TEST(AP_DDS_BOOT_ID, the_count_makes_the_difference)
{
    for (const uint32_t random : { 0U, 1U, 0x00FFFFFFU, UINT32_MAX }) {
        for (uint32_t count = 0; count < 600; count++) {
            EXPECT_NE(AP_DDS_Boot_Id::make(random, 0, count), AP_DDS_Boot_Id::make(random, 0, count + 1)) << random << " " << count;
        }
    }
}

// the count starts again: the random value, or the time, makes the difference
TEST(AP_DDS_BOOT_ID, the_same_count)
{
    for (uint8_t bit = 0; bit < 24; bit++) {
        EXPECT_NE(AP_DDS_Boot_Id::make(1U << bit, 0, 1), AP_DDS_Boot_Id::make(0, 0, 1)) << unsigned(bit);
        EXPECT_NE(AP_DDS_Boot_Id::make(77, 1U << bit, 1), AP_DDS_Boot_Id::make(77, 0, 1)) << unsigned(bit);
    }
}

TEST(AP_DDS_BOOT_ID, never_zero)
{
    EXPECT_EQ(AP_DDS_Boot_Id::make(0, 0, 0), UINT32_MAX);
    EXPECT_EQ(AP_DDS_Boot_Id::make(0, 0, 256), UINT32_MAX);
    // only the low 24 bits of the random value have an effect
    EXPECT_EQ(AP_DDS_Boot_Id::make(0xFF000000U, 0, 0), UINT32_MAX);
    EXPECT_EQ(AP_DDS_Boot_Id::make(5, 5, 0), UINT32_MAX);
    EXPECT_EQ(AP_DDS_Boot_Id::make(0, 0, 1), 1U);
}

// ---- the estimates that the companion gets ----

using Estimate = AP_DDS_Estimate;

static constexpr uint32_t bit(const NavFilterStatusBit flag)
{
    return uint32_t(flag);
}

static constexpr uint32_t POSITION_BITS =
    bit(NavFilterStatusBit::ATTITUDE_VALID) | bit(NavFilterStatusBit::HORIZ_POS_ABS) | bit(NavFilterStatusBit::VERT_POS);
static constexpr uint32_t VELOCITY_BITS =
    bit(NavFilterStatusBit::HORIZ_VEL) | bit(NavFilterStatusBit::VERT_VEL);
static constexpr uint32_t NO_DATA_BIT = bit(NavFilterStatusBit::CONST_POS_MODE);
static constexpr uint8_t NUM_FLAGS = 19;

static Estimate::Input estimate(const uint32_t bits, const bool inertial_nav = true, const bool ekf_bad = false)
{
    Estimate::Input in {};
    in.filter.value = bits;
    in.inertial_nav = inertial_nav;
    in.ekf_bad = ekf_bad;
    return in;
}

// each set of flags: only the necessary flags, and the constant position
// mode, change the answer
TEST(AP_DDS_ESTIMATE, each_set_of_flags)
{
    for (uint32_t bits = 0; bits < (1U << NUM_FLAGS); bits++) {
        const bool data = (bits & NO_DATA_BIT) == 0;
        ASSERT_EQ(Estimate::position_known(estimate(bits)), data && (bits & POSITION_BITS) == POSITION_BITS) << bits;
        ASSERT_EQ(Estimate::velocity_known(estimate(bits)), data && (bits & VELOCITY_BITS) == VELOCITY_BITS) << bits;
    }
}

// good flags are not sufficient: the values must be from this filter, and the
// vehicle must accept it
TEST(AP_DDS_ESTIMATE, the_vehicle_uses_the_filter)
{
    const uint32_t good = POSITION_BITS | VELOCITY_BITS;
    EXPECT_TRUE(Estimate::position_known(estimate(good, true, false)));
    EXPECT_TRUE(Estimate::velocity_known(estimate(good, true, false)));
    // DCM gives the values: the raw position of the GPS
    EXPECT_FALSE(Estimate::position_known(estimate(good, false, false)));
    EXPECT_FALSE(Estimate::velocity_known(estimate(good, false, false)));
    // the EKF check of the vehicle does not accept the estimate
    EXPECT_FALSE(Estimate::position_known(estimate(good, true, true)));
    EXPECT_FALSE(Estimate::velocity_known(estimate(good, true, true)));
}

// the states of EKF3 (NavEKF3_core::updateFilterStatus())
TEST(AP_DDS_ESTIMATE, the_states_of_the_filter)
{
    const uint32_t height = bit(NavFilterStatusBit::ATTITUDE_VALID) | bit(NavFilterStatusBit::VERT_VEL) |
                            bit(NavFilterStatusBit::VERT_POS);
    const uint32_t relative = bit(NavFilterStatusBit::HORIZ_VEL) | bit(NavFilterStatusBit::HORIZ_POS_REL);
    const struct {
        const char *name;
        uint32_t bits;
        bool position;
        bool velocity;
    } rows[] {
        { "before the start", 0, false, false },
        { "no position data yet", height | NO_DATA_BIT, false, false },
        { "with the GPS", height | relative | bit(NavFilterStatusBit::HORIZ_POS_ABS) | bit(NavFilterStatusBit::USING_GPS), true, true },
        { "less than 7 s after the GPS stopped", height | relative | bit(NavFilterStatusBit::HORIZ_POS_ABS), true, true },
        { "the position time limit is over", height, false, false },
        { "no data for 15 s", height | NO_DATA_BIT, false, false },
        { "optical flow", height | relative, false, true },
        { "dead reckoning with the airspeed or the drag", height | relative | bit(NavFilterStatusBit::DEAD_RECKONING), false, true },
        { "no height", bit(NavFilterStatusBit::ATTITUDE_VALID) | relative | bit(NavFilterStatusBit::HORIZ_POS_ABS), false, false },
    };
    for (const auto &row : rows) {
        EXPECT_EQ(Estimate::position_known(estimate(row.bits)), row.position) << row.name;
        EXPECT_EQ(Estimate::velocity_known(estimate(row.bits)), row.velocity) << row.name;
    }
}

AP_GTEST_MAIN()
