/*
  Vortex: the rules for Remote ID in flight (owner ruling of 2026-12-24): the
  faults, the time between the texts, and the arm after a restart in flight.
  The numbers are here as values, and not as names of the header: a test must
  fail when somebody changes them.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_OpenDroneID/AP_OpenDroneID_Rules.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AP_OpenDroneID_Rules Rules;

// the bits of the faults
static const uint8_t NOT_STARTED = 1;
static const uint8_t MODULE_LOST = 2;
static const uint8_t MODULE_ERROR = 4;
static const uint8_t OPERATOR_LOST = 8;
static const uint8_t NO_OPERATOR_POSITION = 16;
static const uint8_t NO_ID = 32;
static const uint8_t NO_VEHICLE_POSITION = 64;
static const uint8_t PERMANENT_ID = 128;

static const uint8_t NO_TEXT = 0;
static const uint8_t ALL_GOOD = 255;

// each source is there, in flight
static Rules::State good()
{
    Rules::State s {};
    s.started = true;
    s.armed = true;
    s.module_age_ms = 1000;
    s.module_good = true;
    s.operator_age_ms = 1000;
    s.operator_seen = true;
    s.operator_position = true;
    s.have_id = true;
    s.vehicle_position = true;
    s.permanent_id = false;
    return s;
}

TEST(RemoteIdRules, TheNamesHaveTheBitsOfTheTest)
{
    EXPECT_EQ(NOT_STARTED, uint8_t(Rules::NOT_STARTED));
    EXPECT_EQ(MODULE_LOST, uint8_t(Rules::MODULE_LOST));
    EXPECT_EQ(MODULE_ERROR, uint8_t(Rules::MODULE_ERROR));
    EXPECT_EQ(OPERATOR_LOST, uint8_t(Rules::OPERATOR_LOST));
    EXPECT_EQ(NO_OPERATOR_POSITION, uint8_t(Rules::NO_OPERATOR_POSITION));
    EXPECT_EQ(NO_ID, uint8_t(Rules::NO_ID));
    EXPECT_EQ(NO_VEHICLE_POSITION, uint8_t(Rules::NO_VEHICLE_POSITION));
    EXPECT_EQ(PERMANENT_ID, uint8_t(Rules::PERMANENT_ID));
}

TEST(RemoteIdRules, EachFaultAlone)
{
    Rules::State s = good();
    EXPECT_EQ(0, Rules::faults(s));

    s = good();
    s.module_age_ms = 5000;
    EXPECT_EQ(0, Rules::faults(s));
    s.module_age_ms = 5001;
    EXPECT_EQ(MODULE_LOST, Rules::faults(s));
    // the last error of a lost module is old
    s.module_good = false;
    EXPECT_EQ(MODULE_LOST, Rules::faults(s));

    s = good();
    s.module_good = false;
    EXPECT_EQ(MODULE_ERROR, Rules::faults(s));

    s = good();
    s.operator_age_ms = 5000;
    EXPECT_EQ(0, Rules::faults(s));
    s.operator_age_ms = 5001;
    EXPECT_EQ(OPERATOR_LOST, Rules::faults(s));
    // the lost station is the one cause of these two
    s.operator_position = false;
    s.have_id = false;
    EXPECT_EQ(OPERATOR_LOST, Rules::faults(s));

    s = good();
    s.operator_position = false;
    EXPECT_EQ(NO_OPERATOR_POSITION, Rules::faults(s));

    s = good();
    s.have_id = false;
    EXPECT_EQ(NO_ID, Rules::faults(s));
}

// the first 5 s after the boot: no source had the time to send
TEST(RemoteIdRules, TheBootIsNoFault)
{
    Rules::State s {};
    s.started = true;
    s.module_good = true;
    for (const uint32_t age_ms : { 0U, 3000U, 5000U }) {
        s.module_age_ms = age_ms;
        s.operator_age_ms = age_ms;
        EXPECT_EQ(0, Rules::faults(s)) << age_ms;
    }
    s.module_age_ms = 5001;
    s.operator_age_ms = 5001;
    EXPECT_EQ(MODULE_LOST | OPERATOR_LOST, Rules::faults(s));
}

TEST(RemoteIdRules, TheArmedStateSelectsTwoFaults)
{
    // no position: only in flight. On the ground each boot has no position
    Rules::State s = good();
    s.vehicle_position = false;
    EXPECT_EQ(NO_VEHICLE_POSITION, Rules::faults(s));
    s.armed = false;
    EXPECT_EQ(0, Rules::faults(s));

    // the permanent ID: a hint for the setup, not for the flight
    s = good();
    s.permanent_id = true;
    EXPECT_EQ(0, Rules::faults(s));
    s.armed = false;
    EXPECT_EQ(PERMANENT_ID, Rules::faults(s));
}

TEST(RemoteIdRules, NotStartedHidesTheOtherFaults)
{
    Rules::State s {};
    s.module_age_ms = 60000;
    s.operator_age_ms = 60000;
    for (const bool armed : { false, true }) {
        s.armed = armed;
        EXPECT_EQ(NOT_STARTED, Rules::faults(s));
    }
}

// a vehicle with 10 Hz, as the scheduler calls the class
class Texts
{
public:
    Rules rules;
    uint32_t now_ms = 100000;

    // the first text in the next seconds, and the time to it in time_ms
    uint8_t next(const Rules::State &s, uint32_t limit_ms, uint32_t &time_ms)
    {
        const uint32_t start_ms = now_ms;
        while (now_ms - start_ms < limit_ms) {
            now_ms += 100;
            const uint8_t text = rules.next_text(now_ms, s);
            if (text != NO_TEXT) {
                time_ms = now_ms - start_ms;
                return text;
            }
        }
        time_ms = 0;
        return NO_TEXT;
    }
};

#define EXPECT_TEXT(texts, state, want, want_ms) \
    do { \
        uint32_t _time_ms; \
        EXPECT_EQ(want, texts.next(state, 60000, _time_ms)); \
        EXPECT_EQ(uint32_t(want_ms), _time_ms); \
    } while (0)

TEST(RemoteIdTexts, NoFaultGivesNoText)
{
    Texts t;
    EXPECT_TEXT(t, good(), NO_TEXT, 0);
}

TEST(RemoteIdTexts, OneFaultAndItsEnd)
{
    Texts t;
    Rules::State s = good();
    s.module_age_ms = 5001;
    EXPECT_TEXT(t, s, MODULE_LOST, 100);
    // the repeat comes after 30 s, and not each 5 s
    EXPECT_TEXT(t, s, MODULE_LOST, 30000);
    EXPECT_TEXT(t, s, MODULE_LOST, 30000);
    // the end has one text, 5 s after the last one
    EXPECT_TEXT(t, good(), ALL_GOOD, 5000);
    EXPECT_TEXT(t, good(), NO_TEXT, 0);
    // a new fault has its text at once
    EXPECT_TEXT(t, s, MODULE_LOST, 100);
}

// a fault that comes again does not wait for the repeat of 30 s
TEST(RemoteIdTexts, AFaultThatComesAgainIsNew)
{
    Texts t;
    Rules::State s = good();
    s.module_good = false;
    EXPECT_TEXT(t, s, MODULE_ERROR, 100);
    EXPECT_TEXT(t, good(), ALL_GOOD, 5000);
    EXPECT_TEXT(t, s, MODULE_ERROR, 5000);
}

// the text can come 1 s after the boot
TEST(RemoteIdTexts, TheFirstTextHasNoDelay)
{
    Texts t;
    t.now_ms = 900;
    Rules::State s = good();
    s.started = false;
    EXPECT_TEXT(t, s, NOT_STARTED, 100);
}

TEST(RemoteIdTexts, FaultsAtTheSameTimeComeOneByOne)
{
    Texts t;
    Rules::State s = good();
    s.module_age_ms = 5001;
    s.operator_age_ms = 5001;
    s.vehicle_position = false;
    for (uint8_t round = 0; round < 3; round++) {
        EXPECT_TEXT(t, s, MODULE_LOST, round == 0 ? 100 : 30000);
        EXPECT_TEXT(t, s, OPERATOR_LOST, 5000);
        EXPECT_TEXT(t, s, NO_VEHICLE_POSITION, 5000);
    }
    // one fault ends: there is no text for it, and the other ones wait for
    // their repeat
    s.module_age_ms = 0;
    EXPECT_TEXT(t, s, OPERATOR_LOST, 30000);
    // the fault comes again: it is new
    s.module_age_ms = 5001;
    EXPECT_TEXT(t, s, MODULE_LOST, 5000);
}

TEST(RemoteIdTexts, TheArmGivesEachFaultAgain)
{
    Texts t;
    Rules::State s = good();
    s.armed = false;
    s.operator_age_ms = 5001;
    EXPECT_TEXT(t, s, OPERATOR_LOST, 100);
    s.armed = true;
    EXPECT_TEXT(t, s, OPERATOR_LOST, 5000);
    EXPECT_TEXT(t, s, OPERATOR_LOST, 30000);
    // the disarm is no reason for a text
    s.armed = false;
    EXPECT_TEXT(t, s, OPERATOR_LOST, 30000);
}

// faults that change at each call: never more than one text in 5 s
TEST(RemoteIdTexts, NeverMoreThanOneTextIn5Seconds)
{
    Rules rules;
    uint32_t random = 12345;
    uint32_t last_ms = 0;
    uint32_t count = 0;
    // the time goes through its end (49 days)
    uint32_t now_ms = 0xFFFFFFFFU - 300000U;
    for (uint32_t i = 0; i < 20000; i++) {
        now_ms += 100;
        random = random * 1103515245U + 12345U;
        const uint32_t bits = random >> 16;
        Rules::State s = good();
        s.module_age_ms = (bits & 1U) ? 5001 : 0;
        s.module_good = (bits & 2U) != 0;
        s.operator_age_ms = (bits & 4U) ? 5001 : 0;
        s.operator_position = (bits & 8U) != 0;
        s.have_id = (bits & 16U) != 0;
        s.vehicle_position = (bits & 32U) != 0;
        s.armed = (bits & 64U) != 0;
        s.permanent_id = (bits & 128U) != 0;
        s.started = (bits & 0x700U) != 0;
        const uint8_t text = rules.next_text(now_ms, s);
        if (text == NO_TEXT) {
            continue;
        }
        if (text != ALL_GOOD) {
            // exactly one fault, and the vehicle has it now
            EXPECT_EQ(0, text & (text - 1));
            EXPECT_NE(0, text & Rules::faults(s));
        } else {
            EXPECT_EQ(0, Rules::faults(s));
        }
        if (count > 0) {
            EXPECT_GE(now_ms - last_ms, 5000U);
        }
        last_ms = now_ms;
        count++;
    }
    // positive control: 2000 s have space for 400 texts
    EXPECT_GT(count, 350U);
}

// ---- the arm after a restart in flight ----

TEST(RemoteIdRestart, OnlyARestartInFlightNeedsNoData)
{
    const Rules rules {};
    EXPECT_TRUE(rules.arm_needs_no_data(true));
    EXPECT_FALSE(rules.arm_needs_no_data(false));
}

TEST(RemoteIdRestart, TheLandingEndsIt)
{
    Rules rules;
    // the aircraft falls, disarmed. The vehicle does not know that it flies
    rules.update_flight(false, false);
    EXPECT_TRUE(rules.arm_needs_no_data(true));
    // the station arms. The land detector still has its state of the boot
    rules.update_flight(true, false);
    EXPECT_TRUE(rules.arm_needs_no_data(true));
    rules.update_flight(true, true);
    EXPECT_TRUE(rules.arm_needs_no_data(true));
    // a disarm in the air: each next arm must also operate. After the arm the
    // land detector starts with "landed", and this is not a landing
    for (uint8_t i = 0; i < 3; i++) {
        rules.update_flight(false, false);
        EXPECT_TRUE(rules.arm_needs_no_data(true));
        rules.update_flight(true, false);
        EXPECT_TRUE(rules.arm_needs_no_data(true));
        rules.update_flight(true, true);
        EXPECT_TRUE(rules.arm_needs_no_data(true));
    }
    // the landing
    rules.update_flight(true, false);
    EXPECT_FALSE(rules.arm_needs_no_data(true));
    // it stays so, also in the next flight
    rules.update_flight(false, false);
    rules.update_flight(true, true);
    EXPECT_FALSE(rules.arm_needs_no_data(true));
}

TEST(RemoteIdRestart, AFlightStateOfADisarmedVehicleSaysNothing)
{
    Rules rules;
    rules.update_flight(false, true);
    rules.update_flight(true, false);
    EXPECT_TRUE(rules.arm_needs_no_data(true));
}

AP_GTEST_MAIN()
