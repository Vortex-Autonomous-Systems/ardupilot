/*
  Vortex: the wait in BRAKE after a fence breach, and the return after it
  (owner ruling of 2026-12-24). The tables have each combination of the inputs.
  The numbers are here as values, and not as names of the header: a test must
  fail when somebody changes them.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_Fence/AC_Fence_BrakeWait.h>
#include <string>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

typedef AC_Fence_BrakeWait Wait;
typedef Wait::Flight Flight;
typedef Wait::Battery Battery;
typedef Wait::Step Step;
typedef Wait::Source Source;
typedef Wait::Action Action;

static const Flight flights[] = { Flight::OTHER, Flight::BRAKE, Flight::SMART_RTL, Flight::RTL, Flight::LAND };
static const Battery batteries[] = { Battery::GOOD, Battery::RETURN, Battery::LAND };
static const bool booleans[] = { false, true };

static Wait::Vehicle vehicle(Flight flight, bool fence_reason = true, bool flies = true, bool landing = false)
{
    Wait::Vehicle v;
    v.flight = flight;
    v.fence_reason = fence_reason;
    v.flies = flies;
    v.landing = landing;
    return v;
}

static const Wait::Vehicle brakes = vehicle(Flight::BRAKE);

// one letter for each step, for the tables
static char letter(Step step)
{
    switch (step) {
    case Step::NOTHING:
        return '-';
    case Step::WAIT_ENDED:
        return 'E';
    case Step::KEEP_MODE:
        return 'K';
    case Step::SAME_WAY:
        return 'S';
    case Step::STRAIGHT:
        return 'R';
    case Step::LAND:
        return 'L';
    }
    return '?';
}

// The expected steps of one mode. In each text: the battery is good, a low
// level came, the battery failsafe demanded a landing
struct Row {
    Flight flight;
    const char *other_reason;
    const char *other_reason_landing;
    const char *fence_reason;
    const char *fence_reason_landing;
    const char *on_ground;              // disarmed or landed, with each reason
    const char *on_ground_landing;
};

static const char *expected(const Row &row, const Wait::Vehicle &v)
{
    if (!v.flies) {
        return v.landing ? row.on_ground_landing : row.on_ground;
    }
    if (v.fence_reason) {
        return v.landing ? row.fence_reason_landing : row.fence_reason;
    }
    return v.landing ? row.other_reason_landing : row.other_reason;
}

// call function(v, battery) for each input, and compare the step with the table
template <typename Function>
static void check_table(const Row (&rows)[5], Function function)
{
    unsigned count = 0;
    for (uint8_t i = 0; i < 5; i++) {
        ASSERT_TRUE(rows[i].flight == flights[i]);
        for (const bool reason : booleans) {
            for (const bool flies : booleans) {
                for (const bool landing : booleans) {
                    for (uint8_t b = 0; b < 3; b++) {
                        const Wait::Vehicle v = vehicle(flights[i], reason, flies, landing);
                        EXPECT_EQ(expected(rows[i], v)[b], letter(function(v, batteries[b])))
                            << "mode " << unsigned(i) << " fence reason " << reason << " flies " << flies
                            << " landing " << landing << " battery " << unsigned(b);
                        count++;
                    }
                }
            }
        }
    }
    EXPECT_EQ(120U, count);
}

TEST(FenceBrakeWait, TheParameterHasLimits)
{
    EXPECT_EQ(0U, Wait::limit_wait_s(0));
    EXPECT_EQ(10U, Wait::limit_wait_s(1));
    EXPECT_EQ(10U, Wait::limit_wait_s(9));
    EXPECT_EQ(10U, Wait::limit_wait_s(10));
    EXPECT_EQ(11U, Wait::limit_wait_s(11));
    EXPECT_EQ(300U, Wait::limit_wait_s(300));
    EXPECT_EQ(900U, Wait::limit_wait_s(900));
    EXPECT_EQ(900U, Wait::limit_wait_s(901));
    EXPECT_EQ(900U, Wait::limit_wait_s(INT16_MAX));
    // an error of the operator does not switch the return off
    EXPECT_EQ(300U, Wait::limit_wait_s(-1));
    EXPECT_EQ(300U, Wait::limit_wait_s(INT16_MIN));
    // 5 minutes is the ruling of the owner
    EXPECT_EQ(300, int(Wait::WAIT_S_DEFAULT));
}

TEST(FenceBrakeWait, TheReturnComesAtTheEndOfTheWait)
{
    // the second start is 100 s before the wrap of the time
    for (const uint32_t start_ms : { uint32_t(5000), uint32_t(UINT32_MAX - 100000U) }) {
        SCOPED_TRACE(start_ms);
        Wait w;
        EXPECT_TRUE(w.start(start_ms, 300));
        EXPECT_EQ('-', letter(w.update(start_ms, brakes, Battery::GOOD, 300)));
        EXPECT_EQ('-', letter(w.update(start_ms + 150000U, brakes, Battery::GOOD, 300)));
        EXPECT_EQ('-', letter(w.update(start_ms + 299999U, brakes, Battery::GOOD, 300)));
        EXPECT_EQ('S', letter(w.update(start_ms + 300000U, brakes, Battery::GOOD, 300)));
        // one time only
        EXPECT_EQ('-', letter(w.update(start_ms + 300040U, brakes, Battery::GOOD, 300)));
        EXPECT_EQ('-', letter(w.update(start_ms + 700000U, brakes, Battery::GOOD, 300)));
        // a new breach starts a new wait
        EXPECT_TRUE(w.start(start_ms + 700000U, 300));
        EXPECT_EQ('-', letter(w.update(start_ms + 999999U, brakes, Battery::GOOD, 300)));
        EXPECT_EQ('S', letter(w.update(start_ms + 1000000U, brakes, Battery::GOOD, 300)));
    }
}

TEST(FenceBrakeWait, ANewBreachInTheWaitDoesNotStartTheTimeAgain)
{
    Wait w;
    EXPECT_TRUE(w.start(1000, 20));
    EXPECT_FALSE(w.start(15000, 20));
    EXPECT_EQ('-', letter(w.breach(brakes, Battery::GOOD, 20)));
    EXPECT_EQ('-', letter(w.update(20999, brakes, Battery::GOOD, 20)));
    EXPECT_EQ('S', letter(w.update(21000, brakes, Battery::GOOD, 20)));
}

TEST(FenceBrakeWait, NoStartNoReturn)
{
    // a person selected BRAKE, or the 100 m rule or a different fence action came
    Wait w;
    EXPECT_EQ('-', letter(w.update(1000000, brakes, Battery::GOOD, 300)));
    EXPECT_EQ('-', letter(w.update(1000000, brakes, Battery::RETURN, 300)));
    EXPECT_EQ(0U, w.seconds_left(1000000, 300));
    EXPECT_EQ(0U, w.reminder(1000000, 300));
}

TEST(FenceBrakeWait, TheValueZeroSwitchesTheRuleOff)
{
    Wait w;
    EXPECT_FALSE(w.start(1000, 0));
    EXPECT_EQ('-', letter(w.update(10000000, brakes, Battery::GOOD, 0)));
    EXPECT_EQ(0U, w.reminder(1000, 0));
    EXPECT_EQ(0U, w.seconds_left(1000, 0));
    // the upstream action comes, also with a low battery
    static const Row rows[5] = {
        { Flight::OTHER,     "---", "---", "---", "---", "---", "---" },
        { Flight::BRAKE,     "---", "---", "---", "---", "---", "---" },
        { Flight::SMART_RTL, "---", "---", "---", "---", "---", "---" },
        { Flight::RTL,       "---", "---", "---", "---", "---", "---" },
        { Flight::LAND,      "---", "---", "---", "---", "---", "---" },
    };
    check_table(rows, [](const Wait::Vehicle &v, Battery battery) {
        return Wait().breach(v, battery, 0);
    });
    check_table(rows, [](const Wait::Vehicle &v, Battery battery) {
        return Wait().update(1000, v, battery, 0);
    });
}

TEST(FenceBrakeWait, ANewBreach)
{
    // "-": the fence action comes. It is the first stop, also in a return that
    // a person, the companion or a lost link started
    static const Row rows[5] = {
        { Flight::OTHER,     "-RL", "-LL", "-RL", "-LL", "-RL", "-LL" },
        { Flight::BRAKE,     "-RL", "-LL", "-RL", "-LL", "-RL", "-LL" },
        { Flight::SMART_RTL, "-RL", "-LL", "KKK", "KKK", "-RL", "-LL" },
        { Flight::RTL,       "-KK", "-LL", "KKK", "KKK", "-KK", "-LL" },
        { Flight::LAND,      "-RL", "-LL", "KKK", "KKK", "-RL", "-LL" },
    };
    check_table(rows, [](const Wait::Vehicle &v, Battery battery) {
        return Wait().breach(v, battery, 300);
    });
}

TEST(FenceBrakeWait, TheWaitInEachState)
{
    static const Row before_end[5] = {
        { Flight::OTHER,     "---", "---", "---", "---", "---", "---" },
        // a person selects BRAKE again: no return comes, and a text says it
        { Flight::BRAKE,     "EEE", "EEE", "-RL", "-LL", "---", "---" },
        { Flight::SMART_RTL, "---", "---", "---", "---", "---", "---" },
        { Flight::RTL,       "---", "---", "---", "---", "---", "---" },
        { Flight::LAND,      "---", "---", "---", "---", "---", "---" },
    };
    static const Row at_end[5] = {
        { Flight::OTHER,     "---", "---", "---", "---", "---", "---" },
        { Flight::BRAKE,     "EEE", "EEE", "SRL", "SLL", "---", "---" },
        { Flight::SMART_RTL, "---", "---", "---", "---", "---", "---" },
        { Flight::RTL,       "---", "---", "---", "---", "---", "---" },
        { Flight::LAND,      "---", "---", "---", "---", "---", "---" },
    };
    for (const bool end : booleans) {
        SCOPED_TRACE(end);
        check_table(end ? at_end : before_end, [end](const Wait::Vehicle &v, Battery battery) -> Step {
            Wait w;
            EXPECT_TRUE(w.start(1000, 20));
            const Step step = w.update(end ? 21000 : 20999, v, battery, 20);
            // the wait goes on only if the vehicle waits with a good battery
            const bool goes_on = !end && battery == Battery::GOOD && v.flight == Flight::BRAKE && v.fence_reason && v.flies;
            EXPECT_EQ(goes_on ? 'S' : '-', letter(w.update(30000, brakes, Battery::GOOD, 20)));
            return step;
        });
    }
}

TEST(FenceBrakeWait, ALowBatteryOnTheWayBack)
{
    // SmartRTL can be long: the straight line. RTL and LAND continue
    static const Row rows[5] = {
        { Flight::OTHER,     "---", "---", "---", "---", "---", "---" },
        { Flight::BRAKE,     "---", "---", "---", "---", "---", "---" },
        { Flight::SMART_RTL, "---", "---", "-RL", "---", "---", "---" },
        { Flight::RTL,       "---", "---", "---", "---", "---", "---" },
        { Flight::LAND,      "---", "---", "---", "---", "---", "---" },
    };
    check_table(rows, [](const Wait::Vehicle &v, Battery battery) {
        return Wait().update(1000, v, battery, 300);
    });
}

TEST(FenceBrakeWait, ALostLinkDoesNotChangeTheWaitOrTheReturn)
{
    static const Source sources[] = { Source::OTHER, Source::LINK, Source::BATTERY };
    static const Action actions[] = { Action::OTHER, Action::RETURN, Action::BRAKE };
    // the three texts are the sources, the letters are the actions
    static const char *const held[] = { "---", "-HH", "--H" };
    unsigned count = 0;
    for (const bool waiting : booleans) {
        for (const uint16_t wait_s : { uint16_t(0), uint16_t(300) }) {
            for (const Flight flight : flights) {
                for (const bool reason : booleans) {
                    for (const bool flies : booleans) {
                        Wait w;
                        if (waiting) {
                            EXPECT_TRUE(w.start(1000, 300));
                        }
                        const bool waits = waiting && flight == Flight::BRAKE;
                        const bool returns = flight == Flight::SMART_RTL || flight == Flight::RTL || flight == Flight::LAND;
                        const bool active = wait_s == 300 && reason && flies && (waits || returns);
                        for (uint8_t s = 0; s < 3; s++) {
                            for (uint8_t a = 0; a < 3; a++) {
                                const bool want = active && held[s][a] == 'H';
                                EXPECT_EQ(want, w.holds(vehicle(flight, reason, flies), wait_s, sources[s], actions[a]))
                                    << "waiting " << waiting << " wait " << wait_s << " mode " << unsigned(flight)
                                    << " fence reason " << reason << " flies " << flies
                                    << " source " << unsigned(s) << " action " << unsigned(a);
                                count++;
                            }
                        }
                    }
                }
            }
        }
    }
    EXPECT_EQ(720U, count);
}

// the reminders of one wait, as a text "<time in ms>:<value> "
static std::string reminders(uint16_t wait_s)
{
    Wait w;
    // the time goes over its end in the wait
    const uint32_t start_ms = UINT32_MAX - 4000U;
    EXPECT_TRUE(w.start(start_ms, wait_s));
    std::string ret;
    for (uint32_t t = 0; t <= wait_s * 1000U + 20000U; t += 40) {
        const Step step = w.update(start_ms + t, brakes, Battery::GOOD, wait_s);
        EXPECT_EQ(t == wait_s * 1000U ? 'S' : '-', letter(step)) << t;
        const uint16_t value = w.reminder(start_ms + t, wait_s);
        if (value != 0) {
            ret += std::to_string(t) + ":" + std::to_string(value) + " ";
        }
    }
    return ret;
}

TEST(FenceBrakeWait, TheReminders)
{
    EXPECT_EQ("240000:60 290000:10 ", reminders(300));
    EXPECT_EQ("840000:60 890000:10 ", reminders(900));
    // the text at the start of the wait has the time: no reminder at the same time
    EXPECT_EQ("50000:10 ", reminders(60));
    EXPECT_EQ("1000:60 51000:10 ", reminders(61));
    EXPECT_EQ("10000:10 ", reminders(20));
    EXPECT_EQ("", reminders(10));
}

TEST(FenceBrakeWait, ANewWaitHasItsReminders)
{
    Wait w;
    EXPECT_TRUE(w.start(0, 20));
    EXPECT_EQ(10U, w.reminder(15000, 20));
    EXPECT_EQ(0U, w.reminder(15040, 20));
    EXPECT_EQ('E', letter(w.update(16000, vehicle(Flight::BRAKE, false), Battery::GOOD, 20)));
    EXPECT_EQ(0U, w.reminder(16000, 20));
    EXPECT_TRUE(w.start(100000, 20));
    EXPECT_EQ(10U, w.reminder(111000, 20));
}

TEST(FenceBrakeWait, TheTimeThatIsLeft)
{
    Wait w;
    EXPECT_EQ(0U, w.seconds_left(0, 300));
    EXPECT_TRUE(w.start(1000, 300));
    EXPECT_EQ(300U, w.seconds_left(1000, 300));
    EXPECT_EQ(300U, w.seconds_left(1001, 300));
    EXPECT_EQ(299U, w.seconds_left(2000, 300));
    EXPECT_EQ(1U, w.seconds_left(300999, 300));
    EXPECT_EQ(0U, w.seconds_left(301000, 300));
    EXPECT_EQ(0U, w.seconds_left(500000, 300));
}

TEST(FenceBrakeWait, AChangeOfTheParameterInTheWait)
{
    // the present value counts, from the same start
    Wait w;
    EXPECT_TRUE(w.start(0, 300));
    EXPECT_EQ('-', letter(w.update(100000, brakes, Battery::GOOD, 300)));
    EXPECT_EQ('-', letter(w.update(100000, brakes, Battery::GOOD, 101)));
    EXPECT_EQ('S', letter(w.update(101000, brakes, Battery::GOOD, 101)));

    // the value 0 ends the wait. A later value does not start it again
    EXPECT_TRUE(w.start(0, 300));
    EXPECT_EQ('E', letter(w.update(1000, brakes, Battery::GOOD, 0)));
    EXPECT_EQ('-', letter(w.update(400000, brakes, Battery::GOOD, 300)));
}

AP_GTEST_MAIN()
