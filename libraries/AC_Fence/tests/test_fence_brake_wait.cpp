/*
  Vortex: the wait in BRAKE after a fence breach, and the return after it
  (owner ruling of 2026-12-24). The tables have each combination of the inputs.
  The numbers are here as values, and not as names of the header: a test must
  fail when somebody changes them.
 */
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AC_Fence/AC_Fence_BrakeWait.h>
#include <AP_Vehicle/ModeReason.h>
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
    v.selected = false;
    v.flies = flies;
    v.landing = landing;
    return v;
}

// the vehicle in flight, as Copter::fence_wait_vehicle() makes it from the mode reason
static Wait::Vehicle in_flight(Flight flight, ModeReason reason)
{
    Wait::Vehicle v = vehicle(flight, reason == ModeReason::FENCE_BREACHED);
    v.selected = mode_reason_is_selected(reason);
    return v;
}

static const Wait::Vehicle brakes = vehicle(Flight::BRAKE);
static const Wait::Vehicle battery_return = in_flight(Flight::RTL, ModeReason::BATTERY_FAILSAFE);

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
    // a value that is not set does not switch the return off. 5 minutes is the
    // ruling of the owner
    EXPECT_EQ(300U, Wait::limit_wait_s(-1));
    EXPECT_EQ(300U, Wait::limit_wait_s(INT16_MIN));
    // the default is "not set": the setup of the model has the value
    EXPECT_EQ(-1, int(Wait::PARAMETER_DEFAULT));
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
    EXPECT_EQ('-', letter(w.breach(brakes, Battery::GOOD, 20, true)));
    EXPECT_EQ('-', letter(w.update(20999, brakes, Battery::GOOD, 20)));
    EXPECT_EQ('S', letter(w.update(21000, brakes, Battery::GOOD, 20)));
}

// A breach that waited for the end of the manual recovery. In this time a
// failsafe can select a return or a landing: it continues, with each fence action
TEST(FenceBrakeWait, AKeptBreachDoesNotStopTheReturnOfAFailsafe)
{
    for (const Flight flight : flights) {
        const bool to_ground = flight == Flight::SMART_RTL || flight == Flight::RTL || flight == Flight::LAND;
        for (const uint16_t wait_s : { uint16_t(0), uint16_t(300) }) {
            for (const bool brake_action : booleans) {
                SCOPED_TRACE(testing::Message() << "mode " << unsigned(flight) << " wait " << wait_s
                             << " brake " << brake_action);
                for (const ModeReason reason : { ModeReason::RADIO_FAILSAFE, ModeReason::GCS_FAILSAFE,
                                                 ModeReason::EKF_FAILSAFE }) {
                    Wait::Vehicle v = in_flight(flight, reason);
                    EXPECT_EQ(to_ground ? 'K' : '-', letter(Wait().breach(v, Battery::GOOD, wait_s, brake_action, true)));
                    // control: a breach with no manual recovery has the fence action
                    EXPECT_EQ('-', letter(Wait().breach(v, Battery::GOOD, wait_s, brake_action)));
                    v.flies = false;
                    EXPECT_EQ('-', letter(Wait().breach(v, Battery::GOOD, wait_s, brake_action, true)));
                }
                // a person or the companion selected the mode: the fence action comes
                for (const ModeReason reason : { ModeReason::RC_COMMAND, ModeReason::GCS_COMMAND,
                                                 ModeReason::DDS_COMMAND }) {
                    EXPECT_EQ('-', letter(Wait().breach(in_flight(flight, reason), Battery::GOOD, wait_s, brake_action, true)));
                }
            }
        }
    }
    // a low battery keeps its rule: the straight return, or the landing
    const Wait::Vehicle smart_rtl = in_flight(Flight::SMART_RTL, ModeReason::BATTERY_FAILSAFE);
    EXPECT_EQ('R', letter(Wait().breach(smart_rtl, Battery::RETURN, 300, true, true)));
    EXPECT_EQ('L', letter(Wait().breach(smart_rtl, Battery::LAND, 300, true, true)));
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
    // no wait and no return of this rule
    static const Row rows[5] = {
        { Flight::OTHER,     "---", "---", "---", "---", "---", "---" },
        { Flight::BRAKE,     "---", "---", "---", "---", "---", "---" },
        { Flight::SMART_RTL, "---", "---", "---", "---", "---", "---" },
        { Flight::RTL,       "---", "---", "---", "---", "---", "---" },
        { Flight::LAND,      "---", "---", "---", "---", "---", "---" },
    };
    check_table(rows, [](const Wait::Vehicle &v, Battery battery) {
        return Wait().update(1000, v, battery, 0);
    });
    // a different FENCE_ACTION: its action comes, also with a low battery
    check_table(rows, [](const Wait::Vehicle &v, Battery battery) {
        return Wait().breach(v, battery, 0, false);
    });
}

TEST(FenceBrakeWait, Active)
{
    Wait w;
    EXPECT_FALSE(w.active(brakes, 20));
    EXPECT_TRUE(w.start(1000, 20));
    EXPECT_TRUE(w.active(brakes, 20));
    EXPECT_FALSE(w.active(brakes, 0));
    EXPECT_FALSE(w.active(vehicle(Flight::OTHER), 20));
    EXPECT_FALSE(w.active(vehicle(Flight::BRAKE, false), 20));

    // A lost position stops the wait with no text. Then BRAKE comes again, and the wait has its full time
    EXPECT_EQ('-', letter(w.update(15000, in_flight(Flight::OTHER, ModeReason::EKF_FAILSAFE), Battery::GOOD, 20)));
    EXPECT_FALSE(w.active(brakes, 20));
    EXPECT_TRUE(w.start(100000, 20));
    EXPECT_EQ('-', letter(w.update(119999, brakes, Battery::GOOD, 20)));
    EXPECT_EQ('S', letter(w.update(120000, brakes, Battery::GOOD, 20)));

    // with a low battery the straight return comes at once
    Wait w2;
    EXPECT_TRUE(w2.start(1000, 20));
    EXPECT_EQ('R', letter(w2.update(1040, brakes, Battery::RETURN, 20)));
}

TEST(FenceBrakeWait, TheReturnAfterTheWait)
{
    const Wait::Vehicle smart = vehicle(Flight::SMART_RTL);
    const Wait::Vehicle rtl = vehicle(Flight::RTL);
    const Wait::Vehicle alt_hold = in_flight(Flight::OTHER, ModeReason::EKF_FAILSAFE);
    for (const Battery battery : { Battery::GOOD, Battery::RETURN }) {
        const char step = battery == Battery::GOOD ? 'S' : 'R';
        Wait w;
        EXPECT_FALSE(w.returns_after_wait(smart, 20));
        EXPECT_TRUE(w.start(1000, 20));
        EXPECT_FALSE(w.returns_after_wait(brakes, 20));
        EXPECT_EQ(step, letter(w.update(21000, brakes, battery, 20)));
        // two times
        for (uint32_t t = 30000; t < 50000; t += 10000) {
            EXPECT_EQ('-', letter(w.update(t, rtl, battery, 20)));
            EXPECT_TRUE(w.returns_after_wait(rtl, 20));
            EXPECT_TRUE(w.returns_after_wait(smart, 20));
            EXPECT_TRUE(w.returns_after_wait(vehicle(Flight::RTL, true, true, true), 20));
            EXPECT_FALSE(w.returns_after_wait(vehicle(Flight::LAND), 20));
            EXPECT_FALSE(w.returns_after_wait(vehicle(Flight::RTL, false), 20));
            EXPECT_FALSE(w.returns_after_wait(vehicle(Flight::RTL, true, false), 20));
            EXPECT_FALSE(w.returns_after_wait(rtl, 0));
            // the position is lost. Then the return starts again, with no wait and to home
            EXPECT_EQ('-', letter(w.update(t + 1000, alt_hold, battery, 20)));
            EXPECT_FALSE(w.returns_after_wait(rtl, 20));
            EXPECT_EQ(step, letter(w.start_return(alt_hold, battery)));
            EXPECT_TRUE(w.returns_home(rtl));
        }
        // the critical battery
        EXPECT_EQ('L', letter(w.start_return(alt_hold, Battery::LAND)));
        // a person ends it, and a later return of the fence has no wait before it
        EXPECT_EQ('-', letter(w.update(60000, in_flight(Flight::OTHER, ModeReason::RC_COMMAND), battery, 20)));
        EXPECT_EQ('-', letter(w.update(61000, rtl, battery, 20)));
        EXPECT_FALSE(w.returns_after_wait(rtl, 20));
    }
    // a low battery at the breach: RTL with no wait
    Wait w;
    EXPECT_EQ('R', letter(w.breach(vehicle(Flight::OTHER, false), Battery::RETURN, 20, true)));
    EXPECT_EQ('-', letter(w.update(2000, rtl, Battery::RETURN, 20)));
    EXPECT_FALSE(w.returns_after_wait(rtl, 20));
}

TEST(FenceBrakeWait, ALowBatteryWithTheValueZero)
{
    // Nobody ends a BRAKE that has no wait. So a low battery has the same rule as with a wait: RTL and LAND continue, and
    // each other mode returns. With a good battery BRAKE comes
    static const Row rows[5] = {
        { Flight::OTHER,     "-RL", "-LL", "-RL", "-LL", "-RL", "-LL" },
        { Flight::BRAKE,     "-RL", "-LL", "-RL", "-LL", "-RL", "-LL" },
        { Flight::SMART_RTL, "-RL", "-LL", "-RL", "-LL", "-RL", "-LL" },
        { Flight::RTL,       "-KK", "-LL", "-KK", "-LL", "-KK", "-LL" },
        { Flight::LAND,      "-RL", "-LL", "-RL", "-LL", "-RL", "-LL" },
    };
    check_table(rows, [](const Wait::Vehicle &v, Battery battery) {
        return Wait().breach(v, battery, 0, true);
    });

    // some fences on the way home: the RTL continues at each one
    Wait w;
    EXPECT_FALSE(w.start(1000, 0));
    Wait::Vehicle v = battery_return;
    for (uint32_t t = 2000; t < 60000; t += 40) {
        EXPECT_EQ('-', letter(w.update(t, v, Battery::RETURN, 0)));
        if (t % 10000 == 0) {
            const Step step = w.breach(v, Battery::RETURN, 0, true);
            EXPECT_EQ('K', letter(step));
            EXPECT_EQ(2, w.due_breaches(t, v, step, true, true, 2, 2));
            v.fence_reason = true;
        }
    }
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
        return Wait().breach(v, battery, 300, true);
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

/*
  The target of an RTL (CR-0026). After a stop at the fence, each RTL of the
  autopilot goes to home. Each other RTL has the rule of ArduPilot, which can
  select a rally point.
 */
static const Wait::Vehicle battery_rtl = in_flight(Flight::RTL, ModeReason::BATTERY_FAILSAFE);
static const Wait::Vehicle fence_rtl = in_flight(Flight::RTL, ModeReason::FENCE_BREACHED);

TEST(FenceStopHome, EachState)
{
    unsigned count = 0;
    unsigned home_count = 0;
    for (const bool stop : booleans) {
        // a stop with no wait (FENCE_BRK_WAIT 0) is a stop too
        for (const uint16_t wait_s : { uint16_t(0), uint16_t(300) }) {
            for (const Flight flight : flights) {
                for (const bool fence_reason : booleans) {
                    for (const bool selected : booleans) {
                        for (const bool flies : booleans) {
                            for (const bool landing : booleans) {
                                for (const Battery battery : batteries) {
                                    Wait w;
                                    if (stop) {
                                        EXPECT_EQ(wait_s != 0, w.start(1000, wait_s));
                                    }
                                    Wait::Vehicle v = vehicle(flight, fence_reason, flies, landing);
                                    v.selected = selected;
                                    SCOPED_TRACE(testing::Message() << "stop " << stop << " wait " << wait_s
                                                 << " mode " << unsigned(flight) << " fence reason " << fence_reason
                                                 << " selected " << selected << " flies " << flies
                                                 << " landing " << landing << " battery " << unsigned(battery));
                                    const bool home = stop && flies && !selected;
                                    // RTL can start before the next update
                                    EXPECT_EQ(home, w.returns_home(v));
                                    // the state goes on, or it is at its end for each later RTL
                                    w.update(2000, v, battery, wait_s);
                                    EXPECT_EQ(home, w.returns_home(v));
                                    EXPECT_EQ(home, w.returns_home(battery_rtl));
                                    EXPECT_EQ(home, w.returns_home(fence_rtl));
                                    count++;
                                    home_count += home;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    EXPECT_EQ(960U, count);
    EXPECT_EQ(120U, home_count);
}

TEST(FenceStopHome, NoSmartRTLAtTheEndOfTheWait)
{
    Wait w;
    EXPECT_FALSE(w.returns_home(battery_rtl));
    EXPECT_TRUE(w.start(1000, 20));
    EXPECT_EQ('S', letter(w.update(21000, brakes, Battery::GOOD, 20)));
    EXPECT_TRUE(w.returns_home(fence_rtl));
}

TEST(FenceStopHome, ALowBatteryInTheWait)
{
    // BATT_FS_LOW_ACT 0, or a monitor with no data: the rule of the wait starts RTL
    Wait w;
    EXPECT_TRUE(w.start(1000, 300));
    EXPECT_EQ('R', letter(w.update(2000, brakes, Battery::RETURN, 300)));
    EXPECT_TRUE(w.returns_home(fence_rtl));

    // BATT_FS_LOW_ACT 2: the battery failsafe starts RTL, with its own reason
    Wait w2;
    EXPECT_TRUE(w2.start(1000, 300));
    EXPECT_FALSE(w2.holds(brakes, 300, Source::BATTERY, Action::RETURN));
    EXPECT_TRUE(w2.returns_home(battery_rtl));
    EXPECT_EQ('-', letter(w2.update(2000, battery_rtl, Battery::RETURN, 300)));
    EXPECT_TRUE(w2.returns_home(battery_rtl));
    // the fence of the way home changes only the reason
    EXPECT_EQ('K', letter(w2.breach(battery_rtl, Battery::RETURN, 300, true)));
    EXPECT_TRUE(w2.returns_home(fence_rtl));
}

TEST(FenceStopHome, ALowBatteryInTheSmartRTLAfterTheWait)
{
    const Wait::Vehicle smart_rtl = in_flight(Flight::SMART_RTL, ModeReason::FENCE_BREACHED);
    for (const bool battery_action : booleans) {
        SCOPED_TRACE(battery_action);
        Wait w;
        EXPECT_TRUE(w.start(1000, 20));
        EXPECT_EQ('S', letter(w.update(21000, brakes, Battery::GOOD, 20)));
        for (uint32_t t = 21040; t < 60000; t += 40) {
            EXPECT_EQ('-', letter(w.update(t, smart_rtl, Battery::GOOD, 20)));
        }
        if (battery_action) {
            // BATT_FS_LOW_ACT 2: the battery failsafe comes first
            EXPECT_FALSE(w.holds(smart_rtl, 20, Source::BATTERY, Action::RETURN));
            EXPECT_TRUE(w.returns_home(battery_rtl));
            EXPECT_EQ('-', letter(w.update(60000, battery_rtl, Battery::RETURN, 20)));
            EXPECT_TRUE(w.returns_home(battery_rtl));
        } else {
            EXPECT_EQ('R', letter(w.update(60000, smart_rtl, Battery::RETURN, 20)));
            EXPECT_TRUE(w.returns_home(fence_rtl));
        }
    }
}

TEST(FenceStopHome, AModeOfTheAutopilotDoesNotEndTheState)
{
    // each reason between the stop and the RTL of the battery failsafe. An
    // example is the EKF failsafe: LAND or ALT_HOLD, then the position is back
    for (uint16_t number = 0; number <= UINT8_MAX; number++) {
        const ModeReason reason = ModeReason(number);
        const bool ends = reason == ModeReason::RC_COMMAND || reason == ModeReason::AUX_FUNCTION ||
                          reason == ModeReason::TOY_MODE || reason == ModeReason::THROTTLE_LAND_ESCAPE ||
                          reason == ModeReason::GCS_COMMAND || reason == ModeReason::FRSKY_COMMAND ||
                          reason == ModeReason::DDS_COMMAND || reason == ModeReason::COMPANION_COMMAND;
        for (const Flight flight : flights) {
            Wait w;
            EXPECT_TRUE(w.start(1000, 300));
            w.update(2000, in_flight(flight, reason), Battery::GOOD, 300);
            w.update(90000, in_flight(flight, reason), Battery::GOOD, 300);
            EXPECT_EQ(!ends, w.returns_home(battery_rtl)) << "reason " << number << " mode " << unsigned(flight);
        }
    }
}

TEST(FenceStopHome, AnRTLOfAPersonOrOfTheCompanion)
{
    for (const ModeReason reason : { ModeReason::RC_COMMAND, ModeReason::GCS_COMMAND, ModeReason::COMPANION_COMMAND,
                                     ModeReason::DDS_COMMAND }) {
        const Wait::Vehicle v = in_flight(Flight::RTL, reason);
        Wait w;
        EXPECT_TRUE(w.start(1000, 300));
        // in the wait: with no update between the selection and the start of RTL
        EXPECT_FALSE(w.returns_home(v));
        EXPECT_EQ('-', letter(w.update(2000, v, Battery::GOOD, 300)));
        EXPECT_FALSE(w.returns_home(battery_rtl));
        // a new stop starts a new state
        EXPECT_TRUE(w.start(3000, 300));
        EXPECT_TRUE(w.returns_home(battery_rtl));
    }
}

TEST(FenceStopHome, NoStop)
{
    // a low battery RTL that goes through the fence: the target does not change
    Wait w;
    EXPECT_FALSE(w.returns_home(battery_rtl));
    EXPECT_EQ('-', letter(w.update(1000, battery_rtl, Battery::RETURN, 300)));
    EXPECT_EQ('K', letter(w.breach(battery_rtl, Battery::RETURN, 300, true)));
    EXPECT_FALSE(w.returns_home(fence_rtl));
    EXPECT_EQ('-', letter(w.update(2000, fence_rtl, Battery::RETURN, 300)));
    EXPECT_FALSE(w.returns_home(fence_rtl));

    // a breach with a battery that is low before: RTL at once, and no stop
    Wait w2;
    EXPECT_EQ('R', letter(w2.breach(vehicle(Flight::OTHER, false), Battery::RETURN, 300, true)));
    EXPECT_FALSE(w2.returns_home(fence_rtl));
}

TEST(FenceStopHome, TheNextFlight)
{
    // the landing or the disarm ends the state, with the reason of the fence
    Wait w;
    EXPECT_TRUE(w.start(1000, 20));
    EXPECT_EQ('S', letter(w.update(21000, brakes, Battery::GOOD, 20)));
    EXPECT_TRUE(w.returns_home(fence_rtl));
    w.update(90000, vehicle(Flight::RTL, true, false, true), Battery::GOOD, 20);
    EXPECT_FALSE(w.returns_home(fence_rtl));
    EXPECT_FALSE(w.returns_home(battery_rtl));
}

/*
  A late breach: the fence action needs a position, and the position is not
  good. The bits of the breaches are the values of AC_FENCE_TYPE.
 */
static const uint8_t ALTITUDE = 1;
static const uint8_t POLYGON = 4;
static const Step steps[] = { Step::NOTHING, Step::WAIT_ENDED, Step::KEEP_MODE, Step::SAME_WAY, Step::STRAIGHT, Step::LAND };

// in ALT_HOLD, with a mode reason that is not the fence
static const Wait::Vehicle hovers = vehicle(Flight::OTHER, false);

TEST(FenceLateBreach, EachState)
{
    unsigned waits = 0;
    for (const Flight flight : flights) {
        for (const bool flies : booleans) {
            for (const Step step : steps) {
                for (const bool brake : booleans) {
                    for (const bool position_ok : booleans) {
                        const Wait::Vehicle v = vehicle(flight, false, flies);
                        // BRAKE or RTL, and the position is not good. BRAKE in BRAKE needs no position
                        const bool late = flies && !position_ok &&
                                          (letter(step) == 'R' || (letter(step) == '-' && brake && flight != Flight::BRAKE));
                        Wait w;
                        EXPECT_EQ(late ? 0 : POLYGON, w.due_breaches(5000, v, step, brake, position_ok, POLYGON, POLYGON))
                            << "mode " << unsigned(flight) << " flies " << flies << " step " << letter(step)
                            << " brake " << brake << " position " << position_ok;
                        // the action comes one time: at once, or after 2 s
                        EXPECT_EQ(0, w.due_breaches(6999, v, step, brake, position_ok, 0, POLYGON));
                        EXPECT_EQ(late ? POLYGON : 0, w.due_breaches(7000, v, step, brake, position_ok, 0, POLYGON));
                        EXPECT_EQ(0, w.due_breaches(7040, v, step, brake, position_ok, 0, POLYGON));
                        waits += late;
                    }
                }
            }
        }
    }
    // STRAIGHT: 5 modes with and without BRAKE. NOTHING: 4 modes with BRAKE
    EXPECT_EQ(14U, waits);
}

TEST(FenceLateBreach, ThePositionComesBack)
{
    Wait w;
    EXPECT_EQ(0, w.due_breaches(5000, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(0, w.due_breaches(6200, hovers, Step::NOTHING, true, false, 0, POLYGON));
    EXPECT_EQ(POLYGON, w.due_breaches(6240, hovers, Step::NOTHING, true, true, 0, POLYGON));
    EXPECT_EQ(0, w.due_breaches(6280, hovers, Step::NOTHING, true, true, 0, POLYGON));
}

TEST(FenceLateBreach, TheTimeCanWrap)
{
    Wait w;
    EXPECT_EQ(0, w.due_breaches(UINT32_MAX - 999, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(0, w.due_breaches(999, hovers, Step::NOTHING, true, false, 0, POLYGON));
    EXPECT_EQ(POLYGON, w.due_breaches(1000, hovers, Step::NOTHING, true, false, 0, POLYGON));
}

TEST(FenceLateBreach, TheBreachEnds)
{
    Wait w;
    EXPECT_EQ(0, w.due_breaches(5000, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(0, w.due_breaches(5040, hovers, Step::NOTHING, true, false, 0, 0));
    // the same breach bit again, but not as a new breach
    EXPECT_EQ(0, w.due_breaches(5080, hovers, Step::NOTHING, true, true, 0, POLYGON));
    EXPECT_EQ(0, w.due_breaches(9000, hovers, Step::NOTHING, true, false, 0, POLYGON));
    // the next breach has its own time
    EXPECT_EQ(0, w.due_breaches(9040, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(0, w.due_breaches(11039, hovers, Step::NOTHING, true, false, 0, POLYGON));
    EXPECT_EQ(POLYGON, w.due_breaches(11040, hovers, Step::NOTHING, true, false, 0, POLYGON));
}

TEST(FenceLateBreach, ASecondBreach)
{
    // it does not start the time again, and it does not take the first one away
    Wait w;
    EXPECT_EQ(0, w.due_breaches(5000, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(0, w.due_breaches(6500, hovers, Step::NOTHING, true, false, ALTITUDE, POLYGON | ALTITUDE));
    EXPECT_EQ(POLYGON | ALTITUDE, w.due_breaches(7000, hovers, Step::NOTHING, true, false, 0, POLYGON | ALTITUDE));

    // the first one ends: the second one stays
    Wait w2;
    EXPECT_EQ(0, w2.due_breaches(5000, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(0, w2.due_breaches(6500, hovers, Step::NOTHING, true, false, ALTITUDE, ALTITUDE));
    EXPECT_EQ(ALTITUDE, w2.due_breaches(7000, hovers, Step::NOTHING, true, false, 0, ALTITUDE));
}

TEST(FenceLateBreach, AnAltitudeThatIsNotKnown)
{
    // AC_Fence gives a new breach each time, and the breach is not active
    Wait w;
    for (uint32_t now_ms = 5000; now_ms < 5400; now_ms += 40) {
        EXPECT_EQ(ALTITUDE, w.due_breaches(now_ms, hovers, Step::NOTHING, true, false, ALTITUDE, 0));
    }
    EXPECT_EQ(0, w.due_breaches(6000, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(POLYGON | ALTITUDE, w.due_breaches(6040, hovers, Step::NOTHING, true, false, ALTITUDE, POLYGON));
}

TEST(FenceLateBreach, APersonSelectsAMode)
{
    Wait w;
    EXPECT_EQ(0, w.due_breaches(5000, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    w.forget_late();
    EXPECT_EQ(0, w.due_breaches(5040, hovers, Step::NOTHING, true, true, 0, POLYGON));
    EXPECT_EQ(0, w.due_breaches(7040, hovers, Step::NOTHING, true, false, 0, POLYGON));
}

TEST(FenceLateBreach, TheLandingOrTheDisarm)
{
    const Wait::Vehicle on_ground = vehicle(Flight::OTHER, false, false);
    Wait w;
    EXPECT_EQ(0, w.due_breaches(5000, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(0, w.due_breaches(5040, on_ground, Step::NOTHING, true, false, 0, POLYGON));
    EXPECT_EQ(0, w.due_breaches(5080, hovers, Step::NOTHING, true, true, 0, POLYGON));
    // a new breach on the ground has its action at once, and the late one has none
    Wait w2;
    EXPECT_EQ(0, w2.due_breaches(5000, hovers, Step::NOTHING, true, false, POLYGON, POLYGON));
    EXPECT_EQ(ALTITUDE, w2.due_breaches(5040, on_ground, Step::NOTHING, true, false, ALTITUDE, POLYGON | ALTITUDE));
}

TEST(FenceLateBreach, ALowBattery)
{
    // no wait in BRAKE: the straight return has the same short time
    Wait w;
    const Step straight = w.breach(hovers, Battery::RETURN, 300, true);
    EXPECT_EQ(0, w.due_breaches(5000, hovers, straight, true, false, POLYGON, POLYGON));
    EXPECT_EQ(POLYGON, w.due_breaches(6200, hovers, straight, true, true, 0, POLYGON));

    // the battery failsafe demands a landing in this time: the vehicle lands at once
    Wait w2;
    EXPECT_EQ(0, w2.due_breaches(5000, hovers, straight, true, false, POLYGON, POLYGON));
    EXPECT_EQ(POLYGON, w2.due_breaches(5040, hovers, w2.breach(hovers, Battery::LAND, 300, true), true, false, 0, POLYGON));
}

AP_GTEST_MAIN()
