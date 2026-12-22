/*
  The confirmation of a gripper command by a payload board.

  The rule: the state is "released" only when the board accepted a release,
  and no later grab went to the board. The board answers in the sequence
  of the commands (payload-mcu-mavlink SPEC 8.1). A command or an answer
  can be lost, and an answer can be late.
 */
#include <AP_gtest.h>

#include <algorithm>
#include <random>
#include <vector>

#include <AP_HAL/AP_HAL.h>
#include <AP_Gripper/AP_Gripper_Confirm.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using Action = AP_Gripper_Confirm::Action;
using Outcome = AP_Gripper_Confirm::Outcome;

static const uint32_t starts[] { 0, 1000, UINT32_MAX - 6000, UINT32_MAX - 3000, UINT32_MAX - 2999, UINT32_MAX - 1, UINT32_MAX };

TEST(GripperConfirm, NothingWaitsAtTheStart)
{
    AP_Gripper_Confirm c;
    EXPECT_FALSE(c.waiting());
    EXPECT_FALSE(c.timed_out(100000));
    EXPECT_EQ(Outcome::NONE, c.answer(true, 100000));
    EXPECT_FALSE(c.waiting());
}

TEST(GripperConfirm, OneCommand)
{
    for (const uint32_t t : starts) {
        SCOPED_TRACE(t);
        AP_Gripper_Confirm c;
        c.sent(Action::RELEASE, t);
        EXPECT_TRUE(c.waiting());
        EXPECT_EQ(Outcome::RELEASED, c.answer(true, t + 20));
        EXPECT_FALSE(c.waiting());
        // one answer for one command
        EXPECT_EQ(Outcome::NONE, c.answer(true, t + 40));

        c.sent(Action::GRAB, t + 100);
        EXPECT_EQ(Outcome::GRABBED, c.answer(true, t + 120));
        c.sent(Action::RELEASE, t + 200);
        EXPECT_EQ(Outcome::REFUSED, c.answer(false, t + 220));
        EXPECT_FALSE(c.waiting());
    }
}

TEST(GripperConfirm, TimeoutOf3Seconds)
{
    for (const uint32_t t : starts) {
        SCOPED_TRACE(t);
        AP_Gripper_Confirm c;
        c.sent(Action::RELEASE, t);
        EXPECT_FALSE(c.timed_out(t));
        EXPECT_FALSE(c.timed_out(t + 3000));
        EXPECT_TRUE(c.waiting());
        EXPECT_TRUE(c.timed_out(t + 3001));
        // one time only
        EXPECT_FALSE(c.timed_out(t + 3002));
        EXPECT_FALSE(c.waiting());
        // a late answer changes nothing
        EXPECT_EQ(Outcome::NONE, c.answer(true, t + 4000));
        EXPECT_FALSE(c.waiting());
    }
}

TEST(GripperConfirm, ALostAnswerExpiresAfter5Seconds)
{
    for (const uint32_t t : starts) {
        SCOPED_TRACE(t);
        // 5000 ms: the grab is in the list, so the answer is not clear
        AP_Gripper_Confirm c;
        c.sent(Action::GRAB, t);
        EXPECT_TRUE(c.timed_out(t + 3001));
        c.sent(Action::RELEASE, t + 4990);
        EXPECT_EQ(Outcome::NONE, c.answer(true, t + 5000));
        EXPECT_TRUE(c.waiting());

        // 5001 ms: the grab is not in the list any more
        AP_Gripper_Confirm d;
        d.sent(Action::GRAB, t);
        EXPECT_TRUE(d.timed_out(t + 3001));
        d.sent(Action::RELEASE, t + 4990);
        EXPECT_EQ(Outcome::RELEASED, d.answer(true, t + 5001));
    }
}

TEST(GripperConfirm, ALostAnswerThenTheSameAction)
{
    AP_Gripper_Confirm c;
    c.sent(Action::RELEASE, 1000);
    c.sent(Action::RELEASE, 2000);
    EXPECT_EQ(Outcome::RELEASED, c.answer(true, 2020));
    // nothing waits: a second answer changes nothing
    EXPECT_EQ(Outcome::NONE, c.answer(true, 2030));
    EXPECT_FALSE(c.waiting());
}

TEST(GripperConfirm, ALateAnswerThenTheOtherAction)
{
    // the answer of the first grab is late. The answer of the second grab
    // comes after the release. It must not confirm the release
    AP_Gripper_Confirm c;
    c.sent(Action::GRAB, 1000);
    EXPECT_TRUE(c.timed_out(4001));
    c.sent(Action::GRAB, 4100);
    EXPECT_EQ(Outcome::GRABBED, c.answer(true, 4500));
    c.sent(Action::RELEASE, 4600);
    EXPECT_EQ(Outcome::NONE, c.answer(true, 4700));
    EXPECT_TRUE(c.waiting());
    EXPECT_EQ(Outcome::REFUSED, c.answer(false, 4800));
}

TEST(GripperConfirm, TheRestOfTheListExpires)
{
    // the first answer is lost. The entry of the second release stays for
    // 5 s. In this time a grab is not clear, and after it a grab is clear
    AP_Gripper_Confirm c;
    c.sent(Action::RELEASE, 1000);
    c.sent(Action::RELEASE, 2000);
    EXPECT_EQ(Outcome::RELEASED, c.answer(true, 2020));
    c.sent(Action::GRAB, 3000);
    EXPECT_EQ(Outcome::NONE, c.answer(true, 3020));
    EXPECT_TRUE(c.timed_out(6001));

    AP_Gripper_Confirm d;
    d.sent(Action::RELEASE, 1000);
    d.sent(Action::RELEASE, 2000);
    EXPECT_EQ(Outcome::RELEASED, d.answer(true, 2020));
    d.sent(Action::GRAB, 7001);
    EXPECT_EQ(Outcome::GRABBED, d.answer(true, 7021));
}

TEST(GripperConfirm, AReplacedGrabDoesNotRelease)
{
    AP_Gripper_Confirm c;
    c.sent(Action::GRAB, 1000);
    c.sent(Action::RELEASE, 1010);
    // the answer of the grab
    EXPECT_EQ(Outcome::NONE, c.answer(true, 1020));
    EXPECT_TRUE(c.waiting());
    // the answer of the release: refused
    EXPECT_EQ(Outcome::REFUSED, c.answer(false, 1030));
}

TEST(GripperConfirm, SixCommandsInAShortTime)
{
    // the list has 4 places. The answers of the dropped commands come too
    AP_Gripper_Confirm c;
    const Action actions[] { Action::GRAB, Action::RELEASE, Action::GRAB, Action::RELEASE, Action::GRAB, Action::RELEASE };
    for (uint8_t i = 0; i < 6; i++) {
        c.sent(actions[i], 1000 + i);
    }
    for (uint8_t i = 0; i < 5; i++) {
        EXPECT_EQ(Outcome::NONE, c.answer(true, 1100 + i)) << unsigned(i);
        EXPECT_TRUE(c.waiting());
    }
    EXPECT_EQ(Outcome::REFUSED, c.answer(false, 1110));
}

// the list is full: it drops the first command. The answer of that command
// is used up first, but only for 5 s
TEST(GripperConfirm, TheDroppedCommandExpiresToo)
{
    for (const uint32_t t : starts) {
        SCOPED_TRACE(t);
        AP_Gripper_Confirm c;
        for (uint8_t i = 0; i < 4; i++) {
            c.sent(Action::GRAB, t + i);
        }
        c.sent(Action::RELEASE, t + 4);
        // the answers of the four grabs
        for (uint8_t i = 0; i < 4; i++) {
            EXPECT_EQ(Outcome::NONE, c.answer(true, t + 100 + i)) << unsigned(i);
        }
        EXPECT_EQ(Outcome::RELEASED, c.answer(true, t + 110));

        // no answer comes. After 5 s the vehicle does not wait for it
        AP_Gripper_Confirm d;
        for (uint8_t i = 0; i < 5; i++) {
            d.sent(Action::GRAB, t + i);
        }
        d.sent(Action::RELEASE, t + 6000);
        EXPECT_EQ(Outcome::RELEASED, d.answer(true, t + 6020));
    }
}

/*
  Random traffic with a fixed seed. A model of the board and of the link:
  each command can be lost, else the board accepts or refuses it. Each
  answer can be lost, or it is late, but the answers keep their sequence.
 */
struct Answer {
    uint64_t at;
    bool accepted;
    Action action;
    uint32_t number;    // the command that it answers
};

static void random_run(std::mt19937 &rng, uint32_t offset, float loss, uint32_t max_delay, uint32_t max_gap, uint32_t &released, uint32_t &unclear)
{
    auto chance = [&](float p) {
        return std::uniform_real_distribution<float>(0, 1)(rng) < p;
    };
    AP_Gripper_Confirm c;
    std::vector<Answer> link;
    uint64_t t = 0;
    uint64_t last_at = 0;
    uint32_t last_grab = 0;     // the number of the newest grab
    uint32_t number = 0;

    const uint8_t num_commands = 6;
    while (number < num_commands || !link.empty()) {
        const bool send = number < num_commands && (link.empty() || chance(0.5f));
        if (send) {
            t += std::uniform_int_distribution<uint32_t>(0, max_gap)(rng);
        } else {
            t = std::max(t, link.front().at);
        }
        // the answers that came before this time
        while (!link.empty() && link.front().at <= t) {
            const Answer a = link.front();
            link.erase(link.begin());
            const uint32_t now_ms = uint32_t(a.at) + offset;
            c.timed_out(now_ms);
            const bool was_waiting = c.waiting();
            const Outcome outcome = c.answer(a.accepted, now_ms);
            switch (outcome) {
            case Outcome::RELEASED:
                released++;
                ASSERT_TRUE(was_waiting);
                ASSERT_TRUE(a.accepted);
                ASSERT_EQ(Action::RELEASE, a.action);
                ASSERT_GT(a.number, last_grab);
                break;
            case Outcome::GRABBED:
                ASSERT_TRUE(was_waiting);
                ASSERT_TRUE(a.accepted);
                ASSERT_EQ(Action::GRAB, a.action);
                break;
            case Outcome::REFUSED:
                ASSERT_TRUE(was_waiting);
                ASSERT_FALSE(a.accepted);
                break;
            case Outcome::NONE:
                unclear++;
                ASSERT_EQ(was_waiting, c.waiting());
                break;
            }
        }
        if (!send) {
            continue;
        }
        const uint32_t now_ms = uint32_t(t) + offset;
        c.timed_out(now_ms);
        const Action action = chance(0.5f) ? Action::RELEASE : Action::GRAB;
        number++;
        if (action == Action::GRAB) {
            last_grab = number;
        }
        c.sent(action, now_ms);
        ASSERT_TRUE(c.waiting());
        if (chance(loss)) {
            // the command does not reach the board, or its answer is lost
            continue;
        }
        // the answers keep their sequence. The contract limit is 5 s
        const uint64_t at = std::min(t + 5000, std::max(last_at, t + std::uniform_int_distribution<uint32_t>(1, max_delay)(rng)));
        last_at = at;
        link.push_back({at, chance(0.7f), action, number});
    }
}

TEST(GripperConfirm, RandomTrafficNeverGivesAFalseRelease)
{
    std::mt19937 rng(20261223);
    uint32_t released = 0;
    uint32_t unclear = 0;
    for (uint32_t run = 0; run < 100000; run++) {
        const float loss = 0.1f * (run % 7);
        const uint32_t max_delay = (run % 3 == 0) ? 50 : ((run % 3 == 1) ? 2500 : 5000);
        const uint32_t max_gap = (run % 5 == 0) ? 10 : ((run % 5 == 1) ? 6000 : 1500);
        // half of the runs cross the overflow of millis()
        const uint32_t offset = (run % 2 == 0) ? 1000 : UINT32_MAX - 4000;
        random_run(rng, offset, loss, max_delay, max_gap, released, unclear);
        if (HasFatalFailure()) {
            FAIL() << "run " << run;
        }
    }
    // the test is of use only if both results occur
    EXPECT_GT(released, 1000U);
    EXPECT_GT(unclear, 1000U);
}

AP_GTEST_MAIN()
