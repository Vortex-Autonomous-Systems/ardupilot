/*
  Tests for the texts about a companion that is silent.

  Vortex: the loss action does not guard each companion. When it does not, a
  silent companion gives one warning, and one text when its heartbeat is back.
  The class has explicit arguments, thus this file needs no vehicle. Each case
  starts with a new object: a step before it must not hide an error.
 */
#include <AP_gtest.h>

#include <AP_ExternalControl/AP_ExternalControl_Silence.h>

#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

using Silence = AP_ExternalControl_Silence;
using Text = Silence::Text;

static constexpr uint32_t TIMEOUT = 5000;
static constexpr uint32_t SPACING = Silence::TEXT_SPACING_MS;
// the time of the last heartbeat before the silence
static constexpr uint32_t BEAT = 100000;
// the first time that is a silence
static constexpr uint32_t SILENT = BEAT + TIMEOUT + 1;

// an armed vehicle in a mode with no loss action. The last heartbeat came at beat_ms
static Silence::Input flight(uint32_t beat_ms = BEAT)
{
    Silence::Input in {};
    in.heard = true;
    in.beat_ms = beat_ms;
    in.armed = true;
    return in;
}

static Silence::Input disarmed(uint32_t beat_ms = BEAT)
{
    Silence::Input in = flight(beat_ms);
    in.armed = false;
    return in;
}

static Silence::Input guarded(uint32_t beat_ms = BEAT)
{
    Silence::Input in = flight(beat_ms);
    in.guarded = true;
    return in;
}

static Silence::Input loss(uint32_t beat_ms = BEAT)
{
    Silence::Input in = guarded(beat_ms);
    in.loss = true;
    return in;
}

// a companion whose warning came at SILENT
class SilenceWarned : public ::testing::Test
{
protected:
    Silence silence;

    void SetUp() override
    {
        ASSERT_EQ(silence.update(SILENT, flight(), TIMEOUT), Text::SILENT);
    }

    // the number of the warnings from first_ms to last_ms, with a run each 50 ms
    uint16_t warnings(uint32_t first_ms, uint32_t last_ms, const Silence::Input &in)
    {
        uint16_t count = 0;
        for (uint32_t t = first_ms; t <= last_ms; t += 50) {
            const Text text = silence.update(t, in, TIMEOUT);
            EXPECT_NE(text, Text::BACK) << t;
            count += text == Text::SILENT ? 1 : 0;
        }
        return count;
    }
};

TEST(SilenceStart, ComesAfterTheTimeLimit)
{
    Silence at_the_limit;
    EXPECT_EQ(at_the_limit.update(BEAT + TIMEOUT, flight(), TIMEOUT), Text::NONE);
    Silence after_the_limit;
    EXPECT_EQ(after_the_limit.update(SILENT, flight(), TIMEOUT), Text::SILENT);
}

// no heartbeat since the boot: also a vehicle with DDS_ENABLE 0
TEST(SilenceStart, NoHeartbeatNoText)
{
    Silence silence;
    Silence::Input in = flight(0);
    in.heard = false;
    EXPECT_EQ(silence.update(SILENT, in, TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(10 * SILENT, in, TIMEOUT), Text::NONE);
}

TEST(SilenceStart, NoTimeLimitNoText)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, flight(), 0), Text::NONE);
    EXPECT_EQ(silence.update(10 * SILENT, flight(), 0), Text::NONE);
}

// the loss action acts on this silence, and it has its own text
TEST(SilenceStart, NoTextWhileTheLossActionGuards)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, guarded(), TIMEOUT), Text::NONE);
}

// the control ended before the loss action came
TEST(SilenceStart, ComesWhenTheLossActionGuardsNoMore)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, guarded(), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(SILENT + 50, flight(), TIMEOUT), Text::SILENT);
}

// a planned stop of the companion on the ground
TEST(SilenceStart, NoTextWhileDisarmed)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, disarmed(), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(10 * SILENT, disarmed(), TIMEOUT), Text::NONE);
}

TEST(SilenceStart, ComesAtTheArm)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, disarmed(), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(SILENT + 60000, flight(), TIMEOUT), Text::SILENT);
}

// a planned stop that ends before the arm
TEST(SilenceStart, NoTextForAStopThatEndedOnTheGround)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, disarmed(), TIMEOUT), Text::NONE);
    const uint32_t back = SILENT + 60000;
    EXPECT_EQ(silence.update(back, disarmed(back), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(back + 50, flight(back), TIMEOUT), Text::NONE);
}

// the first warning has no spacing, also when the clock is near 0
TEST(SilenceStart, FirstWarningSoonAfterTheBoot)
{
    Silence silence;
    EXPECT_EQ(silence.update(6001, flight(1000), TIMEOUT), Text::SILENT);
}

TEST(SilenceStart, CounterWrap)
{
    const uint32_t beat = UINT32_MAX - 100;
    Silence at_the_limit;
    EXPECT_EQ(at_the_limit.update(beat + TIMEOUT, flight(beat), TIMEOUT), Text::NONE);
    Silence after_the_limit;
    EXPECT_EQ(after_the_limit.update(beat + TIMEOUT + 1, flight(beat), TIMEOUT), Text::SILENT);
}

TEST_F(SilenceWarned, OneWarningForOneSilence)
{
    EXPECT_EQ(warnings(SILENT + 50, SILENT + 3 * SPACING, flight()), 0);
}

// a disarm, an arm, or a control with no loss action does not start a new silence
TEST_F(SilenceWarned, NoNewWarningAfterAnArm)
{
    EXPECT_EQ(silence.update(SILENT + SPACING, disarmed(), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(SILENT + 2 * SPACING, flight(), TIMEOUT), Text::NONE);
}

TEST_F(SilenceWarned, HeartbeatGivesOneTextBack)
{
    const uint32_t back = SILENT + 700;
    EXPECT_EQ(silence.update(back, flight(back), TIMEOUT), Text::BACK);
    EXPECT_EQ(silence.update(back + 50, flight(back), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(back + 100, flight(back + 100), TIMEOUT), Text::NONE);
}

TEST_F(SilenceWarned, BackComesAfterADisarm)
{
    EXPECT_EQ(silence.update(SILENT + 50, disarmed(), TIMEOUT), Text::NONE);
    const uint32_t back = SILENT + 60000;
    EXPECT_EQ(silence.update(back, disarmed(back), TIMEOUT), Text::BACK);
}

TEST_F(SilenceWarned, BackComesWithTheControl)
{
    const uint32_t back = SILENT + 700;
    EXPECT_EQ(silence.update(back, guarded(back), TIMEOUT), Text::BACK);
}

// the heartbeat ends the silence. A new time limit does not
TEST_F(SilenceWarned, ALongerTimeLimitIsNoHeartbeat)
{
    EXPECT_EQ(silence.update(SILENT + 50, flight(), 30000), Text::NONE);
}

TEST_F(SilenceWarned, NoTimeLimitIsNoHeartbeat)
{
    EXPECT_EQ(silence.update(SILENT + 50, flight(), 0), Text::NONE);
    const uint32_t back = SILENT + 700;
    EXPECT_EQ(silence.update(back, flight(back), 0), Text::BACK);
}

// a bad link: the second silence starts in the spacing and ends in it
TEST_F(SilenceWarned, ShortSilenceInTheSpacingGivesNoText)
{
    const uint32_t back = SILENT + 700;
    ASSERT_EQ(silence.update(back, flight(back), TIMEOUT), Text::BACK);
    EXPECT_EQ(warnings(back + 50, back + 2 * TIMEOUT, flight(back)), 0);
    // no warning came for it, so there is no text for its end
    const uint32_t again = back + 2 * TIMEOUT + 50;
    EXPECT_EQ(silence.update(again, flight(again), TIMEOUT), Text::NONE);
}

// the spacing makes the warning late. It does not lose a silence that continues
TEST_F(SilenceWarned, LongSilenceInTheSpacingGivesALateText)
{
    const uint32_t back = SILENT + 700;
    ASSERT_EQ(silence.update(back, flight(back), TIMEOUT), Text::BACK);
    EXPECT_EQ(silence.update(SILENT + SPACING - 1, flight(back), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(SILENT + SPACING, flight(back), TIMEOUT), Text::SILENT);
    EXPECT_EQ(silence.update(SILENT + 2 * SPACING, flight(back), TIMEOUT), Text::NONE);
}

// the spacing counts from the last warning, and not from the first one
TEST_F(SilenceWarned, SpacingStartsAtEachWarning)
{
    const uint32_t back = SILENT + 700;
    ASSERT_EQ(silence.update(back, flight(back), TIMEOUT), Text::BACK);
    ASSERT_EQ(silence.update(SILENT + SPACING, flight(back), TIMEOUT), Text::SILENT);
    const uint32_t again = SILENT + SPACING + 700;
    ASSERT_EQ(silence.update(again, flight(again), TIMEOUT), Text::BACK);
    EXPECT_EQ(silence.update(SILENT + 2 * SPACING - 1, flight(again), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(SILENT + 2 * SPACING, flight(again), TIMEOUT), Text::SILENT);
}

// the worst link: a heartbeat only at the end of each time limit
TEST(SilenceRate, NoFloodWithABadLink)
{
    Silence silence;
    uint32_t beat = BEAT;
    uint16_t warnings = 0;
    uint16_t backs = 0;
    for (uint32_t t = BEAT; t < BEAT + 600000; t += 50) {
        if (t - beat > TIMEOUT + 100) {
            beat = t;
        }
        switch (silence.update(t, flight(beat), TIMEOUT)) {
        case Text::SILENT:
            warnings++;
            break;
        case Text::BACK:
            backs++;
            break;
        case Text::NONE:
            break;
        }
    }
    // 600 s: 20 warnings at most
    EXPECT_GE(warnings, 10);
    EXPECT_LE(warnings, 20);
    EXPECT_LE(backs, warnings);
    EXPECT_GE(backs + 1, warnings);
}

// the text of the loss action is the text of the silence
TEST(SilenceLoss, NoWarningAfterTheLossAction)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, loss(), TIMEOUT), Text::NONE);
    // the loss action gave the control away
    EXPECT_EQ(silence.update(SILENT + 50, flight(), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(SILENT + 2 * SPACING, flight(), TIMEOUT), Text::NONE);
}

// the link stopped: the loss action came before the time limit
TEST(SilenceLoss, NoWarningAfterALossOfTheLink)
{
    Silence silence;
    EXPECT_EQ(silence.update(BEAT + 100, loss(), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(SILENT, flight(), TIMEOUT), Text::NONE);
}

// no warning came, so the heartbeat after it gives no text
TEST(SilenceLoss, NoTextBackAfterTheLossAction)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, loss(), TIMEOUT), Text::NONE);
    const uint32_t back = SILENT + 700;
    EXPECT_EQ(silence.update(back, flight(back), TIMEOUT), Text::NONE);
}

TEST(SilenceLoss, NewSilenceAfterTheLossActionHasItsWarning)
{
    Silence silence;
    EXPECT_EQ(silence.update(SILENT, loss(), TIMEOUT), Text::NONE);
    const uint32_t back = SILENT + 700;
    EXPECT_EQ(silence.update(back, flight(back), TIMEOUT), Text::NONE);
    EXPECT_EQ(silence.update(back + TIMEOUT + 1, flight(back), TIMEOUT), Text::SILENT);
}

// a segment starts in the silence, and its loss action comes. The station got
// the warning, so it also gets the end
TEST_F(SilenceWarned, LossActionAfterTheWarningKeepsTheTextBack)
{
    EXPECT_EQ(silence.update(SILENT + 5000, loss(), TIMEOUT), Text::NONE);
    const uint32_t back = SILENT + 9000;
    EXPECT_EQ(silence.update(back, flight(back), TIMEOUT), Text::BACK);
    EXPECT_EQ(silence.update(back + 50, flight(back + 50), TIMEOUT), Text::NONE);
}

// one run sees the new heartbeat and the loss of the link
TEST_F(SilenceWarned, HeartbeatAndLossInOneRun)
{
    const uint32_t back = SILENT + 700;
    EXPECT_EQ(silence.update(back, loss(back), TIMEOUT), Text::BACK);
    EXPECT_EQ(silence.update(back + 2 * SPACING, flight(back), TIMEOUT), Text::NONE);
    const uint32_t again = back + 3 * SPACING;
    EXPECT_EQ(silence.update(again, flight(again), TIMEOUT), Text::NONE);
}

AP_GTEST_MAIN()
