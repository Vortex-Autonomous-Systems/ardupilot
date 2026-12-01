/*
  Tests for the companion authority state machine and watchdog in
  AP_ExternalControl.

  A fake vehicle stands in for Copter, Plane and Rover so that every
  path can be driven without a simulator: who is allowed to command the
  vehicle, what takes that right away, and what the vehicle is told to
  do when the companion goes quiet.
 */
#include <AP_gtest.h>

#include <AP_ExternalControl/AP_ExternalControl.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

// the code under test reports what it does to the ground station
GCS_Dummy _gcs;

#if AP_EXTERNAL_CONTROL_ENABLED

using State = AP_ExternalControl::AuthorityState;
using Reason = AP_ExternalControl::AuthorityReason;
using Result = AP_ExternalControl::Result;
using Setpoint = AP_ExternalControl::SetpointType;
using LossAction = AP_ExternalControl::LossAction;

static constexpr uint8_t MODE_GUIDED = 4;
static constexpr uint8_t MODE_LOITER = 5;
static constexpr uint8_t MODE_AUTO = 3;
static constexpr uint8_t MODE_RTL = 6;
static constexpr uint8_t MODE_LAND = 9;

class FakeVehicle : public AP_ExternalControl
{
public:
    // vehicle state the test controls
    uint8_t mode = MODE_GUIDED;
    ModeReason mode_reason = ModeReason::GCS_COMMAND;
    uint16_t rc_pwm[16] {};
    bool have_vehicle = true;

    // what the vehicle can do
    bool hold_works = true;
    bool land_works = true;
    bool rtl_works = true;

    // what the vehicle was asked to do
    uint16_t hold_calls = 0;
    uint16_t land_calls = 0;
    uint16_t rtl_calls = 0;
    uint16_t rc_override_clears = 0;
    uint16_t arm_calls = 0;
    uint16_t disarm_calls = 0;
    bool arm_works = true;
    ModeReason last_action_reason = ModeReason::UNKNOWN;
    AP_Arming::Method last_disarm = AP_Arming::Method::UNKNOWN;

    bool hold() override
    {
        hold_calls++;
        return hold_works;
    }
    bool arm(AP_Arming::Method method, bool do_arming_checks) override
    {
        arm_calls++;
        return arm_works;
    }
    bool disarm(AP_Arming::Method method, bool do_disarm_checks) override
    {
        disarm_calls++;
        return true;
    }
    // a real vehicle changes flight mode when it lands or returns
    bool land(ModeReason reason) override
    {
        land_calls++;
        last_action_reason = reason;
        if (land_works) {
            set_mode(MODE_LAND, reason);
        }
        return land_works;
    }
    bool return_to_launch(bool smart, ModeReason reason) override
    {
        rtl_calls++;
        last_action_reason = reason;
        if (rtl_works) {
            set_mode(MODE_RTL, reason);
        }
        return rtl_works;
    }
    bool in_external_control_mode() const override
    {
        return mode == MODE_GUIDED;
    }

    void set_mode(uint8_t new_mode, ModeReason reason)
    {
        mode = new_mode;
        mode_reason = reason;
    }

    Status status() const
    {
        Status s;
        get_status(s);
        return s;
    }

    State state() const
    {
        return status().state;
    }

    Reason reason() const
    {
        return status().reason;
    }

protected:
    uint16_t rc_input_pwm(uint8_t channel) const override
    {
        return (channel >= 1 && channel <= 16) ? rc_pwm[channel - 1] : 0;
    }
    bool get_vehicle_mode(uint8_t &_mode, ModeReason &_reason) const override
    {
        _mode = mode;
        _reason = mode_reason;
        return have_vehicle;
    }
    void clear_rc_overrides() override
    {
        rc_override_clears++;
    }
    bool get_last_disarm_method(AP_Arming::Method &method) const override
    {
        method = last_disarm;
        return true;
    }
    // the test drives time itself: the HAL clock can only be stopped and
    // stepped on some boards (on Linux only in Replay builds)
    uint32_t now_ms() const override
    {
        return uint32_t(time_us / 1000ULL);
    }

public:
    uint64_t time_us = 0;
};

class Authority : public ::testing::Test
{
protected:
    FakeVehicle vehicle;
    uint64_t now_us = 10 * 1000 * 1000ULL;

    AP_ExternalControl::Config config {
        .setpoint_timeout_ms = 500,
        .heartbeat_timeout_ms = 5000,
        .loss_action = LossAction::HOLD,
        .implicit_authority = false,
        .rc_cutoff_channel = 0,
    };

    void SetUp() override
    {
        vehicle.time_us = now_us;
        hal.util->set_soft_armed(true);
        vehicle.set_config(config);
        // let the watchdog see the starting mode
        vehicle.update();
    }

    void TearDown() override
    {
        hal.util->set_soft_armed(false);
    }

    // move time forward and run the watchdog as the scheduler would
    void advance_ms(uint32_t ms, uint32_t step_ms = 50)
    {
        while (ms > 0) {
            const uint32_t step = MIN(ms, step_ms);
            now_us += step * 1000ULL;
            vehicle.time_us = now_us;
            vehicle.update();
            ms -= step;
        }
    }

    // move time forward while the companion keeps its heartbeat going
    void advance_with_heartbeat_ms(uint32_t ms, uint32_t step_ms = 50)
    {
        while (ms > 0) {
            const uint32_t step = MIN(ms, step_ms);
            now_us += step * 1000ULL;
            vehicle.time_us = now_us;
            vehicle.heartbeat();
            vehicle.update();
            ms -= step;
        }
    }

    void grant()
    {
        Reason deny;
        ASSERT_TRUE(vehicle.request_authority(deny));
        ASSERT_EQ(deny, Reason::NONE);
    }

    void reconfigure()
    {
        vehicle.set_config(config);
    }
};

// ---------------------------------------------------------------------------
// handshake
// ---------------------------------------------------------------------------

TEST_F(Authority, StartsReleased)
{
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_FALSE(vehicle.has_authority());
    EXPECT_EQ(vehicle.check_authority(), Result::NO_AUTHORITY);
}

TEST_F(Authority, RequestGrantsAndReleaseGivesUp)
{
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::GRANTED);
    EXPECT_EQ(vehicle.check_authority(), Result::ACCEPTED);

    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.check_authority(), Result::NO_AUTHORITY);
}

TEST_F(Authority, SecondRequestIsHarmless)
{
    grant();
    const uint16_t changes = vehicle.status().change_count;
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.status().change_count, changes);
}

TEST_F(Authority, ReleaseWhenNotHeldDoesNothing)
{
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::NONE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, ChangeCountTracksEveryTransition)
{
    const uint16_t start = vehicle.status().change_count;
    grant();
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    grant();
    EXPECT_EQ(vehicle.status().change_count, start + 3);
}

// ---------------------------------------------------------------------------
// implicit authority (legacy behaviour)
// ---------------------------------------------------------------------------

TEST_F(Authority, ImplicitAuthorityGrantsOnFirstCommand)
{
    config.implicit_authority = true;
    reconfigure();
    EXPECT_FALSE(vehicle.has_authority());
    EXPECT_EQ(vehicle.check_authority(), Result::ACCEPTED);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, ImplicitAuthorityDoesNotNeedHeartbeatUntilOneIsSeen)
{
    config.implicit_authority = true;
    reconfigure();
    ASSERT_EQ(vehicle.check_authority(), Result::ACCEPTED);

    // a companion that never sends a heartbeat keeps authority
    advance_ms(20000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    // but once it has sent one, it must keep sending them
    vehicle.heartbeat();
    advance_ms(4900);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    advance_ms(200);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
}

// ---------------------------------------------------------------------------
// pilot RC cut-off switch
// ---------------------------------------------------------------------------

TEST_F(Authority, CutoffRefusesRequest)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1900;

    Reason deny = Reason::NONE;
    EXPECT_FALSE(vehicle.request_authority(deny));
    EXPECT_EQ(deny, Reason::RC_CUTOFF);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_TRUE(vehicle.status().rc_cutoff);
    EXPECT_EQ(vehicle.status().rejected_count, 1U);
}

TEST_F(Authority, CutoffRevokesAndHoldsWhenStreaming)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1100;
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);

    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::RC_CUTOFF);
    // the vehicle must not keep flying the last velocity
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, CutoffBlocksCommandsEvenWithImplicitAuthority)
{
    config.rc_cutoff_channel = 7;
    config.implicit_authority = true;
    reconfigure();
    vehicle.rc_pwm[6] = 1900;
    EXPECT_EQ(vehicle.check_authority(), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
}

TEST_F(Authority, CutoffThresholdAndRecovery)
{
    config.rc_cutoff_channel = 7;
    reconfigure();

    vehicle.rc_pwm[6] = 1699;
    grant();
    advance_with_heartbeat_ms(100);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    vehicle.rc_pwm[6] = 1700;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);

    // switching the cut-off back does not hand control back by itself
    vehicle.rc_pwm[6] = 1100;
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::RELEASED);

    // the companion has to ask again
    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, CutoffDisabledIgnoresChannel)
{
    vehicle.rc_pwm[6] = 2000;
    grant();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_FALSE(vehicle.status().rc_cutoff);
}

TEST_F(Authority, NoRcInputIsNotACutoff)
{
    // a missing receiver reads as zero and must not lock the companion out
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 0;
    grant();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

// ---------------------------------------------------------------------------
// stage 1: setpoint watchdog
// ---------------------------------------------------------------------------

TEST_F(Authority, StreamingSetpointTimeoutHolds)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);

    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);

    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::HOLD);
    EXPECT_EQ(vehicle.reason(), Reason::SETPOINT_TIMEOUT);
    EXPECT_EQ(vehicle.hold_calls, 1);
    // the companion still has authority
    EXPECT_TRUE(vehicle.has_authority());
    EXPECT_EQ(vehicle.check_authority(), Result::ACCEPTED);
}

TEST_F(Authority, HoldIsOnlyCommandedOnce)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(3000);
    EXPECT_EQ(vehicle.state(), State::HOLD);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, FreshSetpointsKeepTheWatchdogQuiet)
{
    grant();
    for (uint8_t i = 0; i < 100; i++) {
        vehicle.note_setpoint(Setpoint::ATTITUDE, true);
        advance_with_heartbeat_ms(100);
    }
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.status().accepted_count, 100U);
}

TEST_F(Authority, SetpointResumesAfterHold)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(600);
    ASSERT_EQ(vehicle.state(), State::HOLD);

    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::SETPOINT_RESUMED);

    // and the watchdog is armed again
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.state(), State::HOLD);
    EXPECT_EQ(vehicle.hold_calls, 2);
}

TEST_F(Authority, GoToTargetNeverTimesOut)
{
    grant();
    vehicle.note_setpoint(Setpoint::LOCAL_POSITION, false);
    advance_with_heartbeat_ms(60000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, GoToTargetAfterStreamCancelsTheWatchdog)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(200);
    vehicle.note_setpoint(Setpoint::GLOBAL_POSITION, false);
    advance_with_heartbeat_ms(5000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, SetpointWatchdogDisabled)
{
    config.setpoint_timeout_ms = 0;
    reconfigure();
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(30000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, SetpointWatchdogWaitsUntilArmed)
{
    hal.util->set_soft_armed(false);
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, SetpointWatchdogOnlyActsInGuided)
{
    vehicle.set_mode(MODE_AUTO, ModeReason::DDS_COMMAND);
    vehicle.update();
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(2000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, FailedHoldIsStillReportedAsHold)
{
    vehicle.hold_works = false;
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.state(), State::HOLD);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, SetpointIgnoredWithoutAuthority)
{
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    EXPECT_EQ(vehicle.status().accepted_count, 0U);
    EXPECT_EQ(vehicle.status().setpoint_age_ms, UINT32_MAX);
    advance_ms(2000);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// ---------------------------------------------------------------------------
// stage 2: heartbeat watchdog
// ---------------------------------------------------------------------------

TEST_F(Authority, HeartbeatLossHoldsByDefault)
{
    grant();
    advance_with_heartbeat_ms(1000);
    advance_ms(5000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    advance_ms(100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.land_calls, 0);
}

TEST_F(Authority, CompanionThatNeverSendsAHeartbeatLosesAuthority)
{
    grant();
    advance_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_FALSE(vehicle.status().heartbeat_seen);
}

TEST_F(Authority, HeartbeatLossRtl)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    grant();
    advance_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
    EXPECT_EQ(vehicle.last_action_reason, ModeReason::FAILSAFE);
}

TEST_F(Authority, HeartbeatLossRtlFallsBackToLand)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.rtl_works = false;
    grant();
    advance_ms(5100);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, HeartbeatLossRtlFallsBackToHoldWhenNothingElseWorks)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    vehicle.rtl_works = false;
    vehicle.land_works = false;
    grant();
    advance_ms(5100);
    EXPECT_EQ(vehicle.rtl_calls, 1);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 1);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
}

TEST_F(Authority, HeartbeatLossLand)
{
    config.loss_action = LossAction::LAND;
    reconfigure();
    grant();
    advance_ms(5100);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, HeartbeatLossLandFallsBackToHold)
{
    config.loss_action = LossAction::LAND;
    reconfigure();
    vehicle.land_works = false;
    grant();
    advance_ms(5100);
    EXPECT_EQ(vehicle.land_calls, 1);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, HeartbeatLossActionIsTakenOnce)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    grant();
    advance_ms(30000);
    EXPECT_EQ(vehicle.rtl_calls, 1);
}

TEST_F(Authority, HeartbeatLossWhileDisarmedOnlyReleases)
{
    config.loss_action = LossAction::LAND;
    reconfigure();
    hal.util->set_soft_armed(false);
    grant();
    advance_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.land_calls, 0);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, HeartbeatLossDuringAutoMissionDoesNotInterruptIt)
{
    config.loss_action = LossAction::RTL;
    reconfigure();
    grant();
    // the companion started a mission itself
    vehicle.set_mode(MODE_AUTO, ModeReason::DDS_COMMAND);
    advance_with_heartbeat_ms(100);
    ASSERT_EQ(vehicle.state(), State::ACTIVE);

    advance_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.rtl_calls, 0);
    EXPECT_EQ(vehicle.mode, MODE_AUTO);
}

TEST_F(Authority, HeartbeatLossWhileAlreadyHolding)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(600);
    ASSERT_EQ(vehicle.state(), State::HOLD);
    advance_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
}

TEST_F(Authority, HeartbeatWatchdogDisabled)
{
    config.heartbeat_timeout_ms = 0;
    reconfigure();
    grant();
    advance_ms(120000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, HeartbeatKeepsAuthorityIndefinitely)
{
    grant();
    advance_with_heartbeat_ms(120000, 1000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_TRUE(vehicle.status().heartbeat_seen);
}

TEST_F(Authority, AuthorityMustBeRequestedAgainAfterHeartbeatLoss)
{
    grant();
    advance_ms(5100);
    ASSERT_EQ(vehicle.state(), State::RELEASED);

    // the companion coming back to life is not enough
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.check_authority(), Result::NO_AUTHORITY);

    grant();
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

// ---------------------------------------------------------------------------
// somebody else takes control
// ---------------------------------------------------------------------------

TEST_F(Authority, PilotModeChangeRevokes)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
    // the pilot has the vehicle, it must not be told to hold
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, PilotAuxSwitchModeChangeRevokes)
{
    grant();
    vehicle.set_mode(MODE_RTL, ModeReason::AUX_FUNCTION);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
}

TEST_F(Authority, GcsModeChangeRevokes)
{
    grant();
    vehicle.set_mode(MODE_RTL, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::GCS_MODE_CHANGE);
}

TEST_F(Authority, FailsafeModeChangeRevokes)
{
    const ModeReason failsafes[] {
        ModeReason::RADIO_FAILSAFE, ModeReason::BATTERY_FAILSAFE, ModeReason::EKF_FAILSAFE,
        ModeReason::GCS_FAILSAFE, ModeReason::FENCE_BREACHED, ModeReason::TERRAIN_FAILSAFE,
        ModeReason::FAILSAFE, ModeReason::CRASH_FAILSAFE,
    };
    for (const ModeReason failsafe : failsafes) {
        vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
        advance_ms(50);
        grant();
        vehicle.set_mode(MODE_RTL, failsafe);
        advance_with_heartbeat_ms(50);
        EXPECT_EQ(vehicle.state(), State::RELEASED) << "failsafe " << unsigned(failsafe);
        EXPECT_EQ(vehicle.reason(), Reason::FAILSAFE_MODE_CHANGE) << "failsafe " << unsigned(failsafe);
    }
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, CompanionOwnModeChangeKeepsAuthority)
{
    grant();
    vehicle.set_mode(MODE_AUTO, ModeReason::DDS_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    vehicle.set_mode(MODE_GUIDED, ModeReason::DDS_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, PilotTakesOverFromCompanionStartedMission)
{
    grant();
    vehicle.set_mode(MODE_AUTO, ModeReason::DDS_COMMAND);
    advance_with_heartbeat_ms(200);
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
}

TEST_F(Authority, EnteringGuidedDoesNotRevoke)
{
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    vehicle.update();
    grant();
    // the pilot or ground station hands the vehicle to guided mode
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, ModeChangeBeforeGrantDoesNotCount)
{
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(200);
    vehicle.set_mode(MODE_GUIDED, ModeReason::GCS_COMMAND);
    advance_ms(200);
    grant();
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, GcsGuidedTargetRevokesAndHolds)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    vehicle.gcs_override();
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::GCS_OVERRIDE);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, GcsGuidedTargetWithoutCompanionDoesNothing)
{
    vehicle.gcs_override();
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::NONE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

// ---------------------------------------------------------------------------
// mode changes that happen between two runs of the watchdog
// ---------------------------------------------------------------------------

TEST_F(Authority, GroundStationUndoingTheCompanionsModeChangeIsNoticed)
{
    // The companion changes mode and the ground station changes it straight
    // back, both before the watchdog runs again.  The mode the watchdog sees
    // is the one it saw last time, but control was still taken away.
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    vehicle.update();
    grant();

    vehicle.set_mode(MODE_GUIDED, ModeReason::DDS_COMMAND);
    vehicle.companion_changed_mode();
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);

    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::GCS_MODE_CHANGE);
}

TEST_F(Authority, SameModeForADifferentReasonIsNoticed)
{
    // as above, but without the companion's mode change being reported
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    vehicle.update();
    grant();

    vehicle.set_mode(MODE_GUIDED, ModeReason::DDS_COMMAND);
    vehicle.set_mode(MODE_LOITER, ModeReason::GCS_COMMAND);

    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::GCS_MODE_CHANGE);
}

TEST_F(Authority, CompanionRepeatingItsOwnModeKeepsAuthority)
{
    grant();
    // guided was entered from the ground station, the companion asks for it again
    vehicle.set_mode(MODE_GUIDED, ModeReason::DDS_COMMAND);
    vehicle.companion_changed_mode();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, PilotSelectingGuidedAgainDoesNotRevoke)
{
    grant();
    vehicle.set_mode(MODE_GUIDED, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, AuthorityRequestedRightAfterTheLossActionIsKept)
{
    // The loss action changes the flight mode.  A companion that comes back
    // and asks for authority before the watchdog runs again must not have it
    // taken away for a mode change that happened before it asked.
    config.loss_action = LossAction::RTL;
    reconfigure();
    grant();
    advance_ms(5100);
    ASSERT_EQ(vehicle.state(), State::RELEASED);
    ASSERT_EQ(vehicle.mode, MODE_RTL);

    grant();
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.reason(), Reason::GRANTED);
}

TEST_F(Authority, AuthorityRequestedRightAfterAnyModeChangeIsKept)
{
    // the pilot changes mode, and the companion asks for authority before
    // the watchdog has run
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    grant();
    advance_with_heartbeat_ms(500);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, CompanionLandAndReturnKeepAuthority)
{
    grant();
    ASSERT_TRUE(vehicle.return_to_launch(true, ModeReason::DDS_COMMAND));
    vehicle.companion_changed_mode();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    ASSERT_TRUE(vehicle.land(ModeReason::DDS_COMMAND));
    vehicle.companion_changed_mode();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, AutopilotChangingModeByItselfRevokes)
{
    // for example a return to launch that ends by switching to land
    grant();
    ASSERT_TRUE(vehicle.return_to_launch(true, ModeReason::DDS_COMMAND));
    vehicle.companion_changed_mode();
    advance_with_heartbeat_ms(200);
    vehicle.set_mode(MODE_LAND, ModeReason::MISSION_END);
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::FAILSAFE_MODE_CHANGE);
}

// ---------------------------------------------------------------------------
// release behaviour
// ---------------------------------------------------------------------------

TEST_F(Authority, ReleaseWhileStreamingHolds)
{
    grant();
    vehicle.note_setpoint(Setpoint::BODY_RATE, true);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, ReleaseDuringGoToHolds)
{
    grant();
    vehicle.note_setpoint(Setpoint::GLOBAL_POSITION, false);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    // the vehicle must not carry on to a target set by a companion that is no longer in control
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, CutoffStopsAGoTo)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    vehicle.rc_pwm[6] = 1100;
    grant();
    vehicle.note_setpoint(Setpoint::LOCAL_POSITION, false);
    advance_with_heartbeat_ms(2000);
    ASSERT_EQ(vehicle.hold_calls, 0);

    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.reason(), Reason::RC_CUTOFF);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, GcsOverrideStopsAGoTo)
{
    grant();
    vehicle.note_setpoint(Setpoint::LOCAL_POSITION, false);
    vehicle.gcs_override();
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, ReleaseDuringCompanionTakeoffHolds)
{
    // a take-off is recorded as a command with no setpoint type
    grant();
    vehicle.note_setpoint(Setpoint::NONE, false);
    vehicle.release_authority(Reason::RC_CUTOFF);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, ReleaseWithNothingCommandedDoesNotHold)
{
    // whatever the vehicle is doing in guided mode was not the companion's doing
    grant();
    advance_with_heartbeat_ms(500);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, CommandFromAnEarlierGrantDoesNotCauseAHold)
{
    grant();
    vehicle.note_setpoint(Setpoint::LOCAL_POSITION, false);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    ASSERT_EQ(vehicle.hold_calls, 1);

    grant();
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

TEST_F(Authority, ReleaseWhileStreamingDisarmedDoesNotHold)
{
    hal.util->set_soft_armed(false);
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, ReleaseWhileAlreadyHoldingDoesNotHoldTwice)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(600);
    ASSERT_EQ(vehicle.hold_calls, 1);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// ---------------------------------------------------------------------------
// arming requested from another thread is carried out by the main thread
// ---------------------------------------------------------------------------

TEST_F(Authority, ArmRequestIsCarriedOutByTheWatchdogThread)
{
    grant();
    bool result = false;
    ASSERT_TRUE(vehicle.queue_arm_request(true, AP_Arming::Method::DDS, true));
    // nothing happens in the requesting thread
    EXPECT_EQ(vehicle.arm_calls, 0);
    EXPECT_FALSE(vehicle.take_arm_result(result));

    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.arm_calls, 1);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_TRUE(result);
    // the result is handed over once
    EXPECT_FALSE(vehicle.take_arm_result(result));

    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.arm_calls, 1);
}

TEST_F(Authority, ArmRequestReportsRefusal)
{
    grant();
    vehicle.arm_works = false;
    bool result = true;
    ASSERT_TRUE(vehicle.queue_arm_request(true, AP_Arming::Method::DDS, true));
    advance_with_heartbeat_ms(50);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
}

TEST_F(Authority, DisarmRequestIsCarriedOut)
{
    grant();
    bool result = false;
    ASSERT_TRUE(vehicle.queue_arm_request(false, AP_Arming::Method::DDS, true));
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.disarm_calls, 1);
    EXPECT_EQ(vehicle.arm_calls, 0);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_TRUE(result);
}

TEST_F(Authority, ArmRequestIsRefusedIfAuthorityWasLostMeanwhile)
{
    grant();
    bool result = true;
    ASSERT_TRUE(vehicle.queue_arm_request(true, AP_Arming::Method::DDS, true));
    // the pilot takes the vehicle before the main thread gets to the request
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.arm_calls, 0);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
}

TEST_F(Authority, ArmRequestIsRefusedWhileTheCutoffIsOn)
{
    config.rc_cutoff_channel = 7;
    reconfigure();
    grant();
    bool result = true;
    ASSERT_TRUE(vehicle.queue_arm_request(true, AP_Arming::Method::DDS, true));
    vehicle.rc_pwm[6] = 1900;
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.arm_calls, 0);
    ASSERT_TRUE(vehicle.take_arm_result(result));
    EXPECT_FALSE(result);
}

TEST_F(Authority, OnlyOneArmRequestAtATime)
{
    grant();
    ASSERT_TRUE(vehicle.queue_arm_request(true, AP_Arming::Method::DDS, true));
    EXPECT_FALSE(vehicle.queue_arm_request(true, AP_Arming::Method::DDS, true));
    advance_with_heartbeat_ms(50);
    bool result = false;
    ASSERT_TRUE(vehicle.take_arm_result(result));
    // and the next one is accepted again
    EXPECT_TRUE(vehicle.queue_arm_request(false, AP_Arming::Method::DDS, true));
}

TEST_F(Authority, AbandonedArmRequestIsNotCarriedOut)
{
    grant();
    ASSERT_TRUE(vehicle.queue_arm_request(true, AP_Arming::Method::DDS, true));
    vehicle.abandon_arm_request();
    advance_with_heartbeat_ms(200);
    EXPECT_EQ(vehicle.arm_calls, 0);
    bool result = false;
    EXPECT_FALSE(vehicle.take_arm_result(result));
    // a new request starts from a clean slate
    ASSERT_TRUE(vehicle.queue_arm_request(true, AP_Arming::Method::DDS, true));
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.arm_calls, 1);
}

// ---------------------------------------------------------------------------
// RC overrides set by the companion
// ---------------------------------------------------------------------------

TEST_F(Authority, RcOverridesAreRemovedOnRelease)
{
    grant();
    vehicle.note_rc_override();
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.rc_override_clears, 1);
}

TEST_F(Authority, RcOverridesAreRemovedWhenThePilotTakesOver)
{
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    vehicle.update();
    grant();
    vehicle.note_rc_override();
    vehicle.set_mode(MODE_AUTO, ModeReason::RC_COMMAND);
    advance_with_heartbeat_ms(50);
    ASSERT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
    EXPECT_EQ(vehicle.rc_override_clears, 1);
}

TEST_F(Authority, RcOverridesAreRemovedOnHeartbeatLoss)
{
    // the companion flies a pilot mode with RC overrides and then dies
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    vehicle.update();
    grant();
    vehicle.note_rc_override();
    advance_ms(5100);
    ASSERT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.rc_override_clears, 1);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, OverridesTheCompanionDidNotSetAreLeftAlone)
{
    // for example a ground station joystick
    grant();
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.rc_override_clears, 0);

    // an override noted without authority is not the companion's either
    vehicle.note_rc_override();
    grant();
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.rc_override_clears, 0);
}

// ---------------------------------------------------------------------------
// a command arriving before the watchdog has seen a mode change
// ---------------------------------------------------------------------------

TEST_F(Authority, PilotModeChangeIsSeenByTheNextCommand)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    // the watchdog has not run yet, and the companion sends a command
    EXPECT_EQ(vehicle.check_authority(), Result::NO_AUTHORITY);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
}

TEST_F(Authority, RefusedCompanionCommandDoesNotHideAPilotModeChange)
{
    grant();
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    // a companion command that changed nothing is reported before the watchdog runs
    vehicle.companion_changed_mode();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::PILOT_MODE_CHANGE);
}

// ---------------------------------------------------------------------------
// a stream left over from an earlier flight
// ---------------------------------------------------------------------------

TEST_F(Authority, OldStreamDoesNotTripTheWatchdogAfterRearming)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    // the companion lands the vehicle, and later flies it again
    ASSERT_TRUE(vehicle.land(ModeReason::DDS_COMMAND));
    vehicle.companion_changed_mode();
    advance_with_heartbeat_ms(200);
    hal.util->set_soft_armed(false);
    advance_with_heartbeat_ms(2000);

    vehicle.set_mode(MODE_GUIDED, ModeReason::DDS_COMMAND);
    vehicle.companion_changed_mode();
    hal.util->set_soft_armed(true);
    advance_with_heartbeat_ms(1000);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, StreamStartedOnTheGroundIsWatchedOnceArmed)
{
    hal.util->set_soft_armed(false);
    grant();
    // setpoints keep coming while the vehicle is armed
    for (uint8_t i = 0; i < 10; i++) {
        vehicle.note_setpoint(Setpoint::VELOCITY, true);
        advance_with_heartbeat_ms(50);
    }
    hal.util->set_soft_armed(true);
    for (uint8_t i = 0; i < 10; i++) {
        vehicle.note_setpoint(Setpoint::VELOCITY, true);
        advance_with_heartbeat_ms(50);
    }
    ASSERT_EQ(vehicle.hold_calls, 0);
    // and then stop
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.state(), State::HOLD);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// ---------------------------------------------------------------------------
// implicit authority after control was taken away
// ---------------------------------------------------------------------------

TEST_F(Authority, ImplicitAuthorityIsNotTakenBackByAStream)
{
    config.implicit_authority = true;
    reconfigure();
    ASSERT_EQ(vehicle.check_authority(false), Result::ACCEPTED);
    vehicle.note_setpoint(Setpoint::VELOCITY, true);

    // the ground station takes the vehicle and the stream carries on
    vehicle.gcs_override();
    ASSERT_EQ(vehicle.state(), State::RELEASED);
    for (uint8_t i = 0; i < 20; i++) {
        EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);
        advance_ms(50);
    }
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::GCS_OVERRIDE);

    // a deliberate request takes it back
    EXPECT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

TEST_F(Authority, ImplicitAuthorityIsNotTakenBackByAStreamAfterThePilotOrTheWatchdog)
{
    config.implicit_authority = true;
    config.rc_cutoff_channel = 7;
    reconfigure();

    // the pilot changes mode
    ASSERT_EQ(vehicle.check_authority(false), Result::ACCEPTED);
    vehicle.set_mode(MODE_LOITER, ModeReason::RC_COMMAND);
    advance_ms(50);
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);
    vehicle.set_mode(MODE_GUIDED, ModeReason::RC_COMMAND);
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);

    // the cut-off switch goes on and off again
    ASSERT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    vehicle.rc_pwm[6] = 1900;
    advance_ms(50);
    vehicle.rc_pwm[6] = 1100;
    advance_ms(50);
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);

    // the heartbeat is lost
    ASSERT_EQ(vehicle.check_authority(true), Result::ACCEPTED);
    vehicle.heartbeat();
    advance_ms(5100);
    ASSERT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
    EXPECT_EQ(vehicle.check_authority(false), Result::NO_AUTHORITY);
}

TEST_F(Authority, ImplicitAuthorityReturnsToAStreamAfterTheCompanionGaveItUp)
{
    config.implicit_authority = true;
    reconfigure();
    ASSERT_EQ(vehicle.check_authority(false), Result::ACCEPTED);
    vehicle.release_authority(Reason::RELEASED_BY_COMPANION);
    EXPECT_EQ(vehicle.check_authority(false), Result::ACCEPTED);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
}

// ---------------------------------------------------------------------------
// status reporting
// ---------------------------------------------------------------------------

TEST_F(Authority, StatusReportsAgesAndCounters)
{
    grant();
    EXPECT_EQ(vehicle.status().setpoint_age_ms, UINT32_MAX);
    EXPECT_EQ(vehicle.status().heartbeat_age_ms, UINT32_MAX);

    vehicle.heartbeat();
    vehicle.note_setpoint(Setpoint::TRAJECTORY, true);
    advance_ms(250);
    AP_ExternalControl::Status status = vehicle.status();
    EXPECT_EQ(status.setpoint_age_ms, 250U);
    EXPECT_EQ(status.heartbeat_age_ms, 250U);
    EXPECT_EQ(status.setpoint_type, Setpoint::TRAJECTORY);
    EXPECT_EQ(status.last_result, Result::ACCEPTED);
    EXPECT_EQ(status.accepted_count, 1U);

    vehicle.note_rejected(Result::INVALID);
    vehicle.note_rejected(Result::NOT_READY);
    status = vehicle.status();
    EXPECT_EQ(status.rejected_count, 2U);
    EXPECT_EQ(status.last_result, Result::NOT_READY);
}

TEST_F(Authority, RejectedSetpointsDoNotFeedTheWatchdog)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    // the companion keeps sending, but everything it sends is refused
    for (uint8_t i = 0; i < 12; i++) {
        vehicle.note_rejected(Result::INVALID);
        advance_with_heartbeat_ms(50);
    }
    EXPECT_EQ(vehicle.state(), State::HOLD);
    EXPECT_EQ(vehicle.hold_calls, 1);
}

// ---------------------------------------------------------------------------
// robustness
// ---------------------------------------------------------------------------

TEST_F(Authority, SurvivesMillisecondCounterWrap)
{
    // start just before the 32 bit millisecond counter wraps (about 49.7 days)
    now_us = (uint64_t(UINT32_MAX) - 300) * 1000ULL;
    vehicle.time_us = now_us;
    vehicle.update();

    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    // keep streaming straight through the wrap
    for (uint8_t i = 0; i < 20; i++) {
        advance_with_heartbeat_ms(50);
        vehicle.note_setpoint(Setpoint::VELOCITY, true);
    }
    EXPECT_EQ(vehicle.state(), State::ACTIVE);
    EXPECT_EQ(vehicle.hold_calls, 0);

    // and the watchdog still fires after it
    advance_with_heartbeat_ms(600);
    EXPECT_EQ(vehicle.state(), State::HOLD);
    advance_ms(5100);
    EXPECT_EQ(vehicle.state(), State::RELEASED);
    EXPECT_EQ(vehicle.reason(), Reason::HEARTBEAT_TIMEOUT);
}

TEST_F(Authority, NoVehicleMeansNoWatchdogAction)
{
    grant();
    vehicle.have_vehicle = false;
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_ms(10000);
    EXPECT_EQ(vehicle.hold_calls, 0);
}

TEST_F(Authority, ConfigChangeTakesEffectWhileRunning)
{
    grant();
    vehicle.note_setpoint(Setpoint::VELOCITY, true);
    advance_with_heartbeat_ms(300);
    EXPECT_EQ(vehicle.state(), State::ACTIVE);

    config.setpoint_timeout_ms = 200;
    reconfigure();
    advance_with_heartbeat_ms(50);
    EXPECT_EQ(vehicle.state(), State::HOLD);
}


// a disarm by the pilot or the ground station takes authority away
TEST_F(Authority, PilotOrGcsDisarmTakesAuthority)
{
    const struct {
        AP_Arming::Method method;
        Reason reason;
    } cases[] = {
        { AP_Arming::Method::RUDDER, Reason::PILOT_DISARM },
        { AP_Arming::Method::AUXSWITCH, Reason::PILOT_DISARM },
        { AP_Arming::Method::MAVLINK, Reason::GCS_DISARM },
    };
    for (const auto &c : cases) {
        hal.util->set_soft_armed(true);
        grant();
        advance_with_heartbeat_ms(100);
        vehicle.last_disarm = c.method;
        hal.util->set_soft_armed(false);
        advance_with_heartbeat_ms(100);
        EXPECT_EQ(vehicle.state(), State::RELEASED);
        EXPECT_EQ(vehicle.reason(), c.reason);
    }
}

// the companion's own disarm, landing and failsafe disarms leave authority alone
TEST_F(Authority, OtherDisarmsKeepAuthority)
{
    const AP_Arming::Method methods[] = {
        AP_Arming::Method::DDS,
        AP_Arming::Method::LANDED,
        AP_Arming::Method::DISARMDELAY,
        AP_Arming::Method::BATTERYFAILSAFE,
    };
    for (const auto method : methods) {
        hal.util->set_soft_armed(true);
        grant();
        advance_with_heartbeat_ms(100);
        vehicle.last_disarm = method;
        hal.util->set_soft_armed(false);
        advance_with_heartbeat_ms(100);
        EXPECT_NE(vehicle.state(), State::RELEASED);
    }
}

#endif // AP_EXTERNAL_CONTROL_ENABLED

AP_GTEST_MAIN()
